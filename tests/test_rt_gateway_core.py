"""针对 RT-Gateway 神经中枢（ServiceRegistry / MotionArbiter / LocalSafetyShield / RTGatewayCore）的完整边界与负面测试。"""

from __future__ import annotations

import math
import sys
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "edge-ros2"))
sys.path.insert(0, str(ROOT / "harness"))

from bench_ipc import MockMCoreSimulator  # noqa: E402
from omni_gateway import (  # noqa: E402
    ArbiterError,
    BehaviorSpec,
    LocalSafetyShield,
    MotionArbiter,
    RTGatewayCore,
    ServiceRegistry,
    ShieldConfig,
)
from omni_gateway.proto import (  # noqa: E402
    Capability,
    CmdMotionHb,
    ExecMode,
    FsmState,
    SafetyVeto,
    TlmChassisFast,
)


class ServiceRegistryTests(unittest.TestCase):
    def test_capability_gating_and_runtime_service_degradation(self) -> None:
        """缺硬件能力时禁止 load；能力对齐后允许 load；服务超时掉线时运行时自动降级。"""
        reg = ServiceRegistry()
        spec = BehaviorSpec(
            name="visual_patrol",
            required_caps=int(Capability.CHASSIS_DIFF | Capability.IMU_6DOF),
            required_services=("ai_perception",),
        )

        # 未握手前能力位图为 0，必须拒绝加载
        ok, reason = reg.register_behavior(spec)
        self.assertFalse(ok)
        self.assertIn("MISSING_CAPABILITY", reason)

        # M7 仅上报底盘能力而无 IMU 时，仍必须拒绝加载
        reg.on_capability_report(int(Capability.CHASSIS_DIFF), now_ms=100)
        ok, reason = reg.register_behavior(spec)
        self.assertFalse(ok)
        self.assertIn("IMU_6DOF", reason)

        # 能力满足后加载成功，但此时 ai_perception 未上线，运行时不可用
        reg.on_capability_report(int(Capability.CHASSIS_DIFF | Capability.IMU_6DOF), now_ms=200)
        ok, reason = reg.register_behavior(spec)
        self.assertTrue(ok)
        avail, reason = reg.is_behavior_available("visual_patrol", now_ms=200)
        self.assertFalse(avail)
        self.assertIn("DEGRADED_SERVICE", reason)

        # 感知心跳上线 -> 正常可用 -> 超过 TTL=500ms 未续报 -> 自动降级
        reg.update_service_health("ai_perception", healthy=True, now_ms=250, ttl_ms=500)
        self.assertEqual(reg.is_behavior_available("visual_patrol", now_ms=700), (True, "OK"))
        avail, reason = reg.is_behavior_available("visual_patrol", now_ms=800)
        self.assertFalse(avail)
        self.assertIn("ai_perception", reason)

        # M 核重启复位丢失 IMU 能力时，已加载行为也应检测出能力降级
        reg.update_service_health("ai_perception", healthy=True, now_ms=810, ttl_ms=500)
        reg.on_capability_report(int(Capability.CHASSIS_DIFF), now_ms=820)
        avail, reason = reg.is_behavior_available("visual_patrol", now_ms=820)
        self.assertFalse(avail)
        self.assertIn("DEGRADED_CAPABILITY", reason)

    def test_invalid_registry_inputs_rejected(self) -> None:
        reg = ServiceRegistry()
        with self.assertRaises(ValueError):
            reg.on_capability_report(-1, now_ms=0)
        with self.assertRaises(ValueError):
            reg.update_service_health("", True, now_ms=0)
        with self.assertRaises(ValueError):
            reg.update_service_health("ai_perception", True, now_ms=0, ttl_ms=0)
        self.assertEqual(reg.register_behavior(BehaviorSpec(name="")), (False, "INVALID_BEHAVIOR_NAME"))


class MotionArbiterTests(unittest.TestCase):
    def test_fail_fast_preemption_and_stale_token_rejection(self) -> None:
        """同级互斥立刻返回 ERR_BUSY 不排队；MANUAL 抢占后旧令牌必须彻底失效。"""
        arb = MotionArbiter(default_lease_ttl_ms=500, cmd_timeout_ms=200)

        # SCRIPT 先取得租约
        r_script = arb.acquire_lease(ExecMode.SCRIPT, now_ms=1000)
        self.assertEqual(r_script.code, ArbiterError.OK)
        assert r_script.lease is not None
        self.assertEqual(
            arb.submit_command(ExecMode.SCRIPT, r_script.lease.lease_id, 300, 50, now_ms=1010),
            ArbiterError.OK,
        )

        # VLA 同级冲突必须立刻返回 ERR_BUSY（严禁排队）
        r_vla = arb.acquire_lease(ExecMode.VLA, now_ms=1020)
        self.assertEqual(r_vla.code, ArbiterError.ERR_BUSY)
        self.assertIsNone(r_vla.lease)

        # MANUAL 高优抢占成功，且立即清零前任速度（新任尚未发指令前应为 IDLE_LOCKED 0）
        r_manual = arb.acquire_lease(ExecMode.MANUAL, now_ms=1030)
        self.assertEqual(r_manual.code, ArbiterError.OK)
        assert r_manual.lease is not None
        self.assertGreater(r_manual.lease.lease_id, r_script.lease.lease_id)

        resolved_pre_cmd = arb.resolve(now_ms=1035)
        self.assertEqual(resolved_pre_cmd.exec_mode, ExecMode.MANUAL)
        self.assertEqual(resolved_pre_cmd.req_state, FsmState.IDLE_LOCKED)
        self.assertEqual(resolved_pre_cmd.vx_mm_s, 0)

        # 被抢占的 SCRIPT 拿旧 lease_id 发速度，必须被拒绝，不能穿透影响 MANUAL
        self.assertEqual(
            arb.submit_command(ExecMode.SCRIPT, r_script.lease.lease_id, 600, 0, now_ms=1040),
            ArbiterError.ERR_INVALID_TOKEN,
        )

    def test_manual_release_goes_to_idle_never_bounces_back(self) -> None:
        """MANUAL 抢占 SCRIPT 后松手，必须退回 NONE / IDLE_LOCKED，绝不自动弹回 SCRIPT。"""
        arb = MotionArbiter()
        arb.acquire_lease(ExecMode.SCRIPT, now_ms=0)
        r_man = arb.acquire_lease(ExecMode.MANUAL, now_ms=10)
        assert r_man.lease is not None
        arb.submit_command(ExecMode.MANUAL, r_man.lease.lease_id, -200, 0, now_ms=20)

        rel = arb.release_lease(ExecMode.MANUAL, r_man.lease.lease_id, now_ms=100)
        self.assertEqual(rel.code, ArbiterError.OK)

        resolved = arb.resolve(now_ms=105)
        self.assertEqual(resolved.exec_mode, ExecMode.NONE)
        self.assertEqual(resolved.req_state, FsmState.IDLE_LOCKED)
        self.assertEqual(resolved.vx_mm_s, 0)
        self.assertEqual(resolved.wz_mrad_s, 0)

    def test_two_tier_timeout_cmd_stale_then_lease_eviction(self) -> None:
        """模拟 VLA 拿租约下发 500mm/s 后卡死：200ms 后先刹停，500ms 后彻底收权。"""
        arb = MotionArbiter(default_lease_ttl_ms=500, cmd_timeout_ms=200)
        res = arb.acquire_lease(ExecMode.VLA, now_ms=1000)
        assert res.lease is not None
        arb.submit_command(ExecMode.VLA, res.lease.lease_id, 500, 100, now_ms=1000)

        # t=1100ms (经过 100ms)：正常 ACTIVE 输出 500
        r1 = arb.resolve(now_ms=1100)
        self.assertEqual(r1.req_state, FsmState.ACTIVE)
        self.assertEqual(r1.vx_mm_s, 500)
        self.assertFalse(r1.cmd_stale)

        # t=1250ms (经过 250ms > cmd_timeout 200ms, 仍 < lease_ttl 500ms)：保持租约但先刹停归零
        r2 = arb.resolve(now_ms=1250)
        self.assertEqual(r2.exec_mode, ExecMode.VLA)
        self.assertEqual(r2.req_state, FsmState.IDLE_LOCKED)
        self.assertEqual(r2.vx_mm_s, 0)
        self.assertTrue(r2.cmd_stale)

        # t=1600ms (经过 600ms > lease_ttl 500ms)：租约过期自动收回，允许 SCRIPT 立刻上车
        r3 = arb.resolve(now_ms=1600)
        self.assertEqual(r3.exec_mode, ExecMode.NONE)
        self.assertEqual(r3.req_state, FsmState.IDLE_LOCKED)
        self.assertEqual(arb.acquire_lease(ExecMode.SCRIPT, now_ms=1600).code, ArbiterError.OK)

    def test_invalid_commands_rejected(self) -> None:
        """拒绝 NONE 申请、负数 TTL、NaN/Inf 与超过 int16 范围的速度。"""
        arb = MotionArbiter()
        self.assertEqual(arb.acquire_lease(ExecMode.NONE, now_ms=0).code, ArbiterError.ERR_INVALID_MODE)
        self.assertEqual(arb.acquire_lease(ExecMode.SCRIPT, now_ms=0, ttl_ms=-10).code, ArbiterError.ERR_INVALID_CMD)

        lease = arb.acquire_lease(ExecMode.SCRIPT, now_ms=0).lease
        assert lease is not None
        for bad_vx, bad_wz in ((math.nan, 0.0), (100.0, math.inf), (40000.0, 0.0), (True, 0.0)):
            self.assertEqual(
                arb.submit_command(ExecMode.SCRIPT, lease.lease_id, bad_vx, bad_wz, now_ms=10),
                ArbiterError.ERR_INVALID_CMD,
            )


class LocalSafetyShieldTests(unittest.TestCase):
    def test_obstacle_stop_forward_allows_turn_and_reverse(self) -> None:
        """<0.35m 贴脸仅压零正向 vx，必须保留后退与原地转向脱困；0.35~1.0m 线性减速。"""
        shield = LocalSafetyShield(ShieldConfig(stop_dist_m=0.35, slow_dist_m=1.0, max_vx_mm_s=800))

        # 贴脸 0.25m：前进+转向 -> vx 压 0，wz 保留
        self.assertTrue(shield.update_observation(0.25, now_ms=100))
        d_fwd = shield.filter_command(500, 600, now_ms=150)
        self.assertEqual(d_fwd.vx_safe_mm_s, 0)
        self.assertEqual(d_fwd.wz_safe_mrad_s, 600)
        self.assertIn("OBSTACLE_STOP_FORWARD", d_fwd.reasons)

        # 贴脸 0.25m：倒车脱困 vx=-250 -> 完整保留
        d_rev = shield.filter_command(-250, -300, now_ms=150)
        self.assertEqual(d_rev.vx_safe_mm_s, -250)
        self.assertEqual(d_rev.wz_safe_mrad_s, -300)
        self.assertFalse(d_rev.clamped)

        # 缓冲带中点 0.675m -> 正向上限 800 * 0.5 = 400mm/s
        self.assertTrue(shield.update_observation(0.675, now_ms=200))
        d_slow = shield.filter_command(750, 0, now_ms=250)
        self.assertEqual(d_slow.vx_safe_mm_s, 400)
        self.assertIn("OBSTACLE_SLOWDOWN", d_slow.reasons)

    def test_perception_stale_or_invalid_locks_zero_all_axes(self) -> None:
        """从未收到观测、感知断流 >500ms、或输入 NaN/负距离时，全轴必须锁死为 (0, 0)。"""
        shield = LocalSafetyShield()

        # 未曾收到观测 -> 锁零
        d_init = shield.filter_command(200, 300, now_ms=100)
        self.assertEqual((d_init.vx_safe_mm_s, d_init.wz_safe_mrad_s), (0, 0))
        self.assertIn("PERCEPTION_STALE", d_init.reasons)

        # 非法观测（负距离 / NaN）必须被拒收，且不能覆盖已有安全态
        self.assertFalse(shield.update_observation(-0.5, now_ms=150))
        self.assertFalse(shield.update_observation(math.nan, now_ms=150))

        # 注入合法 2.5m 观测后，模拟 AI-Perception OOM 断流 600ms (>500ms)
        self.assertTrue(shield.update_observation(2.5, now_ms=1000))
        self.assertEqual(shield.filter_command(300, 200, now_ms=1400).vx_safe_mm_s, 300)
        d_stale = shield.filter_command(-200, 400, now_ms=1600)
        self.assertEqual((d_stale.vx_safe_mm_s, d_stale.wz_safe_mrad_s), (0, 0))
        self.assertIn("PERCEPTION_STALE", d_stale.reasons)

        # 非法速度输入 NaN/Inf 必须锁零
        d_nan = shield.filter_command(math.nan, 100, now_ms=1200)
        self.assertEqual((d_nan.vx_safe_mm_s, d_nan.wz_safe_mrad_s), (0, 0))
        self.assertIn("INVALID_INPUT", d_nan.reasons)


class RTGatewayCoreTests(unittest.TestCase):
    def test_mcore_fault_veto_overrides_manual_and_revokes_lease(self) -> None:
        """M 核进入 SAFE_STOP 时拥有一票否决权，必须压倒 MANUAL 并吊销其租约。"""
        gw = RTGatewayCore()
        gw.shield.update_observation(3.0, now_ms=100)
        lease = gw.arbiter.acquire_lease(ExecMode.MANUAL, now_ms=100).lease
        assert lease is not None
        gw.arbiter.submit_command(ExecMode.MANUAL, lease.lease_id, 400, 0, now_ms=105)

        # M 核回报硬故障
        gw.on_mcore_telemetry(
            TlmChassisFast(fsm_state=int(FsmState.SAFE_STOP), fault_bits=int(SafetyVeto.OVERCURRENT)),
            now_ms=110,
        )
        out = gw.step(now_ms=115)
        self.assertTrue(out.mcore_fault_active)
        self.assertEqual(out.cmd_frame.req_state, FsmState.IDLE_LOCKED)
        self.assertEqual(out.cmd_frame.exec_mode, ExecMode.NONE)
        self.assertEqual((out.cmd_frame.vx_mm_s, out.cmd_frame.wz_mrad_s), (0, 0))
        self.assertIsNone(gw.arbiter.get_current_lease(now_ms=115))

    def test_concurrent_stress_without_deadlock_or_frame_corruption(self) -> None:
        """多线程并发申请/发令/更新感知 + 100Hz step()，不得出现死锁、异常或非法 CAN 帧。"""
        gw = RTGatewayCore()
        errors: list[BaseException] = []
        stop = threading.Event()

        def worker(mode: ExecMode) -> None:
            t_ms = 100
            try:
                while not stop.is_set():
                    t_ms += 5
                    res = gw.arbiter.acquire_lease(mode, now_ms=t_ms, ttl_ms=300)
                    if res.lease is not None:
                        gw.arbiter.submit_command(mode, res.lease.lease_id, 300, 100, now_ms=t_ms)
                        if t_ms % 25 == 0:
                            gw.arbiter.release_lease(mode, res.lease.lease_id, now_ms=t_ms)
                    time.sleep(0.001)
            except BaseException as exc:  # noqa: BLE001
                errors.append(exc)

        def perception_worker() -> None:
            t_ms = 100
            try:
                while not stop.is_set():
                    t_ms += 10
                    gw.shield.update_observation(0.8, now_ms=t_ms)
                    time.sleep(0.001)
            except BaseException as exc:  # noqa: BLE001
                errors.append(exc)

        threads = [
            threading.Thread(target=worker, args=(ExecMode.SCRIPT,)),
            threading.Thread(target=worker, args=(ExecMode.VLA,)),
            threading.Thread(target=worker, args=(ExecMode.MANUAL,)),
            threading.Thread(target=perception_worker),
        ]
        for th in threads:
            th.start()

        now_ms = 100
        for _ in range(150):
            now_ms += 5
            out = gw.step(now_ms=now_ms)
            packed = out.cmd_frame.pack()
            unpacked = CmdMotionHb.unpack(packed)
            self.assertEqual(unpacked.seq_id, out.cmd_frame.seq_id)
            time.sleep(0.001)

        stop.set()
        for th in threads:
            th.join(timeout=2.0)
            self.assertFalse(th.is_alive())
        self.assertEqual(errors, [])

    def test_integration_with_mock_mcore_strategy_x_and_y(self) -> None:
        """端到端联动 MockMCoreSimulator：感知 OOM 仅悬停不断心跳（策略 X），网关停摆则 200ms 急停（策略 Y）。"""
        sim = MockMCoreSimulator()
        gw = RTGatewayCore()
        sim.start()
        try:
            t0_ms = int(time.perf_counter() * 1000)
            gw.shield.update_observation(2.5, now_ms=t0_ms)
            lease = gw.arbiter.acquire_lease(ExecMode.SCRIPT, now_ms=t0_ms, ttl_ms=2000).lease
            assert lease is not None

            # 1. 感知健康阶段（10 帧 = 100ms）：M 核进入 ACTIVE 且速度为 350mm/s
            for _ in range(10):
                now_ms = int(time.perf_counter() * 1000)
                gw.arbiter.submit_command(ExecMode.SCRIPT, lease.lease_id, 350, 0, now_ms=now_ms)
                gw.shield.update_observation(2.5, now_ms=now_ms)
                out = gw.step(now_ms=now_ms)
                sim.send(CmdMotionHb.CAN_ID, out.cmd_frame.pack())
                pkt = sim.recv(timeout_s=0.02)
                if pkt and pkt[0] == TlmChassisFast.CAN_ID:
                    gw.on_mcore_telemetry(TlmChassisFast.unpack(pkt[1]), now_ms=now_ms)
                time.sleep(0.01)

            # 2. 模拟 AI-Perception OOM（停止更新观测 > 500ms），但 RT-Gateway 继续 100Hz step()（策略 X）
            last_tlm: TlmChassisFast | None = None
            deadline = time.perf_counter() + 0.65
            while time.perf_counter() < deadline:
                now_ms = int(time.perf_counter() * 1000)
                gw.arbiter.submit_command(ExecMode.SCRIPT, lease.lease_id, 350, 0, now_ms=now_ms)
                out = gw.step(now_ms=now_ms)
                sim.send(CmdMotionHb.CAN_ID, out.cmd_frame.pack())
                pkt = sim.recv(timeout_s=0.02)
                if pkt and pkt[0] == TlmChassisFast.CAN_ID:
                    last_tlm = TlmChassisFast.unpack(pkt[1])
                    gw.on_mcore_telemetry(last_tlm, now_ms=now_ms)
                time.sleep(0.01)

            assert last_tlm is not None
            self.assertEqual(last_tlm.fsm_state, int(FsmState.IDLE_LOCKED))
            self.assertEqual(last_tlm.vx_act_mm_s, 0)
            self.assertEqual(last_tlm.fault_bits, 0)  # 策略 X 关键验证：未触发 M 核 SAFE_STOP

            # 3. 模拟 RT-Gateway 自身死锁停发 260ms -> M 核必须硬切 SAFE_STOP（策略 Y）
            tripped = False
            stop_deadline = time.perf_counter() + 0.35
            while time.perf_counter() < stop_deadline:
                pkt = sim.recv(timeout_s=0.02)
                if pkt and pkt[0] == TlmChassisFast.CAN_ID:
                    tlm = TlmChassisFast.unpack(pkt[1])
                    if tlm.fsm_state == int(FsmState.SAFE_STOP) and (tlm.fault_bits & int(SafetyVeto.HEARTBEAT_TIMEOUT)):
                        tripped = True
                        break
            self.assertTrue(tripped)
        finally:
            sim.close()


if __name__ == "__main__":
    unittest.main()
