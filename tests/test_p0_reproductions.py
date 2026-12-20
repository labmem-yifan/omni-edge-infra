"""R1 全部 12 个 P0 缺陷的最小复现隔离测试集（纯 Python 3.12 标准库，零第三方依赖）。

所有测试针对当前冻结源码，确定性复现并断言目标 P0 缺陷真实存在：
  - FW-P0-1: M 核看门狗 rx_uptime_ms > 0 门禁在 uptime=0 时永久绕过
  - FW-P0-2: K_THREAD_DEFINE 延时为 0 且 can_start() 早于 can_add_rx_filter_msgq() 导致抢跑
  - FW-P0-3: Zbus 栈结构体未初始化 + 忽略返回值导致 -EAGAIN 脏数据与 RMW 丢故障位
  - GW-P0-1: [FIXED] TriggeredBlackboxRecorder 写盘线程隔离异常，不再因坏 meta 崩溃导致 flush/close 死锁
  - GW-P0-2: MotionArbiter 同级同模式重入返回相同 lease_id 导致双调用方互相覆写
  - GW-P0-3: RTGatewayCore.step() 无锁 TOCTOU 穿透 M 核 SAFE_STOP 与 _tx_seq_id 竞态
  - INF-P0-1: docker-compose.rdkx5.yml 缺失 IPC_LOCK/memlock 且非实时容器配 host 网络
  - INF-P0-2: check_all.py 静态门禁漏放相对导入、动态导入、漏网模块名与直接文件写
  - INF-P0-3: SocketCanTransport 与 candecode 遇到 16B 帧崩溃、非阻塞泄漏与 EFF 掩码伪装
  - INF-P0-4: bench_ipc.run_benchmark 遇单帧坏 CRC 崩溃、65536 溢出、迟到半拍误计丢包
  - INF-P0-5: glassbox_harness 无持久化且 NaN/空 echo 绕过门禁与灵敏度探针
  - INF-P0-6: load_incident/ControlPlaneService 路径穿越与 app.py 无鉴权 0.0.0.0 暴露
"""

from __future__ import annotations

import ast
import contextlib
import inspect
import io
import json
import math
import socket
import struct
import sys
import tempfile
import threading
import time
import unittest
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
for _sub in (
    ROOT / "edge-ros2",
    ROOT / "ops-agent",
    ROOT / "harness",
    ROOT / "tools",
    ROOT / "infra-platform" / "backend",
):
    if str(_sub) not in sys.path:
        sys.path.insert(0, str(_sub))

import bench_ipc  # noqa: E402
import candecode  # noqa: E402
import check_all  # noqa: E402
import glassbox_harness  # noqa: E402
from control_service import ControlPlaneService  # noqa: E402
from omni_gateway import ArbiterError, MotionArbiter, RTGatewayCore  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    WATCHDOG_TIMEOUT_MS,
    CmdMotionHb,
    ExecMode,
    FsmState,
    MgmtMsgType,
    SafetyVeto,
    SysMgmtReq,
    TlmChassisFast,
)
from ops_agent.blackbox_recorder import (  # noqa: E402
    BlackboxConfig,
    TriggeredBlackboxRecorder,
    load_incident,
)


def _parse_compose_services_stdlib(yml_text: str) -> dict[str, dict[str, Any]]:
    """纯 stdlib 极简 YAML 解析器，提取 docker-compose services 下的键、列表与嵌套字段。"""
    services: dict[str, dict[str, Any]] = {}
    in_services = False
    cur_svc: str | None = None
    cur_list_key: str | None = None
    cur_dict_key: str | None = None

    for raw_line in yml_text.splitlines():
        no_comment = raw_line.split("#", 1)[0].rstrip()
        if not no_comment.strip():
            continue
        indent = len(no_comment) - len(no_comment.lstrip(" "))
        stripped = no_comment.strip()

        if indent == 0:
            in_services = stripped == "services:"
            cur_svc = None
            cur_list_key = None
            cur_dict_key = None
            continue
        if not in_services:
            continue

        if indent == 2 and stripped.endswith(":"):
            cur_svc = stripped[:-1].strip()
            services[cur_svc] = {}
            cur_list_key = None
            cur_dict_key = None
            continue
        if cur_svc is None:
            continue

        if indent == 4 and ":" in stripped:
            key, val = stripped.split(":", 1)
            key = key.strip()
            val = val.strip()
            cur_list_key = None
            cur_dict_key = None
            if val == "":
                services[cur_svc][key] = None
                cur_list_key = key
                cur_dict_key = key
            else:
                services[cur_svc][key] = val.strip("\"'")
        elif indent >= 6 and stripped.startswith("- "):
            item = stripped[2:].strip().strip("\"'")
            assert cur_list_key is not None
            if not isinstance(services[cur_svc].get(cur_list_key), list):
                services[cur_svc][cur_list_key] = []
            services[cur_svc][cur_list_key].append(item)
        elif indent >= 6 and ":" in stripped and cur_dict_key is not None:
            k2, v2 = stripped.split(":", 1)
            if not isinstance(services[cur_svc].get(cur_dict_key), dict):
                services[cur_svc][cur_dict_key] = {}
            services[cur_svc][cur_dict_key][k2.strip()] = v2.strip().strip("\"'")

    return services


class P0DefectReproductionTests(unittest.TestCase):
    def test_fw_p0_1_watchdog_bypass_when_first_frame_at_uptime_zero(self) -> None:
        """FW-P0-1: 首帧在 k_uptime_get()==0 到达后，rx_uptime_ms>0 门禁导致看门狗永久绕过。"""
        main_c = (ROOT / "firmware-zephyr" / "src" / "main.c").read_text(encoding="utf-8")
        self.assertIn("cmd.rx_uptime_ms > 0", main_c)
        self.assertNotIn("hb_seen", main_c)

        @dataclass
        class ZbusMotionCmd:
            vx_mm_s: int = 0
            wz_mrad_s: int = 0
            last_seq: int = 0
            rx_uptime_ms: int = 0
            req_state: int = int(FsmState.IDLE_LOCKED)
            exec_mode: int = int(ExecMode.NONE)

        @dataclass
        class ZbusSafetyState:
            veto_mask: int = 0
            fsm_state: int = int(FsmState.IDLE_LOCKED)

        chan_motion_cmd = ZbusMotionCmd()
        chan_safety_state = ZbusSafetyState()
        uptime_ms = 0

        def bus_on_cmd_motion_hb(vx_mm_s: int, seq_id: int) -> None:
            nonlocal chan_motion_cmd
            chan_motion_cmd = ZbusMotionCmd(
                vx_mm_s=vx_mm_s,
                wz_mrad_s=0,
                last_seq=seq_id,
                rx_uptime_ms=uptime_ms,  # main.c: .rx_uptime_ms = k_uptime_get()
                req_state=int(FsmState.ACTIVE),
                exec_mode=int(ExecMode.SCRIPT),
            )

        def ctrl_step(now_ms: int) -> tuple[int, int, int]:
            nonlocal chan_safety_state
            cmd = ZbusMotionCmd(**vars(chan_motion_cmd))
            safety = ZbusSafetyState(**vars(chan_safety_state))
            if cmd.rx_uptime_ms > 0 and (now_ms - cmd.rx_uptime_ms) > WATCHDOG_TIMEOUT_MS:
                safety.veto_mask |= int(SafetyVeto.HEARTBEAT_TIMEOUT)
                safety.fsm_state = int(FsmState.SAFE_STOP)
            elif safety.veto_mask == 0:
                safety.fsm_state = (
                    int(FsmState.ACTIVE)
                    if cmd.req_state == int(FsmState.ACTIVE)
                    else int(FsmState.IDLE_LOCKED)
                )
            chan_safety_state = safety
            vx_act = cmd.vx_mm_s if safety.fsm_state == int(FsmState.ACTIVE) else 0
            return safety.fsm_state, safety.veto_mask, vx_act

        # 首帧在开机 0ms 到达（vx=500, ACTIVE），随后彻底断联推进至 250ms 与 1000ms
        bus_on_cmd_motion_hb(vx_mm_s=500, seq_id=1)
        for t in (250, 1000):
            fsm, veto, vx_act = ctrl_step(now_ms=t)
            self.assertEqual(fsm, int(FsmState.ACTIVE))
            self.assertEqual(veto, 0)
            self.assertEqual(vx_act, 500)

    def test_fw_p0_2_eager_thread_start_and_filter_ordering(self) -> None:
        """FW-P0-2: K_THREAD_DEFINE 零延时抢跑且 can_start 早于 rx_filter，导致未就绪发帧并亮绿不亮红。"""
        main_c = (ROOT / "firmware-zephyr" / "src" / "main.c").read_text(encoding="utf-8")
        self.assertRegex(
            main_c,
            r"K_THREAD_DEFINE\(\s*ctrl_tid\s*,\s*2048\s*,\s*ctrl_thread_fn\s*,\s*NULL\s*,\s*NULL\s*,\s*NULL\s*,\s*2\s*,\s*0\s*,\s*0\s*\)",
        )
        self.assertRegex(
            main_c,
            r"K_THREAD_DEFINE\(\s*bus_tid\s*,\s*2048\s*,\s*bus_thread_fn\s*,\s*NULL\s*,\s*NULL\s*,\s*NULL\s*,\s*3\s*,\s*0\s*,\s*0\s*\)",
        )
        self.assertNotIn("k_thread_start", main_c)
        self.assertLess(main_c.index("can_start("), main_c.index("can_add_rx_filter_msgq("))

        def run_zephyr_boot_model(can_ready: bool, yield_in_set_mode: bool) -> dict[str, Any]:
            events: list[str] = []
            green_led = 0
            red_led = 0
            can_started = False
            filters_added = False
            ctrl_started_at_boot = True  # K_THREAD_DEFINE(..., delay=0)

            def ctrl_run_ticks(ticks: int) -> None:
                nonlocal green_led, red_led
                led_state = False
                fsm_state = int(FsmState.IDLE_LOCKED)
                for t in range(1, ticks + 1):
                    events.append(f"ctrl_can_send(ready={can_ready},started={can_started},filters={filters_added})")
                    if (t % 100) == 0:
                        led_state = not led_state
                        green_led = 1 if led_state else 0
                    red_led = 1 if fsm_state == int(FsmState.SAFE_STOP) else 0

            # 模拟 main() 按 main.c:271-323 执行路径
            def main_fn() -> int:
                nonlocal can_started, filters_added
                if not can_ready:
                    events.append("main_exit_not_ready")
                    return -1
                events.append("can_set_mode")
                if yield_in_set_mode and ctrl_started_at_boot:
                    # main 在驱动锁/调度点让出，已零延时就绪的 ctrl_tid (prio 2) 立刻抢跑
                    ctrl_run_ticks(100)
                can_started = True
                events.append("can_start")
                filters_added = True
                events.append("can_add_rx_filter_msgq")
                return 0

            rc = main_fn()
            if rc == -1 and ctrl_started_at_boot:
                # main 退出后，静态创建的 ctrl_tid 仍持续运行并闪烁绿灯，红灯始终熄灭
                ctrl_run_ticks(100)
            return {
                "rc": rc,
                "events": events,
                "green_led": green_led,
                "red_led": red_led,
            }

        res_unready = run_zephyr_boot_model(can_ready=False, yield_in_set_mode=False)
        self.assertEqual(res_unready["rc"], -1)
        self.assertIn("ctrl_can_send(ready=False,started=False,filters=False)", res_unready["events"])
        self.assertEqual(res_unready["green_led"], 1)
        self.assertEqual(res_unready["red_led"], 0)

        res_yield = run_zephyr_boot_model(can_ready=True, yield_in_set_mode=True)
        self.assertIn("ctrl_can_send(ready=True,started=False,filters=False)", res_yield["events"])
        self.assertLess(
            res_yield["events"].index("ctrl_can_send(ready=True,started=False,filters=False)"),
            res_yield["events"].index("can_start"),
        )
        self.assertEqual(res_yield["green_led"], 1)
        self.assertEqual(res_yield["red_led"], 0)

    def test_fw_p0_3_uninitialized_zbus_stack_garbage_and_rmw_veto_wipe(self) -> None:
        """FW-P0-3: 未初始化栈变量 + (void)zbus_chan_read 导致 -EAGAIN 发布脏状态及 RMW 抹除故障位。"""
        main_c = (ROOT / "firmware-zephyr" / "src" / "main.c").read_text(encoding="utf-8")
        self.assertIn("struct zbus_motion_cmd cmd;", main_c)
        self.assertIn("struct zbus_safety_state safety;", main_c)
        self.assertIn("(void)zbus_chan_read(&chan_motion_cmd, &cmd, K_MSEC(2));", main_c)
        self.assertIn("(void)zbus_chan_read(&chan_safety_state, &safety, K_MSEC(2));", main_c)

        @dataclass
        class MotionCmd:
            vx_mm_s: int
            wz_mrad_s: int
            last_seq: int
            rx_uptime_ms: int
            req_state: int
            exec_mode: int

        @dataclass
        class SafetyState:
            veto_mask: int
            fsm_state: int

        # ① -EAGAIN 超时未覆盖未初始化栈变量，直接通过 0x201 发布栈垃圾 fsm_state=ACTIVE(2)
        chan_motion = MotionCmd(0, 0, 0, 0, int(FsmState.IDLE_LOCKED), int(ExecMode.NONE))
        chan_safety = SafetyState(0, int(FsmState.IDLE_LOCKED))
        stack_cmd = MotionCmd(777, 0, 99, 0, int(FsmState.ACTIVE), int(ExecMode.SCRIPT))
        stack_safety = SafetyState(0, int(FsmState.ACTIVE))

        def zbus_read_timeout() -> int:
            return -11  # -EAGAIN，未写入目标结构体

        _ = zbus_read_timeout()
        _ = zbus_read_timeout()
        now_ms = 50
        if stack_cmd.rx_uptime_ms > 0 and (now_ms - stack_cmd.rx_uptime_ms) > WATCHDOG_TIMEOUT_MS:
            stack_safety.veto_mask |= int(SafetyVeto.HEARTBEAT_TIMEOUT)
            stack_safety.fsm_state = int(FsmState.SAFE_STOP)
        elif stack_safety.veto_mask == 0:
            stack_safety.fsm_state = (
                int(FsmState.ACTIVE)
                if stack_cmd.req_state == int(FsmState.ACTIVE)
                else int(FsmState.IDLE_LOCKED)
            )
        chan_safety = SafetyState(**vars(stack_safety))
        tlm_fsm = chan_safety.fsm_state
        tlm_vx = stack_cmd.vx_mm_s if chan_safety.fsm_state == int(FsmState.ACTIVE) else 0
        self.assertEqual(tlm_fsm, int(FsmState.ACTIVE))
        self.assertEqual(tlm_vx, 777)

        # ② 读-改-写窗口被外部故障置位 OVERCURRENT 交错，过期写回静默抹除故障位
        chan_motion = MotionCmd(300, 0, 1, 10, int(FsmState.ACTIVE), int(ExecMode.SCRIPT))
        chan_safety = SafetyState(0, int(FsmState.IDLE_LOCKED))

        # ctrl_thread_fn 第 149-150 行读取快照
        local_cmd = MotionCmd(**vars(chan_motion))
        local_safety = SafetyState(**vars(chan_safety))

        # 交错窗口：外部故障发布 OVERCURRENT + SAFE_STOP
        chan_safety = SafetyState(
            veto_mask=int(SafetyVeto.OVERCURRENT),
            fsm_state=int(FsmState.SAFE_STOP),
        )

        # ctrl_thread_fn 继续执行第 158-172 行并回写过期 local_safety
        now_ms = 20
        if local_cmd.rx_uptime_ms > 0 and (now_ms - local_cmd.rx_uptime_ms) > WATCHDOG_TIMEOUT_MS:
            local_safety.veto_mask |= int(SafetyVeto.HEARTBEAT_TIMEOUT)
            local_safety.fsm_state = int(FsmState.SAFE_STOP)
        elif local_safety.veto_mask == 0:
            local_safety.fsm_state = (
                int(FsmState.ACTIVE)
                if local_cmd.req_state == int(FsmState.ACTIVE)
                else int(FsmState.IDLE_LOCKED)
            )
        chan_safety = SafetyState(**vars(local_safety))

        self.assertEqual(chan_safety.veto_mask, 0)
        self.assertEqual(chan_safety.fsm_state, int(FsmState.ACTIVE))

    def test_gw_p0_1_blackbox_worker_crash_causes_flush_and_close_deadlock(self) -> None:
        """GW-P0-1（已修复回归守卫）：不可序列化 meta 只计 failed_dumps，不崩溃也不死锁 flush/close。"""
        caught: list[BaseException] = []
        orig_excepthook = threading.excepthook

        def capture_excepthook(args: threading.ExceptHookArgs) -> None:
            if args.exc_value is not None:
                caught.append(args.exc_value)

        threading.excepthook = capture_excepthook
        try:
            with tempfile.TemporaryDirectory() as tmp:
                rec = TriggeredBlackboxRecorder(
                    Path(tmp),
                    BlackboxConfig(pre_trigger_ms=100, post_trigger_ms=10, max_pending_dumps=1),
                )
                rec.trigger("CRASH_META", now_ms=100, meta={"bad": object()})
                rec.flush_pending()
                self.assertTrue(rec._worker.is_alive())
                self.assertEqual(caught, [])
                self.assertGreaterEqual(rec.stats()["failed_dumps"], 1)

                # 后续合法事故仍可正常落盘，且 flush_pending()/close() 在超时内正常返回
                rec.ingest(200, "/tlm", b"ok_after_err")
                ok_id = rec.trigger("RECOVERY", now_ms=210, meta={"ok": True})
                assert ok_id is not None

                t_flush = threading.Thread(target=rec.flush_pending, daemon=True)
                t_flush.start()
                t_flush.join(timeout=1.0)
                self.assertFalse(t_flush.is_alive(), "flush_pending() 不应阻塞死锁")

                meta, frames = load_incident(Path(tmp), ok_id)
                self.assertEqual(meta["status"], "complete")
                self.assertEqual([fr.payload for fr in frames], [b"ok_after_err"])

                t_close = threading.Thread(target=rec.close, daemon=True)
                t_close.start()
                t_close.join(timeout=1.0)
                self.assertFalse(t_close.is_alive(), "close() 不应阻塞死锁")
                self.assertFalse(rec._worker.is_alive())
        finally:
            threading.excepthook = orig_excepthook

    def test_gw_p0_2_same_mode_reacquire_shares_lease_id_without_isolation(self) -> None:
        """GW-P0-2: 第二个 SCRIPT(force=False) 抢占成功且拿到相同 lease_id，双调用方可互相覆写。"""
        arb = MotionArbiter(default_lease_ttl_ms=500, cmd_timeout_ms=200)
        res1 = arb.acquire_lease(ExecMode.SCRIPT, now_ms=100, force=False)
        self.assertEqual(res1.code, ArbiterError.OK)
        assert res1.lease is not None
        self.assertEqual(arb.submit_command(ExecMode.SCRIPT, res1.lease.lease_id, 600, 0, now_ms=110), ArbiterError.OK)

        res2 = arb.acquire_lease(ExecMode.SCRIPT, now_ms=120, force=False)
        self.assertEqual(res2.code, ArbiterError.OK)
        assert res2.lease is not None
        self.assertEqual(res2.lease.lease_id, res1.lease.lease_id)

        self.assertEqual(
            arb.submit_command(ExecMode.SCRIPT, res2.lease.lease_id, -300, 120, now_ms=130),
            ArbiterError.OK,
        )
        self.assertEqual(arb.resolve(now_ms=135).vx_mm_s, -300)

        self.assertEqual(
            arb.submit_command(ExecMode.SCRIPT, res1.lease.lease_id, 600, 0, now_ms=140),
            ArbiterError.OK,
        )
        self.assertEqual(arb.resolve(now_ms=145).vx_mm_s, 600)

    def test_gw_p0_3_gateway_step_toctou_penetrates_safe_stop_and_seq_race(self) -> None:
        """GW-P0-3: step() 无锁 TOCTOU 穿透 M 核 SAFE_STOP 发出 ACTIVE(vx=600)，且 _tx_seq_id 存在并发竞态。"""
        gw = RTGatewayCore()
        gw.registry.update_service_health("ai_perception", healthy=True, now_ms=1000, ttl_ms=1000)
        gw.shield.update_observation(3.0, now_ms=1000)
        lease = gw.arbiter.acquire_lease(ExecMode.SCRIPT, now_ms=1000).lease
        assert lease is not None
        self.assertEqual(gw.arbiter.submit_command(ExecMode.SCRIPT, lease.lease_id, 600, 0, now_ms=1005), ArbiterError.OK)

        entered_resolve = threading.Event()
        allow_resume = threading.Event()
        orig_resolve = gw.arbiter.resolve
        hooked_once = False

        def blocked_once_resolve(now_ms: int) -> Any:
            nonlocal hooked_once
            resolved = orig_resolve(now_ms)
            if not hooked_once:
                hooked_once = True
                entered_resolve.set()
                allow_resume.wait(timeout=2.0)
            return resolved

        gw.arbiter.resolve = blocked_once_resolve  # type: ignore[method-assign]
        stale_out_box: list[Any] = []
        t_stale = threading.Thread(target=lambda: stale_out_box.append(gw.step(now_ms=1010)), daemon=True)
        t_stale.start()
        self.assertTrue(entered_resolve.wait(timeout=2.0))

        # M 核报告 SAFE_STOP + ESTOP_HW，主线程跑完一拍并吊销租约
        gw.on_mcore_telemetry(
            TlmChassisFast(fsm_state=int(FsmState.SAFE_STOP), fault_bits=int(SafetyVeto.ESTOP_HW)),
            now_ms=1015,
        )
        out_fault = gw.step(now_ms=1020)
        self.assertTrue(out_fault.mcore_fault_active)
        self.assertEqual(out_fault.cmd_frame.req_state, int(FsmState.IDLE_LOCKED))
        self.assertEqual(out_fault.cmd_frame.vx_mm_s, 0)
        self.assertIsNone(gw.arbiter.get_current_lease(now_ms=1020))

        # 放行滞后线程：其穿透 SAFE_STOP 发出 ACTIVE + vx=600
        allow_resume.set()
        t_stale.join(timeout=2.0)
        self.assertEqual(len(stale_out_box), 1)
        stale_out = stale_out_box[0]
        self.assertFalse(stale_out.mcore_fault_active)
        self.assertEqual(stale_out.cmd_frame.req_state, int(FsmState.ACTIVE))
        self.assertEqual(stale_out.cmd_frame.vx_mm_s, 600)

        # 第二部分：用确定性 trace 拦截复现 _tx_seq_id 读-改-写后读取旧/重复值竞态
        gw2 = RTGatewayCore()
        gw_src_file = str(Path(RTGatewayCore.__module__ and sys.modules[RTGatewayCore.__module__].__file__ or "").resolve())
        step_lines, start_line = inspect.getsourcelines(RTGatewayCore.step)
        seq_read_line = next(
            start_line + idx
            for idx, line in enumerate(step_lines)
            if "seq_id = self._tx_seq_id" in line
        )

        paused_before_seq_read = threading.Event()
        allow_seq_read = threading.Event()
        res_a: list[Any] = []

        def trace_pause(frame: Any, event: str, _arg: Any) -> Any:
            if (
                event == "line"
                and Path(frame.f_code.co_filename).resolve() == Path(gw_src_file)
                and frame.f_code.co_name == "step"
                and frame.f_lineno == seq_read_line
            ):
                paused_before_seq_read.set()
                allow_seq_read.wait(timeout=2.0)
                sys.settrace(None)
                return None
            return trace_pause

        def run_a() -> None:
            sys.settrace(trace_pause)
            try:
                res_a.append(gw2.step(now_ms=2000))
            finally:
                sys.settrace(None)

        ta = threading.Thread(target=run_a, daemon=True)
        ta.start()
        self.assertTrue(paused_before_seq_read.wait(timeout=2.0))
        out_b = gw2.step(now_ms=2005)
        allow_seq_read.set()
        ta.join(timeout=2.0)
        self.assertEqual(len(res_a), 1)
        self.assertEqual(res_a[0].cmd_frame.seq_id, out_b.cmd_frame.seq_id)

    def test_inf_p0_1_compose_missing_memlock_and_unprivileged_af_can_host_net(self) -> None:
        """INF-P0-1: docker-compose.rdkx5.yml 缺 IPC_LOCK/memlock，且非实时容器设 host 网络。"""
        yml_text = (ROOT / "docker" / "docker-compose.rdkx5.yml").read_text(encoding="utf-8")
        services = _parse_compose_services_stdlib(yml_text)

        rt = services["rt-gateway"]
        caps = rt.get("cap_add") or []
        self.assertNotIn("IPC_LOCK", caps)
        self.assertNotIn("CAP_IPC_LOCK", caps)
        self.assertNotIn("ulimits", rt)

        self.assertEqual(services["ai-perception"].get("network_mode"), "host")
        self.assertEqual(services["ops-agent"].get("network_mode"), "host")

    def test_inf_p0_2_check_all_misses_relative_dynamic_alias_and_direct_io(self) -> None:
        """INF-P0-2: check_all 静态门禁对 4 类典型违规模块错误返回 True (PASS)。"""
        with tempfile.TemporaryDirectory() as tmp:
            tmp_root = Path(tmp)
            gw_dir = tmp_root / "edge-ros2" / "omni_gateway"
            ops_pkg_dir = tmp_root / "ops-agent" / "ops_agent"
            gw_dir.mkdir(parents=True)
            ops_pkg_dir.mkdir(parents=True)
            (gw_dir / "__init__.py").write_text("", encoding="utf-8")
            (ops_pkg_dir / "__init__.py").write_text("", encoding="utf-8")
            (ops_pkg_dir / "blackbox_recorder.py").write_text("# stub\n", encoding="utf-8")
            # 模拟同级模块路径存在时，import blackbox_recorder 被视作仓内模块放行
            (tmp_root / "ops-agent" / "blackbox_recorder.py").write_text("# stub\n", encoding="utf-8")

            # 4 类违规模块
            (gw_dir / "rel_leak.py").write_text(
                "from ..ops_agent import blackbox_recorder\n", encoding="utf-8"
            )
            (gw_dir / "dyn_import.py").write_text(
                "import importlib\n"
                "importlib.import_module('fastapi')\n"
                "__import__('sqlite3')\n",
                encoding="utf-8",
            )
            (gw_dir / "alias_leak.py").write_text(
                "import blackbox_recorder\n", encoding="utf-8"
            )
            (gw_dir / "direct_io.py").write_text(
                "from pathlib import Path\n"
                "with open('dump.txt', 'w', encoding='utf-8') as f:\n"
                "    f.write('leak')\n"
                "Path('dump.bin').write_bytes(b'leak')\n",
                encoding="utf-8",
            )

            ok_stdlib, _ = check_all.check_core_stdlib_only(tmp_root)
            ok_iso, _ = check_all.check_rt_gateway_isolation(tmp_root)
            self.assertTrue(ok_stdlib)
            self.assertTrue(ok_iso)

            # 即使没有 ops-agent/blackbox_recorder.py，隔离检查仍漏放 import blackbox_recorder
            (tmp_root / "ops-agent" / "blackbox_recorder.py").unlink()
            ok_iso_no_top, _ = check_all.check_rt_gateway_isolation(tmp_root)
            self.assertTrue(ok_iso_no_top)

    def test_inf_p0_3_socketcan_classic_frame_nonblocking_leak_and_eff_mask(self) -> None:
        """INF-P0-3: 16B 帧抛 struct.error、recv(0.0) 泄漏非阻塞导致 send 抛错、扩展帧 0x80000201 伪装 0x201。"""

        class StubCanSocket:
            def __init__(self, rx_frames: list[bytes], fail_send_when_nonblocking: bool = False) -> None:
                self.rx_frames = list(rx_frames)
                self.fail_send_when_nonblocking = fail_send_when_nonblocking
                self.timeout: float | None = None
                self.closed = False

            def setsockopt(self, *_args: Any) -> None:
                return None

            def bind(self, _addr: Any) -> None:
                return None

            def settimeout(self, timeout: float | None) -> None:
                self.timeout = timeout

            def recv(self, _bufsize: int) -> bytes:
                if not self.rx_frames:
                    raise BlockingIOError("Resource temporarily unavailable")
                return self.rx_frames.pop(0)

            def send(self, _data: bytes) -> int:
                if self.fail_send_when_nonblocking and self.timeout == 0.0:
                    raise BlockingIOError("TX queue full in leaked non-blocking mode")
                return len(_data)

            def close(self) -> None:
                self.closed = True

        classic_16b = struct.pack("<IB3x8s", 0x20000004, 8, b"\x01" * 8)
        tlm_payload = TlmChassisFast(seq_id=1, vx_act_mm_s=123, fsm_state=int(FsmState.ACTIVE)).pack()
        eff_72b = struct.pack("<IBB2x64s", 0x80000201, len(tlm_payload), 0x01, tlm_payload.ljust(64, b"\x00"))

        with (
            mock.patch.object(socket, "AF_CAN", 29, create=True),
            mock.patch.object(socket, "SOL_CAN_RAW", 101, create=True),
            mock.patch.object(socket, "CAN_RAW", 1, create=True),
        ):
            # ① 16B 经典帧在 SocketCanTransport 与 candecode.sniff_socketcan 均抛 struct.error
            sock_16a = StubCanSocket([classic_16b])
            with mock.patch.object(socket, "socket", return_value=sock_16a):
                tr1 = bench_ipc.SocketCanTransport("can0")
                with self.assertRaises(struct.error):
                    tr1.recv(0.1)
                tr1.close()

            sock_16b = StubCanSocket([classic_16b])
            with mock.patch.object(socket, "socket", return_value=sock_16b):
                with self.assertRaises(struct.error):
                    candecode.sniff_socketcan("can0", limit=1)

            # ② recv(0.0) 后 socket 保留非阻塞 timeout=0.0，导致下一次 send() 抛 BlockingIOError
            sock_nb = StubCanSocket([], fail_send_when_nonblocking=True)
            with mock.patch.object(socket, "socket", return_value=sock_nb):
                tr2 = bench_ipc.SocketCanTransport("can0")
                self.assertIsNone(tr2.recv(0.0))
                self.assertEqual(sock_nb.timeout, 0.0)
                with self.assertRaises(BlockingIOError):
                    tr2.send(0x101, b"\x00" * 16)
                tr2.close()

            # ③ 扩展帧 0x80000201 被 & 0x1FFFFFFF 抹除 EFF 标志位，伪装成标准帧 0x201
            sock_eff_tr = StubCanSocket([eff_72b])
            with mock.patch.object(socket, "socket", return_value=sock_eff_tr):
                tr3 = bench_ipc.SocketCanTransport("can0")
                pkt = tr3.recv(0.1)
                self.assertIsNotNone(pkt)
                assert pkt is not None
                self.assertEqual(pkt[0], 0x201)
                tr3.close()

            sock_eff_cd = StubCanSocket([eff_72b])
            buf = io.StringIO()
            with (
                mock.patch.object(socket, "socket", return_value=sock_eff_cd),
                contextlib.redirect_stdout(buf),
            ):
                candecode.sniff_socketcan("can0", limit=1)
            decoded = json.loads(buf.getvalue().strip())
            self.assertEqual(decoded["can_id"], "0x201")
            self.assertTrue(decoded["ok"])

    def test_inf_p0_4_bench_ipc_bad_crc_crash_u16_overflow_and_late_echo_drop(self) -> None:
        """INF-P0-4: 坏 CRC 崩溃、frames=65537 在 65536 溢出、迟到半拍回显被错判丢包。"""

        class BadCrcTransport:
            def send(self, can_id: int, payload: bytes) -> None:
                return None

            def recv(self, timeout_s: float) -> tuple[int, bytes] | None:
                bad = bytearray(TlmChassisFast(seq_id=1).pack())
                bad[-1] ^= 0xFF
                return TlmChassisFast.CAN_ID, bytes(bad)

            def close(self) -> None:
                return None

        with self.assertRaises(ValueError):
            bench_ipc.run_benchmark(BadCrcTransport(), "bad-crc", frames=1, rate_hz=1000)

        class NoopTransport:
            def send(self, can_id: int, payload: bytes) -> None:
                return None

            def recv(self, timeout_s: float) -> tuple[int, bytes] | None:
                return None

            def close(self) -> None:
                return None

        with self.assertRaises(struct.error):
            bench_ipc.run_benchmark(NoopTransport(), "overflow", frames=65537, rate_hz=10_000_000)

        class DelayedOneBeatTransport:
            def __init__(self) -> None:
                self.pending_echo: int | None = None
                self.rx_queue: list[tuple[int, bytes]] = []
                self.last_cmd_t: float | None = None

            def send(self, can_id: int, payload: bytes) -> None:
                if can_id == CmdMotionHb.CAN_ID:
                    cmd = CmdMotionHb.unpack(payload)
                    self.last_cmd_t = time.perf_counter()
                    # 先投递上一周期迟到半拍的回显，本周期 seq 扣到下一周期再发
                    if self.pending_echo is not None:
                        tlm = TlmChassisFast(
                            seq_id=self.pending_echo,
                            echo_cmd_seq=self.pending_echo,
                            fsm_state=int(FsmState.ACTIVE),
                        )
                        self.rx_queue.append((TlmChassisFast.CAN_ID, tlm.pack()))
                    self.pending_echo = cmd.seq_id
                elif can_id == SysMgmtReq.CAN_ID:
                    tlm = TlmChassisFast(seq_id=999, fsm_state=int(FsmState.IDLE_LOCKED), fault_bits=0)
                    self.rx_queue.append((TlmChassisFast.CAN_ID, tlm.pack()))

            def recv(self, timeout_s: float) -> tuple[int, bytes] | None:
                if self.rx_queue:
                    return self.rx_queue.pop(0)
                if self.last_cmd_t is not None and (time.perf_counter() - self.last_cmd_t) > 0.06:
                    return (
                        TlmChassisFast.CAN_ID,
                        TlmChassisFast(
                            seq_id=500,
                            fsm_state=int(FsmState.SAFE_STOP),
                            fault_bits=int(SafetyVeto.HEARTBEAT_TIMEOUT),
                        ).pack(),
                    )
                return None

            def close(self) -> None:
                return None

        delayed = DelayedOneBeatTransport()
        report = bench_ipc.run_benchmark(delayed, "delayed-echo", frames=4, rate_hz=100)
        self.assertGreater(report.drop_count, 0)
        self.assertLess(report.frames_acked, 4)

    def test_inf_p0_5_glassbox_ledger_no_persistence_and_nan_bypass(self) -> None:
        """INF-P0-5: ExperimentLedger 无持久化能力、空 echo + NaN 绕过门禁、NaN 绕过灵敏度探针。"""
        base = glassbox_harness.TuningProfile(name="base")
        cand = glassbox_harness.TuningProfile(name="cand", gateway_sched_prio=90)

        for method_name in ("save", "load", "dump", "dumps", "to_json", "from_json", "persist", "restore"):
            self.assertFalse(hasattr(glassbox_harness.ExperimentLedger, method_name))

        ledger1 = glassbox_harness.ExperimentLedger(base, initial_score=10.0)
        accepted, diag = ledger1.evaluate_and_commit(
            cand,
            lambda p: glassbox_harness.GlassboxDiagnostics(
                profile_name=p.name,
                param_applied_echo={},
                saturation_ratio=float("nan"),
                branch_hit_counts={"ok": 1},
                rtt_p50_ms=2.0,
                rtt_p99_ms=5.0,
                drop_count=0,
                watchdog_trip_ms=210.0,
                slo_passed=True,
            ),
        )
        self.assertTrue(accepted)
        self.assertFalse(diag.suspect_pipeline_bug)
        self.assertEqual(ledger1.best_profile, cand)

        # 重建实例后所有历史记录与最优配置完全丢失
        ledger2 = glassbox_harness.ExperimentLedger(base, initial_score=10.0)
        self.assertEqual(ledger2.records, ())
        self.assertEqual(ledger2.best_profile, base)

        # NaN rtt_p99_ms 导致灵敏度探针 delta < min_expected_delta 为 False，错判 passed=True
        probe = glassbox_harness.run_sensitivity_probe(
            lambda p: glassbox_harness.GlassboxDiagnostics(
                profile_name=p.name,
                param_applied_echo={},
                saturation_ratio=0.1,
                branch_hit_counts={},
                rtt_p50_ms=1.0,
                rtt_p99_ms=float("nan") if p.name == "cand" else 3.0,
                drop_count=0,
                watchdog_trip_ms=210.0,
                slo_passed=True,
            ),
            base,
            cand,
        )
        self.assertTrue(math.isnan(probe.delta))
        self.assertTrue(probe.passed)
        self.assertEqual(probe.reason, "OK")

    def test_inf_p0_6_incident_path_traversal_and_unauthenticated_control_routes(self) -> None:
        """INF-P0-6: load_incident/ControlPlaneService 相对与绝对路径穿越，且 app.py 无鉴权绑定 0.0.0.0。"""
        with tempfile.TemporaryDirectory() as tmp:
            root_tmp = Path(tmp)
            dump_dir = root_tmp / "dumps"
            dump_dir.mkdir()
            outside_dir = root_tmp / "outside_secret"
            outside_dir.mkdir()

            secret_meta = {"incident_id": "secret_leak", "secret": "TOP_SECRET_KEY"}
            (outside_dir / "key.meta.json").write_text(json.dumps(secret_meta), encoding="utf-8")
            (outside_dir / "key.omni_bb.jsonl").write_text(
                json.dumps({"ts_ms": 1, "topic": "/secret", "payload_hex": "deadbeef"}) + "\n",
                encoding="utf-8",
            )

            # 1) load_incident 直接支持相对路径与绝对路径穿越 dump_dir
            rel_meta, rel_frames = load_incident(dump_dir, "../outside_secret/key")
            self.assertEqual(rel_meta["secret"], "TOP_SECRET_KEY")
            self.assertEqual(rel_frames[0].payload, b"\xde\xad\xbe\xef")

            abs_id = str(outside_dir / "key")
            abs_meta, _ = load_incident(dump_dir, abs_id)
            self.assertEqual(abs_meta["secret"], "TOP_SECRET_KEY")

            # 2) ControlPlaneService.get_incident_detail（不依赖 FastAPI）同样可越权读取
            svc = ControlPlaneService(dump_dir=dump_dir, auto_start_sim=False, auto_start_loop=False)
            try:
                rel_detail = svc.get_incident_detail("../outside_secret/key")
                abs_detail = svc.get_incident_detail(abs_id)
                self.assertEqual(rel_detail["meta"]["secret"], "TOP_SECRET_KEY")
                self.assertEqual(abs_detail["meta"]["secret"], "TOP_SECRET_KEY")
            finally:
                svc.close()

        # 3) 用 ast 解析 app.py 实证 0.0.0.0 暴露且高危控制接口无鉴权/Origin 校验
        app_path = ROOT / "infra-platform" / "backend" / "app.py"
        app_src = app_path.read_text(encoding="utf-8")
        self.assertIn("--host 0.0.0.0", app_src)

        tree = ast.parse(app_src, filename=str(app_path))
        routes: dict[str, ast.FunctionDef | ast.AsyncFunctionDef] = {}
        has_app_dependencies = False
        has_auth_middleware = False

        for node in ast.walk(tree):
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if isinstance(target, ast.Name) and target.id == "app" and isinstance(node.value, ast.Call):
                        if any(kw.arg == "dependencies" for kw in node.value.keywords):
                            has_app_dependencies = True
            elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                for dec in node.decorator_list:
                    if isinstance(dec, ast.Call) and isinstance(dec.func, ast.Attribute):
                        if dec.func.attr == "middleware":
                            has_auth_middleware = True
                        if (
                            isinstance(dec.func.value, ast.Name)
                            and dec.func.value.id == "app"
                            and dec.func.attr in {"get", "post", "websocket"}
                            and dec.args
                            and isinstance(dec.args[0], ast.Constant)
                            and isinstance(dec.args[0].value, str)
                        ):
                            routes[dec.args[0].value] = node

        self.assertFalse(has_app_dependencies)
        self.assertFalse(has_auth_middleware)

        for dangerous_route in ("/api/drive", "/api/clear-fault", "/api/obstacle", "/ws/telemetry"):
            self.assertIn(dangerous_route, routes)
            fn = routes[dangerous_route]
            arg_names = {a.arg.lower() for a in fn.args.args}
            self.assertFalse(arg_names & {"token", "auth", "authorization", "header", "cookie", "origin"})
            fn_src = ast.get_source_segment(app_src, fn) or ""
            self.assertNotIn("Depends", fn_src)
            self.assertNotIn("origin", fn_src.lower())
            self.assertNotIn("authorization", fn_src.lower())


if __name__ == "__main__":
    unittest.main()
