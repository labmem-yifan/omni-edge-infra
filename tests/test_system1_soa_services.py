"""System 1 性能优先 SOA 服务全量单元测试（C++17/20 Seqlock/RTC/握手 + SEN0705/滑脱 + 无标记自发现 + 盲握/自探索）。"""

from __future__ import annotations

import math
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for _sub in (ROOT, ROOT / "edge-ros2", ROOT / "tools"):
    if str(_sub) not in sys.path:
        sys.path.insert(0, str(_sub))

from experiments.m3_tentacle_sys1.run_tentacle_sys1 import TentacleSys1Runtime  # noqa: E402
from omni_services import (  # noqa: E402
    ActionChunkCmd,
    BabbleConfig,
    BabbleStage,
    BodyTelemetry,
    ContactPolicy,
    GS130W_DEFAULT_INTRINSICS,
    GraspState,
    InMemoryGatewayClient,
    MockModbusTactileBus,
    MotionCorrelatedBodyDiscoverer,
    SelfBabblingBrain,
    Sen0705Config,
    Sen0705Processor,
    SlipDetector,
    StereoTipTracker,
    TactileFrame,
    TipObservation,
    backproject_pixel_to_3d,
    modbus_crc16,
    pack_udp_chunk,
    pack_udp_mgmt,
    probe_modbus_register,
    unpack_udp_chunk,
    unpack_udp_telemetry,
)
from omni_services.stereo_tip_tracker import detect_bright_blob_luma, sample_median_depth  # noqa: E402
from omni_services.tactile_sen0705 import SEN0705_POINTS  # noqa: E402


class System1SoaServicesTests(unittest.TestCase):
    def test_cpp_rt_gateway_daemon_selftest_and_udp_wire_parity(self) -> None:
        gxx = shutil.which("g++")
        if not gxx:
            self.skipTest("g++ not installed on host")

        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / ("rt_gateway_daemon.exe" if sys.platform == "win32" else "rt_gateway_daemon")
            compile_cmd = [
                gxx,
                "-O2",
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-Werror",
                *(["-mno-ms-bitfields"] if sys.platform == "win32" else []),
                f"-I{ROOT / 'edge-ros2' / 'cpp_gateway' / 'include'}",
                str(ROOT / "edge-ros2" / "cpp_gateway" / "src" / "rt_gateway_daemon.cpp"),
                "-o",
                str(exe),
                "-lm",
            ]
            res_cc = subprocess.run(compile_cmd, capture_output=True, text=True, check=False)
            self.assertEqual(res_cc.returncode, 0, f"g++ failed:\n{res_cc.stdout}\n{res_cc.stderr}")

            # 1. C++ 自检（ARM64 原子 Seqlock / 10Hz 不饥饿 / uint32 回绕 / 0x301-302 握手 / 0x211-212 CRC 合并 / mgmt）
            res_st = subprocess.run([str(exe), "--selftest"], capture_output=True, text=True, check=False)
            self.assertEqual(res_st.returncode, 0, res_st.stderr or res_st.stdout)
            self.assertIn("RT_GATEWAY_DAEMON_SELFTEST_OK", res_st.stdout)

            # 2. Python -> C++ -> Python 二进制 UDP 逐字节互通校验
            chunk = ActionChunkCmd(
                chunk_id=77,
                issued_ms=1000,
                dt_ms=100,
                dof_count=3,
                req_state=2,
                steps=((2100, 1990, 2048), (2120, 1970, 2048)),
            )
            raw_chunk = pack_udp_chunk(chunk)
            self.assertEqual(len(raw_chunk), 210)
            self.assertEqual(unpack_udp_chunk(raw_chunk), chunk)
            self.assertEqual(len(pack_udp_mgmt(1, seq_id=2)), 12)

            res_hex = subprocess.run(
                [str(exe), "--verify-udp-hex", raw_chunk.hex()],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(res_hex.returncode, 0, res_hex.stderr or res_hex.stdout)
            lines = {ln.split(" ", 1)[0]: ln.split(" ", 1)[1].strip() for ln in res_hex.stdout.splitlines() if " " in ln}
            self.assertEqual(lines["CMD"], "2100 1990 2048")

            tlm = unpack_udp_telemetry(bytes.fromhex(lines["TLM"]))
            self.assertEqual(tlm.seq_id, 77)
            self.assertEqual(tlm.pos_vec, (2100, 1990, 2048))
            self.assertTrue(tlm.imu_valid)

            bad_chunk = bytearray(raw_chunk)
            bad_chunk[-1] ^= 0xFF
            res_bad = subprocess.run([str(exe), "--verify-udp-hex", bad_chunk.hex()], capture_output=True, text=True, check=False)
            self.assertNotEqual(res_bad.returncode, 0)
            with self.assertRaises(ValueError):
                unpack_udp_chunk(bytes(bad_chunk))

    def test_sen0705_noise_recovery_slip_detector_and_negative_paths(self) -> None:
        self.assertEqual(modbus_crc16(b"123456789"), 0x4B37)

        # 前后带串口杂波噪声时滑窗仍可精准恢复有效帧
        noisy_bus = MockModbusTactileBus(
            slave_id=1,
            valid_fc=0x03,
            valid_reg=0x0006,
            leading_noise=b"\x00\xAA\x55",
            trailing_noise=b"\xFE\x01",
        )
        self.assertEqual(probe_modbus_register(noisy_bus, slave_id=1), (0x03, 0x0006))

        proc = Sen0705Processor(
            noisy_bus,
            Sen0705Config(slave_id=1, func_code=0x03, start_reg=0x0006, tare_frames=3, contact_total_threshold=200),
        )
        noisy_bus.cells = [150] * SEN0705_POINTS
        for t in (0, 20, 40):
            f = proc.poll_frame(t)
            assert f is not None
        noisy_bus.cells[2 * 8 + 5] = 550
        fc = proc.poll_frame(60)
        assert fc is not None
        self.assertTrue(fc.contact_detected)
        self.assertEqual(fc.centroid_rc, (2.0, 5.0))

        # SlipDetector：轴向质心漂移 & 总力骤降均触发滑脱告警
        det = SlipDetector(drift_thresh_cells=0.35, force_drop_ratio=0.75, min_active_force=150)
        self.assertFalse(det.update(fc)[0])
        shifted = TactileFrame(80, fc.cells_raw, fc.cells_net, 390, 390, (2.6, 5.0), True)
        slipped_drift, score_drift = det.update(shifted)
        self.assertTrue(slipped_drift)
        self.assertGreaterEqual(score_drift, 0.5)
        dropped = TactileFrame(100, fc.cells_raw, fc.cells_net, 200, 200, (2.6, 5.0), True)
        self.assertTrue(det.update(dropped)[0])

        for bad_kwargs in ({"corrupt_crc": True}, {"truncate": True}, {"exception_code": 0x02}, {"disconnected": True}):
            bad_bus = MockModbusTactileBus(valid_fc=0x03, valid_reg=0x0006, **bad_kwargs)
            bad_proc = Sen0705Processor(bad_bus, Sen0705Config(func_code=0x03, start_reg=0x0006))
            self.assertIsNone(bad_proc.poll_frame(100))
            self.assertEqual(bad_proc.error_count, 1)

    def test_markerless_body_discoverer_and_tracker_guards(self) -> None:
        # 硬骨头 #1：旁边有无关干扰物挥手，互相关自发现仍精准锁定真正随电机动的触手尖端 (10, 6)
        disc = MotionCorrelatedBodyDiscoverer(grid_w=16, grid_h=12, min_corr=0.65)
        exc_seq = [0.0, 1.0, 0.2, 0.9, 0.9, 0.1, 1.2, 1.2, 0.0, 0.8, 0.3, 1.0]
        distractor_seq = [1.0, 0.1, 0.9, 0.9, 0.1, 0.8, 0.2, 1.0, 0.2, 0.8, 0.9, 0.1]
        for t, u_pos in enumerate(exc_seq):
            grid = [[20.0 for _ in range(16)] for _ in range(12)]
            # 真触手末端 (10, 6) 与电机位置变化严格同步
            grid[6][10] = 20.0 + 80.0 * u_pos
            # 干扰物 (2, 2) 胡乱晃动（与电机 Δu 不相关）
            grid[2][2] = 20.0 + 90.0 * distractor_seq[t]
            disc.observe(grid, u_pos)
        found = disc.localize_tip()
        assert found is not None
        self.assertEqual((int(found[0]), int(found[1])), (10, 6))
        self.assertGreater(found[2], 0.8)

        # StereoTipTracker：绿色连通域 + 近场盲区 + 3D 瞬跳拒收 + TipTrackerProto.detect
        center = backproject_pixel_to_3d(320.0, 176.0, 0.50, GS130W_DEFAULT_INTRINSICS)
        assert center is not None
        self.assertAlmostEqual(center[2], 0.50, places=5)
        self.assertIsNone(backproject_pixel_to_3d(320.0, 176.0, 0.12))

        dmap = [[0.0 if (x + y) % 2 == 0 else 0.45 for x in range(16)] for y in range(16)]
        self.assertAlmostEqual(sample_median_depth(dmap, 8, 8, radius=2) or 0.0, 0.45, places=4)

        rgb = [[(10, 10, 10) for _ in range(16)] for _ in range(16)]
        for y in range(6, 9):
            for x in range(10, 13):
                rgb[y][x] = (20, 235, 60)
        # 左上角塞 1 颗孤立背景噪点 -> 最大连通域应彻底忽略它
        rgb[1][1] = (20, 235, 60)
        tracker = StereoTipTracker(
            GS130W_DEFAULT_INTRINSICS,
            target_hue="green",
            min_pixels=3,
            max_jump_m=0.15,
            frame_provider=lambda: (rgb, dmap),
        )
        obs = tracker.detect(100)
        assert obs is not None
        self.assertAlmostEqual(obs.u_px, 11.0, places=2)
        self.assertAlmostEqual(obs.v_px, 7.0, places=2)

        # 突然跳远 0.5m -> 被 3D 跳变异常门限拦截
        dmap_jump = [[0.95 for _ in range(16)] for _ in range(16)]
        self.assertIsNone(tracker.track_rgb_depth(rgb, dmap_jump, 120))

        luma = [[20 for _ in range(16)] for _ in range(16)]
        for y in range(2, 4):
            for x in range(4, 6):
                luma[y][x] = 250
        self.assertIsNotNone(detect_bright_blob_luma(luma))

    def test_realistic_step_self_babbling_wrap_grasp_occlusion_and_runtime(self) -> None:
        # 非 2048 真实开机零位 + 故意反转方向符号 + 真实单拍推进（绝不 teleport steps[-1]！）
        zeros = (1650, 2320, 1890)
        lo = tuple(z - 250 for z in zeros)
        hi = tuple(z + 250 for z in zeros)

        def plant_tip(pos_ticks: tuple[int, ...]) -> tuple[float, float, float]:
            d0 = (pos_ticks[0] - zeros[0]) / 1000.0
            d1 = (pos_ticks[1] - zeros[1]) / 1000.0
            d2 = (pos_ticks[2] - zeros[2]) / 1000.0
            return (
                -0.30 * d0 + 0.16 * d1 + 0.08 * d2,
                -0.12 * d0 - 0.28 * d1 + 0.22 * d2,
                0.52 - 0.06 * (d0 * d0 + d1 * d1 + d2 * d2),
            )

        def mk_body(pos: tuple[int, ...], t_ms: int, load_pm: int = 120, contact: bool = False) -> BodyTelemetry:
            return BodyTelemetry(t_ms, t_ms, 2, 3, 2, 1 if contact else 0, 0, load_pm, 12000, 320, 320, 0x0017, pos)

        brain = SelfBabblingBrain()
        brain.sync_manifest(zeros, lo, hi)
        pos = zeros
        t_ms = 0
        for _ in range(45):
            tip = TipObservation(t_ms, 320.0, 176.0, plant_tip(pos), 1.0)
            chunk = brain.step(t_ms, mk_body(pos, t_ms), tip, None)
            pos = chunk.steps[0]  # 真实物理单拍推进！
            t_ms += 100
            if brain.stage in (BabbleStage.CLOSED_LOOP, BabbleStage.UNDERDETERMINED):
                break
        self.assertEqual(brain.stage, BabbleStage.CLOSED_LOOP, brain.diagnostics().reason)

        # 闭环追踪目标收敛
        goal = (-0.025, 0.02, 0.52)
        brain.set_goal(goal)
        start_err = math.dist(plant_tip(pos), goal)
        for _ in range(30):
            tip = TipObservation(t_ms, 320.0, 176.0, plant_tip(pos), 1.0)
            chunk = brain.step(t_ms, mk_body(pos, t_ms), tip, None)
            pos = chunk.steps[0]
            t_ms += 100
        self.assertLess(math.dist(plant_tip(pos), goal), start_err * 0.65)

        # 硬骨头 #2a：WRAP_GRASP 卷绕抓握 -> 捂死镜头 20 拍稳稳保持 -> 滑脱自动补握力（受 max_grasp_load 约束）
        brain.set_contact_policy(ContactPolicy.WRAP_GRASP, target_skin_force=260, max_grasp_load_pm=550, coil_axis=0, coil_dir=1)
        tac_touch = TactileFrame(t_ms, (0,) * 32, (100, 80) + (0,) * 30, 180, 100, (0.0, 0.4), True)
        c_coil = brain.step(t_ms, mk_body(pos, t_ms, load_pm=260, contact=True), None, tac_touch)
        self.assertEqual(brain.grasp_state, GraspState.COILING)
        self.assertGreaterEqual(c_coil.steps[-1][0], pos[0])
        pos = c_coil.steps[-1]

        tac_lock = TactileFrame(t_ms + 100, (0,) * 32, (160, 140) + (0,) * 30, 300, 160, (0.0, 0.45), True)
        brain.step(t_ms + 100, mk_body(pos, t_ms + 100, load_pm=380, contact=True), None, tac_lock)
        self.assertEqual(brain.grasp_state, GraspState.GRASP_LOCKED)
        # 连续 20 拍镜头全盲（tip=None），必须稳定保持 GRASP_LOCKED 不松手
        for k in range(20):
            brain.step(t_ms + 200 + k * 100, mk_body(pos, t_ms + 200 + k * 100, load_pm=380, contact=True), None, tac_lock)
            self.assertEqual(brain.grasp_state, GraspState.GRASP_LOCKED)
        # 模拟罐子往下 micro-slip（质心漂移 0.6 格）-> 触发 SLIP_RECOVERING 补握力
        tac_slip = TactileFrame(t_ms + 2300, (0,) * 32, (140, 110) + (0,) * 30, 250, 140, (0.6, 0.45), True)
        c_boost = brain.step(t_ms + 2300, mk_body(pos, t_ms + 2300, load_pm=420, contact=True), None, tac_slip)
        self.assertEqual(brain.grasp_state, GraspState.SLIP_RECOVERING)
        self.assertGreater(c_boost.steps[-1][0], pos[0])

        # 负载已达 max_grasp_load_pm=550 时，即便再滑脱也严禁继续加力捏扁罐子
        tac_slip2 = TactileFrame(t_ms + 2400, (0,) * 32, (90, 60) + (0,) * 30, 150, 90, (1.2, 0.45), True)
        c_clamp = brain.step(t_ms + 2400, mk_body(pos, t_ms + 2400, load_pm=560, contact=True), None, tac_slip2)
        self.assertEqual(c_clamp.steps[-1][0], pos[0])

        # 硬骨头 #2b：AVOID 模式下接触仍必须柔顺退让
        brain.release_grasp()
        retreat_pos = (zeros[0] + 130, zeros[1] - 110, zeros[2] + 90)
        c_retreat = brain.step(t_ms + 2500, mk_body(retreat_pos, t_ms + 2500, contact=True), None, tac_lock)
        self.assertEqual(brain.diagnostics().reason, "CONTACT_COMPLIANCE_RETREAT")
        self.assertLess(abs(c_retreat.steps[-1][0] - zeros[0]), abs(retreat_pos[0] - zeros[0]))

        # 负面路径：松弛死区过滤 + 全盲不进闭环
        slack_brain = SelfBabblingBrain()
        still_tip = TipObservation(0, 320.0, 176.0, (0.0, 0.0, 0.48), 1.0)
        for i in range(45):
            slack_pos = (2048 + (80 if i % 2 else 0), 2048, 2048)
            slack_brain.step(i * 100, mk_body(slack_pos, i * 100), still_tip, None)
        self.assertGreater(slack_brain.deadzone_skipped, 0)
        self.assertEqual(slack_brain.stage, BabbleStage.UNDERDETERMINED)

        # RDK X5 主入口 TentacleSys1Runtime 端到端冒烟
        gw = InMemoryGatewayClient(mk_body(zeros, 0))
        rt = TentacleSys1Runtime(gw)
        rt.step_once(0, TipObservation(0, 320.0, 176.0, (0.0, 0.0, 0.50), 1.0))
        self.assertTrue(rt.handle_goal([0.02, -0.01, 0.49], policy="AVOID")["ok"])
        self.assertTrue(rt.handle_grasp()["ok"])
        self.assertTrue(rt.handle_release()["ok"])
        self.assertTrue(rt.handle_babble()["ok"])
        self.assertTrue(rt.handle_relax()["ok"])
        self.assertIn("diagnostics", rt.get_snapshot_dict())


if __name__ == "__main__":
    unittest.main()
