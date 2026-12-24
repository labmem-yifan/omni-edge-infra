"""System 1 性能优先 SOA 服务全量单元测试（C++17/20 Seqlock/UDP 线缆 + SEN0705 + 双目追踪 + 零手量自探索）。"""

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

from omni_services import (  # noqa: E402
    ActionChunkCmd,
    BabbleConfig,
    BabbleStage,
    BodyTelemetry,
    GS130W_DEFAULT_INTRINSICS,
    MockModbusTactileBus,
    SelfBabblingBrain,
    Sen0705Config,
    Sen0705Processor,
    StereoTipTracker,
    TipObservation,
    backproject_pixel_to_3d,
    modbus_crc16,
    pack_udp_chunk,
    pack_udp_telemetry,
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

            # 1. C++ 自检（Seqlock / uint32 回绕 / 3-DOF 安全窗裁剪 / 坏 CRC 拦截）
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
            self.assertEqual(tlm.bus_mv, 12000)

            # 3. 损坏 CRC 的 UDP 包必须被 C++ 与 Python 同时拒收
            bad_chunk = bytearray(raw_chunk)
            bad_chunk[-1] ^= 0xFF
            res_bad = subprocess.run(
                [str(exe), "--verify-udp-hex", bad_chunk.hex()],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(res_bad.returncode, 0)
            with self.assertRaises(ValueError):
                unpack_udp_chunk(bytes(bad_chunk))

    def test_sen0705_modbus_probe_tare_centroid_and_negative_paths(self) -> None:
        # 标准 Modbus CRC-16 测试向量（"123456789" -> 0x4B37）
        self.assertEqual(modbus_crc16(b"123456789"), 0x4B37)

        # 到货自动探测功能码与起始寄存器（模拟设备位于 0x03 / 0x0006）
        bus = MockModbusTactileBus(slave_id=1, valid_fc=0x03, valid_reg=0x0006)
        found = probe_modbus_register(bus, slave_id=1)
        self.assertEqual(found, (0x03, 0x0006))

        proc = Sen0705Processor(
            bus,
            Sen0705Config(slave_id=1, func_code=0x03, start_reg=0x0006, tare_frames=3, contact_total_threshold=200),
        )
        # 模拟贴在弯曲触手上的初始残余压力底噪 = 150
        bus.cells = [150] * SEN0705_POINTS
        f0 = proc.poll_frame(0)
        f1 = proc.poll_frame(20)
        f2 = proc.poll_frame(40)
        assert f0 is not None and f1 is not None and f2 is not None
        self.assertFalse(f2.contact_detected)
        self.assertEqual(f2.total_force, 0)

        # 在第 2 行第 5 列施压 (+400)
        bus.cells[2 * 8 + 5] = 550
        fc = proc.poll_frame(60)
        assert fc is not None
        self.assertTrue(fc.contact_detected)
        self.assertEqual(fc.max_cell, 400)
        self.assertEqual(fc.centroid_rc, (2.0, 5.0))

        # 负面路径：坏 CRC / 截断 / Modbus 异常码 / 掉线均优雅返回 None 且累计 error_count
        for bad_kwargs in (
            {"corrupt_crc": True},
            {"truncate": True},
            {"exception_code": 0x02},
            {"disconnected": True},
        ):
            bad_bus = MockModbusTactileBus(valid_fc=0x03, valid_reg=0x0006, **bad_kwargs)
            bad_proc = Sen0705Processor(bad_bus, Sen0705Config(func_code=0x03, start_reg=0x0006))
            self.assertIsNone(bad_proc.poll_frame(100))
            self.assertEqual(bad_proc.error_count, 1)

    def test_stereo_tip_tracker_intrinsics_holes_and_blind_zone(self) -> None:
        # 中心像素反投影应落在光轴正前方 (0, 0, 0.5)
        center = backproject_pixel_to_3d(320.0, 176.0, 0.50, GS130W_DEFAULT_INTRINSICS)
        assert center is not None
        self.assertAlmostEqual(center[0], 0.0, places=5)
        self.assertAlmostEqual(center[1], 0.0, places=5)
        self.assertAlmostEqual(center[2], 0.50, places=5)

        # 近场盲区 (<0.20m) 与超远/NaN 必须拒绝
        self.assertIsNone(backproject_pixel_to_3d(320.0, 176.0, 0.12))
        self.assertIsNone(backproject_pixel_to_3d(320.0, 176.0, 2.50))
        self.assertIsNone(backproject_pixel_to_3d(320.0, 176.0, float("nan")))

        # 中值深度滤除 0/NaN 空洞
        dmap = [[0.0 if (x + y) % 2 == 0 else 0.45 for x in range(16)] for y in range(16)]
        self.assertAlmostEqual(sample_median_depth(dmap, 8, 8, radius=2) or 0.0, 0.45, places=4)

        # 构造黑底 + 橙色尖端色标图（16x16）
        rgb = [[(10, 10, 10) for _ in range(16)] for _ in range(16)]
        for y in range(6, 9):
            for x in range(10, 13):
                rgb[y][x] = (245, 110, 15)
        tracker = StereoTipTracker(GS130W_DEFAULT_INTRINSICS, target_hue="orange", min_pixels=3)
        obs = tracker.track_rgb_depth(rgb, dmap, ts_ms=100)
        assert obs is not None
        self.assertAlmostEqual(obs.u_px, 11.0, places=2)
        self.assertAlmostEqual(obs.v_px, 7.0, places=2)
        self.assertAlmostEqual(obs.xyz_m[2], 0.45, places=4)

        # 近场盲区 -> track_rgb_depth 返回 None
        dmap_near = [[0.10 for _ in range(16)] for _ in range(16)]
        self.assertIsNone(tracker.track_rgb_depth(rgb, dmap_near, ts_ms=120))

        # 亮度兜底检测
        luma = [[20 for _ in range(16)] for _ in range(16)]
        for y in range(2, 4):
            for x in range(4, 6):
                luma[y][x] = 250
        blob = detect_bright_blob_luma(luma)
        assert blob is not None
        self.assertAlmostEqual(blob[0], 4.5, places=2)

    def test_self_babbling_reversed_wiring_deadzone_underdetermined_and_compliance(self) -> None:
        # 未知 3-DOF 柔体触手（故意反转舵机方向符号，检验零人工标定自探索能力）
        def plant_tip(pos_ticks: tuple[int, ...]) -> tuple[float, float, float]:
            d0 = (pos_ticks[0] - 2048) / 1000.0
            d1 = (pos_ticks[1] - 2048) / 1000.0
            d2 = (pos_ticks[2] - 2048) / 1000.0
            x = -0.35 * d0 + 0.18 * d1 + 0.10 * d2
            y = -0.10 * d0 - 0.32 * d1 + 0.25 * d2
            z = 0.48 - 0.08 * (d0 * d0 + d1 * d1 + d2 * d2)
            return (x, y, z)

        def mk_body(pos: tuple[int, ...], t_ms: int, contact: bool = False) -> BodyTelemetry:
            return BodyTelemetry(
                seq_id=t_ms,
                m_ts_ms=t_ms,
                embodiment_id=2,
                dof_count=3,
                fsm_state=2,
                event_flags=1 if contact else 0,
                fault_bits=0,
                max_load_pm=420 if contact else 120,
                bus_mv=12000,
                total_curr_ma=320,
                max_temp_dc=320,
                sensor_mask=0x0017,
                pos_vec=pos,
            )

        brain = SelfBabblingBrain(BabbleConfig(min_valid_samples=8, max_val_rmse_m=0.03))
        pos = (2048, 2048, 2048)
        t_ms = 0
        for _ in range(30):
            tip = TipObservation(t_ms, 320.0, 176.0, plant_tip(pos), 1.0)
            chunk = brain.step(t_ms, mk_body(pos, t_ms), tip, None)
            pos = chunk.steps[-1]
            t_ms += 100
            if brain.stage in (BabbleStage.CLOSED_LOOP, BabbleStage.UNDERDETERMINED):
                break
        self.assertEqual(brain.stage, BabbleStage.CLOSED_LOOP, brain.diagnostics().reason)

        # 闭环追踪目标：误差应显著下降
        goal = (-0.03, 0.02, 0.48)
        brain.set_goal(goal)
        start_err = math.dist(plant_tip(pos), goal)
        for _ in range(25):
            tip = TipObservation(t_ms, 320.0, 176.0, plant_tip(pos), 1.0)
            chunk = brain.step(t_ms, mk_body(pos, t_ms), tip, None)
            pos = chunk.steps[0]
            t_ms += 100
        end_err = math.dist(plant_tip(pos), goal)
        self.assertLess(end_err, start_err * 0.7)

        # 触觉/负载接触 -> 柔顺退让向零位收力
        pushed_pos = (2180, 1920, 2140)
        tip_now = TipObservation(t_ms, 320.0, 176.0, plant_tip(pushed_pos), 1.0)
        retreat_chunk = brain.step(t_ms, mk_body(pushed_pos, t_ms, contact=True), tip_now, None)
        self.assertEqual(brain.diagnostics().reason, "CONTACT_COMPLIANCE_RETREAT")
        self.assertLess(abs(retreat_chunk.steps[-1][0] - 2048), abs(pushed_pos[0] - 2048))

        # 负面路径 1：绳索松弛死区样本必须被剔除而不污染 RLS
        slack_brain = SelfBabblingBrain(BabbleConfig(min_valid_samples=8, max_val_rmse_m=0.03))
        still_tip = TipObservation(0, 320.0, 176.0, (0.0, 0.0, 0.48), 1.0)
        for i in range(30):
            slack_pos = (2048 + (80 if i % 2 else 0), 2048, 2048)
            slack_brain.step(i * 100, mk_body(slack_pos, i * 100), still_tip, None)
        self.assertGreater(slack_brain.deadzone_skipped, 0)
        self.assertEqual(slack_brain.stage, BabbleStage.UNDERDETERMINED)

        # 负面路径 2：视觉全盲 -> 诚实停留在 BASELINE/UNDERDETERMINED，绝不盲进闭环
        blind_brain = SelfBabblingBrain()
        for i in range(25):
            blind_brain.step(i * 100, mk_body((2048, 2048, 2048), i * 100), None, None)
        self.assertNotEqual(blind_brain.stage, BabbleStage.CLOSED_LOOP)


if __name__ == "__main__":
    unittest.main()
