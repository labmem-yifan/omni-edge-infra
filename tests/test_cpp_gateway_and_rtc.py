"""P2.1 C++17/20 零堆 RT-Gateway、RTC 异步调度与 Python↔C++ 线缆等价及对照基准测试。"""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for _p in (str(ROOT / "edge-ros2"), str(ROOT / "harness")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import bench_py_vs_cpp  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    CmdActuatorVec,
    CtrlSpace,
    EmbodimentType,
    ExecMode,
    FsmState,
)


class CppGatewayAndRtcTests(unittest.TestCase):
    def test_python_rtc_scheduler_negative_and_stale_fail_closed(self) -> None:
        sched = bench_py_vs_cpp.PyRtcNdofScheduler()
        with self.assertRaises(ValueError):
            sched.submit_chunk(bench_py_vs_cpp.PyActionChunk(1, 0, ()), 0)

        sched.submit_chunk(bench_py_vs_cpp._make_step_chunk(1, 0, 2800), 0)
        fresh = sched.step(100)
        self.assertFalse(fresh.stale)
        self.assertEqual(fresh.cmd_vec[0], 2800)

        # 超过 max_chunk_age_ms=800 -> Policy X Fail-Closed 回中位并置 stale=True
        stale = sched.step(950)
        self.assertTrue(stale.stale)
        self.assertEqual(stale.cmd_vec[:4], (2048, 2048, 2048, 2048))
        self.assertEqual(stale.cmd_vec[4:], (0,) * 12)

    def test_cpp_gateway_cross_lang_wire_rtc_ablation_and_py_comparison(self) -> None:
        if shutil.which("g++") is None:
            self.skipTest("g++ not available on PATH")

        with tempfile.TemporaryDirectory() as tmp:
            cpp_bin = bench_py_vs_cpp.compile_cpp_bench(Path(tmp))

            # 1. C++ 自检
            st = subprocess.run([str(cpp_bin), "--selftest"], capture_output=True, text=True, check=False)
            self.assertEqual(st.returncode, 0, st.stderr or st.stdout)
            self.assertIn("CPP_SELFTEST_OK", st.stdout)

            # 2. Python <-> C++ 跨语言字节级线缆等价与坏 CRC 拒收
            cmd = CmdActuatorVec(
                seq_id=123,
                a_ts_ms=456789,
                embodiment_id=int(EmbodimentType.TENDON_TENTACLE_4DOF),
                ctrl_space=int(CtrlSpace.POSITION_TICKS),
                dof_count=4,
                req_state=int(FsmState.ACTIVE),
                exec_mode=int(ExecMode.VLA),
                cmd_vec=(-150, 2048, 4095, 0) + (0,) * 12,
                chunk_id=9,
            )
            wire = cmd.pack()
            ver = subprocess.run(
                [str(cpp_bin), "--verify-hex", wire.hex()],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertEqual(ver.returncode, 0, ver.stderr or ver.stdout)
            parsed = json.loads(ver.stdout)
            self.assertTrue(parsed["ok"])
            self.assertEqual(parsed["seq_id"], 123)
            self.assertEqual(parsed["cmd_vec"][:4], [-150, 2048, 4095, 0])
            self.assertEqual(parsed["repacked_hex"], wire.hex())

            bad_wire = bytearray(wire)
            bad_wire[12] ^= 0xAA
            bad = subprocess.run(
                [str(cpp_bin), "--verify-hex", bytes(bad_wire).hex()],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(bad.returncode, 0)

            # 3. RTC vs Hard-Switch 消融 + Python vs C++ 对照基准
            report = bench_py_vs_cpp.run_comparison(
                frames=120,
                rate_hz=100,
                inject_delay_ms=200,
                cpp_bin=cpp_bin,
            )
            self.assertEqual(report["python"]["crc_errors"], 0)
            self.assertEqual(report["cpp"]["crc_errors"], 0)
            on_s = report["rtc_ablation"]["rtc_on"]
            off_s = report["rtc_ablation"]["rtc_off"]
            self.assertLess(on_s["max_step_delta_ticks"], off_s["max_step_delta_ticks"])
            self.assertLess(on_s["max_jerk_ticks_s3"], off_s["max_jerk_ticks_s3"])
            self.assertLess(report["cpp"]["compute_us"]["p99"], report["python"]["compute_us"]["p99"])


if __name__ == "__main__":
    unittest.main()
