"""P0 零第三方依赖单元测试与纯软沙盒集成测试（守护协议同步与看门狗 SLO 闭环）。"""

from __future__ import annotations

import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "edge-ros2"))
sys.path.insert(0, str(ROOT / "harness"))

import gen_protocol  # noqa: E402
from bench_ipc import MockMCoreSimulator, SocketCanTransport, _canfd_discrete_len, run_benchmark  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    CAN_MTU_BYTES,
    CmdMotionHb,
    ExecMode,
    FsmState,
    SysMgmtReq,
    SysMgmtRsp,
    TlmChassisFast,
    TlmPowerHealth,
)


class P0SandboxTests(unittest.TestCase):
    def test_protocol_files_in_sync(self) -> None:
        """铁律守卫：确认磁盘上的 C/Python 生成文件与 protocol.json 实时重新渲染结果逐字一致。"""
        contract = gen_protocol.json.loads(gen_protocol.CONTRACT_PATH.read_text(encoding="utf-8"))
        expected_h = gen_protocol.render_c_header(contract)
        expected_py = gen_protocol.render_python_codec(contract)
        self.assertEqual(gen_protocol.C_OUT_PATH.read_text(encoding="utf-8"), expected_h)
        self.assertEqual(gen_protocol.PY_OUT_PATH.read_text(encoding="utf-8"), expected_py)

    def test_frame_sizes_within_can_fd_mtu(self) -> None:
        """检查协议中定义的全部 5 类帧都不超过 CAN-FD 单帧 64 字节上限。"""
        for cls in (CmdMotionHb, TlmChassisFast, TlmPowerHealth, SysMgmtReq, SysMgmtRsp):
            self.assertLessEqual(cls.FRAME_SIZE, CAN_MTU_BYTES)

    def test_canfd_discrete_len_helper(self) -> None:
        """验证 CAN-FD 非连续 DLC 离散长度向上对齐规则（26->32、58->64、>64 抛异常）。"""
        self.assertEqual(_canfd_discrete_len(8), 8)
        self.assertEqual(_canfd_discrete_len(16), 16)
        self.assertEqual(_canfd_discrete_len(26), 32)
        self.assertEqual(_canfd_discrete_len(58), 64)
        with self.assertRaises(ValueError):
            _canfd_discrete_len(65)

    def test_roundtrip_and_crc_tamper_detection(self) -> None:
        """验证有符号速率（如 -350 mm/s）无损往返编解码，且任意字节被篡改时 CRC16 必拒绝。"""
        pkt = CmdMotionHb(
            seq_id=42,
            a_ts_ms=123456,
            vx_mm_s=-350,
            wz_mrad_s=120,
            req_state=int(FsmState.ACTIVE),
            exec_mode=int(ExecMode.VLA),
        )
        raw = pkt.pack()
        decoded = CmdMotionHb.unpack(raw)
        self.assertEqual(decoded.seq_id, 42)
        self.assertEqual(decoded.vx_mm_s, -350)
        self.assertEqual(decoded.exec_mode, ExecMode.VLA)

        # 翻转中间任意 1 字节模拟总线电磁干扰，验证 unpack 必须抛 ValueError
        corrupted = bytearray(raw)
        corrupted[4] ^= 0xFF
        with self.assertRaises(ValueError):
            CmdMotionHb.unpack(bytes(corrupted))

    def test_mock_harness_rtt_and_watchdog_slo(self) -> None:
        """端到端跑通 Mode A 内存沙盒：50 帧 100Hz 闭环 + >=180ms 断线急停 + CLEAR_FAULT 恢复。"""
        sim = MockMCoreSimulator()
        sim.start()
        try:
            report = run_benchmark(sim, "mock", frames=50, rate_hz=100)
        finally:
            sim.close()

        self.assertTrue(report.slo_passed, f"SLO failed: {report.slo_violations}")
        self.assertTrue(report.watchdog_tripped)
        self.assertTrue(report.fault_cleared)
        self.assertGreaterEqual(report.watchdog_trip_ms, 180.0)

    def test_socketcan_recv_handles_nonblocking_eagain(self) -> None:
        """验证 timeout_s=0.0 触发非阻塞模式且队列为空时，EAGAIN/BlockingIOError 返回 None 而不崩溃。"""
        recorded_timeouts: list[float] = []

        class _StubSocket:
            def settimeout(self, timeout_s: float) -> None:
                recorded_timeouts.append(timeout_s)

            def recv(self, _bufsize: int) -> bytes:
                raise BlockingIOError(11, "Resource temporarily unavailable")

        transport = object.__new__(SocketCanTransport)
        transport._sock = _StubSocket()  # type: ignore[assignment]
        self.assertIsNone(transport.recv(0.0))
        self.assertEqual(recorded_timeouts, [0.0])

    def test_firmware_can_send_uses_async_callback(self) -> None:
        """回归守卫：firmware-zephyr/src/main.c 中所有 can_send() 必须传非空异步回调，严禁 NULL 同步阻塞。"""
        main_c = (ROOT / "firmware-zephyr" / "src" / "main.c").read_text(encoding="utf-8")
        self.assertIn("can_tx_async_cb", main_c)
        calls = re.findall(r"can_send\s*\([^;]+\)", main_c)
        self.assertGreaterEqual(len(calls), 1)
        self.assertIsNone(
            re.search(r"can_send\s*\([^;]*,\s*NULL\s*,\s*NULL\s*\)", main_c),
            "Found blocking can_send(..., NULL, NULL) which stalls Thread_Ctrl on ACK-less CAN bus",
        )
        for call in calls:
            self.assertIn("can_tx_async_cb", call)


if __name__ == "__main__":
    unittest.main()
