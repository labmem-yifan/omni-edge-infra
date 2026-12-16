"""M1+M2 全链路 CAN-FD + 视觉感知闭环桥接与旁路黑匣子单元测试（纯 Python 标准库）。"""

from __future__ import annotations

import errno
import json
import math
import os
import struct
import sys
import tempfile
import threading
import time
import unittest
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
for _path in (
    str(ROOT / "edge-ros2"),
    str(ROOT / "ops-agent"),
    str(ROOT / "harness"),
    str(ROOT / "experiments" / "m1_m2_full_loop"),
):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from bench_ipc import MockMCoreSimulator  # noqa: E402
from canfd_vision_bridge import (  # noqa: E402
    CanFdVisionBridge,
    SocketCanTransport,
    VisionSnapshotPoller,
    canfd_discrete_len,
    parse_vision_snapshot,
)
from omni_gateway import RTGatewayCore  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    CmdMotionHb,
    ExecMode,
    FsmState,
    MgmtMsgType,
    SafetyVeto,
    SysMgmtRsp,
    TlmChassisFast,
)
from ops_agent.blackbox_recorder import BlackboxConfig, load_incident  # noqa: E402
from ops_blackbox_sidecar import OpsBlackboxSidecar, run_mock_fault_smoke  # noqa: E402


class _MockVisionServer:
    """本地测试用 :8090 /snapshot?no_image=1 轻量桩服务。"""

    def __init__(self, initial_payload: dict[str, Any] | str) -> None:
        self._lock = threading.Lock()
        self._payload: dict[str, Any] | str = initial_payload
        self._status = HTTPStatus.OK

        outer = self

        class _Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def do_GET(self) -> None:  # noqa: N802
                with outer._lock:
                    payload = outer._payload
                    status = outer._status
                raw = (
                    payload.encode("utf-8")
                    if isinstance(payload, str)
                    else json.dumps(payload).encode("utf-8")
                )
                self.send_response(status)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

        self._server = ThreadingHTTPServer(("127.0.0.1", 0), _Handler)
        self._thread = threading.Thread(
            target=self._server.serve_forever,
            kwargs={"poll_interval": 0.05},
            daemon=True,
        )

    @property
    def snapshot_url(self) -> str:
        host, port = self._server.server_address
        return f"http://{host}:{port}/snapshot?no_image=1"

    def set_payload(self, payload: dict[str, Any] | str, status: int = HTTPStatus.OK) -> None:
        with self._lock:
            self._payload = payload
            self._status = status

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        self._server.shutdown()
        self._server.server_close()
        self._thread.join(timeout=1.0)


class _LoopbackCanTransport:
    """可控的单步内存传输桩，用于精确测试 M7 否决与损坏帧场景。"""

    def __init__(self) -> None:
        self.tx_frames: list[tuple[int, bytes]] = []
        self._rx_queue: list[tuple[int, bytes]] = []

    def push_rx(self, can_id: int, payload: bytes) -> None:
        self._rx_queue.append((can_id, payload))

    def send(self, can_id: int, payload: bytes) -> None:
        self.tx_frames.append((can_id, payload))

    def recv(self, timeout_s: float) -> tuple[int, bytes] | None:
        if not self._rx_queue:
            return None
        return self._rx_queue.pop(0)

    def close(self) -> None:
        return None


class _FakeSocket:
    """模拟 Linux AF_CAN 套接字，用于测试 BlockingIOError/TimeoutError 与 72B CAN-FD 解包。"""

    def __init__(self, recv_actions: list[bytes | BaseException]) -> None:
        self._actions = list(recv_actions)
        self.sent_raw: list[bytes] = []
        self.timeouts: list[float] = []
        self.closed = False

    def settimeout(self, timeout_s: float) -> None:
        self.timeouts.append(timeout_s)

    def send(self, raw: bytes) -> int:
        self.sent_raw.append(raw)
        return len(raw)

    def recv(self, _bufsize: int) -> bytes:
        if not self._actions:
            raise BlockingIOError(errno.EAGAIN, "Resource temporarily unavailable")
        action = self._actions.pop(0)
        if isinstance(action, BaseException):
            raise action
        return action

    def close(self) -> None:
        self.closed = True


class M1M2FullLoopTests(unittest.TestCase):
    def test_100hz_mock_loop_with_vision_http_reaches_active(self) -> None:
        """主路径：100Hz 闭环 + 本地 :8090 视觉 HTTP 轮询驱动 Mock M-core 进入 ACTIVE。"""
        srv = _MockVisionServer({"min_dist_m": 2.2, "depth_age_ms": 15})
        srv.start()
        sim = MockMCoreSimulator()
        sim.start()
        try:
            gw = RTGatewayCore()
            poller = VisionSnapshotPoller(srv.snapshot_url, gw.shield, poll_hz=50.0)
            bridge = CanFdVisionBridge(
                transport=sim,
                gateway=gw,
                nom_vx_mm_s=320,
                nom_wz_mrad_s=40,
                poller=poller,
                transport_name="mock",
            )
            stats = bridge.run_loop(rate_hz=100, duration_s=0.35, clear_fault=False, log_interval_s=0.0)
            self.assertGreaterEqual(stats.frames_sent, 20)
            self.assertGreaterEqual(stats.tlm_rx_count, 10)
            self.assertGreater(stats.vision_poll_ok, 0)
            self.assertGreater(stats.active_ticks, 5)
            self.assertEqual(stats.last_fsm_state, int(FsmState.ACTIVE))
            self.assertEqual(stats.last_vx_act_mm_s, 320)
            self.assertEqual(stats.last_fault_bits, 0)
            self.assertGreater(stats.tick_jitter_p99_us, 0.0)
            self.assertGreaterEqual(stats.tick_jitter_max_us, stats.tick_jitter_p99_us)
        finally:
            sim.close()
            srv.stop()

    def test_policy_x_vision_timeout_clamps_zero_with_heartbeat_preserved(self) -> None:
        """负面路径 1 (Policy X)：击杀 :8090 后 >500ms 触发 PERCEPTION_STALE 锁零，但 100Hz 心跳不断。"""
        srv = _MockVisionServer({"min_dist_m": 2.5, "depth_age_ms": 10})
        srv.start()
        sim = MockMCoreSimulator()
        sim.start()
        try:
            gw = RTGatewayCore()
            poller = VisionSnapshotPoller(srv.snapshot_url, gw.shield, poll_hz=40.0, http_timeout_s=0.05)
            bridge = CanFdVisionBridge(
                transport=sim,
                gateway=gw,
                nom_vx_mm_s=350,
                nom_wz_mrad_s=120,
                poller=poller,
                transport_name="mock",
            )
            # 运行连续 1.05s 100Hz 闭环：0.25s 时异步击杀 :8090 模拟运行期视觉崩溃
            kill_timer = threading.Timer(0.25, srv.stop)
            kill_timer.start()
            try:
                stats_stale = bridge.run_loop(rate_hz=100, duration_s=1.05, log_interval_s=0.0)
            finally:
                kill_timer.cancel()

            self.assertGreaterEqual(stats_stale.frames_sent, 70)
            self.assertGreater(stats_stale.active_ticks, 5)
            self.assertGreater(stats_stale.perception_stale_ticks, 0)
            self.assertGreater(stats_stale.vision_poll_err, 0)
            self.assertEqual(stats_stale.last_fsm_state, int(FsmState.IDLE_LOCKED))
            self.assertEqual(stats_stale.last_vx_act_mm_s, 0)
            self.assertEqual(stats_stale.last_fault_bits, 0)
        finally:
            sim.close()

    def test_m7_safe_stop_veto_revokes_lease_and_zeros_output(self) -> None:
        """负面路径 2：M7 SAFE_STOP 一票否决立即吊销租约并清零输出，且不会静默自动复飞。"""
        tx = _LoopbackCanTransport()
        bridge = CanFdVisionBridge(transport=tx, nom_vx_mm_s=400, nom_wz_mrad_s=100)
        bridge.gateway.shield.update_observation(3.0, now_ms=1000)

        out1 = bridge.tick_once(now_ms=1010)
        self.assertFalse(out1.mcore_fault_active)
        self.assertEqual(out1.cmd_frame.req_state, int(FsmState.ACTIVE))
        self.assertEqual(out1.cmd_frame.vx_mm_s, 400)
        self.assertIsNotNone(bridge.gateway.arbiter.get_current_lease(now_ms=1010))

        # M7 上报 SAFE_STOP (OVERCURRENT)
        veto_tlm = TlmChassisFast(
            seq_id=10,
            m_ts_ms=1015,
            echo_cmd_seq=out1.cmd_frame.seq_id,
            vx_act_mm_s=0,
            wz_act_mrad_s=0,
            fsm_state=int(FsmState.SAFE_STOP),
            fault_bits=int(SafetyVeto.OVERCURRENT),
        )
        tx.push_rx(TlmChassisFast.CAN_ID, veto_tlm.pack())
        out2 = bridge.tick_once(now_ms=1020)

        self.assertTrue(out2.mcore_fault_active)
        self.assertEqual(out2.shield_reasons, ("MCORE_FAULT_VETO",))
        self.assertEqual(out2.cmd_frame.req_state, int(FsmState.IDLE_LOCKED))
        self.assertEqual(out2.cmd_frame.exec_mode, int(ExecMode.NONE))
        self.assertEqual((out2.cmd_frame.vx_mm_s, out2.cmd_frame.wz_mrad_s), (0, 0))
        self.assertIsNone(bridge.gateway.arbiter.get_current_lease(now_ms=1020))

        # 下一拍即使未再收到故障帧，也不得私自重新夺取租约恢复速度
        out3 = bridge.tick_once(now_ms=1030)
        self.assertTrue(out3.mcore_fault_active)
        self.assertEqual((out3.cmd_frame.vx_mm_s, out3.cmd_frame.wz_mrad_s), (0, 0))

        # 显式发送 CLEAR_FAULT 并收到 M7 恢复到 IDLE_LOCKED 后才解除否决锁存
        recovered_tlm = TlmChassisFast(
            seq_id=11,
            m_ts_ms=1035,
            echo_cmd_seq=out3.cmd_frame.seq_id,
            fsm_state=int(FsmState.IDLE_LOCKED),
            fault_bits=0,
        )
        tx.push_rx(TlmChassisFast.CAN_ID, recovered_tlm.pack())
        self.assertTrue(bridge.send_clear_fault(wait_clear_s=0.05))
        self.assertEqual(bridge.last_mgmt_rsp, None)  # 未注入 0x302 但已通过 0x201 确认退出故障
        out4 = bridge.tick_once(now_ms=1040)
        self.assertFalse(out4.mcore_fault_active)
        self.assertEqual(out4.cmd_frame.req_state, int(FsmState.ACTIVE))

    def test_non_finite_nan_telemetry_and_corrupted_can_frames_rejected(self) -> None:
        """负面路径 3：拒收 NaN/Inf/负值/超龄视觉遥测，以及 CRC 损坏或截断的 CAN 帧。"""
        bad_snapshots: list[Any] = [
            None,
            [],
            {"min_dist_m": None},
            {"min_dist_m": math.nan},
            {"min_dist_m": math.inf},
            {"min_dist_m": -math.inf},
            {"min_dist_m": -0.01},
            {"min_dist_m": True},
            {"min_dist_m": "1.2"},
            {"min_dist_m": 1.5, "depth_age_ms": -1},
            {"min_dist_m": 1.5, "depth_age_ms": 501},
            {"min_dist_m": 1.5, "depth_age_ms": math.nan},
            {"min_dist_m": 1.5, "depth_age_ms": False},
        ]
        for snap in bad_snapshots:
            self.assertIsNone(parse_vision_snapshot(snap, max_age_ms=500), f"Should reject {snap!r}")

        # HTTP 服务返回带 NaN 的 JSON 文本时，Poller 必须拒收且不能污染护栏
        srv = _MockVisionServer('{"min_dist_m": NaN, "depth_age_ms": 5}')
        srv.start()
        try:
            gw = RTGatewayCore()
            poller = VisionSnapshotPoller(srv.snapshot_url, gw.shield)
            self.assertFalse(poller.poll_once(now_ms=1000))
            self.assertEqual(poller.rejected_count, 1)
            decision = gw.shield.filter_command(300, 0, now_ms=1010)
            self.assertEqual((decision.vx_safe_mm_s, decision.wz_safe_mrad_s), (0, 0))
            self.assertIn("PERCEPTION_STALE", decision.reasons)
        finally:
            srv.stop()

        # CAN 0x201 CRC 损坏帧与截断帧不得导致桥接崩溃，且应递增 crc_errors
        tx = _LoopbackCanTransport()
        bridge = CanFdVisionBridge(transport=tx)
        good = TlmChassisFast(seq_id=1, fsm_state=int(FsmState.IDLE_LOCKED), fault_bits=0).pack()
        bad_crc = bytearray(good)
        bad_crc[-1] ^= 0xFF
        tx.push_rx(TlmChassisFast.CAN_ID, good)
        tx.push_rx(TlmChassisFast.CAN_ID, bytes(bad_crc))
        tx.push_rx(TlmChassisFast.CAN_ID, good[:10])
        tx.push_rx(SysMgmtRsp.CAN_ID, SysMgmtRsp(msg_type=int(MgmtMsgType.CLEAR_FAULT)).pack()[:12])

        rx_cnt = bridge.drain_rx(now_ms=2000)
        self.assertEqual(rx_cnt, 4)
        self.assertEqual(bridge.tlm_rx_count, 1)
        self.assertEqual(bridge.crc_errors, 3)
        assert bridge.last_tlm is not None
        self.assertEqual(bridge.last_tlm.seq_id, 1)

    def test_socketcan_blocking_io_and_timeout_handled_cleanly(self) -> None:
        """负面路径 4：非阻塞 SocketCAN recv 遇到 BlockingIOError / TimeoutError 时干净返回 None。"""
        cmd = CmdMotionHb(seq_id=7, a_ts_ms=1234, vx_mm_s=150, wz_mrad_s=-30, req_state=2, exec_mode=2)
        cmd_bytes = cmd.pack()
        # 构造真实 72B struct canfd_frame（带高位标志测试掩码）
        raw_fd = struct.pack("<IBB2x64s", CmdMotionHb.CAN_ID | 0x40000000, 16, 0x01, cmd_bytes.ljust(64, b"\x00"))
        # 构造 16B 经典 struct can_frame 测试兼容分支
        raw_classic = struct.pack("<IB3x8s", 0x123, 4, b"\xaa\xbb\xcc\xdd\x00\x00\x00\x00")

        fake_sock = _FakeSocket(
            [
                BlockingIOError(errno.EAGAIN, "Resource temporarily unavailable"),
                TimeoutError("timed out"),
                raw_fd,
                raw_classic,
            ]
        )
        transport = SocketCanTransport("can0", sock=fake_sock)
        self.assertIsNone(transport.recv(0.0))
        self.assertIsNone(transport.recv(0.0))
        self.assertEqual(fake_sock.timeouts, [0.0])  # 相同 timeout 不重复 syscall

        pkt_fd = transport.recv(0.01)
        self.assertIsNotNone(pkt_fd)
        assert pkt_fd is not None
        self.assertEqual(pkt_fd[0], CmdMotionHb.CAN_ID)
        self.assertEqual(CmdMotionHb.unpack(pkt_fd[1]).seq_id, 7)

        pkt_classic = transport.recv(0.01)
        self.assertEqual(pkt_classic, (0x123, b"\xaa\xbb\xcc\xdd"))

        # 验证发送对齐到 CAN-FD 离散 DLC 且置位 BRS=0x01
        tlm_bytes = TlmChassisFast(seq_id=9).pack()  # 26B -> 对齐 32B DLC
        self.assertEqual(canfd_discrete_len(len(tlm_bytes)), 32)
        transport.send(TlmChassisFast.CAN_ID, tlm_bytes)
        self.assertEqual(len(fake_sock.sent_raw[0]), 72)
        tx_cid, tx_len, tx_flags, _tx_data = struct.unpack("<IBB2x64s", fake_sock.sent_raw[0])
        self.assertEqual((tx_cid, tx_len, tx_flags), (TlmChassisFast.CAN_ID, 32, 0x01))

        transport.close()
        self.assertTrue(fake_sock.closed)

    def test_ops_blackbox_sidecar_triggers_atomic_dump_on_safe_stop(self) -> None:
        """负面路径 5：旁路 Sidecar 捕获 SAFE_STOP 遥测后触发 30s+10s 原子落盘且无残余 .tmp。"""
        with tempfile.TemporaryDirectory() as tmp:
            dump_dir = Path(tmp)
            cfg = BlackboxConfig(pre_trigger_ms=30_000, post_trigger_ms=10_000)
            sidecar = OpsBlackboxSidecar(dump_dir=dump_dir, config=cfg)
            try:
                for i in range(1, 6):
                    ts = 5000 + i * 10
                    cmd = CmdMotionHb(seq_id=i, a_ts_ms=ts, vx_mm_s=250, req_state=int(FsmState.ACTIVE))
                    tlm = TlmChassisFast(
                        seq_id=i,
                        m_ts_ms=ts + 1,
                        echo_cmd_seq=i,
                        vx_act_mm_s=240,
                        fsm_state=int(FsmState.ACTIVE),
                        fault_bits=0,
                    )
                    self.assertIsNone(sidecar.process_frame(CmdMotionHb.CAN_ID, cmd.pack(), ts))
                    self.assertIsNone(sidecar.process_frame(TlmChassisFast.CAN_ID, tlm.pack(), ts + 1))

                # 注入 SAFE_STOP 触发事故
                fault_tlm = TlmChassisFast(
                    seq_id=6,
                    m_ts_ms=5100,
                    echo_cmd_seq=5,
                    fsm_state=int(FsmState.SAFE_STOP),
                    fault_bits=int(SafetyVeto.HEARTBEAT_TIMEOUT),
                )
                inc_id = sidecar.process_frame(TlmChassisFast.CAN_ID, fault_tlm.pack(), 5100)
                self.assertIsNotNone(inc_id)
                assert inc_id is not None

                # 同故障持续上报不得重复开新事故单
                dup_tlm = TlmChassisFast(
                    seq_id=7,
                    m_ts_ms=5110,
                    echo_cmd_seq=5,
                    fsm_state=int(FsmState.SAFE_STOP),
                    fault_bits=int(SafetyVeto.HEARTBEAT_TIMEOUT),
                )
                self.assertIsNone(sidecar.process_frame(TlmChassisFast.CAN_ID, dup_tlm.pack(), 5110))
            finally:
                sidecar.flush_and_close()

            # 校验原子落盘产物完整且无遗留 .tmp
            self.assertEqual(list(dump_dir.glob("*.tmp")), [])
            meta, frames = load_incident(dump_dir, inc_id)
            self.assertIn("SAFE_STOP", meta["trigger_reason"])
            self.assertIn("HEARTBEAT_TIMEOUT", meta["trigger_reason"])
            self.assertGreaterEqual(meta["pre_count"], 11)
            self.assertGreaterEqual(len(frames), 12)

            # 同时校验 --mock-fault 烟雾入口
            smoke_dir = Path(tmp) / "smoke"
            smoke = run_mock_fault_smoke(smoke_dir)
            self.assertEqual(smoke["trigger_count"], 1)
            self.assertEqual(smoke["recorder_stats"]["completed_dumps"], 1)

    def test_vision_poller_bypasses_http_proxy_env(self) -> None:
        """边界路径：即使环境变量配置了不可达 HTTP_PROXY，ProxyHandler({}) 仍能直连 127.0.0.1。"""
        srv = _MockVisionServer({"min_dist_m": 1.8, "depth_age_ms": 5})
        srv.start()
        old_http = os.environ.get("HTTP_PROXY")
        old_http_lower = os.environ.get("http_proxy")
        try:
            os.environ["HTTP_PROXY"] = "http://127.0.0.1:9"
            os.environ["http_proxy"] = "http://127.0.0.1:9"
            gw = RTGatewayCore()
            poller = VisionSnapshotPoller(srv.snapshot_url, gw.shield)
            self.assertTrue(poller.poll_once(now_ms=2000))
            dec = gw.shield.filter_command(400, 0, now_ms=2010)
            self.assertEqual(dec.vx_safe_mm_s, 400)
        finally:
            if old_http is None:
                os.environ.pop("HTTP_PROXY", None)
            else:
                os.environ["HTTP_PROXY"] = old_http
            if old_http_lower is None:
                os.environ.pop("http_proxy", None)
            else:
                os.environ["http_proxy"] = old_http_lower
            srv.stop()

    def test_shell_scripts_use_pure_lf_and_support_dry_run(self) -> None:
        """规范检查：.sh 脚本严禁 CRLF 并保留 --dry-run 与核心 CAN-FD/Policy 关键字。"""
        pkg_dir = ROOT / "experiments" / "m1_m2_full_loop"
        setup_sh = (pkg_dir / "setup_can0_rdkx5.sh").read_bytes()
        demo_sh = (pkg_dir / "run_policy_xy_demo.sh").read_bytes()
        self.assertNotIn(b"\r", setup_sh)
        self.assertNotIn(b"\r", demo_sh)
        self.assertIn(b"--dry-run", setup_sh)
        self.assertIn(b"dbitrate 5000000", setup_sh)
        self.assertIn(b"--dry-run", demo_sh)
        self.assertIn(b"SIGSTOP", demo_sh)


if __name__ == "__main__":
    unittest.main()
