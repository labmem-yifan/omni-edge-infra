"""M2 端侧连续 BPU 感知、MPPI 规划与 100Hz CAN-FD 轨迹执行器单元测试（纯 Python 标准库）。"""

from __future__ import annotations

from array import array
import json
import math
import sys
import threading
import time
import unittest
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
for _p in (
    str(ROOT / "edge-ros2"),
    str(ROOT / "harness"),
    str(ROOT / "experiments" / "m1_m2_full_loop"),
    str(ROOT / "experiments" / "m2_continuous_brain"),
):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from bench_ipc import MockMCoreSimulator  # noqa: E402
from canfd_chunk_executor import (  # noqa: E402
    CanFdChunkExecutor,
    ChunkPoller,
    ParsedChunkObservation,
    parse_chunk_payload,
    sample_chunk_velocity,
)
from continuous_mppi_planner import (  # noqa: E402
    ContinuousGoal,
    ContinuousMPPIPlanner,
    MPPIPlannerConfig,
    parse_goal_dict,
)
from omni_gateway import RTGatewayCore  # noqa: E402
from omni_gateway.proto import ExecMode, FsmState, SafetyVeto, TlmChassisFast  # noqa: E402
from polar_world_state import (  # noqa: E402
    CameraIntrinsics,
    Detection2D,
    ObjectTracker3D,
    backproject_detection_3d,
    extract_polar_scan,
)
from rdkx5_continuous_brain_node import ContinuousBrainEngine, create_http_server  # noqa: E402


def _make_mono16_frame(
    width: int = 640,
    height: int = 352,
    default_mm: int = 2500,
    patches: list[tuple[int, int, int, int, int]] | None = None,
) -> bytes:
    """生成合成 mono16 小端深度帧，patches 为 (x1, y1, x2, y2, depth_mm)。"""
    arr = array("H", [default_mm] * (width * height))
    if patches:
        for x1, y1, x2, y2, val in patches:
            for row in range(max(0, y1), min(height, y2)):
                base = row * width
                for col in range(max(0, x1), min(width, x2)):
                    arr[base + col] = val
    return arr.tobytes()


class _LoopbackTransport:
    def __init__(self) -> None:
        self.tx: list[tuple[int, bytes]] = []
        self._rx: list[tuple[int, bytes]] = []

    def push_rx(self, can_id: int, payload: bytes) -> None:
        self._rx.append((can_id, payload))

    def send(self, can_id: int, payload: bytes) -> None:
        self.tx.append((can_id, payload))

    def recv(self, timeout_s: float = 0.0) -> tuple[int, bytes] | None:
        return self._rx.pop(0) if self._rx else None

    def close(self) -> None:
        return None


class _MockChunkServer:
    def __init__(self, payload: dict[str, Any] | str) -> None:
        self._lock = threading.Lock()
        self._payload = payload
        outer = self

        class _H(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

            def do_GET(self) -> None:  # noqa: N802
                with outer._lock:
                    p = outer._payload
                raw = p.encode("utf-8") if isinstance(p, str) else json.dumps(p).encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)

        self._srv = ThreadingHTTPServer(("127.0.0.1", 0), _H)
        self._th = threading.Thread(target=self._srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)

    @property
    def url(self) -> str:
        h, p = self._srv.server_address
        return f"http://{h}:{p}/chunk"

    def set_payload(self, payload: dict[str, Any] | str) -> None:
        with self._lock:
            self._payload = payload

    def start(self) -> None:
        self._th.start()

    def stop(self) -> None:
        self._srv.shutdown()
        self._srv.server_close()
        self._th.join(timeout=1.0)


class ContinuousBrainTests(unittest.TestCase):
    def test_polar_scan_and_3d_backprojection_accuracy(self) -> None:
        """主路径 1：36 扇区极坐标轮廓与 2D->3D 针孔反投影几何精度验证。"""
        cam = CameraIntrinsics()
        # 在图像左侧区域放置一块 0.65m 近障碍块，其余保持 3.0m
        raw = _make_mono16_frame(640, 352, default_mm=3000, patches=[(120, 90, 220, 260, 650)])
        scan = extract_polar_scan(raw, 640, 352, encoding="mono16", intrinsics=cam, stride=8)

        self.assertEqual(len(scan.sector_ranges_m), 36)
        self.assertGreater(scan.valid_pixel_ratio, 0.95)
        self.assertIsNotNone(scan.min_dist_m)
        assert scan.min_dist_m is not None
        self.assertLess(scan.min_dist_m, 0.90)

        det = Detection2D(label="person", score=0.91, x1=120, y1=90, x2=220, y2=260)
        xyz = backproject_detection_3d(det, raw, 640, 352, encoding="mono16", intrinsics=cam)
        self.assertIsNotNone(xyz)
        assert xyz is not None
        x_fwd, y_lat, z_up = xyz
        self.assertAlmostEqual(x_fwd, 0.65, delta=0.02)
        # 目标中心 u=170 < cx=328.4 -> 本体系正左侧 +y
        expected_y = -((170.0 - cam.cx) * 0.65) / cam.fx
        self.assertAlmostEqual(y_lat, expected_y, delta=0.03)
        self.assertAlmostEqual(z_up, 0.0, delta=0.05)

    def test_object_tracker_3d_velocity_and_expiry(self) -> None:
        """主路径 2：3D α-β 跟踪器连续速度收敛与超时自动剔除。"""
        tracker = ObjectTracker3D(stale_ms=600)
        det = Detection2D(label="person", score=0.88, x1=300, y1=100, x2=360, y2=240)

        # 目标以 -0.5 m/s 朝机器人逼近 (2.0m -> 1.8m -> 1.6m)
        for idx, x_m in enumerate((2.0, 1.8, 1.6)):
            tracks = tracker.update([(det, (x_m, 0.05, 0.0))], now_ms=1000 + idx * 400)
            self.assertEqual(len(tracks), 1)

        tr = tracks[0]
        self.assertLess(tr.vx_m_s, -0.25)
        self.assertEqual(tr.hits, 3)

        # 超过 stale_ms 无观测后航迹必须清除
        tracks_after = tracker.update([], now_ms=2500)
        self.assertEqual(tracks_after, [])

    def test_mppi_continuous_steering_and_semantic_tracking(self) -> None:
        """主路径 3：MPPI 在偏移障碍前连续转向绕行，在 track_semantic 模式下连续对准与停距保持。"""
        cam = CameraIntrinsics()
        planner = ContinuousMPPIPlanner(MPPIPlannerConfig(seed=7))

        # 场景 A：左前至正前 0.65m 有较大障碍，右侧开阔 -> MPPI 应明显向右绕行 (wz < -0.15) 并前进
        raw_obs = _make_mono16_frame(640, 352, default_mm=3000, patches=[(120, 100, 370, 260, 650)])
        scan_obs = extract_polar_scan(raw_obs, 640, 352, intrinsics=cam)
        chunk_free = planner.plan(scan_obs, [], ContinuousGoal(mode="free_space", max_vx_m_s=0.45), now_ms=100)
        self.assertEqual(len(chunk_free.steps), 10)
        self.assertLess(chunk_free.cbf_safe_w0_rad_s, -0.15)
        self.assertGreater(chunk_free.cbf_safe_v0_m_s, 0.0)

        # 场景 B：左侧 1.8m 发现 person，goal=track_semantic standoff=0.9m -> 正角速度转向目标并前进
        engine = ContinuousBrainEngine(interval_ms=20, planner=ContinuousMPPIPlanner(MPPIPlannerConfig(seed=7)))
        engine.set_goal({"mode": "track_semantic", "target_label": "person", "standoff_m": 0.90, "max_vx_m_s": 0.50})
        raw_trk = _make_mono16_frame(640, 352, default_mm=3500, patches=[(90, 90, 190, 250, 1800)])
        engine.on_detections([Detection2D("person", 0.92, 90, 90, 190, 250)], now_ms=200)
        chunk_trk = engine.on_depth(raw_trk, 640, 352, "mono16", 0, 0, now_ms=210)
        self.assertIsNotNone(chunk_trk)
        assert chunk_trk is not None
        self.assertEqual(chunk_trk.goal_mode, "track_semantic")
        self.assertIsNotNone(chunk_trk.active_target_id)
        self.assertGreater(chunk_trk.cbf_safe_w0_rad_s, 0.15)
        self.assertGreater(chunk_trk.cbf_safe_v0_m_s, 0.05)

    def test_blind_nan_depth_fails_closed(self) -> None:
        """负面路径 1：全零盲区与 NaN 32FC1 深度输入必须触发 FAIL_CLOSED_BLIND_DEPTH 全零轨迹。"""
        planner = ContinuousMPPIPlanner()
        raw_zero = bytes(640 * 352 * 2)
        scan_zero = extract_polar_scan(raw_zero, 640, 352, encoding="mono16")
        self.assertIsNone(scan_zero.min_dist_m)
        chunk1 = planner.plan(scan_zero, [], ContinuousGoal(mode="free_space"), now_ms=500)
        self.assertEqual(chunk1.cbf_reason, "FAIL_CLOSED_BLIND_DEPTH")
        self.assertTrue(all(step == (0.0, 0.0) for step in chunk1.steps))

        nan_arr = array("f", [float("nan")] * (640 * 352))
        scan_nan = extract_polar_scan(nan_arr.tobytes(), 640, 352, encoding="32FC1")
        chunk2 = planner.plan(scan_nan, [], ContinuousGoal(mode="waypoint", goal_x_m=2.0), now_ms=600)
        self.assertEqual(chunk2.cbf_reason, "FAIL_CLOSED_BLIND_DEPTH")
        self.assertEqual((chunk2.cbf_safe_v0_m_s, chunk2.cbf_safe_w0_rad_s), (0.0, 0.0))

    def test_invalid_bbox_and_malformed_goal_rejected_cleanly(self) -> None:
        """负面路径 2：越界/反转/NaN 检测框与非法 /goal JSON 必须拒绝且不得崩溃或切换旧目标。"""
        raw = _make_mono16_frame(640, 352, default_mm=1500)
        bad_dets = [
            Detection2D("person", 0.9, 200, 100, 150, 200),          # 反转 x2 < x1
            Detection2D("person", 0.9, 700, 100, 750, 200),          # 完全出界
            Detection2D("person", 0.0, 100, 100, 180, 200),          # score <= 0
            Detection2D("person", 0.9, float("nan"), 10, 50, 60),    # NaN
        ]
        for det in bad_dets:
            self.assertIsNone(backproject_detection_3d(det, raw, 640, 352))

        for bad_goal in [
            {"mode": "approach"},  # 已废弃离散原语严禁伪装进入连续目标
            {"mode": "track_semantic", "standoff_m": float("nan")},
            {"mode": "track_semantic", "standoff_m": 0.05},
            {"mode": "waypoint", "max_vx_m_s": 9.9},
            "not_a_dict",
        ]:
            with self.assertRaises(ValueError):
                parse_goal_dict(bad_goal)

        # HTTP POST /goal 返回 400 且保留先前合法目标
        engine = ContinuousBrainEngine()
        srv = create_http_server(engine, host="127.0.0.1", port=0)
        th = threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
        th.start()
        try:
            import urllib.error
            import urllib.request

            host, port = srv.server_address
            opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
            req = urllib.request.Request(
                f"http://{host}:{port}/goal",
                data=b'{"mode":"approach"}',
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with self.assertRaises(urllib.error.HTTPError) as ctx:
                opener.open(req, timeout=1.0)
            self.assertEqual(ctx.exception.code, 400)
            self.assertEqual(engine.get_goal()["mode"], "free_space")
        finally:
            srv.shutdown()
            srv.server_close()
            th.join(timeout=1.0)

    def test_cbf_projects_oncoming_dynamic_obstacle_or_fails_closed(self) -> None:
        """负面路径 3：迎面高速障碍物触发 2D ZCBF 介入投影，无可行解夹击时 Fail-Closed 锁零。"""
        cam = CameraIntrinsics()
        planner = ContinuousMPPIPlanner(MPPIPlannerConfig(seed=11))
        raw = _make_mono16_frame(640, 352, default_mm=3000, patches=[(300, 120, 360, 240, 420)])
        scan = extract_polar_scan(raw, 640, 352, intrinsics=cam)

        # 用 Tracker 注入一个迎面高速逼近动态障碍物 (-1.2 m/s)
        tracker = ObjectTracker3D()
        det = Detection2D("person", 0.95, 300, 120, 360, 240)
        tracker.update([(det, (0.90, 0.02, 0.0))], now_ms=100)
        tracks = tracker.update([(det, (0.42, 0.02, 0.0))], now_ms=500)

        chunk = planner.plan(scan, tracks, ContinuousGoal(mode="waypoint", goal_x_m=2.0, goal_y_m=0.0), now_ms=520)
        self.assertTrue(chunk.cbf_intervened)
        self.assertIn(chunk.cbf_reason, ("CBF_ACTIVE_PROJECTION", "FAIL_CLOSED_QP_INFEASIBLE"))
        # 无论投影避让还是不可行锁零，前向速度都必须大幅低于名义上限或已转向/停稳
        self.assertLessEqual(chunk.cbf_safe_v0_m_s, 0.25)

    def test_executor_linear_interpolation_and_policy_x_stale_chunk(self) -> None:
        """负面路径 4 (Policy X)：动作块插值平滑，且 >500ms 断流时锁零输出并保留 100Hz 心跳。"""
        v_mid, w_mid = sample_chunk_velocity([(0.20, 0.40), (0.40, -0.20)], dt_ms=100, age_ms=50)
        self.assertAlmostEqual(v_mid, 0.30, places=4)
        self.assertAlmostEqual(w_mid, 0.10, places=4)

        payload = {
            "ready": True,
            "age_ms": 10,
            "chunk": {
                "dt_ms": 100,
                "min_dist_m": 2.2,
                "cbf_reason": "PASS_THROUGH",
                "goal_mode": "free_space",
                "steps": [[0.32, 0.20] for _ in range(10)],
            },
        }
        srv = _MockChunkServer(payload)
        srv.start()
        sim = MockMCoreSimulator()
        sim.start()
        try:
            poller = ChunkPoller(srv.url, poll_hz=40.0, http_timeout_s=0.05)
            exec_loop = CanFdChunkExecutor(transport=sim, poller=poller, transport_name="mock")
            stop_timer = threading.Timer(0.28, srv.stop)
            stop_timer.start()
            try:
                st = exec_loop.run_loop(rate_hz=100, duration_s=1.05, clear_fault=False, log_interval_s=0.0)
            finally:
                stop_timer.cancel()

            self.assertGreaterEqual(st.frames_sent, 70)
            self.assertGreater(st.active_ticks, 5)
            self.assertGreater(st.perception_stale_ticks, 0)
            self.assertEqual(st.last_fsm_state, int(FsmState.IDLE_LOCKED))
            self.assertEqual(st.last_cmd_vx_mm_s, 0)
            self.assertEqual(st.last_fault_bits, 0)
        finally:
            sim.close()

    def test_executor_rejects_nan_chunk_and_honors_m7_safe_stop_veto(self) -> None:
        """负面路径 5：拒收 NaN 轨迹 JSON，且 M7 上报 SAFE_STOP 立刻吊销租约并清零。"""
        self.assertIsNone(parse_chunk_payload({"ready": True, "age_ms": 10, "chunk": {"dt_ms": 100, "min_dist_m": 1.0, "steps": [[math.nan, 0.0]]}}, now_ms=1000))
        self.assertIsNone(parse_chunk_payload({"ready": True, "age_ms": 600, "chunk": {"dt_ms": 100, "min_dist_m": 1.0, "steps": [[0.2, 0.0]]}}, now_ms=1000, max_age_ms=500))

        tx = _LoopbackTransport()
        ex = CanFdChunkExecutor(transport=tx)
        ex.inject_chunk_for_test(
            ParsedChunkObservation(
                steps=((0.35, -0.25),) * 10,
                dt_ms=100,
                min_dist_m=2.5,
                obs_ts_ms=1000,
                cbf_reason="PASS_THROUGH",
                goal_mode="free_space",
                solve_ms=5.0,
            )
        )
        out1 = ex.tick_once(now_ms=1010)
        self.assertEqual(out1.cmd_frame.req_state, int(FsmState.ACTIVE))
        self.assertEqual(out1.cmd_frame.vx_mm_s, 350)

        veto = TlmChassisFast(
            seq_id=2,
            m_ts_ms=1015,
            echo_cmd_seq=out1.cmd_frame.seq_id,
            fsm_state=int(FsmState.SAFE_STOP),
            fault_bits=int(SafetyVeto.OVERCURRENT),
        )
        tx.push_rx(TlmChassisFast.CAN_ID, veto.pack())
        out2 = ex.tick_once(now_ms=1020)
        self.assertTrue(out2.mcore_fault_active)
        self.assertEqual(out2.shield_reasons, ("MCORE_FAULT_VETO",))
        self.assertEqual((out2.cmd_frame.vx_mm_s, out2.cmd_frame.wz_mrad_s), (0, 0))
        self.assertEqual(out2.cmd_frame.exec_mode, int(ExecMode.NONE))
        self.assertIsNone(ex.gateway.arbiter.get_current_lease(now_ms=1020))


if __name__ == "__main__":
    unittest.main()
