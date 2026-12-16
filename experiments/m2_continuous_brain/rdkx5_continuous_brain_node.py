#!/usr/bin/env python3
"""RDK X5 端侧连续 BPU 大脑服务节点（DStereo 深度 + YOLOv12n 语义 + MPPI + 2D ZCBF）。

架构职责：
  1. ContinuousBrainEngine 与 HTTP 服务严格使用纯 Python 标准库实现（可在无 ROS 环境全量单测）；
  2. on_depth() 在自旋锁外解析 36 扇区极坐标扫描、反投影 3D 检测框、更新 α-β 跟踪器并求解 MPPI+ZCBF；
  3. 暴露 :8091 HTTP 接口（/health、/chunk、POST /goal），供 100Hz CAN-FD 轨迹执行器消费；
  4. ROS 2 (rclpy/sensor_msgs/ai_msgs) 仅在 run_ros2_node() 延迟导入。
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import asdict
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import time
from typing import Any, Sequence

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from continuous_mppi_planner import (  # noqa: E402
    ContinuousActionChunk,
    ContinuousGoal,
    ContinuousMPPIPlanner,
    parse_goal_dict,
)
from polar_world_state import (  # noqa: E402
    CameraIntrinsics,
    Detection2D,
    ObjectTracker3D,
    PolarScan,
    TrackedObject3D,
    backproject_detection_3d,
    extract_polar_scan,
)


def monotonic_ms() -> int:
    return time.monotonic_ns() // 1_000_000


class ContinuousBrainEngine:
    """线程安全的端侧连续世界状态融合 + MPPI Action Chunk 求解引擎。"""

    def __init__(
        self,
        interval_ms: int = 90,
        stride: int = 8,
        det_stale_ms: int = 600,
        planner: ContinuousMPPIPlanner | None = None,
    ) -> None:
        self._interval_ms = max(20, int(interval_ms))
        self._stride = max(1, int(stride))
        self._det_stale_ms = max(100, int(det_stale_ms))
        self._planner = planner or ContinuousMPPIPlanner()
        self._tracker = ObjectTracker3D()

        self._lock = threading.Lock()
        self._started_s = time.monotonic()
        self._last_parse_ms = -1
        self._depth_frames = 0
        self._det_msgs = 0
        self._depth_rate_ts: deque[int] = deque(maxlen=32)

        self._intrinsics = CameraIntrinsics()
        self._goal = ContinuousGoal(mode="free_space")
        self._latest_detections: list[Detection2D] = []
        self._latest_det_ts_ms = -1
        self._latest_tracks: list[TrackedObject3D] = []
        self._latest_scan: PolarScan | None = None
        self._latest_chunk: ContinuousActionChunk | None = None

    def set_intrinsics(self, width: int, height: int, fx: float, fy: float, cx: float, cy: float) -> None:
        try:
            cam = CameraIntrinsics(width=width, height=height, fx=fx, fy=fy, cx=cx, cy=cy)
        except ValueError:
            return
        with self._lock:
            self._intrinsics = cam

    def set_goal(self, payload: Any) -> dict[str, Any]:
        goal = parse_goal_dict(payload)
        with self._lock:
            self._goal = goal
        return asdict(goal)

    def get_goal(self) -> dict[str, Any]:
        with self._lock:
            return asdict(self._goal)

    def on_detections(self, detections: Sequence[Detection2D], now_ms: int | None = None) -> None:
        ts = monotonic_ms() if now_ms is None else now_ms
        valid = [d for d in detections if d.label and d.score > 0.0]
        with self._lock:
            self._det_msgs += 1
            self._latest_detections = valid
            self._latest_det_ts_ms = ts

    def on_depth(
        self,
        raw_bytes: bytes | bytearray | memoryview,
        width: int,
        height: int,
        encoding: str,
        step: int,
        is_bigendian: int,
        now_ms: int | None = None,
    ) -> ContinuousActionChunk | None:
        ts = monotonic_ms() if now_ms is None else now_ms
        with self._lock:
            if self._last_parse_ms >= 0 and (ts - self._last_parse_ms) < self._interval_ms:
                return None
            self._last_parse_ms = ts
            cam = self._intrinsics
            goal = self._goal
            prev_chunk = self._latest_chunk
            dets = (
                list(self._latest_detections)
                if (self._latest_det_ts_ms >= 0 and (ts - self._latest_det_ts_ms) <= self._det_stale_ms)
                else []
            )

        # 锁外完成深度解析、3D 反投影、跟踪更新与 MPPI+ZCBF 求解，防止阻塞 HTTP/ROS 回调
        scan = extract_polar_scan(
            raw_bytes=raw_bytes,
            width=width,
            height=height,
            encoding=encoding,
            step=step,
            is_bigendian=is_bigendian,
            intrinsics=cam,
            stride=self._stride,
        )

        dets_3d: list[tuple[Detection2D, tuple[float, float, float]]] = []
        for det in dets:
            xyz = backproject_detection_3d(
                det=det,
                raw_bytes=raw_bytes,
                width=width,
                height=height,
                encoding=encoding,
                step=step,
                is_bigendian=is_bigendian,
                intrinsics=cam,
            )
            if xyz is not None:
                dets_3d.append((det, xyz))

        tracks = self._tracker.update(dets_3d, now_ms=ts)
        chunk = self._planner.plan(
            scan=scan,
            tracked_objects=tracks,
            goal=goal,
            prev_chunk=prev_chunk,
            now_ms=ts,
        )

        with self._lock:
            self._depth_frames += 1
            self._depth_rate_ts.append(ts)
            self._latest_scan = scan
            self._latest_tracks = tracks
            self._latest_chunk = chunk
        return chunk

    def _compute_hz(self) -> float:
        if len(self._depth_rate_ts) < 2:
            return 0.0
        span = self._depth_rate_ts[-1] - self._depth_rate_ts[0]
        if span <= 0:
            return 0.0
        return round((len(self._depth_rate_ts) - 1) * 1000.0 / span, 2)

    def get_health(self, now_ms: int | None = None) -> dict[str, Any]:
        ts = monotonic_ms() if now_ms is None else now_ms
        with self._lock:
            chunk = self._latest_chunk
            age_ms = (ts - chunk.created_ts_ms) if chunk is not None else -1
            return {
                "status": "ok" if (chunk is not None and 0 <= age_ms < 2000) else "warming_up",
                "uptime_s": round(time.monotonic() - self._started_s, 1),
                "depth_frames": self._depth_frames,
                "det_msgs": self._det_msgs,
                "plan_hz": self._compute_hz(),
                "solve_ms": chunk.solve_ms if chunk is not None else None,
                "age_ms": age_ms,
                "min_dist_m": chunk.min_dist_m if chunk is not None else None,
                "forward_min_dist_m": chunk.forward_min_dist_m if chunk is not None else None,
                "tracked_count": len(self._latest_tracks),
                "cbf_reason": chunk.cbf_reason if chunk is not None else None,
                "goal": asdict(self._goal),
            }

    def get_chunk_payload(self, now_ms: int | None = None) -> dict[str, Any]:
        ts = monotonic_ms() if now_ms is None else now_ms
        with self._lock:
            chunk = self._latest_chunk
            scan = self._latest_scan
            tracks = [asdict(t) for t in self._latest_tracks]
            goal = asdict(self._goal)
            det_msgs = self._det_msgs

        if chunk is None:
            return {
                "ready": False,
                "timestamp_ms": ts,
                "age_ms": -1,
                "goal": goal,
                "det_msgs": det_msgs,
                "tracked_objects": tracks,
            }

        age_ms = max(0, ts - chunk.created_ts_ms)
        return {
            "ready": True,
            "timestamp_ms": ts,
            "wall_time_iso": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "age_ms": age_ms,
            "det_msgs": det_msgs,
            "goal": goal,
            "chunk": chunk.to_dict(),
            "tracked_objects": tracks,
            "polar_summary": {
                "valid_pixel_ratio": scan.valid_pixel_ratio if scan else 0.0,
                "sector_count": len(scan.sector_ranges_m) if scan else 0,
                "ranges_m": list(scan.sector_ranges_m) if scan else [],
            },
        }


class _ReuseHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def create_http_server(engine: ContinuousBrainEngine, host: str = "0.0.0.0", port: int = 8091) -> ThreadingHTTPServer:
    """构造面向端侧执行器/控制面的轻量 HTTP 服务。"""

    class _Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _send_json(self, code: int, payload: Any) -> None:
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            try:
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(raw)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path == "/health":
                self._send_json(HTTPStatus.OK, engine.get_health())
                return
            if path == "/chunk":
                self._send_json(HTTPStatus.OK, engine.get_chunk_payload())
                return
            self._send_json(HTTPStatus.NOT_FOUND, {"error": f"Unknown path: {path}"})

        def do_POST(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path != "/goal":
                self._send_json(HTTPStatus.NOT_FOUND, {"error": f"Unknown path: {path}"})
                return
            try:
                content_len = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Invalid Content-Length"})
                return
            if content_len <= 0 or content_len > 32768:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Body size out of range"})
                return
            try:
                body = json.loads(self.rfile.read(content_len).decode("utf-8"))
                updated = engine.set_goal(body)
            except (UnicodeDecodeError, json.JSONDecodeError, ValueError) as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
                return
            self._send_json(HTTPStatus.OK, {"ok": True, "goal": updated})

    return _ReuseHTTPServer((host, port), _Handler)


def run_ros2_node(args: argparse.Namespace) -> int:
    """延迟导入 ROS 2 接口并在 RDK X5 上运行双目+YOLO 融合闭环。"""
    import rclpy  # type: ignore[import-not-found]
    from rclpy.node import Node  # type: ignore[import-not-found]
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # type: ignore[import-not-found]
    from sensor_msgs.msg import CameraInfo, Image  # type: ignore[import-not-found]

    try:
        from ai_msgs.msg import PerceptionTargets  # type: ignore[import-not-found]
    except ImportError:
        PerceptionTargets = None

    engine = ContinuousBrainEngine(interval_ms=args.interval_ms, stride=args.stride)
    server = create_http_server(engine, host=args.host, port=args.port)
    http_thread = threading.Thread(target=server.serve_forever, daemon=True)
    http_thread.start()

    rclpy.init()
    qos = QoSProfile(
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )

    class _ContinuousBrainNode(Node):
        def __init__(self) -> None:
            super().__init__("omni_continuous_bpu_brain")
            self.create_subscription(Image, args.depth_topic, self._on_depth_msg, qos)
            self.create_subscription(CameraInfo, args.camera_info_topic, self._on_info_msg, qos)
            if PerceptionTargets is not None and args.det_topic:
                self.create_subscription(PerceptionTargets, args.det_topic, self._on_det_msg, qos)

        def _on_info_msg(self, msg: Any) -> None:
            if len(msg.k) >= 6 and msg.width > 0 and msg.height > 0:
                engine.set_intrinsics(
                    width=int(msg.width),
                    height=int(msg.height),
                    fx=float(msg.k[0]),
                    fy=float(msg.k[4]),
                    cx=float(msg.k[2]),
                    cy=float(msg.k[5]),
                )

        def _on_det_msg(self, msg: Any) -> None:
            dets: list[Detection2D] = []
            for target in getattr(msg, "targets", []):
                t_label = str(getattr(target, "type", "")).strip()
                t_id_raw = int(getattr(target, "track_id", 0) or 0)
                t_id = t_id_raw if t_id_raw > 0 else None
                for roi in getattr(target, "rois", []):
                    rect = getattr(roi, "rect", None)
                    if rect is None:
                        continue
                    r_label = str(getattr(roi, "type", "")).strip() or t_label
                    score = float(getattr(roi, "confidence", 0.0) or 0.0)
                    x1 = float(rect.x_offset)
                    y1 = float(rect.y_offset)
                    x2 = x1 + float(rect.width)
                    y2 = y1 + float(rect.height)
                    dets.append(
                        Detection2D(
                            label=r_label,
                            score=score,
                            x1=x1,
                            y1=y1,
                            x2=x2,
                            y2=y2,
                            detector_track_id=t_id,
                        )
                    )
            engine.on_detections(dets)

        def _on_depth_msg(self, msg: Any) -> None:
            engine.on_depth(
                raw_bytes=bytes(msg.data),
                width=int(msg.width),
                height=int(msg.height),
                encoding=str(msg.encoding),
                step=int(msg.step),
                is_bigendian=int(msg.is_bigendian),
            )

    node = _ContinuousBrainNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="RDK X5 连续 BPU 感知与 MPPI+ZCBF 规划服务")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8091)
    parser.add_argument("--depth-topic", default="/StereoNetNode/stereonet_depth")
    parser.add_argument("--camera-info-topic", default="/StereoNetNode/stereonet_depth/camera_info")
    parser.add_argument("--det-topic", default="/omni_yolo_det")
    parser.add_argument("--interval-ms", type=int, default=90)
    parser.add_argument("--stride", type=int, default=8)
    args = parser.parse_args(argv)
    return run_ros2_node(args)


if __name__ == "__main__":
    raise SystemExit(main())
