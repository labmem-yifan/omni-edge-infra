#!/usr/bin/env python3
"""RDK X5 端侧双目深度雷达 + 本地安全护栏轻量 HTTP 桥接节点（Python 3.10 + ROS 2 Humble）。

运行位置：D-Robotics RDK X5（先 `source /opt/tros/humble/setup.bash`）。
职责边界：
  1. 以 BEST_EFFORT/VOLATILE QoS 订阅 `/StereoNetNode/stereonet_depth` 与 `/image_jpeg`；
  2. 限频约 10Hz 解析 3x3 立体深度栅格（零额外 BPU 占用），计算逼近速度并喂入 `EdgeSafetyArbiter`；
  3. 暴露 `:8090` 轻量 HTTP 接口（`/health`、`/snapshot`、`/action`、`/history`），
     供上位机世界大脑拉取真实视野+米制深度并接收云端原语裁决结果。
"""

from __future__ import annotations

import argparse
import base64
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import time
from typing import Any
from urllib.parse import parse_qs, urlparse

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from depth_grid_core import DepthGridSnapshot, EdgeSafetyArbiter, parse_depth_grid  # noqa: E402


def _now_ms() -> int:
    return int(time.monotonic() * 1000)


class StereoBridgeState:
    """线程安全的端侧传感器快照与仲裁审计缓存。"""

    def __init__(self, depth_interval_ms: int = 90, stride: int = 8) -> None:
        self.depth_interval_ms = max(20, depth_interval_ms)
        self.stride = max(1, stride)
        self.arbiter = EdgeSafetyArbiter()
        self._lock = threading.Lock()
        self._started_at_s = time.monotonic()
        self._last_depth_parse_ms = -1
        self._depth_frames = 0
        self._jpeg_frames = 0
        self._depth_ts_ms = -1
        self._jpeg_ts_ms = -1
        self._latest_grid: DepthGridSnapshot | None = None
        self._latest_closing_m_s = 0.0
        self._latest_jpeg: bytes = b""
        self._dist_hist: deque[tuple[int, float]] = deque(maxlen=16)
        self._depth_rate_ts: deque[int] = deque(maxlen=32)
        self._action_history: deque[dict[str, Any]] = deque(maxlen=20)

    def on_jpeg(self, raw_jpeg: bytes, now_ms: int | None = None) -> None:
        ts = _now_ms() if now_ms is None else now_ms
        with self._lock:
            self._latest_jpeg = bytes(raw_jpeg)
            self._jpeg_ts_ms = ts
            self._jpeg_frames += 1

    def on_depth(
        self,
        raw_bytes: bytes | bytearray | memoryview,
        width: int,
        height: int,
        encoding: str,
        step: int,
        is_bigendian: int,
        now_ms: int | None = None,
    ) -> DepthGridSnapshot | None:
        ts = _now_ms() if now_ms is None else now_ms
        with self._lock:
            if self._last_depth_parse_ms >= 0 and (ts - self._last_depth_parse_ms) < self.depth_interval_ms:
                return None
            self._last_depth_parse_ms = ts

        grid = parse_depth_grid(
            raw_bytes=raw_bytes,
            width=width,
            height=height,
            encoding=encoding,
            step=step,
            is_bigendian=is_bigendian,
            stride=self.stride,
        )

        with self._lock:
            self._depth_frames += 1
            self._depth_ts_ms = ts
            self._depth_rate_ts.append(ts)
            self._latest_grid = grid
            closing = 0.0
            if grid.min_dist_m is not None:
                # 选取 200ms~800ms 之前的有效样本估算目标相对逼近速度（正值=靠近相机）
                for prev_ts, prev_d in reversed(self._dist_hist):
                    dt_ms = ts - prev_ts
                    if 200 <= dt_ms <= 800:
                        closing = round((prev_d - grid.min_dist_m) / (dt_ms / 1000.0), 3)
                        break
                self._dist_hist.append((ts, grid.min_dist_m))
            self._latest_closing_m_s = closing

        self.arbiter.update_depth(grid, ts, closing_speed_m_s=closing)
        return grid

    def _compute_depth_hz(self) -> float:
        if len(self._depth_rate_ts) < 2:
            return 0.0
        span_ms = self._depth_rate_ts[-1] - self._depth_rate_ts[0]
        if span_ms <= 0:
            return 0.0
        return round((len(self._depth_rate_ts) - 1) * 1000.0 / span_ms, 2)

    def get_health(self, now_ms: int | None = None) -> dict[str, Any]:
        ts = _now_ms() if now_ms is None else now_ms
        with self._lock:
            grid = self._latest_grid
            depth_age = (ts - self._depth_ts_ms) if self._depth_ts_ms >= 0 else -1
            jpeg_age = (ts - self._jpeg_ts_ms) if self._jpeg_ts_ms >= 0 else -1
            hz = self._compute_depth_hz()
            return {
                "status": "ok" if (grid is not None and depth_age >= 0 and depth_age < 2000) else "warming_up",
                "uptime_s": round(time.monotonic() - self._started_at_s, 1),
                "depth_frames": self._depth_frames,
                "jpeg_frames": self._jpeg_frames,
                "depth_hz": hz,
                "min_dist_m": grid.min_dist_m if grid else None,
                "closest_sector": grid.closest_sector if grid else None,
                "closing_speed_m_s": self._latest_closing_m_s,
                "depth_age_ms": depth_age,
                "jpeg_age_ms": jpeg_age,
                "jpeg_bytes": len(self._latest_jpeg),
            }

    def get_snapshot(self, include_image: bool = True, now_ms: int | None = None) -> dict[str, Any]:
        ts = _now_ms() if now_ms is None else now_ms
        with self._lock:
            grid = self._latest_grid
            depth_age = (ts - self._depth_ts_ms) if self._depth_ts_ms >= 0 else -1
            jpeg_age = (ts - self._jpeg_ts_ms) if self._jpeg_ts_ms >= 0 else -1
            closing = self._latest_closing_m_s
            jpeg_bytes = self._latest_jpeg if include_image else b""

        probe = self.arbiter.evaluate_action("approach", 0.45, 0.0, ts)
        payload: dict[str, Any] = {
            "timestamp_ms": ts,
            "wall_time_iso": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "depth_age_ms": depth_age,
            "jpeg_age_ms": jpeg_age,
            "grid_3x3": grid.grid_3x3 if grid else {},
            "min_dist_m": grid.min_dist_m if grid else None,
            "forward_min_dist_m": grid.forward_min_dist_m if grid else None,
            "closest_sector": grid.closest_sector if grid else None,
            "valid_pixel_ratio": grid.valid_pixel_ratio if grid else 0.0,
            "closing_speed_m_s": closing,
            "shield_probe": probe,
            "jpeg_bytes": len(jpeg_bytes),
        }
        if include_image:
            payload["jpeg_b64"] = base64.b64encode(jpeg_bytes).decode("ascii") if jpeg_bytes else ""
        return payload

    def handle_action(self, body: dict[str, Any], now_ms: int | None = None) -> dict[str, Any]:
        ts = _now_ms() if now_ms is None else now_ms
        primitive = body.get("action_primitive", "halt")
        vx = body.get("target_vx_m_s")
        wz = body.get("target_wz_rad_s")
        result = self.arbiter.evaluate_action(primitive, vx, wz, ts)
        result["timestamp_ms"] = ts
        result["wall_time_iso"] = time.strftime("%Y-%m-%dT%H:%M:%S")
        result["model"] = str(body.get("model", ""))
        result["cloud_latency_ms"] = body.get("latency_ms")
        result["rationale"] = str(body.get("rationale", ""))[:240]

        with self._lock:
            self._action_history.append(result)
        return result

    def get_history(self) -> list[dict[str, Any]]:
        with self._lock:
            return list(self._action_history)


class _ReuseHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def _make_handler(state: StereoBridgeState) -> type[BaseHTTPRequestHandler]:
    class _BridgeHandler(BaseHTTPRequestHandler):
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
            parsed = urlparse(self.path)
            if parsed.path == "/health":
                self._send_json(HTTPStatus.OK, state.get_health())
                return
            if parsed.path == "/snapshot":
                qs = parse_qs(parsed.query)
                no_img = qs.get("no_image", ["0"])[0] in ("1", "true", "yes")
                self._send_json(HTTPStatus.OK, state.get_snapshot(include_image=not no_img))
                return
            if parsed.path == "/history":
                self._send_json(HTTPStatus.OK, {"items": state.get_history()})
                return
            self._send_json(HTTPStatus.NOT_FOUND, {"error": f"Unknown path: {parsed.path}"})

        def do_POST(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            if parsed.path != "/action":
                self._send_json(HTTPStatus.NOT_FOUND, {"error": f"Unknown path: {parsed.path}"})
                return
            try:
                content_len = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Invalid Content-Length"})
                return
            if content_len <= 0 or content_len > 65536:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Body size out of range (1..65536)"})
                return
            raw_body = self.rfile.read(content_len)
            try:
                body = json.loads(raw_body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": f"Invalid JSON: {exc}"})
                return
            if not isinstance(body, dict):
                self._send_json(HTTPStatus.BAD_REQUEST, {"error": "JSON payload must be an object"})
                return

            result = state.handle_action(body)
            print(
                f"[ACTION] model={result['model'] or '?'} prim={result['primitive']} "
                f"req=({result['nominal_vx_mm_s']},{result['nominal_wz_mrad_s']}) -> "
                f"{result['verdict']} safe=({result['vx_safe_mm_s']},{result['wz_safe_mrad_s']}) "
                f"dist={result['min_dist_m']}m reasons={result['shield_reasons']}",
                flush=True,
            )
            self._send_json(HTTPStatus.OK, result)

    return _BridgeHandler


def run_ros2_bridge(args: argparse.Namespace) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image

    state = StereoBridgeState(depth_interval_ms=args.depth_interval_ms, stride=args.stride)
    server = _ReuseHTTPServer((args.host, args.port), _make_handler(state))
    http_thread = threading.Thread(target=server.serve_forever, name="stereo-http", daemon=True)
    http_thread.start()
    print(
        f"[BRIDGE] HTTP listening on http://{args.host}:{args.port} "
        f"(depth={args.depth_topic}, jpeg={args.jpeg_topic})",
        flush=True,
    )

    rclpy.init()
    node = Node("omni_m2_stereo_bridge")
    sensor_qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )

    def _depth_cb(msg: Image) -> None:
        state.on_depth(
            raw_bytes=bytes(msg.data),
            width=int(msg.width),
            height=int(msg.height),
            encoding=str(msg.encoding),
            step=int(msg.step),
            is_bigendian=int(msg.is_bigendian),
        )

    def _jpeg_cb(msg: CompressedImage) -> None:
        state.on_jpeg(bytes(msg.data))

    node.create_subscription(Image, args.depth_topic, _depth_cb, sensor_qos)
    node.create_subscription(CompressedImage, args.jpeg_topic, _jpeg_cb, sensor_qos)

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


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="RDK X5 GS130W 3D 深度雷达与本地安全护栏 HTTP 桥接")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8090)
    parser.add_argument("--depth-topic", default="/StereoNetNode/stereonet_depth")
    parser.add_argument("--jpeg-topic", default="/image_jpeg")
    parser.add_argument("--depth-interval-ms", type=int, default=90)
    parser.add_argument("--stride", type=int, default=8)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    return run_ros2_bridge(args)


if __name__ == "__main__":
    raise SystemExit(main())
