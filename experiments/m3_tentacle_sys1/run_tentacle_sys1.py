#!/usr/bin/env python3
"""RDK X5 触手 System 1 一键运行主入口（支持 --mock 离线自检与 --ros2 真机双目闭环）。

架构分工：
  - 本脚本作为 Core 2-5 非实时大脑宿主，通过固定 210B/54B 二进制 UDP 连向 Core 6 rt_gateway_daemon；
  - 真机 --ros2 模式懒加载 rclpy / numpy / cv2，对 GS130W 640x352 NV12+16UC1 执行 1~2ms 向量化追踪；
  - 对本地 127.0.0.1:8092 暴露薄 HTTP JSON 接口（/snapshot, /goal, /grasp, /release, /babble, /relax）供 System 2 调用。
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
import time
from typing import Any

ROOT = Path(__file__).resolve().parent.parent.parent
if str(ROOT / "edge-ros2") not in sys.path:
    sys.path.insert(0, str(ROOT / "edge-ros2"))

from omni_services import (  # noqa: E402
    BabbleConfig,
    BodyTelemetry,
    ContactPolicy,
    GS130W_DEFAULT_INTRINSICS,
    InMemoryGatewayClient,
    PosixSerialModbusBus,
    SelfBabblingBrain,
    Sen0705Config,
    Sen0705Processor,
    System1Snapshot,
    TactileFrame,
    TipObservation,
    UdpGatewayClient,
    backproject_pixel_to_3d,
)


class TentacleSys1Runtime:
    """线程安全的 System 1 运行时核（可同时被真机主循环与单元测试驱动）。"""

    def __init__(
        self,
        gateway: Any,
        tactile: Sen0705Processor | None = None,
        brain: SelfBabblingBrain | None = None,
    ) -> None:
        self._lock = threading.Lock()
        self.gateway = gateway
        self.tactile = tactile
        self.brain = brain if brain is not None else SelfBabblingBrain()
        self._zero_synced = False
        self._relaxed = False
        self._last_body: BodyTelemetry | None = None
        self._last_tip: TipObservation | None = None
        self._last_tactile: TactileFrame | None = None
        self._goal_xyz: tuple[float, float, float] | None = None
        self._last_ts_ms = 0

    def step_once(self, now_ms: int, tip: TipObservation | None) -> System1Snapshot:
        body = self.gateway.poll_telemetry()
        tac = self.tactile.poll_frame(now_ms) if self.tactile is not None else None
        with self._lock:
            if body is not None:
                self._last_body = body
                if not self._zero_synced and len(body.pos_vec) >= self.brain.cfg.dof_count:
                    zeros = tuple(body.pos_vec[: self.brain.cfg.dof_count])
                    lo = tuple(max(64, z - 250) for z in zeros)
                    hi = tuple(min(4031, z + 250) for z in zeros)
                    self.brain.sync_manifest(zeros, lo, hi)
                    self._zero_synced = True
            self._last_tip = tip
            if tac is not None:
                self._last_tactile = tac
            self._last_ts_ms = now_ms
            chunk = self.brain.step(now_ms, self._last_body, tip, self._last_tactile)
            if self._relaxed:
                # 软卸力锁存态：严禁主循环悄悄改回 ACTIVE(2)
                chunk = type(chunk)(
                    chunk_id=chunk.chunk_id,
                    issued_ms=chunk.issued_ms,
                    dt_ms=chunk.dt_ms,
                    dof_count=chunk.dof_count,
                    req_state=1,
                    steps=chunk.steps,
                )
            self.gateway.send_chunk(chunk)
            return self._build_snapshot_locked()

    def _build_snapshot_locked(self) -> System1Snapshot:
        return System1Snapshot(
            ts_ms=self._last_ts_ms,
            body=self._last_body,
            tip=self._last_tip,
            tactile=self._last_tactile,
            diagnostics=self.brain.diagnostics(),
            goal_xyz_m=self._goal_xyz,
        )

    def get_snapshot_dict(self) -> dict[str, Any]:
        with self._lock:
            return asdict(self._build_snapshot_locked())

    def handle_simulate(self, xyz: list[float] | tuple[float, float, float]) -> dict[str, Any]:
        if len(xyz) != 3:
            raise ValueError("simulate xyz must have length 3")
        target = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
        with self._lock:
            if self.brain.stage.value != "CLOSED_LOOP":
                return {
                    "feasible": False,
                    "min_z_m": target[2],
                    "max_radius_m": (target[0] ** 2 + target[1] ** 2) ** 0.5,
                    "predicted_tip_seq": [],
                    "reason": f"STAGE_NOT_READY({self.brain.stage.value})",
                }
            pos_m = self._last_tip.xyz_m if self._last_tip is not None else self.brain.mpc.neutral_pos_m
            cur_abs = (
                tuple(self._last_body.pos_vec[: self.brain.cfg.dof_count])
                if (self._last_body is not None and len(self._last_body.pos_vec) >= self.brain.cfg.dof_count)
                else self.brain.cfg.zero_pos
            )
            q_rel = tuple(float(cur_abs[i] - self.brain.cfg.zero_pos[i]) for i in range(3))
            verdict = self.brain.mpc.rollout_check(pos_m, (0.0, 0.0, 0.0), q_rel, (0.0, 0.0, 0.0), target)
            return {
                "feasible": verdict.feasible,
                "min_z_m": round(verdict.min_z_m, 4),
                "max_radius_m": round(verdict.max_radius_m, 4),
                "predicted_tip_seq": [list(p) for p in verdict.predicted_tip_seq],
                "reason": verdict.reason,
            }

    def handle_goal(self, xyz: list[float] | tuple[float, float, float], policy: str = "AVOID") -> dict[str, Any]:
        if len(xyz) != 3:
            raise ValueError("goal xyz must have length 3")
        goal = (float(xyz[0]), float(xyz[1]), float(xyz[2]))
        with self._lock:
            self._relaxed = False
            self._goal_xyz = goal
            self.brain.set_goal(goal)
            pol = ContactPolicy.WRAP_GRASP if policy.upper() == "WRAP_GRASP" else ContactPolicy.AVOID
            self.brain.set_contact_policy(pol)
            return {"ok": True, "goal_xyz_m": list(goal), "policy": pol.value}

    def handle_grasp(
        self,
        target_skin_force: int = 260,
        max_grasp_load_pm: int = 550,
        coil_axis: int = 0,
        coil_dir: int = 1,
    ) -> dict[str, Any]:
        with self._lock:
            self.brain.set_contact_policy(
                ContactPolicy.WRAP_GRASP,
                target_skin_force=target_skin_force,
                max_grasp_load_pm=max_grasp_load_pm,
                coil_axis=coil_axis,
                coil_dir=coil_dir,
            )
            return {"ok": True, "policy": "WRAP_GRASP", "grasp_state": self.brain.grasp_state.value}

    def handle_release(self) -> dict[str, Any]:
        with self._lock:
            self.brain.release_grasp()
            return {"ok": True, "policy": "AVOID", "grasp_state": self.brain.grasp_state.value}

    def handle_babble(self) -> dict[str, Any]:
        with self._lock:
            self._relaxed = False
            self.brain.reset_discovery()
            return {"ok": True, "stage": self.brain.stage.value}

    def handle_relax(self) -> dict[str, Any]:
        """纯软卸力锁存：固定输出 req_state=1 (IDLE_LOCKED)，严禁调用 send_clear_fault()。"""
        with self._lock:
            self._relaxed = True
            self.brain.release_grasp()
            return {"ok": True, "action": "RELAX_LATCHED", "req_state": 1}

    def handle_clear_fault(self) -> dict[str, Any]:
        """显式人工/管理恢复接口：仅在确认安全后手动发送 0x301 CLEAR_FAULT。"""
        with self._lock:
            if hasattr(self.gateway, "send_clear_fault"):
                self.gateway.send_clear_fault()
            return {"ok": True, "action": "CLEAR_FAULT_SENT"}


def make_http_handler(runtime: TentacleSys1Runtime) -> type[BaseHTTPRequestHandler]:
    class Handler(BaseHTTPRequestHandler):
        def _send_json(self, code: int, payload: dict[str, Any]) -> None:
            raw = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _read_json(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0:
                return {}
            return dict(json.loads(self.rfile.read(length).decode("utf-8")))

        def log_message(self, format: str, *args: object) -> None:
            del format, args

        def do_GET(self) -> None:
            if self.path == "/snapshot":
                self._send_json(HTTPStatus.OK, runtime.get_snapshot_dict())
            elif self.path == "/health":
                self._send_json(HTTPStatus.OK, {"ok": True})
            else:
                self._send_json(HTTPStatus.NOT_FOUND, {"error": "not_found"})

        def do_POST(self) -> None:
            try:
                body = self._read_json()
                if self.path == "/simulate":
                    self._send_json(HTTPStatus.OK, runtime.handle_simulate(body["xyz_m"]))
                elif self.path == "/goal":
                    self._send_json(HTTPStatus.OK, runtime.handle_goal(body["xyz_m"], str(body.get("policy", "AVOID"))))
                elif self.path == "/grasp":
                    self._send_json(
                        HTTPStatus.OK,
                        runtime.handle_grasp(
                            target_skin_force=int(body.get("target_skin_force", 260)),
                            max_grasp_load_pm=int(body.get("max_grasp_load_pm", 550)),
                            coil_axis=int(body.get("coil_axis", 0)),
                            coil_dir=int(body.get("coil_dir", 1)),
                        ),
                    )
                elif self.path == "/release":
                    self._send_json(HTTPStatus.OK, runtime.handle_release())
                elif self.path == "/babble":
                    self._send_json(HTTPStatus.OK, runtime.handle_babble())
                elif self.path == "/relax":
                    self._send_json(HTTPStatus.OK, runtime.handle_relax())
                elif self.path == "/clear_fault":
                    self._send_json(HTTPStatus.OK, runtime.handle_clear_fault())
                else:
                    self._send_json(HTTPStatus.NOT_FOUND, {"error": "not_found"})
            except Exception as exc:
                self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "error": str(exc)})

    return Handler


def _build_ros2_tip_provider(target_hue: str = "green") -> tuple[Any, Any]:
    """懒加载 RDK X5 上的 rclpy / numpy / cv2（1~2ms 向量化 HSV+16UC1 深度追踪）。"""
    import cv2  # type: ignore[import-not-found]
    import numpy as np  # type: ignore[import-not-found]
    import rclpy  # type: ignore[import-not-found]
    from rclpy.node import Node  # type: ignore[import-not-found]
    from rclpy.qos import QoSProfile, ReliabilityPolicy  # type: ignore[import-not-found]
    from sensor_msgs.msg import CompressedImage, Image  # type: ignore[import-not-found]

    hue_ranges = {
        "green": ((38, 100, 80), (88, 255, 255)),
        "orange": ((8, 120, 90), (24, 255, 255)),
        "yellow": ((22, 120, 90), (38, 255, 255)),
    }
    lo_hsv, hi_hsv = hue_ranges.get(target_hue, hue_ranges["green"])
    state: dict[str, Any] = {"bgr": None, "depth_mm": None}

    class VisionSub(Node):
        def __init__(self) -> None:
            super().__init__("omni_tentacle_vision")
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(CompressedImage, "/image_jpeg", self._on_jpeg, qos)
            self.create_subscription(Image, "/StereoNetNode/stereonet_depth", self._on_depth, qos)

        def _on_jpeg(self, msg: Any) -> None:
            arr = np.frombuffer(bytes(msg.data), dtype=np.uint8)
            img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if img is not None:
                state["bgr"] = img

        def _on_depth(self, msg: Any) -> None:
            if msg.encoding in ("16UC1", "mono16"):
                state["depth_mm"] = np.frombuffer(bytes(msg.data), dtype=np.uint16).reshape((msg.height, msg.width))

    rclpy.init()
    node = VisionSub()

    def detect_fast(ts_ms: int) -> TipObservation | None:
        rclpy.spin_once(node, timeout_sec=0.0)
        bgr = state["bgr"]
        depth = state["depth_mm"]
        if bgr is None or depth is None:
            return None
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array(lo_hsv), np.array(hi_hsv))
        num_labels, _labels, stats, centroids = cv2.connectedComponentsWithStats(mask, connectivity=4)
        if num_labels <= 1:
            return None
        best_idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        area = int(stats[best_idx, cv2.CC_STAT_AREA])
        if area < 25:
            return None
        u_px, v_px = float(centroids[best_idx][0]), float(centroids[best_idx][1])
        h, w = depth.shape
        x0, x1 = max(0, int(round(u_px)) - 2), min(w, int(round(u_px)) + 3)
        y0, y1 = max(0, int(round(v_px)) - 2), min(h, int(round(v_px)) + 3)
        patch = depth[y0:y1, x0:x1].astype(np.float32) / 1000.0
        valid = patch[(patch >= GS130W_DEFAULT_INTRINSICS.min_depth_m) & (patch <= GS130W_DEFAULT_INTRINSICS.max_depth_m)]
        if valid.size == 0:
            return None
        depth_m = float(np.median(valid))
        xyz = backproject_pixel_to_3d(u_px, v_px, depth_m, GS130W_DEFAULT_INTRINSICS)
        if xyz is None:
            return None
        return TipObservation(ts_ms=ts_ms, u_px=u_px, v_px=v_px, xyz_m=xyz, confidence=min(1.0, area / 200.0))

    return node, detect_fast


def main() -> int:
    parser = argparse.ArgumentParser(description="RDK X5 触手 System 1 运行主入口")
    parser.add_argument("--mock", action="store_true", help="离线纯标准库自检模式")
    parser.add_argument("--ros2", action="store_true", help="连接 RDK X5 真实 ROS 2 双目与 UDP C++ 网关")
    parser.add_argument("--http-port", type=int, default=8092)
    parser.add_argument("--tactile-port", default="", help="SEN0705 CH340 串口（如 /dev/ttyUSB0）")
    parser.add_argument("--tactile-fc", type=int, default=0x04)
    parser.add_argument("--tactile-reg", type=int, default=0x0000)
    parser.add_argument("--target-hue", default="green", choices=("green", "orange", "yellow"))
    args = parser.parse_args()

    tactile = None
    if args.tactile_port:
        bus = PosixSerialModbusBus(args.tactile_port)
        tactile = Sen0705Processor(bus, Sen0705Config(func_code=args.tactile_fc, start_reg=args.tactile_reg))

    if args.mock or not args.ros2:
        gw = InMemoryGatewayClient()
        runtime = TentacleSys1Runtime(gw, tactile=tactile, brain=SelfBabblingBrain(BabbleConfig()))
        snap = runtime.step_once(0, TipObservation(0, 320.0, 176.0, (0.0, 0.0, 0.48), 1.0))
        print(json.dumps(asdict(snap), ensure_ascii=False))
        return 0

    gw_live = UdpGatewayClient()
    runtime = TentacleSys1Runtime(gw_live, tactile=tactile)
    server = ThreadingHTTPServer(("127.0.0.1", args.http_port), make_http_handler(runtime))
    srv_thread = threading.Thread(target=server.serve_forever, daemon=True)
    srv_thread.start()
    _node, detect_fast = _build_ros2_tip_provider(args.target_hue)
    try:
        while True:
            t0 = time.monotonic()
            now_ms = int(t0 * 1000.0)
            runtime.step_once(now_ms, detect_fast(now_ms))
            elapsed = time.monotonic() - t0
            if elapsed < 0.1:
                time.sleep(0.1 - elapsed)
    except KeyboardInterrupt:
        return 0
    finally:
        server.shutdown()
        gw_live.close()


if __name__ == "__main__":
    raise SystemExit(main())
