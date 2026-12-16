#!/usr/bin/env python3
"""纯标准库 3D 极坐标世界状态提取与多目标 3D α-β 跟踪器（Python 3.10 / 3.12）。

设计目标（彻底替代离散动作原语 approach/backup/halt）：
  1. 从 RDK X5 双目深度流 (/StereoNetNode/stereonet_depth) 在可通行高度带提取 36 扇区连续极坐标障碍轮廓；
  2. 将端侧 BPU 检测框 (YOLOv12n / DOSOD) 通过真实针孔内参反投影至本体系 3D 坐标 (x_fwd, y_lat, z_up)；
  3. 用常数速度 α-β 滤波器估计目标相对速度 (vx_m_s, vy_m_s)，直接喂给连续 MPPI 规划器与 2D 动态 ZCBF QP。
"""

from __future__ import annotations

from array import array
from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class CameraIntrinsics:
    """双目左目针孔内参（默认值对齐 RDK X5 GS130W 实机标定 K 矩阵）。"""

    width: int = 640
    height: int = 352
    fx: float = 248.912626
    fy: float = 161.061111
    cx: float = 328.415764
    cy: float = 176.424494

    def __post_init__(self) -> None:
        if self.width < 8 or self.height < 8:
            raise ValueError("Image dimensions must be >= 8x8")
        if not all(math.isfinite(v) and v > 0.0 for v in (self.fx, self.fy)):
            raise ValueError("Focal lengths fx/fy must be positive and finite")
        if not all(math.isfinite(v) for v in (self.cx, self.cy)):
            raise ValueError("Principal point cx/cy must be finite")


@dataclass(frozen=True)
class PolarScan:
    """连续 36 扇区极坐标障碍轮廓（角度正值=本体系左侧 +y，0=正前 +x）。"""

    width: int
    height: int
    encoding: str
    sector_angles_rad: tuple[float, ...]
    sector_ranges_m: tuple[float | None, ...]
    obstacle_points_2d: tuple[tuple[float, float], ...]
    min_dist_m: float | None
    forward_min_dist_m: float | None
    valid_pixel_ratio: float


@dataclass(frozen=True)
class Detection2D:
    """BPU 2D 目标检测框输入（像素坐标，允许带可选 track_id 提示）。"""

    label: str
    score: float
    x1: float
    y1: float
    x2: float
    y2: float
    detector_track_id: int | None = None


@dataclass
class TrackedObject3D:
    """本体系 3D 多目标跟踪状态（x 正前方, y 正左方, z 正上方）。"""

    track_id: int
    label: str
    x_m: float
    y_m: float
    z_m: float
    vx_m_s: float
    vy_m_s: float
    score: float
    last_seen_ms: int
    hits: int = 1


def _resolve_depth_format(encoding: str, width: int, step: int, raw_len: int, height: int) -> tuple[str, int, str, float, int]:
    """校验深度图像编码与缓冲区字节边界，返回 (enc, bpp, arr_code, scale, eff_step)。"""
    enc = encoding.strip()
    if enc in ("mono16", "16UC1"):
        bpp, arr_code, scale = 2, "H", 0.001
    elif enc == "32FC1":
        bpp, arr_code, scale = 4, "f", 1.0
    else:
        raise ValueError(f"Unsupported depth encoding: {encoding!r}")

    row_bytes = width * bpp
    eff_step = row_bytes if step <= 0 else step
    if eff_step < row_bytes:
        raise ValueError(f"Row step {eff_step} < required row bytes {row_bytes}")
    min_bytes = (height - 1) * eff_step + row_bytes
    if raw_len < min_bytes:
        raise ValueError(f"Depth buffer truncated: got {raw_len}B, need >= {min_bytes}B")
    return enc, bpp, arr_code, scale, eff_step


def _decode_row(
    buf: memoryview,
    row: int,
    eff_step: int,
    row_bytes: int,
    arr_code: str,
    need_swap: bool,
) -> array[float] | array[int]:
    offset = row * eff_step
    arr = array(arr_code)
    arr.frombytes(buf[offset : offset + row_bytes])
    if need_swap:
        arr.byteswap()
    return arr


def _percentile_valid(values: list[float], total_samples: int, quantile: float, min_ratio: float) -> float | None:
    if total_samples <= 0 or not values:
        return None
    if (len(values) / float(total_samples)) < min_ratio:
        return None
    values.sort()
    idx = min(len(values) - 1, max(0, int(quantile * (len(values) - 1))))
    return round(values[idx], 4)


def extract_polar_scan(
    raw_bytes: bytes | bytearray | memoryview,
    width: int,
    height: int,
    encoding: str = "mono16",
    step: int = 0,
    is_bigendian: int = 0,
    intrinsics: CameraIntrinsics | None = None,
    num_sectors: int = 36,
    stride: int = 8,
    min_valid_m: float = 0.15,
    max_valid_m: float = 8.0,
) -> PolarScan:
    """在可通行高度带提取连续极坐标 36 扇区安全距离并投影为本体系 2D 障碍点云。"""
    if width < 8 or height < 8:
        raise ValueError(f"Invalid depth image dimensions: {width}x{height}")
    if num_sectors < 6 or stride < 1:
        raise ValueError("num_sectors must be >= 6 and stride >= 1")
    if not (0.0 < min_valid_m < max_valid_m):
        raise ValueError("Require 0 < min_valid_m < max_valid_m")

    cam = intrinsics or CameraIntrinsics(width=width, height=height)
    buf = memoryview(raw_bytes)
    enc, bpp, arr_code, scale, eff_step = _resolve_depth_format(encoding, width, step, len(buf), height)
    row_bytes = width * bpp
    need_swap = (sys_byteorder_is_big() != bool(is_bigendian))

    # 只关注机器人本体及前方可行高度带，过滤天花板与近脚盲区噪声
    r_start = int(0.25 * height)
    r_end = max(r_start + 1, int(0.85 * height))

    theta_left = math.atan2(cam.cx, cam.fx)       # 正值（左侧）
    theta_right = math.atan2(-(width - 1 - cam.cx), cam.fx)  # 负值（右侧）
    span = max(1e-6, theta_left - theta_right)
    dtheta = span / float(num_sectors)

    sector_angles = tuple(round(theta_left - (i + 0.5) * dtheta, 4) for i in range(num_sectors))
    cols = list(range(0, width, stride))
    col_sectors: list[int] = []
    for c in cols:
        ang = math.atan2(-(c - cam.cx), cam.fx)
        idx = int((theta_left - ang) / dtheta)
        col_sectors.append(max(0, min(num_sectors - 1, idx)))

    buckets: list[list[float]] = [[] for _ in range(num_sectors)]
    counts: list[int] = [0] * num_sectors
    total_sampled = 0
    total_valid = 0

    for row in range(r_start, r_end, stride):
        row_arr = _decode_row(buf, row, eff_step, row_bytes, arr_code, need_swap)
        sampled = row_arr[::stride]
        for idx, raw_v in enumerate(sampled):
            sec = col_sectors[idx]
            counts[sec] += 1
            total_sampled += 1
            dist_m = float(raw_v) * scale
            if math.isfinite(dist_m) and min_valid_m <= dist_m <= max_valid_m:
                buckets[sec].append(dist_m)
                total_valid += 1

    ranges: list[float | None] = []
    obs_pts: list[tuple[float, float]] = []
    min_dist: float | None = None
    fwd_min: float | None = None
    fwd_half_rad = math.radians(25.0)

    for i in range(num_sectors):
        # Z 相机轴深度，经余弦校正换算为射线斜距用于极坐标轮廓展示与点云投影
        z_p10 = _percentile_valid(buckets[i], counts[i], quantile=0.10, min_ratio=0.05)
        if z_p10 is None:
            ranges.append(None)
            continue
        ang = sector_angles[i]
        # Camera Z = x_fwd; y_lat = Z * tan(ang)
        x_fwd = z_p10
        y_lat = round(z_p10 * math.tan(ang), 4)
        ray_dist = round(math.hypot(x_fwd, y_lat), 4)
        ranges.append(ray_dist)
        obs_pts.append((x_fwd, y_lat))
        if min_dist is None or ray_dist < min_dist:
            min_dist = ray_dist
        if abs(ang) <= fwd_half_rad and (fwd_min is None or ray_dist < fwd_min):
            fwd_min = ray_dist

    valid_ratio = round(total_valid / float(total_sampled), 4) if total_sampled > 0 else 0.0
    return PolarScan(
        width=width,
        height=height,
        encoding=enc,
        sector_angles_rad=sector_angles,
        sector_ranges_m=tuple(ranges),
        obstacle_points_2d=tuple(obs_pts),
        min_dist_m=min_dist,
        forward_min_dist_m=fwd_min,
        valid_pixel_ratio=valid_ratio,
    )


def sys_byteorder_is_big() -> bool:
    import sys

    return sys.byteorder == "big"


def backproject_detection_3d(
    det: Detection2D,
    raw_bytes: bytes | bytearray | memoryview,
    width: int,
    height: int,
    encoding: str = "mono16",
    step: int = 0,
    is_bigendian: int = 0,
    intrinsics: CameraIntrinsics | None = None,
    min_valid_m: float = 0.15,
    max_valid_m: float = 8.0,
) -> tuple[float, float, float] | None:
    """将 2D 检测框内芯深度样本反投影为本体系 3D 坐标 (x_fwd, y_lat, z_up)。"""
    coords = (det.score, det.x1, det.y1, det.x2, det.y2)
    if not all(math.isfinite(v) for v in coords) or det.score <= 0.0:
        return None
    if det.x2 <= det.x1 or det.y2 <= det.y1:
        return None
    if det.x2 <= 0.0 or det.y2 <= 0.0 or det.x1 >= float(width) or det.y1 >= float(height):
        return None

    cx1 = max(0, min(width - 1, int(det.x1)))
    cy1 = max(0, min(height - 1, int(det.y1)))
    cx2 = max(0, min(width, int(math.ceil(det.x2))))
    cy2 = max(0, min(height, int(math.ceil(det.y2))))
    bw = cx2 - cx1
    bh = cy2 - cy1
    if bw < 4 or bh < 4:
        return None

    # 取内芯 50% ROI 避免边界背景穿深污染目标测距
    ix1 = cx1 + bw // 4
    ix2 = max(ix1 + 1, cx2 - bw // 4)
    iy1 = cy1 + bh // 4
    iy2 = max(iy1 + 1, cy2 - bh // 4)

    cam = intrinsics or CameraIntrinsics(width=width, height=height)
    buf = memoryview(raw_bytes)
    _enc, bpp, arr_code, scale, eff_step = _resolve_depth_format(encoding, width, step, len(buf), height)
    row_bytes = width * bpp
    need_swap = sys_byteorder_is_big() != bool(is_bigendian)

    row_step = max(1, (iy2 - iy1) // 8)
    col_step = max(1, (ix2 - ix1) // 8)
    samples: list[float] = []
    for row in range(iy1, iy2, row_step):
        row_arr = _decode_row(buf, row, eff_step, row_bytes, arr_code, need_swap)
        for col in range(ix1, ix2, col_step):
            d_m = float(row_arr[col]) * scale
            if math.isfinite(d_m) and min_valid_m <= d_m <= max_valid_m:
                samples.append(d_m)

    if len(samples) < 4:
        return None
    samples.sort()
    z_cam = samples[int(0.20 * (len(samples) - 1))]

    u_center = 0.5 * (cx1 + cx2)
    v_center = 0.5 * (cy1 + cy2)
    x_fwd = round(z_cam, 4)
    y_lat = round(-((u_center - cam.cx) * z_cam) / cam.fx, 4)
    z_up = round(-((v_center - cam.cy) * z_cam) / cam.fy, 4)
    return x_fwd, y_lat, z_up


class ObjectTracker3D:
    """多目标本体系 3D α-β 恒速跟踪器（输出连续坐标与速度供 MPPI/ZCBF 使用）。"""

    def __init__(
        self,
        gate_dist_m: float = 0.70,
        alpha: float = 0.55,
        beta: float = 0.35,
        max_speed_m_s: float = 3.0,
        stale_ms: int = 1000,
    ) -> None:
        self._gate_dist_m = gate_dist_m
        self._alpha = alpha
        self._beta = beta
        self._max_speed_m_s = max_speed_m_s
        self._stale_ms = stale_ms
        self._next_id = 1
        self._tracks: dict[int, TrackedObject3D] = {}

    def update(
        self,
        detections_3d: Sequence[tuple[Detection2D, tuple[float, float, float]]],
        now_ms: int,
    ) -> list[TrackedObject3D]:
        """用本帧 3D 反投影观测更新现有航迹、剔除过期航迹并初始化新航迹。"""
        # 先按上一拍速度外推当前时刻做门限关联
        used_tracks: set[int] = set()
        for det, (mx, my, mz) in detections_3d:
            if not all(math.isfinite(v) for v in (mx, my, mz)):
                continue
            best_tid: int | None = None
            best_d = self._gate_dist_m
            for tid, tr in self._tracks.items():
                if tid in used_tracks or tr.label != det.label:
                    continue
                dt_s = max(0.0, (now_ms - tr.last_seen_ms) / 1000.0)
                px = tr.x_m + tr.vx_m_s * dt_s
                py = tr.y_m + tr.vy_m_s * dt_s
                d = math.hypot(mx - px, my - py)
                if d < best_d:
                    best_d = d
                    best_tid = tid

            if best_tid is None:
                tid = self._next_id
                self._next_id += 1
                self._tracks[tid] = TrackedObject3D(
                    track_id=tid,
                    label=det.label,
                    x_m=round(mx, 4),
                    y_m=round(my, 4),
                    z_m=round(mz, 4),
                    vx_m_s=0.0,
                    vy_m_s=0.0,
                    score=round(float(det.score), 3),
                    last_seen_ms=now_ms,
                    hits=1,
                )
                used_tracks.add(tid)
                continue

            tr = self._tracks[best_tid]
            dt_s = (now_ms - tr.last_seen_ms) / 1000.0
            if dt_s >= 0.02:
                pred_x = tr.x_m + tr.vx_m_s * dt_s
                pred_y = tr.y_m + tr.vy_m_s * dt_s
                rx = mx - pred_x
                ry = my - pred_y
                nx = pred_x + self._alpha * rx
                ny = pred_y + self._alpha * ry
                nvx = max(-self._max_speed_m_s, min(self._max_speed_m_s, tr.vx_m_s + (self._beta / dt_s) * rx))
                nvy = max(-self._max_speed_m_s, min(self._max_speed_m_s, tr.vy_m_s + (self._beta / dt_s) * ry))
            else:
                nx, ny = mx, my
                nvx, nvy = tr.vx_m_s, tr.vy_m_s

            tr.x_m = round(nx, 4)
            tr.y_m = round(ny, 4)
            tr.z_m = round(mz, 4)
            tr.vx_m_s = round(nvx, 4)
            tr.vy_m_s = round(nvy, 4)
            tr.score = round(float(det.score), 3)
            tr.last_seen_ms = now_ms
            tr.hits += 1
            used_tracks.add(best_tid)

        expired = [tid for tid, tr in self._tracks.items() if (now_ms - tr.last_seen_ms) > self._stale_ms]
        for tid in expired:
            del self._tracks[tid]

        return sorted(self._tracks.values(), key=lambda t: t.x_m)
