"""GS130W 双目彩色/亮度高对比尖端 3D 追踪服务（纯 Python 3.12 标准库）。

使用已在 RDK X5 上通过 EEPROM 实测得到的真实内参（docs/modules/rdkx5-gs130w-stereonet-bringup-sop.md）：
  fx=248.91, fy=161.06, baseline=0.079985m (640x352 NV12 输入)
并强制实施双目近场盲区护栏（默认 <0.20m 或 >1.50m 直接丢弃，杜绝视差爆炸污染控制）。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from .contracts import TipObservation


@dataclass(frozen=True)
class CameraIntrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    baseline_m: float
    width: int = 640
    height: int = 352
    min_depth_m: float = 0.20
    max_depth_m: float = 1.50


GS130W_DEFAULT_INTRINSICS = CameraIntrinsics(
    fx=248.91,
    fy=161.06,
    cx=320.0,
    cy=176.0,
    baseline_m=0.079985,
)


def backproject_pixel_to_3d(
    u_px: float,
    v_px: float,
    depth_m: float,
    intrinsics: CameraIntrinsics = GS130W_DEFAULT_INTRINSICS,
) -> tuple[float, float, float] | None:
    if not (math.isfinite(u_px) and math.isfinite(v_px) and math.isfinite(depth_m)):
        return None
    if depth_m < intrinsics.min_depth_m or depth_m > intrinsics.max_depth_m:
        return None
    x_m = (u_px - intrinsics.cx) * depth_m / intrinsics.fx
    y_m = (v_px - intrinsics.cy) * depth_m / intrinsics.fy
    return (x_m, y_m, depth_m)


def sample_median_depth(
    depth_map_m: Sequence[Sequence[float]],
    u_px: int,
    v_px: int,
    *,
    radius: int = 2,
    min_depth_m: float = 0.20,
    max_depth_m: float = 1.50,
) -> float | None:
    """在尖端像素周围取中值深度，剔除单像素视差空洞与近场盲区噪声。"""
    h = len(depth_map_m)
    if h == 0:
        return None
    w = len(depth_map_m[0])
    samples: list[float] = []
    for y in range(max(0, v_px - radius), min(h, v_px + radius + 1)):
        row = depth_map_m[y]
        for x in range(max(0, u_px - radius), min(w, u_px + radius + 1)):
            d = float(row[x])
            if math.isfinite(d) and min_depth_m <= d <= max_depth_m:
                samples.append(d)
    if not samples:
        return None
    samples.sort()
    mid = len(samples) // 2
    if len(samples) % 2 == 1:
        return samples[mid]
    return 0.5 * (samples[mid - 1] + samples[mid])


def detect_color_blob_rgb(
    rgb_pixels: Sequence[Sequence[tuple[int, int, int]]],
    *,
    target_hue: str = "orange",
    min_pixels: int = 3,
    min_saturation: float = 0.45,
    min_value: float = 0.35,
) -> tuple[float, float, float] | None:
    """检测黑触手尖帽上的高饱和亮色胶带标记（返回 (u_px, v_px, confidence)）。"""
    h = len(rgb_pixels)
    if h == 0:
        return None
    w = len(rgb_pixels[0])
    sum_x = 0.0
    sum_y = 0.0
    hits = 0

    for y in range(h):
        row = rgb_pixels[y]
        for x in range(w):
            r_i, g_i, b_i = row[x]
            r, g, b = r_i / 255.0, g_i / 255.0, b_i / 255.0
            cmax = max(r, g, b)
            cmin = min(r, g, b)
            delta = cmax - cmin
            if cmax < min_value or delta <= 1e-6:
                continue
            sat = delta / cmax
            if sat < min_saturation:
                continue
            if cmax == r:
                hue = 60.0 * (((g - b) / delta) % 6.0)
            elif cmax == g:
                hue = 60.0 * (((b - r) / delta) + 2.0)
            else:
                hue = 60.0 * (((r - g) / delta) + 4.0)

            matched = False
            if target_hue == "orange":
                matched = 5.0 <= hue <= 48.0
            elif target_hue == "green":
                matched = 80.0 <= hue <= 165.0
            elif target_hue == "yellow":
                matched = 45.0 <= hue <= 75.0
            else:
                matched = True

            if matched:
                sum_x += x
                sum_y += y
                hits += 1

    if hits < min_pixels:
        return None
    conf = min(1.0, hits / float(max(min_pixels * 4, 1)))
    return (sum_x / hits, sum_y / hits, conf)


def detect_bright_blob_luma(
    luma_pixels: Sequence[Sequence[int]],
    *,
    threshold: int = 210,
    min_pixels: int = 3,
) -> tuple[float, float, float] | None:
    """高对比亮度兜底检测器（用于强背光或纯灰度测试图）。"""
    h = len(luma_pixels)
    if h == 0:
        return None
    w = len(luma_pixels[0])
    sum_x = 0.0
    sum_y = 0.0
    hits = 0
    for y in range(h):
        row = luma_pixels[y]
        for x in range(w):
            if row[x] >= threshold:
                sum_x += x
                sum_y += y
                hits += 1
    if hits < min_pixels:
        return None
    conf = min(1.0, hits / float(max(min_pixels * 4, 1)))
    return (sum_x / hits, sum_y / hits, conf)


class StereoTipTracker:
    """组合 2D 色标/亮度检测 + 中值深度采样 + 内参反投影，零第三方依赖。"""

    def __init__(
        self,
        intrinsics: CameraIntrinsics = GS130W_DEFAULT_INTRINSICS,
        *,
        target_hue: str = "orange",
        min_pixels: int = 3,
        depth_radius: int = 2,
    ) -> None:
        self.intrinsics = intrinsics
        self.target_hue = target_hue
        self.min_pixels = min_pixels
        self.depth_radius = depth_radius

    def track_rgb_depth(
        self,
        rgb_pixels: Sequence[Sequence[tuple[int, int, int]]],
        depth_map_m: Sequence[Sequence[float]],
        ts_ms: int,
    ) -> TipObservation | None:
        blob = detect_color_blob_rgb(rgb_pixels, target_hue=self.target_hue, min_pixels=self.min_pixels)
        if blob is None:
            return None
        u_px, v_px, conf = blob
        depth_m = sample_median_depth(
            depth_map_m,
            int(round(u_px)),
            int(round(v_px)),
            radius=self.depth_radius,
            min_depth_m=self.intrinsics.min_depth_m,
            max_depth_m=self.intrinsics.max_depth_m,
        )
        if depth_m is None:
            return None
        xyz = backproject_pixel_to_3d(u_px, v_px, depth_m, self.intrinsics)
        if xyz is None:
            return None
        return TipObservation(ts_ms=ts_ms, u_px=u_px, v_px=v_px, xyz_m=xyz, confidence=conf)
