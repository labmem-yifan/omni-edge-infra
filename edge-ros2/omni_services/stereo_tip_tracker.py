"""GS130W 双目尖端 3D 追踪 + 硬骨头 #1：零贴纸无标记运动互相关身体自发现（纯标准库）。

实板备注：
  - 本文件保持纯 Python 3.12 标准库，适合单元测试与低分辨率网格（32×18 < 1ms on A55）；
  - RDK X5 实机全分辨率 640×352 NV12/16UC1 向量化抠点位于 run_tentacle_sys1.py（numpy/cv2 1~2ms）。
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Callable, Sequence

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
    return (
        (u_px - intrinsics.cx) * depth_m / intrinsics.fx,
        (v_px - intrinsics.cy) * depth_m / intrinsics.fy,
        depth_m,
    )


def sample_median_depth(
    depth_map_m: Sequence[Sequence[float]],
    u_px: int,
    v_px: int,
    *,
    radius: int = 2,
    min_depth_m: float = 0.20,
    max_depth_m: float = 1.50,
) -> float | None:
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
    return samples[mid] if (len(samples) % 2 == 1) else 0.5 * (samples[mid - 1] + samples[mid])


def _largest_component_centroid(mask_pts: set[tuple[int, int]], min_pixels: int) -> tuple[float, float, int] | None:
    """选取最大 4-邻域连通域质心，防止背景噪点把尖端拉飞。"""
    visited: set[tuple[int, int]] = set()
    best_cluster: list[tuple[int, int]] = []
    for pt in mask_pts:
        if pt in visited:
            continue
        cluster: list[tuple[int, int]] = []
        q: deque[tuple[int, int]] = deque([pt])
        visited.add(pt)
        while q:
            x, y = q.popleft()
            cluster.append((x, y))
            for nx, ny in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if (nx, ny) in mask_pts and (nx, ny) not in visited:
                    visited.add((nx, ny))
                    q.append((nx, ny))
        if len(cluster) > len(best_cluster):
            best_cluster = cluster
    if len(best_cluster) < min_pixels:
        return None
    sx = sum(p[0] for p in best_cluster)
    sy = sum(p[1] for p in best_cluster)
    n = float(len(best_cluster))
    return (sx / n, sy / n, len(best_cluster))


def detect_color_blob_rgb(
    rgb_pixels: Sequence[Sequence[tuple[int, int, int]]],
    *,
    target_hue: str = "green",
    min_pixels: int = 3,
    min_saturation: float = 0.45,
    min_value: float = 0.35,
) -> tuple[float, float, float] | None:
    """默认追踪亮绿色（避开人手肤色与暖色木桌）最大连通域。"""
    h = len(rgb_pixels)
    if h == 0:
        return None
    w = len(rgb_pixels[0])
    hits: set[tuple[int, int]] = set()
    for y in range(h):
        row = rgb_pixels[y]
        for x in range(w):
            r_i, g_i, b_i = row[x]
            r, g, b = r_i / 255.0, g_i / 255.0, b_i / 255.0
            cmax = max(r, g, b)
            cmin = min(r, g, b)
            delta = cmax - cmin
            if cmax < min_value or delta <= 1e-6 or (delta / cmax) < min_saturation:
                continue
            if cmax == r:
                hue = 60.0 * (((g - b) / delta) % 6.0)
            elif cmax == g:
                hue = 60.0 * (((b - r) / delta) + 2.0)
            else:
                hue = 60.0 * (((r - g) / delta) + 4.0)

            if (target_hue == "green" and 80.0 <= hue <= 165.0) or (
                target_hue == "orange" and 5.0 <= hue <= 48.0
            ) or (target_hue == "yellow" and 45.0 <= hue <= 75.0):
                hits.add((x, y))

    res = _largest_component_centroid(hits, min_pixels)
    if res is None:
        return None
    u_px, v_px, count = res
    return (u_px, v_px, min(1.0, count / float(max(min_pixels * 4, 1))))


def detect_bright_blob_luma(
    luma_pixels: Sequence[Sequence[int]],
    *,
    threshold: int = 210,
    min_pixels: int = 3,
) -> tuple[float, float, float] | None:
    h = len(luma_pixels)
    if h == 0:
        return None
    w = len(luma_pixels[0])
    hits: set[tuple[int, int]] = set()
    for y in range(h):
        row = luma_pixels[y]
        for x in range(w):
            if row[x] >= threshold:
                hits.add((x, y))
    res = _largest_component_centroid(hits, min_pixels)
    if res is None:
        return None
    u_px, v_px, count = res
    return (u_px, v_px, min(1.0, count / float(max(min_pixels * 4, 1))))


class MotionCorrelatedBodyDiscoverer:
    """硬骨头 #1：零贴纸、无标记因果互相关身体自发现。

    在低分辨率灰度网格（如 32×18）上，逐像素统计“帧间绝对运动能量”与“电机激励幅值”的
    时间域皮尔逊相关系数 r。旁边路人挥手与本机电机相位不相关，会被自动滤除。
    """

    def __init__(self, grid_w: int = 32, grid_h: int = 18, min_corr: float = 0.65) -> None:
        self.grid_w = grid_w
        self.grid_h = grid_h
        self.min_corr = min_corr
        self._prev_grid: list[float] | None = None
        self._prev_exc: float | None = None
        self._motion_hist: list[list[float]] = []
        self._exc_hist: list[float] = []

    def reset(self) -> None:
        self._prev_grid = None
        self._prev_exc = None
        self._motion_hist.clear()
        self._exc_hist.clear()

    def observe(self, luma_grid: Sequence[Sequence[float]], motor_pos_scalar: float) -> None:
        """记录 (灰度网格, 当前电机位置/激励标量)；自动按相邻帧差 |ΔI| 与 |Δu| 计算互相关。"""
        if len(luma_grid) != self.grid_h or len(luma_grid[0]) != self.grid_w:
            raise ValueError(f"Expected grid {self.grid_w}x{self.grid_h}")
        flat = [float(luma_grid[y][x]) for y in range(self.grid_h) for x in range(self.grid_w)]
        cur_u = float(motor_pos_scalar)
        if self._prev_grid is not None and self._prev_exc is not None:
            diff = [abs(flat[i] - self._prev_grid[i]) for i in range(len(flat))]
            du = abs(cur_u - self._prev_exc)
            self._motion_hist.append(diff)
            self._exc_hist.append(du)
        self._prev_grid = flat
        self._prev_exc = cur_u

    def localize_tip(self) -> tuple[float, float, float] | None:
        """返回 (u_grid, v_grid, peak_corr)；样本不足或相关性低于阈值返回 None。"""
        n = len(self._exc_hist)
        if n < 6:
            return None
        e_mean = sum(self._exc_hist) / n
        e_dev = [e - e_mean for e in self._exc_hist]
        e_var = sum(d * d for d in e_dev)
        if e_var <= 1e-9:
            return None

        best_score = -1.0
        best_cell: tuple[int, int] | None = None
        best_corr = 0.0
        total_cells = self.grid_w * self.grid_h

        for idx in range(total_cells):
            col = [self._motion_hist[t][idx] for t in range(n)]
            m_mean = sum(col) / n
            if m_mean < 1.0:
                continue
            m_dev = [v - m_mean for v in col]
            m_var = sum(d * d for d in m_dev)
            if m_var <= 1e-9:
                continue
            cov = sum(m_dev[t] * e_dev[t] for t in range(n))
            corr = cov / math.sqrt(m_var * e_var)
            # 按 corr * sqrt(运动能量) 打分：优先选出“严格相位同步且摆幅最大”的触手末端
            if corr >= self.min_corr:
                score = corr * math.sqrt(m_mean)
                if score > best_score:
                    best_score = score
                    best_corr = corr
                    best_cell = (idx % self.grid_w, idx // self.grid_w)

        if best_cell is None:
            return None
        return (float(best_cell[0]), float(best_cell[1]), round(best_corr, 4))


class StereoTipTracker:
    """实现 TipTrackerProto：最大连通域色标追踪 + 中值深度 + 3D 跳变异常门限。"""

    def __init__(
        self,
        intrinsics: CameraIntrinsics = GS130W_DEFAULT_INTRINSICS,
        *,
        target_hue: str = "green",
        min_pixels: int = 3,
        depth_radius: int = 2,
        max_jump_m: float = 0.15,
        frame_provider: Callable[[], tuple[Sequence[Sequence[tuple[int, int, int]]], Sequence[Sequence[float]]] | None] | None = None,
    ) -> None:
        self.intrinsics = intrinsics
        self.target_hue = target_hue
        self.min_pixels = min_pixels
        self.depth_radius = depth_radius
        self.max_jump_m = max_jump_m
        self._frame_provider = frame_provider
        self._last_xyz: tuple[float, float, float] | None = None

    def detect(self, ts_ms: int) -> TipObservation | None:
        if self._frame_provider is None:
            return None
        pair = self._frame_provider()
        if pair is None:
            return None
        return self.track_rgb_depth(pair[0], pair[1], ts_ms)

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
        if self._last_xyz is not None and math.dist(xyz, self._last_xyz) > self.max_jump_m:
            return None
        self._last_xyz = xyz
        return TipObservation(ts_ms=ts_ms, u_px=u_px, v_px=v_px, xyz_m=xyz, confidence=conf)
