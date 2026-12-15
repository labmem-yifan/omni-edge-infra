#!/usr/bin/env python3
"""纯标准库 3x3 立体深度栅格解析器与端侧安全仲裁桥接（兼容 Python 3.10 / 3.12）。

设计目标：
  1. 将 RDK X5 GS130W 双目节点发布的 `/StereoNetNode/stereonet_depth`（mono16 / 16UC1 / 32FC1）
     无依赖降采样压缩为 3x3 空间障碍距离矩阵（单位：米），用单扇区 10% 分位数（p10）抑制偶发孤立噪点；
  2. 直接复用冻结核心 `edge-ros2/omni_gateway/safety_shield.py`（LocalSafetyShield）与
     `model-lab/tools/cbf_safety_filter.py`（2D ZCBF），对云端 Gemini 4 下发的高层原语执行本地零延迟裁决；
  3. 盲区（全 0/NaN）或感知超时 Fail-Closed：当全帧无有效深度像素时停止刷新盾牌时间戳，
     让 LocalSafetyShield 在 500ms 后自动触发 PERCEPTION_STALE 全轴锁零。
"""

from __future__ import annotations

from array import array
from dataclasses import dataclass
import math
from pathlib import Path
import sys
import threading
from typing import Any

_REPO_ROOT = Path(__file__).resolve().parent.parent.parent
_EDGE_ROS2_DIR = _REPO_ROOT / "edge-ros2"
_MODEL_TOOLS_DIR = _REPO_ROOT / "model-lab" / "tools"
for _p in (_EDGE_ROS2_DIR, _MODEL_TOOLS_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from cbf_safety_filter import CBFConfig, CBFSafetyFilter, DynamicObstacle  # noqa: E402
from omni_gateway.safety_shield import LocalSafetyShield, ShieldConfig  # noqa: E402

SECTOR_NAMES: tuple[str, ...] = (
    "top_left",
    "top_center",
    "top_right",
    "mid_left",
    "mid_center",
    "mid_right",
    "bot_left",
    "bot_center",
    "bot_right",
)

FORWARD_SECTORS: tuple[str, ...] = ("mid_left", "mid_center", "mid_right", "bot_center")

# 云端允许输出的结构化动作原语及默认名义速度 (vx_m_s, wz_rad_s)
ACTION_PRIMITIVES: dict[str, tuple[float, float]] = {
    "approach": (0.45, 0.0),
    "orbit_left": (0.25, 0.70),
    "orbit_right": (0.25, -0.70),
    "backup": (-0.25, 0.0),
    "scan_left": (0.0, 0.65),
    "scan_right": (0.0, -0.65),
    "halt": (0.0, 0.0),
}


@dataclass(frozen=True)
class DepthGridSnapshot:
    """3x3 空间立体深度矩阵快照（所有距离单位为米，无效扇区为 None）。"""

    width: int
    height: int
    encoding: str
    grid_3x3: dict[str, float | None]
    min_dist_m: float | None
    forward_min_dist_m: float | None
    closest_sector: str | None
    valid_pixel_ratio: float


def _sector_p10(values: list[float], total_samples: int) -> float | None:
    """计算扇区有效像素 10% 分位数；有效像素占比低于 5% 视作盲区/不可信返回 None。"""
    if total_samples <= 0 or not values:
        return None
    if (len(values) / float(total_samples)) < 0.05:
        return None
    values.sort()
    idx = min(len(values) - 1, int(0.10 * (len(values) - 1)))
    return round(values[idx], 3)


def parse_depth_grid(
    raw_bytes: bytes | bytearray | memoryview,
    width: int,
    height: int,
    encoding: str = "mono16",
    step: int = 0,
    is_bigendian: int = 0,
    stride: int = 8,
    min_valid_m: float = 0.15,
    max_valid_m: float = 8.0,
) -> DepthGridSnapshot:
    """从 ROS 2 Image 原始字节解析 3x3 立体深度栅格（支持 mono16 / 16UC1 / 32FC1）。"""
    if width < 3 or height < 3:
        raise ValueError(f"Invalid depth image dimensions: {width}x{height}")
    if stride < 1:
        raise ValueError(f"stride must be >= 1, got {stride}")
    if not (0.0 < min_valid_m < max_valid_m):
        raise ValueError("Require 0 < min_valid_m < max_valid_m")

    enc = encoding.strip()
    if enc in ("mono16", "16UC1"):
        bpp = 2
        arr_code = "H"
        scale = 0.001
    elif enc == "32FC1":
        bpp = 4
        arr_code = "f"
        scale = 1.0
    else:
        raise ValueError(f"Unsupported depth encoding: {encoding!r}")

    row_bytes = width * bpp
    eff_step = row_bytes if step <= 0 else step
    if eff_step < row_bytes:
        raise ValueError(f"Row step {eff_step} < required row bytes {row_bytes}")

    expected_min_bytes = (height - 1) * eff_step + row_bytes
    buf = memoryview(raw_bytes)
    if len(buf) < expected_min_bytes:
        raise ValueError(
            f"Depth buffer truncated: got {len(buf)} bytes, need >= {expected_min_bytes}"
        )

    need_swap = (sys.byteorder == "big") != bool(is_bigendian)
    r_split1 = height // 3
    r_split2 = (2 * height) // 3
    c_split1 = width // 3
    c_split2 = (2 * width) // 3

    sampled_cols = list(range(0, width, stride))
    col_buckets = [0 if c < c_split1 else (1 if c < c_split2 else 2) for c in sampled_cols]

    buckets: list[list[float]] = [[] for _ in range(9)]
    counts: list[int] = [0] * 9
    total_valid = 0
    total_sampled = 0

    for row in range(0, height, stride):
        rb = 0 if row < r_split1 else (1 if row < r_split2 else 2)
        row_offset = row * eff_step
        row_arr = array(arr_code)
        row_arr.frombytes(buf[row_offset : row_offset + row_bytes])
        if need_swap:
            row_arr.byteswap()
        sampled_vals = row_arr[::stride]

        row_base_idx = rb * 3
        for idx, raw_val in enumerate(sampled_vals):
            sec_idx = row_base_idx + col_buckets[idx]
            counts[sec_idx] += 1
            total_sampled += 1
            dist_m = float(raw_val) * scale
            if math.isfinite(dist_m) and min_valid_m <= dist_m <= max_valid_m:
                buckets[sec_idx].append(dist_m)
                total_valid += 1

    grid: dict[str, float | None] = {}
    min_dist: float | None = None
    closest_sector: str | None = None
    for idx, name in enumerate(SECTOR_NAMES):
        p10 = _sector_p10(buckets[idx], counts[idx])
        grid[name] = p10
        if p10 is not None and (min_dist is None or p10 < min_dist):
            min_dist = p10
            closest_sector = name

    forward_vals = [grid[s] for s in FORWARD_SECTORS if grid[s] is not None]
    forward_min = min(forward_vals) if forward_vals else None
    valid_ratio = round(total_valid / float(total_sampled), 4) if total_sampled > 0 else 0.0

    return DepthGridSnapshot(
        width=width,
        height=height,
        encoding=enc,
        grid_3x3=grid,
        min_dist_m=min_dist,
        forward_min_dist_m=forward_min,
        closest_sector=closest_sector,
        valid_pixel_ratio=valid_ratio,
    )


def grid_to_dynamic_obstacles(
    grid: DepthGridSnapshot,
    closing_speed_m_s: float = 0.0,
    max_range_m: float = 2.5,
) -> list[DynamicObstacle]:
    """将中层左/中/右扇区深度投影为本体系 2D DynamicObstacle，供 ZCBF 评估侧向绕行。"""
    v_close = float(closing_speed_m_s) if math.isfinite(closing_speed_m_s) else 0.0
    v_close = max(-1.5, min(2.0, v_close))
    obs_radius_m = 0.15
    sector_angles = (
        ("mid_left", math.radians(30.0)),
        ("mid_center", 0.0),
        ("mid_right", math.radians(-30.0)),
    )

    obstacles: list[DynamicObstacle] = []
    for name, theta in sector_angles:
        surf_dist = grid.grid_3x3.get(name)
        if surf_dist is None or surf_dist > max_range_m:
            continue
        r_center = surf_dist + obs_radius_m
        cos_t = math.cos(theta)
        sin_t = math.sin(theta)
        obstacles.append(
            DynamicObstacle(
                x_m=r_center * cos_t,
                y_m=r_center * sin_t,
                vx_m_s=-v_close * cos_t,
                vy_m_s=-v_close * sin_t,
                radius_m=obs_radius_m,
            )
        )
    return obstacles


class EdgeSafetyArbiter:
    """线程安全的端云动作仲裁器：结合 1D LocalSafetyShield 硬护栏与 2D ZCBF 避障投影。"""

    def __init__(
        self,
        shield_config: ShieldConfig | None = None,
        cbf_config: CBFConfig | None = None,
    ) -> None:
        self._shield = LocalSafetyShield(shield_config)
        self._cbf = CBFSafetyFilter(cbf_config)
        self._lock = threading.Lock()
        self._latest_grid: DepthGridSnapshot | None = None
        self._updated_at_ms: int = -1
        self._closing_speed_m_s: float = 0.0

    @property
    def shield_config(self) -> ShieldConfig:
        return self._shield.config

    def update_depth(
        self,
        grid: DepthGridSnapshot,
        now_ms: int,
        closing_speed_m_s: float = 0.0,
    ) -> bool:
        """注入最新 3x3 深度快照；全帧盲区时不刷新护栏时间戳，令超时 Fail-Closed 生效。"""
        if isinstance(now_ms, bool) or now_ms < 0:
            return False
        v_close = float(closing_speed_m_s) if math.isfinite(closing_speed_m_s) else 0.0
        with self._lock:
            self._latest_grid = grid
            self._updated_at_ms = now_ms
            self._closing_speed_m_s = v_close
        if grid.min_dist_m is not None:
            return self._shield.update_observation(grid.min_dist_m, now_ms, confidence=1.0)
        return False

    def latest_state(self) -> tuple[DepthGridSnapshot | None, int, float]:
        with self._lock:
            return self._latest_grid, self._updated_at_ms, self._closing_speed_m_s

    def evaluate_action(
        self,
        primitive: str,
        target_vx_m_s: float | None,
        target_wz_rad_s: float | None,
        now_ms: int,
    ) -> dict[str, Any]:
        """校验并裁剪来自云端世界大脑的动作原语，返回可观测的护栏裁决与 ZCBF 建议。"""
        grid, updated_at_ms, closing_speed = self.latest_state()

        invalid = (
            not isinstance(primitive, str)
            or primitive not in ACTION_PRIMITIVES
            or isinstance(now_ms, bool)
            or now_ms < 0
            or isinstance(target_vx_m_s, bool)
            or isinstance(target_wz_rad_s, bool)
        )
        default_vx, default_wz = ACTION_PRIMITIVES.get(primitive, (0.0, 0.0))
        vx_req = default_vx if target_vx_m_s is None else target_vx_m_s
        wz_req = default_wz if target_wz_rad_s is None else target_wz_rad_s
        if not invalid:
            if not (math.isfinite(vx_req) and math.isfinite(wz_req)):
                invalid = True

        if invalid:
            # 同步驱动底层护栏检查，避免非法输入绕过日志与Fail-Closed记录
            self._shield.filter_command(0.0, 0.0, max(0, now_ms) if not isinstance(now_ms, bool) else 0)
            return {
                "verdict": "VETOED",
                "primitive": str(primitive),
                "nominal_vx_mm_s": 0,
                "nominal_wz_mrad_s": 0,
                "vx_safe_mm_s": 0,
                "wz_safe_mrad_s": 0,
                "clamped": True,
                "shield_reasons": ["INVALID_PRIMITIVE"],
                "cbf": {
                    "vx_m_s": 0.0,
                    "wz_rad_s": 0.0,
                    "intervened": True,
                    "feasible": False,
                    "min_h": -1.0,
                    "reason": "INVALID_PRIMITIVE",
                },
                "min_dist_m": grid.min_dist_m if grid else None,
                "closest_sector": grid.closest_sector if grid else None,
            }

        nom_vx_mm_s = int(round(float(vx_req) * 1000.0))
        nom_wz_mrad_s = int(round(float(wz_req) * 1000.0))
        decision = self._shield.filter_command(nom_vx_mm_s, nom_wz_mrad_s, now_ms)

        is_fresh = (
            grid is not None
            and grid.min_dist_m is not None
            and updated_at_ms >= 0
            and now_ms >= updated_at_ms
            and (now_ms - updated_at_ms) <= self._shield.config.obs_timeout_ms
        )
        if is_fresh and grid is not None:
            obstacles = grid_to_dynamic_obstacles(grid, closing_speed_m_s=closing_speed)
            cbf_dec = self._cbf.filter_command(
                0.0, 0.0, 0.0, float(vx_req), float(wz_req), obstacles
            )
            cbf_dict = {
                "vx_m_s": cbf_dec.vx_m_s,
                "wz_rad_s": cbf_dec.wz_rad_s,
                "intervened": cbf_dec.intervened,
                "feasible": cbf_dec.feasible,
                "min_h": cbf_dec.min_h,
                "reason": cbf_dec.reason,
            }
        else:
            cbf_dict = {
                "vx_m_s": 0.0,
                "wz_rad_s": 0.0,
                "intervened": True,
                "feasible": False,
                "min_h": -1.0,
                "reason": "FAIL_CLOSED_PERCEPTION_STALE",
            }

        reasons = list(decision.reasons)
        if "PERCEPTION_STALE" in reasons or "INVALID_INPUT" in reasons:
            verdict = "VETOED"
        elif "OBSTACLE_STOP_FORWARD" in reasons and decision.vx_safe_mm_s == 0 and nom_vx_mm_s > 0:
            verdict = "VETOED"
        elif decision.clamped:
            verdict = "CLIPPED"
        else:
            verdict = "APPROVED"

        return {
            "verdict": verdict,
            "primitive": primitive,
            "nominal_vx_mm_s": nom_vx_mm_s,
            "nominal_wz_mrad_s": nom_wz_mrad_s,
            "vx_safe_mm_s": decision.vx_safe_mm_s,
            "wz_safe_mrad_s": decision.wz_safe_mrad_s,
            "clamped": decision.clamped,
            "shield_reasons": reasons,
            "cbf": cbf_dict,
            "min_dist_m": grid.min_dist_m if grid else None,
            "closest_sector": grid.closest_sector if grid else None,
        }
