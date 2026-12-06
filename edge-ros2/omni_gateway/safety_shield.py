"""本地安全护栏（Domain B / RT-Gateway）。

位于仲裁器之后、CAN-FD 发送之前，作为“副驾电子刹车”对任何来源的期望速度做硬性过滤：
  1. 拒收 NaN/Inf/非数值输入并做整车物理动力学上下限裁剪；
  2. 感知数据陈旧超时（如 AI-Perception OOM 断流 > 500ms）一律锁零速度 (0, 0)；
  3. 近距障碍物（< 0.35m）仅禁止前进（vx > 0 -> 0），保留原地转向与后退脱困；
  4. 缓冲带（0.35m ~ 1.0m）线性压缩正向速度上限，防止高速临障急刹俯仰。
"""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass


@dataclass(frozen=True)
class ShieldConfig:
    """安全护栏物理约束与超时阈值配置。"""

    stop_dist_m: float = 0.35
    slow_dist_m: float = 1.0
    obs_timeout_ms: int = 500
    max_vx_mm_s: int = 800
    min_vx_mm_s: int = -400
    max_wz_mrad_s: int = 1500

    def __post_init__(self) -> None:
        if not (0.0 < self.stop_dist_m < self.slow_dist_m):
            raise ValueError("Require 0 < stop_dist_m < slow_dist_m")
        if self.obs_timeout_ms <= 0:
            raise ValueError("Require obs_timeout_ms > 0")
        if self.max_vx_mm_s <= 0 or self.min_vx_mm_s > 0 or self.max_wz_mrad_s <= 0:
            raise ValueError("Invalid kinematic speed bounds")


@dataclass(frozen=True)
class ObstacleObservation:
    """来自 AI-Perception 的最近障碍物距离观测快照。"""

    min_dist_m: float
    updated_at_ms: int
    confidence: float = 1.0


@dataclass(frozen=True)
class ShieldDecision:
    """护栏过滤输出的最终安全速度及裁剪原因。"""

    vx_safe_mm_s: int
    wz_safe_mrad_s: int
    clamped: bool
    reasons: tuple[str, ...]


class LocalSafetyShield:
    """线程安全的 100Hz 本地避障与动力学护栏（锁内仅做快照赋值/读取）。"""

    def __init__(self, config: ShieldConfig | None = None) -> None:
        self._cfg = config if config is not None else ShieldConfig()
        self._lock = threading.Lock()
        self._obs: ObstacleObservation | None = None

    @property
    def config(self) -> ShieldConfig:
        return self._cfg

    def update_observation(
        self,
        min_dist_m: float,
        now_ms: int,
        confidence: float = 1.0,
    ) -> bool:
        """注入最新障碍物最小距离观测；非法 NaN/负值直接拒收以防污染安全快照。"""
        if isinstance(min_dist_m, bool) or isinstance(now_ms, bool) or isinstance(confidence, bool):
            return False
        if now_ms < 0:
            return False
        if not (math.isfinite(min_dist_m) and math.isfinite(confidence)):
            return False
        if min_dist_m < 0.0 or not (0.0 <= confidence <= 1.0):
            return False

        snap = ObstacleObservation(
            min_dist_m=float(min_dist_m),
            updated_at_ms=now_ms,
            confidence=float(confidence),
        )
        with self._lock:
            self._obs = snap
        return True

    def filter_command(
        self,
        vx_mm_s: float,
        wz_mrad_s: float,
        now_ms: int,
    ) -> ShieldDecision:
        """对任意上层来源的 (vx, wz) 执行安全过滤并返回受控速度。"""
        if (
            isinstance(vx_mm_s, bool)
            or isinstance(wz_mrad_s, bool)
            or isinstance(now_ms, bool)
            or now_ms < 0
            or not (math.isfinite(vx_mm_s) and math.isfinite(wz_mrad_s))
        ):
            return ShieldDecision(0, 0, True, ("INVALID_INPUT",))

        cfg = self._cfg
        reasons: list[str] = []
        vx = int(round(vx_mm_s))
        wz = int(round(wz_mrad_s))
        clamped = False

        # 1. 硬动力学上下限裁剪（与感知状态无关，永远生效）
        if vx > cfg.max_vx_mm_s:
            vx = cfg.max_vx_mm_s
            clamped = True
        elif vx < cfg.min_vx_mm_s:
            vx = cfg.min_vx_mm_s
            clamped = True

        if wz > cfg.max_wz_mrad_s:
            wz = cfg.max_wz_mrad_s
            clamped = True
        elif wz < -cfg.max_wz_mrad_s:
            wz = -cfg.max_wz_mrad_s
            clamped = True

        if clamped:
            reasons.append("PHYSICAL_LIMIT_CLAMPED")

        # 短锁只复制不可变快照引用，避免过滤计算阻塞感知写入线程
        with self._lock:
            obs = self._obs

        # 2. 感知缺失或超过 500ms 陈旧（以及时钟倒退保护）：视觉失明期间一律全轴锁零
        if (
            obs is None
            or now_ms < obs.updated_at_ms
            or (now_ms - obs.updated_at_ms) > cfg.obs_timeout_ms
        ):
            if vx != 0 or wz != 0:
                clamped = True
            reasons.append("PERCEPTION_STALE")
            return ShieldDecision(0, 0, clamped, tuple(reasons))

        # 3. 贴脸障碍物（< stop_dist_m）：仅禁止正向推进，保留原地转向与倒车脱困能力
        if obs.min_dist_m < cfg.stop_dist_m:
            if vx > 0:
                vx = 0
                clamped = True
                reasons.append("OBSTACLE_STOP_FORWARD")
            return ShieldDecision(vx, wz, clamped, tuple(reasons))

        # 4. 缓冲减速带（stop_dist_m <= d < slow_dist_m）：线性压缩允许的最大前进速度
        if obs.min_dist_m < cfg.slow_dist_m and vx > 0:
            ratio = (obs.min_dist_m - cfg.stop_dist_m) / (cfg.slow_dist_m - cfg.stop_dist_m)
            max_allowed_vx = int(cfg.max_vx_mm_s * ratio)
            if vx > max_allowed_vx:
                vx = max_allowed_vx
                clamped = True
                reasons.append("OBSTACLE_SLOWDOWN")

        return ShieldDecision(vx, wz, clamped, tuple(reasons))
