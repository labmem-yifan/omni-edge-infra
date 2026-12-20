"""视-本体多模态状态融合器（遮挡续航 + 零额外硬件成本载荷残差接触检测）。"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class FusedTipState:
    pos_m: tuple[float, float, float]
    vel_m_s: tuple[float, float, float]
    occlusion_ticks: int
    contact_detected: bool
    contact_tendon_idx: int | None
    max_load_residual_pm: float


class VisuoProprioFusion:
    """融合 10Hz 双目 3D 尖端与 100Hz/10Hz 舵机本体载荷/位置遥测。"""

    def __init__(
        self,
        dt_s: float = 0.10,
        k_pos: float = 0.72,
        k_vel: float = 0.35,
        contact_threshold_pm: float = 180.0,
        debounce_ticks: int = 2,
    ) -> None:
        self.dt_s = dt_s
        self.k_pos = k_pos
        self.k_vel = k_vel
        self.contact_threshold_pm = contact_threshold_pm
        self.debounce_ticks = debounce_ticks
        self.reset()

    def reset(self, init_pos_m: tuple[float, float, float] = (0.0, 0.0, 0.25)) -> None:
        self._pos = [init_pos_m[0], init_pos_m[1], init_pos_m[2]]
        self._vel = [0.0, 0.0, 0.0]
        self._q_prev = [0.0, 0.0, 0.0]
        self._occlusion_ticks = 0
        self._contact_streak = 0
        self._last_contact_idx: int | None = None

    def update(
        self,
        vis_tip_m: tuple[float, float, float] | None,
        q_meas_mm: tuple[float, float, float],
        load_pm: tuple[float, float, float],
        *,
        pred_tip_m: tuple[float, float, float] | None = None,
    ) -> FusedTipState:
        # 1. 预测步：有 Koopman 模型预测时优先借用模型状态，保障短时遮挡不发散
        if pred_tip_m is not None and all(math.isfinite(v) for v in pred_tip_m):
            pred = [pred_tip_m[0], pred_tip_m[1], pred_tip_m[2]]
        else:
            pred = [
                self._pos[i] + self._vel[i] * self.dt_s * 0.85
                for i in range(3)
            ]

        # 2. 量测更新步（双目可用时修正；遮挡时依靠预测续航）
        if vis_tip_m is not None and all(math.isfinite(v) for v in vis_tip_m):
            for i in range(3):
                innov = vis_tip_m[i] - pred[i]
                self._pos[i] = pred[i] + self.k_pos * innov
                self._vel[i] = 0.7 * self._vel[i] + (self.k_vel / self.dt_s) * innov
            self._occlusion_ticks = 0
        else:
            for i in range(3):
                self._vel[i] = 0.5 * self._vel[i] + 0.5 * ((pred[i] - self._pos[i]) / self.dt_s)
                self._pos[i] = pred[i]
            self._occlusion_ticks += 1

        # 3. 载荷残差接触检测（自由空间基线 = 110 + 14*|q| + 18*|dq|）
        best_res = -1e9
        best_idx = 0
        for i in range(3):
            dq = abs(q_meas_mm[i] - self._q_prev[i])
            self._q_prev[i] = q_meas_mm[i]
            expected_free = 110.0 + 14.0 * abs(q_meas_mm[i]) + 18.0 * dq
            residual = load_pm[i] - expected_free
            if residual > best_res:
                best_res = residual
                best_idx = i

        if best_res > self.contact_threshold_pm:
            self._contact_streak += 1
            self._last_contact_idx = best_idx
        else:
            self._contact_streak = 0
            self._last_contact_idx = None

        contact_detected = self._contact_streak >= self.debounce_ticks
        return FusedTipState(
            pos_m=(self._pos[0], self._pos[1], self._pos[2]),
            vel_m_s=(self._vel[0], self._vel[1], self._vel[2]),
            occlusion_ticks=self._occlusion_ticks,
            contact_detected=contact_detected,
            contact_tendon_idx=self._last_contact_idx if contact_detected else None,
            max_load_residual_pm=round(best_res, 2),
        )
