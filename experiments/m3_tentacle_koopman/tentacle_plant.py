"""非线性 3 绳 TPU 柔性触手物理仿真器（纯 Python 3.12 标准库）。

建模特征：
  - 3 根肌腱按 0°/120°/240° 均布，固定弧长 L=0.25m；
  - 含死区背隙 (backlash)、一阶粘弹迟滞 (viscoelastic lag) 与方向摩擦滞回 (hysteresis)；
  - 支持运行时突变挂载 40g 负载（Z 向重力下垂 + X 向偏置 + 刚度增益衰减）；
  - 支持双目遮挡窗口 (vis_tip_m=None) 与外力接触载荷尖峰注入。
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

_SQRT3_OVER_2 = math.sqrt(3.0) * 0.5


@dataclass(frozen=True)
class TentacleParams:
    length_m: float = 0.25
    tendon_radius_m: float = 0.014
    max_pull_mm: float = 25.0
    backlash_mm: float = 0.6
    lag_beta: float = 0.55
    hysteresis_gamma: float = 0.35
    stereo_noise_m: float = 0.0012
    dt_s: float = 0.10


@dataclass(frozen=True)
class PlantTelemetry:
    true_tip_m: tuple[float, float, float]
    vis_tip_m: tuple[float, float, float] | None
    q_meas_mm: tuple[float, float, float]
    load_pm: tuple[float, float, float]
    temp_dc: int
    occluded: bool
    external_contact: bool


def _pcc_fk_from_effective(
    q_eff_mm: tuple[float, float, float],
    params: TentacleParams,
    bending_gain: float = 1.0,
    x_sag_m: float = 0.0,
    z_droop_m: float = 0.0,
) -> tuple[float, float, float]:
    """根据有效绳长 (mm) 计算非线性常曲率末端 3D 坐标 (m)。"""
    q0, q1, q2 = q_eff_mm[0] * 0.001, q_eff_mm[1] * 0.001, q_eff_mm[2] * 0.001
    bx = q0 - 0.5 * q1 - 0.5 * q2
    by = _SQRT3_OVER_2 * (q1 - q2)
    b_norm = math.hypot(bx, by)
    denom = params.tendon_radius_m * params.length_m
    kappa = (b_norm / denom) * bending_gain
    # 轻微非线性变刚度：大曲率下 TPU 压缩硬化
    kappa_nl = kappa / (1.0 + 0.08 * kappa)
    theta = kappa_nl * params.length_m
    if theta < 1e-6:
        return (x_sag_m, 0.0, params.length_m + z_droop_m)
    phi = math.atan2(by, bx)
    r = (1.0 - math.cos(theta)) / kappa_nl
    x = r * math.cos(phi) + x_sag_m
    y = r * math.sin(phi)
    z = (math.sin(theta) / kappa_nl) + z_droop_m
    return (x, y, z)


def analytic_pcc_ik(
    target_xyz: tuple[float, float, float],
    params: TentacleParams | None = None,
) -> tuple[float, float, float]:
    """理想无负载/无迟滞常曲率解析逆运动学（Baseline 1）。"""
    p = params if params is not None else TentacleParams()
    tx, ty, tz = target_xyz
    r = math.hypot(tx, ty)
    if r < 1e-6:
        return (0.0, 0.0, 0.0)
    phi = math.atan2(ty, tx)
    z_eff = max(0.05, tz)
    # 小-中角度球面弦长反解曲率: kappa ≈ 2r / (r^2 + z^2)
    kappa = (2.0 * r) / (r * r + z_eff * z_eff)
    # 等价 3 绳差分映射: bx = (2/3) * b_norm * cos(phi), q_i 满足 q0+q1+q2=0
    b_norm = kappa * p.tendon_radius_m * p.length_m
    bx = b_norm * math.cos(phi)
    by = b_norm * math.sin(phi)
    scale = (2.0 / 3.0) * 1000.0
    q0 = scale * bx
    q1 = scale * (-0.5 * bx + _SQRT3_OVER_2 * by)
    q2 = scale * (-0.5 * bx - _SQRT3_OVER_2 * by)
    lim = p.max_pull_mm
    return (
        max(-lim, min(lim, q0)),
        max(-lim, min(lim, q1)),
        max(-lim, min(lim, q2)),
    )


class NonlinearTentaclePlant:
    """带背隙、粘弹滞后、负载突变与噪声的 3 绳柔性触手真机代理模型。"""

    def __init__(self, params: TentacleParams | None = None, seed: int = 42) -> None:
        self.params = params if params is not None else TentacleParams()
        self._rng = random.Random(seed)
        self.reset()

    def reset(self) -> None:
        self._q_cmd_prev = [0.0, 0.0, 0.0]
        self._q_deadzone = [0.0, 0.0, 0.0]
        self._q_eff = [0.0, 0.0, 0.0]
        self.payload_g: float = 0.0
        self.temp_dc: int = 320

    def set_payload(self, payload_g: float) -> None:
        self.payload_g = max(0.0, payload_g)

    def current_true_tip(self) -> tuple[float, float, float]:
        gain = 1.0 - 0.0055 * self.payload_g
        gain = max(0.65, gain)
        x_sag = 0.0003 * self.payload_g
        z_droop = -0.00045 * self.payload_g
        return _pcc_fk_from_effective(
            (self._q_eff[0], self._q_eff[1], self._q_eff[2]),
            self.params,
            bending_gain=gain,
            x_sag_m=x_sag,
            z_droop_m=z_droop,
        )

    def step(
        self,
        q_cmd_mm: tuple[float, float, float],
        *,
        occluded: bool = False,
        contact_tendon_idx: int | None = None,
        contact_load_pm: float = 380.0,
    ) -> PlantTelemetry:
        p = self.params
        dq_cmd = [0.0, 0.0, 0.0]
        q_clamped = [0.0, 0.0, 0.0]
        for i in range(3):
            qc = max(-p.max_pull_mm, min(p.max_pull_mm, float(q_cmd_mm[i])))
            if not math.isfinite(qc):
                raise ValueError("q_cmd_mm must contain finite values")
            q_clamped[i] = qc
            dq_cmd[i] = qc - self._q_cmd_prev[i]

            # 1. 死区背隙 (play/backlash)
            diff = qc - self._q_deadzone[i]
            if diff > p.backlash_mm:
                self._q_deadzone[i] = qc - p.backlash_mm
            elif diff < -p.backlash_mm:
                self._q_deadzone[i] = qc + p.backlash_mm

            # 2. 一阶粘弹滞后 + 方向摩擦滞回
            sign_dq = 1.0 if dq_cmd[i] > 0.05 else (-1.0 if dq_cmd[i] < -0.05 else 0.0)
            target_eff = self._q_deadzone[i] - p.hysteresis_gamma * sign_dq
            self._q_eff[i] = (1.0 - p.lag_beta) * self._q_eff[i] + p.lag_beta * target_eff
            self._q_cmd_prev[i] = qc

        true_tip = self.current_true_tip()
        vis_tip: tuple[float, float, float] | None
        if occluded:
            vis_tip = None
        else:
            ns = p.stereo_noise_m
            vis_tip = (
                true_tip[0] + self._rng.uniform(-ns, ns),
                true_tip[1] + self._rng.uniform(-ns, ns),
                true_tip[2] + self._rng.uniform(-ns, ns),
            )

        # 模拟 STS3215 自由空间载荷 + 外力接触尖峰
        loads: list[float] = []
        for i in range(3):
            base_load = 110.0 + 14.0 * abs(q_clamped[i]) + 18.0 * abs(dq_cmd[i])
            noise = self._rng.uniform(-12.0, 12.0)
            extra = contact_load_pm if contact_tendon_idx == i else 0.0
            loads.append(max(0.0, min(1000.0, base_load + noise + extra)))

        return PlantTelemetry(
            true_tip_m=true_tip,
            vis_tip_m=vis_tip,
            q_meas_mm=(q_clamped[0], q_clamped[1], q_clamped[2]),
            load_pm=(loads[0], loads[1], loads[2]),
            temp_dc=self.temp_dc,
            occluded=occluded,
            external_contact=contact_tendon_idx is not None,
        )
