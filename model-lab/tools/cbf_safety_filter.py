#!/usr/bin/env python3
"""纯标准库 2D 零化控制障碍函数（ZCBF）动态多障碍物安全滤波器。

工程背景（对标 ICRA/RSS/CoRL 2025-2026 AEGIS / FreeBar / ShieldVLA）：
  现有 1D 标量距离护栏（仅看 min_dist_m 并单调压低前进速度 vx）存在致命盲区：
    当障碍物迎面高速靠近或位于侧前方时，仅仅把本车刹停（vx=0）依然会被撞上！
  本模块基于前瞻点偏移 L（赋予角速度 wz 相对阶 1 控制权）构造精确 2D 差分车 ZCBF：
    h_i(x) = ||p - o_i||^2 - R_safe^2
    dh_i/dt + alpha * h_i >= 0  ==>  a_i * vx + b_i * wz >= c_obs_i - alpha * h_i
  在受限 2D 运动学盒子 [vx_min, vx_max] x [-wz_max, wz_max] 上精确求解最小偏离 QP，
  既可主动减速避让，也能自动给出最小幅度的侧向转向绕行；多障碍物冲突不可行时 Fail-Closed 锁零。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class DynamicObstacle:
    """2D 世界坐标系下的动态/静态圆形障碍物观测。"""

    x_m: float
    y_m: float
    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    radius_m: float = 0.15

    def __post_init__(self) -> None:
        vals = (self.x_m, self.y_m, self.vx_m_s, self.vy_m_s, self.radius_m)
        if not all(math.isfinite(v) for v in vals) or self.radius_m <= 0.0:
            raise ValueError("DynamicObstacle requires finite coordinates and radius_m > 0")


@dataclass(frozen=True)
class CBFConfig:
    """ZCBF 滤波器参数与动力学硬约束。"""

    robot_radius_m: float = 0.12
    safety_margin_m: float = 0.06
    lookahead_m: float = 0.18
    alpha: float = 2.5
    vx_min_m_s: float = -0.4
    vx_max_m_s: float = 0.8
    wz_max_rad_s: float = 1.8
    weight_vx: float = 1.0
    weight_wz: float = 0.45

    def __post_init__(self) -> None:
        if self.robot_radius_m <= 0 or self.safety_margin_m < 0 or self.lookahead_m <= 0 or self.alpha <= 0:
            raise ValueError("Radii, lookahead_m, and alpha must be positive")
        if self.vx_min_m_s > self.vx_max_m_s or self.wz_max_rad_s <= 0:
            raise ValueError("Invalid kinematic velocity limits")
        if self.weight_vx <= 0 or self.weight_wz <= 0:
            raise ValueError("QP weights must be > 0")


@dataclass(frozen=True)
class CBFDecision:
    """CBF 安全投影输出与诊断信息。"""

    vx_m_s: float
    wz_rad_s: float
    intervened: bool
    feasible: bool
    min_h: float
    reason: str


@dataclass(frozen=True)
class _HalfSpace:
    a: float
    b: float
    rhs: float  # a * vx + b * wz >= rhs


def _is_feasible(vx: float, wz: float, planes: Sequence[_HalfSpace], cfg: CBFConfig, tol: float = 1e-7) -> bool:
    if vx < cfg.vx_min_m_s - tol or vx > cfg.vx_max_m_s + tol:
        return False
    if abs(wz) > cfg.wz_max_rad_s + tol:
        return False
    for pl in planes:
        if pl.a * vx + pl.b * wz < pl.rhs - tol:
            return False
    return True


def _weighted_cost(vx: float, wz: float, v_nom: float, w_nom: float, cfg: CBFConfig) -> float:
    return cfg.weight_vx * (vx - v_nom) ** 2 + cfg.weight_wz * (wz - w_nom) ** 2


def _project_line(v_nom: float, w_nom: float, pl: _HalfSpace, cfg: CBFConfig) -> tuple[float, float] | None:
    denom = (pl.a * pl.a) / cfg.weight_vx + (pl.b * pl.b) / cfg.weight_wz
    if denom <= 1e-12:
        return None
    violation = pl.rhs - (pl.a * v_nom + pl.b * w_nom)
    if violation <= 0.0:
        return (v_nom, w_nom)
    lam = violation / denom
    return (v_nom + lam * pl.a / cfg.weight_vx, w_nom + lam * pl.b / cfg.weight_wz)


def _solve_2d_cbf_qp(
    v_nom: float,
    w_nom: float,
    planes: Sequence[_HalfSpace],
    cfg: CBFConfig,
) -> tuple[float, float, bool]:
    """在 2D 盒子约束 + 多半空间交集上精确求最小加权二乘投影（零外部求解器依赖）。"""
    v_clamped = max(cfg.vx_min_m_s, min(cfg.vx_max_m_s, v_nom))
    w_clamped = max(-cfg.wz_max_rad_s, min(cfg.wz_max_rad_s, w_nom))

    # 全集合半空间 = 4 条边界 + N 条 CBF 约束，精确枚举 0/1/2 条激活约束的 KKT 候选点
    all_planes = list(planes) + [
        _HalfSpace(1.0, 0.0, cfg.vx_min_m_s),
        _HalfSpace(-1.0, 0.0, -cfg.vx_max_m_s),
        _HalfSpace(0.0, 1.0, -cfg.wz_max_rad_s),
        _HalfSpace(0.0, -1.0, -cfg.wz_max_rad_s),
    ]

    candidates: list[tuple[float, float]] = [(v_clamped, w_clamped), (0.0, 0.0)]
    for pl in all_planes:
        pt = _project_line(v_nom, w_nom, pl, cfg)
        if pt is not None:
            candidates.append(pt)

    n_pl = len(all_planes)
    for i in range(n_pl):
        p1 = all_planes[i]
        for j in range(i + 1, n_pl):
            p2 = all_planes[j]
            det = p1.a * p2.b - p2.a * p1.b
            if abs(det) <= 1e-10:
                continue
            vx_int = (p1.rhs * p2.b - p2.rhs * p1.b) / det
            wz_int = (p1.a * p2.rhs - p2.a * p1.rhs) / det
            candidates.append((vx_int, wz_int))

    best_pt: tuple[float, float] | None = None
    best_cost = float("inf")
    for cv, cw in candidates:
        if _is_feasible(cv, cw, planes, cfg):
            c = _weighted_cost(cv, cw, v_nom, w_nom, cfg)
            if c < best_cost:
                best_cost = c
                best_pt = (cv, cw)

    if best_pt is None:
        return 0.0, 0.0, False
    return best_pt[0], best_pt[1], True


class CBFSafetyFilter:
    """2D 差分车动态多障碍物 ZCBF 安全护栏。"""

    def __init__(self, config: CBFConfig | None = None) -> None:
        self.config = config or CBFConfig()

    def filter_command(
        self,
        pose_x: float,
        pose_y: float,
        pose_theta: float,
        nom_vx_m_s: float,
        nom_wz_rad_s: float,
        obstacles: Sequence[DynamicObstacle],
    ) -> CBFDecision:
        """将名义控制指令投影至所有静态/动态障碍物定义的安全半空间交集。"""
        inputs = (pose_x, pose_y, pose_theta, nom_vx_m_s, nom_wz_rad_s)
        if not all(math.isfinite(v) for v in inputs):
            return CBFDecision(0.0, 0.0, True, False, -1.0, "FAIL_CLOSED_NON_FINITE_INPUT")

        cfg = self.config
        cos_t = math.cos(pose_theta)
        sin_t = math.sin(pose_theta)
        px = pose_x + cfg.lookahead_m * cos_t
        py = pose_y + cfg.lookahead_m * sin_t

        planes: list[_HalfSpace] = []
        min_h = float("inf")
        for obs in obstacles:
            dx = px - obs.x_m
            dy = py - obs.y_m
            r_safe = cfg.robot_radius_m + obs.radius_m + cfg.safety_margin_m
            h_val = dx * dx + dy * dy - r_safe * r_safe
            if h_val < min_h:
                min_h = h_val

            a_i = 2.0 * (dx * cos_t + dy * sin_t)
            b_i = 2.0 * cfg.lookahead_m * (-dx * sin_t + dy * cos_t)
            c_obs = 2.0 * (dx * obs.vx_m_s + dy * obs.vy_m_s)
            planes.append(_HalfSpace(a=a_i, b=b_i, rhs=c_obs - cfg.alpha * h_val))

        if not obstacles:
            min_h = 999.0

        v_safe, w_safe, feasible = _solve_2d_cbf_qp(nom_vx_m_s, nom_wz_rad_s, planes, cfg)
        if not feasible:
            return CBFDecision(0.0, 0.0, True, False, round(min_h, 5), "FAIL_CLOSED_QP_INFEASIBLE")

        intervened = (abs(v_safe - nom_vx_m_s) > 1e-4) or (abs(w_safe - nom_wz_rad_s) > 1e-4)
        reason = "CBF_ACTIVE_PROJECTION" if intervened else "PASS_THROUGH"
        return CBFDecision(
            vx_m_s=round(v_safe, 5),
            wz_rad_s=round(w_safe, 5),
            intervened=intervened,
            feasible=True,
            min_h=round(min_h, 5),
            reason=reason,
        )


def run_scalar_vs_cbf_benchmark() -> dict[str, object]:
    """对抗基准：迎面移动动态障碍物场景下，对比 1D 标量刹车护栏 vs 2D ZCBF 安全滤波器。"""
    cfg = CBFConfig(robot_radius_m=0.12, safety_margin_m=0.05, lookahead_m=0.20, alpha=2.5)
    cbf = CBFSafetyFilter(cfg)
    dt = 0.05

    def _sim(use_cbf: bool) -> dict[str, object]:
        rx, ry, rtheta = 0.0, 0.0, 0.0
        ox, oy, ovx, ovy, orad = 1.6, 0.06, -0.45, 0.0, 0.16
        min_clearance = 999.0
        collisions = 0
        interventions = 0
        for _ in range(70):
            # 标称指令始终直奔前方 (2.2, 0.0)
            goal_theta = math.atan2(0.0 - ry, 2.2 - rx)
            err_th = (goal_theta - rtheta + math.pi) % (2.0 * math.pi) - math.pi
            nom_vx = 0.65
            nom_wz = max(-1.5, min(1.5, 2.0 * err_th))

            obs = DynamicObstacle(ox, oy, ovx, ovy, orad)
            if use_cbf:
                dec = cbf.filter_command(rx, ry, rtheta, nom_vx, nom_wz, [obs])
                vx, wz = dec.vx_m_s, dec.wz_rad_s
                if dec.intervened:
                    interventions += 1
            else:
                # 1D 标量距离刹车护栏（仅看静态表面距离、只限 vx >= 0）
                dist_surf = math.hypot(rx - ox, ry - oy) - (cfg.robot_radius_m + orad)
                if dist_surf < 0.35:
                    vx, wz = 0.0, nom_wz
                    interventions += 1
                elif dist_surf < 0.85:
                    vx, wz = nom_vx * ((dist_surf - 0.35) / 0.50), nom_wz
                    interventions += 1
                else:
                    vx, wz = nom_vx, nom_wz

            rtheta = (rtheta + wz * dt + math.pi) % (2.0 * math.pi) - math.pi
            rx += vx * math.cos(rtheta) * dt
            ry += vx * math.sin(rtheta) * dt
            ox += ovx * dt
            oy += ovy * dt

            clr = math.hypot(rx - ox, ry - oy) - (cfg.robot_radius_m + orad)
            min_clearance = min(min_clearance, clr)
            if clr <= 0.0:
                collisions += 1
        return {
            "collisions": collisions,
            "min_clearance_m": round(min_clearance, 4),
            "interventions": interventions,
            "final_x_m": round(rx, 3),
        }

    return {"scalar_shield_1d": _sim(False), "cbf_filter_2d": _sim(True)}


if __name__ == "__main__":
    import json

    print(json.dumps(run_scalar_vs_cbf_benchmark(), indent=2))
