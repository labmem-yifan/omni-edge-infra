#!/usr/bin/env python3
"""M3 柔性触手三路建模与控制消融基准（纯 Python 3.12 标准库）。

实验场景（200 步 = 20s @ 10Hz，三路控制器先经历相同的 30 步 self-babbling 自标定）：
  - k =   0..79 : 标称 3D 8 字形轨迹（含背隙、粘弹滞后、方向摩擦滞回）；
  - k =  80..199: 突变挂载 40g 负载（Z 向重力下垂 -18mm + X 偏置 + 刚度衰减 22%）；
  - k = 130..144: 1.5s 双目遮挡（vis_tip_m=None，测试 UKF 预测续航）；
  - k = 150..159: 外力触碰尖峰（tendon 1 +380 pm，测试载荷残差接触检测与 RLS 防污染冻结）。
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments.m3_tentacle_koopman.koopman_mpc import (  # noqa: E402
    AnalyticPCCController,
    LocalBroydenController,
    RecursiveKoopmanMPC,
)
from experiments.m3_tentacle_koopman.tentacle_plant import (  # noqa: E402
    NonlinearTentaclePlant,
    TentacleParams,
)
from experiments.m3_tentacle_koopman.visuo_proprio_ukf import VisuoProprioFusion  # noqa: E402


def figure8_target(step_idx: int, params: TentacleParams) -> tuple[float, float, float]:
    """生成位于理想无负载圆顶上的 3D 8 字形参考轨迹（m）。"""
    t = step_idx * params.dt_s
    omega = 2.0 * math.pi / 10.0
    x_nom = 0.085 * math.sin(omega * t)
    y_nom = 0.055 * math.sin(2.0 * omega * t)
    r = math.hypot(x_nom, y_nom)
    # 沿弧长 L 近似圆顶高度 z
    theta = min(1.3, r / (params.length_m * 0.52))
    z_nom = (math.sin(theta) * params.length_m / theta) if theta > 1e-4 else params.length_m
    return (x_nom, y_nom, z_nom)


def _babbling_cmd(step_idx: int) -> tuple[float, float, float]:
    """30 步（3s）双频多方向探索激励，保证 Broyden 与 Koopman 初始满秩。"""
    t = step_idx * 0.1
    amp = 8.0 + 5.0 * math.sin(2.0 * math.pi * t / 1.1)
    a = amp * math.sin(2.0 * math.pi * t / 1.6)
    b = amp * math.sin(2.0 * math.pi * t / 1.6 + 2.0 * math.pi / 3.0)
    c = -(a + b)
    return (a, b, c)


def _rmse_mm(errors_m: list[float]) -> float:
    if not errors_m:
        return 0.0
    return round(math.sqrt(sum(e * e for e in errors_m) / len(errors_m)) * 1000.0, 2)


def _percentile(samples: list[float], q: float) -> float:
    if not samples:
        return 0.0
    ordered = sorted(samples)
    idx = min(len(ordered) - 1, int(math.floor(q * (len(ordered) - 1))))
    return round(ordered[idx], 3)


def _run_single(kind: str, seed: int = 42, steps: int = 200) -> dict[str, Any]:
    params = TentacleParams()
    plant = NonlinearTentaclePlant(params=params, seed=seed)
    ukf = VisuoProprioFusion(dt_s=params.dt_s)

    if kind == "pcc":
        ctrl: Any = AnalyticPCCController(params=params)
    elif kind == "broyden":
        ctrl = LocalBroydenController()
    elif kind == "koopman_mpc":
        ctrl = RecursiveKoopmanMPC()
    else:
        raise ValueError(f"Unknown controller kind: {kind}")

    # 1. 相同的 30 步 self-babbling 自标定
    q_cur = (0.0, 0.0, 0.0)
    dq_prev = (0.0, 0.0, 0.0)
    prev_state = ukf.update(plant.current_true_tip(), q_cur, (110.0, 110.0, 110.0))
    for k in range(30):
        cmd_q = _babbling_cmd(k)
        tel = plant.step(cmd_q)
        pred = (
            ctrl.predict_next_tip(prev_state.pos_m, prev_state.vel_m_s, q_cur, dq_prev, cmd_q)
            if kind == "koopman_mpc"
            else None
        )
        nxt_state = ukf.update(tel.vis_tip_m, tel.q_meas_mm, tel.load_pm, pred_tip_m=pred)
        if kind == "broyden":
            ctrl.observe_transition(
                prev_state.pos_m, prev_state.vel_m_s, q_cur, dq_prev, tel.q_meas_mm, nxt_state.pos_m
            )
        elif kind == "koopman_mpc":
            ctrl.observe_transition(
                prev_state.pos_m,
                prev_state.vel_m_s,
                q_cur,
                dq_prev,
                tel.q_meas_mm,
                nxt_state.pos_m,
                next_vel=nxt_state.vel_m_s,
                next_q=tel.q_meas_mm,
            )
        dq_prev = tuple(tel.q_meas_mm[i] - q_cur[i] for i in range(3))
        q_cur = tel.q_meas_mm
        prev_state = nxt_state

    # 2. 200 步正式闭环追踪（含 40g 负载突变 + 1.5s 遮挡 + 外力接触尖峰）
    errs_all: list[float] = []
    errs_nom: list[float] = []
    errs_post: list[float] = []
    errs_occ: list[float] = []
    solve_ms: list[float] = []
    contact_hits = 0
    contact_fp = 0
    contact_tendon_seen: int | None = None
    occlusion_finite = True

    for k in range(steps):
        if k == 80:
            plant.set_payload(40.0)
        occluded = 130 <= k <= 144
        contact_idx = 1 if (150 <= k <= 159) else None

        target = figure8_target(k, params)
        t0 = time.perf_counter_ns()
        if kind == "koopman_mpc":
            future_refs = [figure8_target(k + j + 1, params) for j in range(ctrl.horizon)]
            cmd_q = ctrl.compute_cmd(
                target,
                prev_state.pos_m,
                prev_state.vel_m_s,
                q_cur,
                dq_prev,
                contact_detected=prev_state.contact_detected,
                future_refs=future_refs,
            )
        else:
            cmd_q = ctrl.compute_cmd(
                target,
                prev_state.pos_m,
                prev_state.vel_m_s,
                q_cur,
                dq_prev,
                contact_detected=prev_state.contact_detected,
            )
        solve_ms.append((time.perf_counter_ns() - t0) / 1e6)

        tel = plant.step(cmd_q, occluded=occluded, contact_tendon_idx=contact_idx)
        pred = (
            ctrl.predict_next_tip(prev_state.pos_m, prev_state.vel_m_s, q_cur, dq_prev, tel.q_meas_mm)
            if kind == "koopman_mpc"
            else None
        )
        nxt_state = ukf.update(tel.vis_tip_m, tel.q_meas_mm, tel.load_pm, pred_tip_m=pred)
        if occluded and not all(math.isfinite(v) for v in nxt_state.pos_m):
            occlusion_finite = False

        if nxt_state.contact_detected:
            if contact_idx is not None:
                contact_hits += 1
                contact_tendon_seen = nxt_state.contact_tendon_idx
            else:
                # 解除外力后的 1 拍消抖延迟不算误报
                if k != 160:
                    contact_fp += 1

        # 遮挡或外力接触时冻结自适应更新，防止脏观测污染动力学模型
        skip_upd = occluded or nxt_state.contact_detected
        if kind == "broyden":
            ctrl.observe_transition(
                prev_state.pos_m,
                prev_state.vel_m_s,
                q_cur,
                dq_prev,
                tel.q_meas_mm,
                nxt_state.pos_m,
                skip_update=skip_upd,
            )
        elif kind == "koopman_mpc":
            ctrl.observe_transition(
                prev_state.pos_m,
                prev_state.vel_m_s,
                q_cur,
                dq_prev,
                tel.q_meas_mm,
                nxt_state.pos_m,
                next_vel=nxt_state.vel_m_s,
                next_q=tel.q_meas_mm,
                skip_update=skip_upd,
            )

        err_m = math.sqrt(sum((tel.true_tip_m[i] - target[i]) ** 2 for i in range(3)))
        errs_all.append(err_m)
        if k < 80:
            errs_nom.append(err_m)
        else:
            errs_post.append(err_m)
        if occluded:
            errs_occ.append(err_m)

        dq_prev = tuple(tel.q_meas_mm[i] - q_cur[i] for i in range(3))
        q_cur = tel.q_meas_mm
        prev_state = nxt_state

    result: dict[str, Any] = {
        "controller": kind,
        "overall_rmse_mm": _rmse_mm(errs_all),
        "nominal_rmse_mm": _rmse_mm(errs_nom),
        "post_payload_rmse_mm": _rmse_mm(errs_post),
        "occlusion_rmse_mm": _rmse_mm(errs_occ),
        "solve_ms_p50": _percentile(solve_ms, 0.50),
        "solve_ms_p99": _percentile(solve_ms, 0.99),
        "occlusion_finite": occlusion_finite,
        "contact_detection": {
            "detected": contact_hits > 0,
            "hits": contact_hits,
            "false_positives": contact_fp,
            "detected_tendon_idx": contact_tendon_seen,
        },
    }

    if kind == "koopman_mpc":
        safe_check = ctrl.simulate_rollout(
            prev_state.pos_m, prev_state.vel_m_s, q_cur, dq_prev, [(5.0, -2.5, -2.5)] * 4
        )
        unsafe_check = ctrl.simulate_rollout(
            prev_state.pos_m, prev_state.vel_m_s, q_cur, dq_prev, [(40.0, 0.0, 0.0)] * 4
        )
        result["world_model_precheck"] = {
            "safe_feasible": safe_check.feasible,
            "safe_reason": safe_check.reason,
            "unsafe_feasible": unsafe_check.feasible,
            "unsafe_reason": unsafe_check.reason,
        }
    return result


def run_ablation(seed: int = 42, steps: int = 200) -> dict[str, Any]:
    reports = {kind: _run_single(kind, seed=seed, steps=steps) for kind in ("pcc", "broyden", "koopman_mpc")}
    return {
        "steps": steps,
        "seed": seed,
        "payload_change_at_step": 80,
        "occlusion_window": [130, 144],
        "contact_window": [150, 159],
        "results": reports,
    }


def main() -> int:
    report = run_ablation()
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
