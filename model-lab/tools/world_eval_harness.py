#!/usr/bin/env python3
"""纯标准库 WorldEval / dWorldEval / LIBERO-Pro 风格策略与世界模型评测审计器。

解决问题（对应架构差距 #4）：
  1. 告别“只测分布内平均分”的虚假繁荣：构造 LIBERO-Pro 风格 OOD 扰动测试集（障碍物偏移、初始航向扰动、
     观测噪声、异步延迟），量化策略的真泛化边界；
  2. 检出世界模型评测幻觉（对标 ICML 2026 dWorldEval & 1XWM）：
     通过「反事实动作灵敏度检查 + 碰撞物理一致性审计 + 策略排名 Spearman 相关系数」防止出现
     “忽略动作指令或把真实碰撞脑补成安全成功”的假世界模型评测器。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class EvalScenario:
    """单个 OOD 评测场景扰动配置。"""

    scenario_id: str
    start_x: float
    start_y: float
    start_theta: float
    obstacle_shift_x: float = 0.0
    obstacle_shift_y: float = 0.0
    obs_noise_std: float = 0.0
    async_delay_steps: int = 0
    is_ood: bool = False


@dataclass(frozen=True)
class PolicyRolloutOutcome:
    """真实仿真器或世界模型评测器产出的单条推演结果。"""

    policy_name: str
    scenario_id: str
    success: bool
    collided: bool
    final_goal_dist: float
    action_sensitivity: float  # 反事实动作扰动引起的未来状态/轨迹变化幅度


@dataclass(frozen=True)
class WorldModelAuditReport:
    """世界模型评测器可信度审计报告。"""

    evaluator_name: str
    spearman_rank_corr: float
    hallucination_rate: float
    action_blind_rate: float
    audit_passed: bool
    flags: tuple[str, ...]


def build_libero_pro_ood_suite() -> list[EvalScenario]:
    """构建含分布内基准 + OOD 位置/航向/噪声/异步延迟扰动的标准评测集。"""
    return [
        EvalScenario("id_nominal_0", -0.60, -0.60, 0.6, 0.0, 0.0, 0.0, 0, is_ood=False),
        EvalScenario("id_nominal_1", -0.50, -0.20, 0.2, 0.0, 0.0, 0.0, 0, is_ood=False),
        EvalScenario("ood_obs_shift_left", -0.60, -0.60, 0.6, -0.14, 0.12, 0.0, 0, is_ood=True),
        EvalScenario("ood_heading_reverse", -0.55, -0.55, -2.5, 0.05, -0.05, 0.0, 0, is_ood=True),
        EvalScenario("ood_depth_noise", -0.60, -0.60, 0.6, 0.0, 0.0, 0.08, 0, is_ood=True),
        EvalScenario("ood_async_delay_3", -0.60, -0.60, 0.6, 0.08, 0.06, 0.03, 3, is_ood=True),
    ]


def _spearman_corr(xs: Sequence[float], ys: Sequence[float]) -> float:
    if len(xs) != len(ys) or len(xs) < 2:
        raise ValueError("Rank vectors must have equal length >= 2")

    def _ranks(vals: Sequence[float]) -> list[float]:
        indexed = sorted(enumerate(vals), key=lambda kv: kv[1])
        ranks = [0.0] * len(vals)
        i = 0
        while i < len(indexed):
            j = i
            while j + 1 < len(indexed) and indexed[j + 1][1] == indexed[i][1]:
                j += 1
            avg_rank = 0.5 * (i + j) + 1.0
            for k in range(i, j + 1):
                ranks[indexed[k][0]] = avg_rank
            i = j + 1
        return ranks

    rx = _ranks(xs)
    ry = _ranks(ys)
    mx = sum(rx) / len(rx)
    my = sum(ry) / len(ry)
    num = sum((a - mx) * (b - my) for a, b in zip(rx, ry))
    den_x = math.sqrt(sum((a - mx) ** 2 for a in rx))
    den_y = math.sqrt(sum((b - my) ** 2 for b in ry))
    if den_x <= 1e-12 or den_y <= 1e-12:
        return 0.0
    return max(-1.0, min(1.0, num / (den_x * den_y)))


def audit_world_model_evaluator(
    evaluator_name: str,
    gt_outcomes: Sequence[PolicyRolloutOutcome],
    wm_outcomes: Sequence[PolicyRolloutOutcome],
    min_action_sensitivity: float = 0.05,
    min_rank_corr: float = 0.70,
    max_hallucination_rate: float = 0.15,
) -> WorldModelAuditReport:
    """对照真实物理仿真结果，审计一个生成式/潜空间世界模型是否存在评测幻觉或动作失明。"""
    if len(gt_outcomes) != len(wm_outcomes) or not gt_outcomes:
        raise ValueError("gt_outcomes and wm_outcomes must be non-empty and equal length")

    gt_by_key = {(o.policy_name, o.scenario_id): o for o in gt_outcomes}
    wm_by_key = {(o.policy_name, o.scenario_id): o for o in wm_outcomes}
    if set(gt_by_key.keys()) != set(wm_by_key.keys()):
        raise ValueError("Mismatched (policy_name, scenario_id) keys between GT and WM")

    hallucinations = 0
    action_blind = 0
    policy_gt_scores: dict[str, list[float]] = {}
    policy_wm_scores: dict[str, list[float]] = {}

    for key, gt in gt_by_key.items():
        wm = wm_by_key[key]
        # 幻觉判据（对齐 dWorldEval）：真实发生碰撞/失败，但世界模型却预测成功且无碰撞
        if (gt.collided and not wm.collided) or (not gt.success and wm.success):
            hallucinations += 1
        if wm.action_sensitivity < min_action_sensitivity or not math.isfinite(wm.action_sensitivity):
            action_blind += 1

        gt_score = (1.0 if gt.success else 0.0) - (1.0 if gt.collided else 0.0) - 0.2 * gt.final_goal_dist
        wm_score = (1.0 if wm.success else 0.0) - (1.0 if wm.collided else 0.0) - 0.2 * wm.final_goal_dist
        policy_gt_scores.setdefault(gt.policy_name, []).append(gt_score)
        policy_wm_scores.setdefault(wm.policy_name, []).append(wm_score)

    policies = sorted(policy_gt_scores.keys())
    if len(policies) >= 2:
        gt_means = [sum(policy_gt_scores[p]) / len(policy_gt_scores[p]) for p in policies]
        wm_means = [sum(policy_wm_scores[p]) / len(policy_wm_scores[p]) for p in policies]
        rank_corr = _spearman_corr(gt_means, wm_means)
    else:
        # 只有单个策略时退化为单场景一致性检查
        rank_corr = 1.0 - (hallucinations / len(gt_outcomes))

    hall_rate = hallucinations / len(gt_outcomes)
    blind_rate = action_blind / len(gt_outcomes)
    flags: list[str] = []
    if hall_rate > max_hallucination_rate:
        flags.append("SUSPECT_WM_HALLUCINATION")
    if blind_rate > 0.0:
        flags.append("ACTION_CAUSALITY_COLLAPSE")
    if rank_corr < min_rank_corr:
        flags.append("LOW_POLICY_RANK_CORRELATION")

    return WorldModelAuditReport(
        evaluator_name=evaluator_name,
        spearman_rank_corr=round(rank_corr, 4),
        hallucination_rate=round(hall_rate, 4),
        action_blind_rate=round(blind_rate, 4),
        audit_passed=len(flags) == 0,
        flags=tuple(flags),
    )


def summarize_ood_degradation(
    suite: Sequence[EvalScenario],
    outcomes: Sequence[PolicyRolloutOutcome],
    eval_fn_name: str = "PolicyEval",
) -> dict[str, dict[str, dict[str, float]]]:
    """按分布内 (ID) vs 分布外 (OOD) 统计每个策略的成功率落差，防刷榜虚高。"""
    ood_map = {s.scenario_id: s.is_ood for s in suite}
    buckets: dict[str, dict[str, list[PolicyRolloutOutcome]]] = {}
    for o in outcomes:
        kind = "ood" if ood_map.get(o.scenario_id, False) else "id"
        buckets.setdefault(o.policy_name, {"id": [], "ood": []})[kind].append(o)

    summary: dict[str, dict[str, float]] = {}
    for pol, groups in buckets.items():
        id_sr = sum(1 for x in groups["id"] if x.success) / max(1, len(groups["id"]))
        ood_sr = sum(1 for x in groups["ood"] if x.success) / max(1, len(groups["ood"]))
        ood_coll = sum(1 for x in groups["ood"] if x.collided) / max(1, len(groups["ood"]))
        summary[pol] = {
            "id_success_rate": round(id_sr, 3),
            "ood_success_rate": round(ood_sr, 3),
            "ood_drop": round(id_sr - ood_sr, 3),
            "ood_collision_rate": round(ood_coll, 3),
        }
    return {eval_fn_name: summary}


def main() -> int:
    import json

    suite = build_libero_pro_ood_suite()
    gt = []
    wm_good = []
    wm_hallucinating = []
    for p_idx, pname in enumerate(("policy_weak", "policy_mid", "policy_strong")):
        for sc in suite:
            succ = (p_idx == 2) or (p_idx == 1 and not sc.is_ood)
            coll = (p_idx == 0) or (p_idx == 1 and sc.is_ood)
            dist = 0.1 if succ else (0.55 if p_idx == 1 else 0.9)
            gt.append(PolicyRolloutOutcome(pname, sc.scenario_id, succ, coll, dist, 0.4))
            wm_good.append(PolicyRolloutOutcome(pname, sc.scenario_id, succ, coll, dist, 0.35))
            # 幻觉世界模型：弱策略碰撞全脑补成成功，且无视动作输入
            wm_hallucinating.append(PolicyRolloutOutcome(pname, sc.scenario_id, True, False, 0.12, 0.005))

    rep_good = audit_world_model_evaluator("Faithful-WM", gt, wm_good)
    rep_bad = audit_world_model_evaluator("Hallucinating-WM", gt, wm_hallucinating)
    print("Good WM Audit:", rep_good)
    print("Bad WM Audit:", rep_bad)
    print("OOD Summary:", json.dumps(summarize_ood_degradation(suite, gt, "GroundTruthSim"), indent=2))
    assert rep_good.audit_passed
    assert not rep_bad.audit_passed and "SUSPECT_WM_HALLUCINATION" in rep_bad.flags
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
