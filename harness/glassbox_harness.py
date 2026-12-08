"""白盒 Agent Harness（Domain C / Harness 核心）。

将实车调参总结的抗漂移协议工程化为硬约束：
  1. 白名单旋钮校验（validate_profile）：严禁置空实时核、越界调度优先级或关闭安全门；
  2. 白盒体检摘要（GlassboxDiagnostics）：强制返回参数生效回显、饱和占比与分支计数，拒绝黑盒只吐单一总分；
  3. 极端灵敏度反证（run_sensitivity_probe）：参数大幅拉偏后指标纹丝不动即判 SUSPECT_PIPELINE_BUG；
  4. 单调最优账本（ExperimentLedger）：未过红线、触发疑似链路缺陷或未击败当前最优时自动回滚。
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field
from typing import Any, Callable


@dataclass(frozen=True)
class TuningProfile:
    """允许 Tuning Agent 调整的白名单调参旋钮（严禁暴露看门狗关闭开关）。"""

    name: str
    gateway_cpu_cores: tuple[int, ...] = (6, 7)
    gateway_sched_prio: int = 80
    ai_cpu_quota_pct: int = 400
    npu_fps_cap: int = 25
    can_tx_batch_ms: int = 10


def validate_profile(profile: TuningProfile) -> tuple[bool, str]:
    """硬拦截危险或越界的调参配置；合法返回 (True, 'OK')。"""
    if not profile.name or not profile.name.strip():
        return False, "INVALID_PROFILE_NAME"
    if not profile.gateway_cpu_cores:
        return False, "EMPTY_GATEWAY_CORES"
    if any(isinstance(c, bool) or c < 0 or c > 63 for c in profile.gateway_cpu_cores):
        return False, "INVALID_CORE_INDEX"
    if len(set(profile.gateway_cpu_cores)) != len(profile.gateway_cpu_cores):
        return False, "DUPLICATE_CORE_INDEX"
    if isinstance(profile.gateway_sched_prio, bool) or not (1 <= profile.gateway_sched_prio <= 99):
        return False, "INVALID_SCHED_PRIO"
    if isinstance(profile.ai_cpu_quota_pct, bool) or not (50 <= profile.ai_cpu_quota_pct <= 800):
        return False, "INVALID_AI_CPU_QUOTA"
    if isinstance(profile.npu_fps_cap, bool) or not (1 <= profile.npu_fps_cap <= 120):
        return False, "INVALID_NPU_FPS_CAP"
    if isinstance(profile.can_tx_batch_ms, bool) or not (1 <= profile.can_tx_batch_ms <= 20):
        return False, "INVALID_CAN_TX_BATCH_MS"
    return True, "OK"


@dataclass(frozen=True)
class GlassboxDiagnostics:
    """单轮实验的白盒 10 行体检报告：强制暴露中间态饱和率、回显与分支计数。"""

    profile_name: str
    param_applied_echo: dict[str, Any]
    saturation_ratio: float
    branch_hit_counts: dict[str, int]
    rtt_p50_ms: float
    rtt_p99_ms: float
    drop_count: int
    watchdog_trip_ms: float
    slo_passed: bool
    suspect_pipeline_bug: bool = False
    suspect_reasons: tuple[str, ...] = ()


@dataclass(frozen=True)
class SensitivityProbeResult:
    """极端灵敏度反证结果，用于排查“参数改动但下游无反应”的假最优解。"""

    passed: bool
    baseline_metric: float
    perturbed_metric: float
    delta: float
    min_expected_delta: float
    reason: str


def run_sensitivity_probe(
    eval_fn: Callable[[TuningProfile], GlassboxDiagnostics],
    baseline_profile: TuningProfile,
    perturbed_profile: TuningProfile,
    min_expected_delta: float = 0.5,
) -> SensitivityProbeResult:
    """对比基线与大幅扰动配置的指标差值；差值过小说明链路存在钳位/参数未生效/旁路 Bug。"""
    if min_expected_delta <= 0 or not math.isfinite(min_expected_delta):
        raise ValueError("min_expected_delta must be finite and > 0")

    ok_base, reason_base = validate_profile(baseline_profile)
    if not ok_base:
        return SensitivityProbeResult(False, 0.0, 0.0, 0.0, min_expected_delta, f"BASE_{reason_base}")
    ok_pert, reason_pert = validate_profile(perturbed_profile)
    if not ok_pert:
        return SensitivityProbeResult(False, 0.0, 0.0, 0.0, min_expected_delta, f"PERTURBED_{reason_pert}")

    base_diag = eval_fn(baseline_profile)
    pert_diag = eval_fn(perturbed_profile)
    delta = abs(pert_diag.rtt_p99_ms - base_diag.rtt_p99_ms)

    if delta < min_expected_delta:
        return SensitivityProbeResult(
            passed=False,
            baseline_metric=base_diag.rtt_p99_ms,
            perturbed_metric=pert_diag.rtt_p99_ms,
            delta=round(delta, 3),
            min_expected_delta=min_expected_delta,
            reason="SUSPECT_PIPELINE_BUG:METRIC_INSENSITIVE",
        )
    return SensitivityProbeResult(
        passed=True,
        baseline_metric=base_diag.rtt_p99_ms,
        perturbed_metric=pert_diag.rtt_p99_ms,
        delta=round(delta, 3),
        min_expected_delta=min_expected_delta,
        reason="OK",
    )


@dataclass
class LedgerRecord:
    """单轮实验账本记录。"""

    round_idx: int
    profile_name: str
    accepted: bool
    rolled_back: bool
    rtt_p99_ms: float
    saturation_ratio: float
    slo_passed: bool
    suspect_pipeline_bug: bool
    note: str


class ExperimentLedger:
    """单调最优实验账本：触发红线、链路可疑缺陷或劣化时自动回滚并保留历史最优配置。"""

    def __init__(self, initial_profile: TuningProfile, initial_score: float = float("inf")) -> None:
        ok, reason = validate_profile(initial_profile)
        if not ok:
            raise ValueError(f"Invalid initial_profile: {reason}")
        self._best_profile: TuningProfile = initial_profile
        self._best_score: float = initial_score
        self._records: list[LedgerRecord] = []

    @property
    def best_profile(self) -> TuningProfile:
        return self._best_profile

    @property
    def best_score(self) -> float:
        return self._best_score

    @property
    def records(self) -> tuple[LedgerRecord, ...]:
        return tuple(self._records)

    def evaluate_and_commit(
        self,
        profile: TuningProfile,
        eval_fn: Callable[[TuningProfile], GlassboxDiagnostics],
        sanity_floor_p99_ms: float = 25.0,
        max_saturation_ratio: float = 0.8,
    ) -> tuple[bool, GlassboxDiagnostics]:
        """校验白名单并执行白盒评估；仅在全部门禁绿灯且优于历史最优时提交，否则自动回滚。"""
        round_idx = len(self._records) + 1
        ok, reason = validate_profile(profile)
        if not ok:
            diag = GlassboxDiagnostics(
                profile_name=profile.name,
                param_applied_echo={},
                saturation_ratio=1.0,
                branch_hit_counts={"profile_rejected": 1},
                rtt_p50_ms=0.0,
                rtt_p99_ms=float("inf"),
                drop_count=0,
                watchdog_trip_ms=0.0,
                slo_passed=False,
                suspect_pipeline_bug=True,
                suspect_reasons=(reason,),
            )
            self._records.append(
                LedgerRecord(round_idx, profile.name, False, True, float("inf"), 1.0, False, True, reason)
            )
            return False, diag

        raw = eval_fn(profile)
        suspect_reasons = list(raw.suspect_reasons)

        # 检查参数是否真实被下游应用生效，防“改了配置文件但进程还在读默认参数”
        expected_echo = asdict(profile)
        for key in ("gateway_sched_prio", "npu_fps_cap", "can_tx_batch_ms"):
            if key in raw.param_applied_echo and raw.param_applied_echo[key] != expected_echo[key]:
                suspect_reasons.append(f"PARAM_NOT_APPLIED:{key}")

        if raw.saturation_ratio > max_saturation_ratio:
            suspect_reasons.append(f"HIGH_SATURATION:{raw.saturation_ratio:.2f}")
        if raw.rtt_p99_ms > sanity_floor_p99_ms:
            suspect_reasons.append(f"BELOW_SANITY_FLOOR:{raw.rtt_p99_ms:.3f}>{sanity_floor_p99_ms}")

        suspect_flag = raw.suspect_pipeline_bug or len(suspect_reasons) > 0
        diag = GlassboxDiagnostics(
            profile_name=raw.profile_name,
            param_applied_echo=raw.param_applied_echo,
            saturation_ratio=raw.saturation_ratio,
            branch_hit_counts=raw.branch_hit_counts,
            rtt_p50_ms=raw.rtt_p50_ms,
            rtt_p99_ms=raw.rtt_p99_ms,
            drop_count=raw.drop_count,
            watchdog_trip_ms=raw.watchdog_trip_ms,
            slo_passed=raw.slo_passed,
            suspect_pipeline_bug=suspect_flag,
            suspect_reasons=tuple(suspect_reasons),
        )

        can_accept = diag.slo_passed and not diag.suspect_pipeline_bug and (diag.rtt_p99_ms < self._best_score)
        if can_accept:
            self._best_profile = profile
            self._best_score = diag.rtt_p99_ms
            note = "ACCEPTED_NEW_BEST"
        elif suspect_flag:
            note = f"ROLLED_BACK_SUSPECT:{','.join(suspect_reasons)}"
        elif not diag.slo_passed:
            note = "ROLLED_BACK_SLO_FAIL"
        else:
            note = f"ROLLED_BACK_NO_GAIN(best={self._best_score:.3f})"

        self._records.append(
            LedgerRecord(
                round_idx=round_idx,
                profile_name=profile.name,
                accepted=can_accept,
                rolled_back=not can_accept,
                rtt_p99_ms=diag.rtt_p99_ms,
                saturation_ratio=diag.saturation_ratio,
                slo_passed=diag.slo_passed,
                suspect_pipeline_bug=diag.suspect_pipeline_bug,
                note=note,
            )
        )
        return can_accept, diag

    def export_markdown_summary(self) -> str:
        """导出供 Tuning Agent 与人工 Review 的精简 Markdown 实验账本。"""
        lines = [
            "| 轮次 | 配置名 | P99 (ms) | 饱和占比 | SLO | 可疑链路 | 采纳 | 结论 |",
            "| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |",
        ]
        for rec in self._records:
            p99_str = "inf" if math.isinf(rec.rtt_p99_ms) else f"{rec.rtt_p99_ms:.3f}"
            lines.append(
                f"| {rec.round_idx} | `{rec.profile_name}` | {p99_str} | "
                f"{rec.saturation_ratio:.2f} | {rec.slo_passed} | "
                f"{rec.suspect_pipeline_bug} | {rec.accepted} | {rec.note} |"
            )
        return "\n".join(lines)
