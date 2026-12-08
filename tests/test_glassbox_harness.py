"""针对 harness/glassbox_harness.py 的负面、防假收敛与真实 Mock 联调测试。"""

from __future__ import annotations

import sys
import unittest
from dataclasses import asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "harness"))

from bench_ipc import MockMCoreSimulator, run_benchmark  # noqa: E402
from glassbox_harness import (  # noqa: E402
    ExperimentLedger,
    GlassboxDiagnostics,
    TuningProfile,
    run_sensitivity_probe,
    validate_profile,
)


def _make_diag(
    profile: TuningProfile,
    p99: float,
    sat: float = 0.1,
    slo: bool = True,
    echo_override: dict | None = None,
) -> GlassboxDiagnostics:
    echo = asdict(profile)
    if echo_override:
        echo.update(echo_override)
    return GlassboxDiagnostics(
        profile_name=profile.name,
        param_applied_echo=echo,
        saturation_ratio=sat,
        branch_hit_counts={"normal_tick": 100},
        rtt_p50_ms=round(p99 * 0.7, 3),
        rtt_p99_ms=p99,
        drop_count=0,
        watchdog_trip_ms=210.0,
        slo_passed=slo,
    )


class GlassboxHarnessTests(unittest.TestCase):
    def test_rejects_dangerous_or_out_of_bounds_profiles(self) -> None:
        """禁止置空实时核、越界调度优先级、重复核号与非法 batch 间隔。"""
        bad_profiles = [
            TuningProfile(name="empty_cores", gateway_cpu_cores=()),
            TuningProfile(name="bad_prio", gateway_sched_prio=100),
            TuningProfile(name="dup_cores", gateway_cpu_cores=(6, 6)),
            TuningProfile(name="bad_batch", can_tx_batch_ms=25),
            TuningProfile(name="zero_fps", npu_fps_cap=0),
        ]
        for prof in bad_profiles:
            ok, _ = validate_profile(prof)
            self.assertFalse(ok, f"Expected profile {prof.name} to be rejected")

    def test_detects_high_saturation_sanity_floor_and_param_mismatch(self) -> None:
        """饱和度过高、低于直觉底线或配置未实际生效时，必须判为 SUSPECT 且拒绝采纳。"""
        base = TuningProfile(name="base")
        ledger = ExperimentLedger(base)

        # 1. 饱和占比 0.92 > 0.8 -> 即使 slo_passed=True 也必须拒收并标疑
        cand_sat = TuningProfile(name="high_sat", gateway_sched_prio=70)
        accepted, diag = ledger.evaluate_and_commit(
            cand_sat,
            lambda p: _make_diag(p, p99=8.0, sat=0.92, slo=True),
        )
        self.assertFalse(accepted)
        self.assertTrue(diag.suspect_pipeline_bug)
        self.assertTrue(any("HIGH_SATURATION" in r for r in diag.suspect_reasons))

        # 2. 参数回显与下发不一致（配置未生效被默认值覆盖）-> 必须判可疑拒收
        cand_stale = TuningProfile(name="not_applied", gateway_sched_prio=90)
        accepted2, diag2 = ledger.evaluate_and_commit(
            cand_stale,
            lambda p: _make_diag(p, p99=6.0, echo_override={"gateway_sched_prio": 50}),
        )
        self.assertFalse(accepted2)
        self.assertTrue(diag2.suspect_pipeline_bug)
        self.assertTrue(any("PARAM_NOT_APPLIED" in r for r in diag2.suspect_reasons))

        # 3. 高于直觉底线 25ms -> 拒收
        cand_slow = TuningProfile(name="below_floor", gateway_sched_prio=85)
        accepted3, diag3 = ledger.evaluate_and_commit(
            cand_slow,
            lambda p: _make_diag(p, p99=30.0, slo=True),
            sanity_floor_p99_ms=25.0,
        )
        self.assertFalse(accepted3)
        self.assertTrue(diag3.suspect_pipeline_bug)

    def test_sensitivity_probe_catches_fake_optimum(self) -> None:
        """极端灵敏度反证：大幅拉偏参数但指标纹丝不动，必须报 SUSPECT_PIPELINE_BUG。"""
        base = TuningProfile(name="base", gateway_sched_prio=80, npu_fps_cap=25)
        perturbed = TuningProfile(name="perturbed", gateway_sched_prio=1, npu_fps_cap=5)

        # 坏掉的被测链路：忽略一切参数永远返回 12.0ms
        res_bad = run_sensitivity_probe(
            lambda p: _make_diag(p, p99=12.0),
            base,
            perturbed,
            min_expected_delta=1.0,
        )
        self.assertFalse(res_bad.passed)
        self.assertIn("SUSPECT_PIPELINE_BUG", res_bad.reason)

        # 正常灵敏链路
        res_good = run_sensitivity_probe(
            lambda p: _make_diag(p, p99=4.0 if p.gateway_sched_prio == 80 else 14.0),
            base,
            perturbed,
            min_expected_delta=1.0,
        )
        self.assertTrue(res_good.passed)
        self.assertEqual(res_good.delta, 10.0)

    def test_ledger_monotonic_rollback_keeps_best(self) -> None:
        """劣化参数或 SLO 失败必须自动回滚，绝不在更差配置上继续叠加。"""
        base = TuningProfile(name="base", gateway_sched_prio=50)
        ledger = ExperimentLedger(base)

        ok1, _ = ledger.evaluate_and_commit(base, lambda p: _make_diag(p, p99=9.0))
        self.assertTrue(ok1)
        self.assertEqual(ledger.best_profile.name, "base")

        # 更好的配置 -> 采纳
        better = TuningProfile(name="fifo_80", gateway_sched_prio=80)
        ok2, _ = ledger.evaluate_and_commit(better, lambda p: _make_diag(p, p99=4.2))
        self.assertTrue(ok2)
        self.assertEqual(ledger.best_profile.name, "fifo_80")
        self.assertEqual(ledger.best_score, 4.2)

        # 更差的配置 -> 拒绝并自动回滚保持 fifo_80
        worse = TuningProfile(name="worse_60", gateway_sched_prio=60)
        ok3, _ = ledger.evaluate_and_commit(worse, lambda p: _make_diag(p, p99=7.5))
        self.assertFalse(ok3)
        self.assertEqual(ledger.best_profile.name, "fifo_80")
        self.assertIn("fifo_80", ledger.export_markdown_summary())

    def test_live_mock_mcore_evaluation_through_glassbox_ledger(self) -> None:
        """真实串联 MockMCoreSimulator 跑通白盒评估账本。"""
        prof = TuningProfile(name="mock_baseline", gateway_cpu_cores=(6, 7), gateway_sched_prio=80)
        ledger = ExperimentLedger(prof)

        def eval_mock(p: TuningProfile) -> GlassboxDiagnostics:
            sim = MockMCoreSimulator()
            sim.start()
            try:
                rep = run_benchmark(sim, "mock", frames=40, rate_hz=100)
            finally:
                sim.close()
            return GlassboxDiagnostics(
                profile_name=p.name,
                param_applied_echo=asdict(p),
                saturation_ratio=0.05,
                branch_hit_counts={"safe_stop_tripped": 1 if rep.watchdog_tripped else 0},
                rtt_p50_ms=rep.rtt_p50_ms,
                rtt_p99_ms=rep.rtt_p99_ms,
                drop_count=rep.drop_count,
                watchdog_trip_ms=rep.watchdog_trip_ms,
                slo_passed=rep.slo_passed,
            )

        accepted, diag = ledger.evaluate_and_commit(prof, eval_mock)
        self.assertTrue(accepted, f"Unexpected reject: {diag}")
        self.assertLessEqual(diag.rtt_p99_ms, 15.0)


if __name__ == "__main__":
    unittest.main()
