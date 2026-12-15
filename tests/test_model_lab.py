"""针对 model-lab 纯标准库工具、数据飞轮桥接、数学校验与 Colab Notebook 的全量正负向单测。"""

from __future__ import annotations

import ast
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "model-lab" / "tools"))
sys.path.insert(0, str(ROOT / "edge-ros2"))
sys.path.insert(0, str(ROOT / "ops-agent"))

import bpu_readiness_analyzer as bra  # noqa: E402
import cbf_safety_filter as cbf  # noqa: E402
import math_ref_verifier as mrv  # noqa: E402
import mcap_to_lerobot_bridge as bridge  # noqa: E402
import power_thermal_budget as ptb  # noqa: E402
import rtc_chunk_scheduler as rtc  # noqa: E402
import world_eval_harness as weval  # noqa: E402
from omni_gateway.proto import CmdMotionHb, ExecMode, FsmState, TlmChassisFast  # noqa: E402
from ops_agent import BlackboxConfig, TriggeredBlackboxRecorder  # noqa: E402


class BpuReadinessAnalyzerTests(unittest.TestCase):
    def test_default_tracks_and_pruned_tiny_actor_pass_budget(self) -> None:
        reports = {r.model_name: r for r in (bra.analyze_model(s) for s in bra.build_default_track_specs())}
        tiny = reports["Dreamer-Distilled Tiny Edge Actor"]
        self.assertLess(tiny.total_params, 150_000)
        self.assertEqual(tiny.bpu_native_op_ratio, 1.0)
        self.assertTrue(tiny.fits_3gb_container)
        self.assertTrue(tiny.meets_15hz_rdkx5)

        smolvla = reports["SmolVLA-450M Reference"]
        self.assertFalse(smolvla.meets_15hz_rdkx5)
        self.assertGreater(len(smolvla.warnings), 0)

    def test_negative_gru_fallback_and_oom_and_invalid_shapes(self) -> None:
        gru_spec = bra.ModelSpec(
            name="BadGRU",
            track="Negative",
            variant="CPUFallback",
            layers=(bra.LayerSpec("g1", "GRU", (1, 8, 64), (1, 8, 128)),),
            runtime_overhead_mb=3200.0,
        )
        rep = bra.analyze_model(gru_spec)
        self.assertEqual(rep.bpu_native_op_ratio, 0.0)
        self.assertFalse(rep.fits_3gb_container)
        self.assertTrue(any("GRU" in w for w in rep.warnings))
        self.assertTrue(any("3072 MB" in w for w in rep.warnings))

        with self.assertRaises(ValueError):
            bra.LayerSpec("bad", "UnknownOp", (1, 3), (1, 3))
        with self.assertRaises(ValueError):
            bra.LayerSpec("bad_dim", "Linear", (1, 0), (1, 4))


class McapToLeRobotBridgeTests(unittest.TestCase):
    def test_roundtrip_blackbox_to_lerobot_and_rejects_bad_frames(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            dump_dir = Path(tmp) / "dumps"
            out_dir = Path(tmp) / "lerobot_out"
            rec = TriggeredBlackboxRecorder(
                dump_dir, BlackboxConfig(pre_trigger_ms=5000, post_trigger_ms=20, max_memory_bytes=1024 * 1024)
            )
            try:
                tlm = TlmChassisFast(seq_id=1, m_ts_ms=100, echo_cmd_seq=1, vx_act_mm_s=400, wz_act_mrad_s=-300, fsm_state=int(FsmState.ACTIVE))
                cmd = CmdMotionHb(seq_id=1, a_ts_ms=110, vx_mm_s=600, wz_mrad_s=-450, req_state=int(FsmState.ACTIVE), exec_mode=int(ExecMode.SCRIPT))
                rec.ingest(100, "/can/tlm_chassis_fast", tlm.pack())
                rec.ingest(110, "/can/cmd_motion_hb", cmd.pack())
                inc_id = rec.trigger("TEST_BRIDGE", now_ms=120)
                assert inc_id is not None
                rec.ingest(125, "/can/cmd_motion_hb", cmd.pack())
                rec.flush_pending()
            finally:
                rec.close()

            # 故意在 jsonl 追加一条时间戳倒流帧和一条损坏十六进制帧
            jsonl_path = dump_dir / f"{inc_id}.omni_bb.jsonl"
            with jsonl_path.open("a", encoding="utf-8") as fp:
                fp.write(json.dumps({"ts_ms": 50, "topic": "/can/cmd_motion_hb", "payload_hex": "00"}) + "\n")
                fp.write(json.dumps({"ts_ms": 200, "topic": "/can/cmd_motion_hb", "payload_hex": "ZZZZ"}) + "\n")

            stats = bridge.convert_incident_to_lerobot(dump_dir, inc_id, out_dir)
            self.assertEqual(stats.exported_steps, 2)
            self.assertEqual(stats.rejected_non_monotonic, 1)
            self.assertEqual(stats.rejected_corrupted, 1)

            rows = [json.loads(line) for line in (out_dir / "episodes.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
            self.assertEqual(len(rows), 2)
            self.assertAlmostEqual(rows[0]["observation.state"][0], 0.5)
            self.assertAlmostEqual(rows[0]["action"][0], 0.75)

    def test_path_traversal_is_blocked(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                bridge.convert_incident_to_lerobot(Path(tmp), "../../secret", Path(tmp) / "out")
            with self.assertRaises(ValueError):
                bridge.convert_incident_to_lerobot(Path(tmp), "inc/123", Path(tmp) / "out")


class MathVerifierAndRTCSchedulerTests(unittest.TestCase):
    def test_sigreg_shortcut_and_pruning_verifiers(self) -> None:
        sig = mrv.verify_sigreg_anti_collapse()
        self.assertGreater(sig["loss_collapsed"], 10.0 * sig["loss_gaussian"])
        sc = mrv.verify_shortcut_consistency()
        self.assertLess(sc["abs_error"], 1e-9)
        pr = mrv.verify_l1_structured_pruning([[0.01, 0.01], [5.0, -4.0], [0.02, -0.01], [-3.0, 2.0]], 0.5)
        self.assertEqual(pr["keep_indices"], [1, 3])
        self.assertEqual(pr["compression_ratio"], 0.5)

    def test_rtc_scheduler_freeze_blend_and_fail_closed(self) -> None:
        sched = rtc.RealTimeChunkScheduler(
            inference_delay_steps=2, blend_steps=2, max_dvx_per_step=500.0, max_dwz_per_step=500.0, max_chunk_age_ms=100
        )
        # 未提交 chunk 前必须 Fail-Closed 锁零
        out0 = sched.step(0)
        self.assertTrue(out0.stale)
        self.assertEqual(out0.vx_mm_s, 0.0)

        chunk_a = [rtc.ActionStep(400.0, 0.0)] * 6
        chunk_b = [rtc.ActionStep(200.0, 200.0)] * 6
        sched.submit_chunk(chunk_a, issued_at_ms=10)
        self.assertEqual(sched.step(10).source, "ACTIVE_CHUNK")

        # 异步提交新块后，前 2 步 (cursor < 2) 必须冻结旧前缀
        sched.submit_chunk(chunk_b, issued_at_ms=20)
        p1 = sched.step(20)
        self.assertEqual(p1.source, "RTC_FROZEN_PREFIX")
        self.assertEqual(p1.vx_mm_s, 400.0)

        # 越过冻结前缀后进入余弦重叠融合区，再平滑切入新块
        b1 = sched.step(30)
        self.assertEqual(b1.source, "RTC_BLENDED")
        self.assertTrue(200.0 < b1.vx_mm_s < 400.0)

        # 超期未更新 -> Fail-Closed 归零
        stale = sched.step(500)
        self.assertTrue(stale.stale)
        self.assertEqual(stale.source, "CHUNK_STALE")
        self.assertEqual(stale.vx_mm_s, 0.0)

        with self.assertRaises(ValueError):
            rtc.ActionStep(math.nan, 0.0)
        with self.assertRaises(ValueError):
            sched.submit_chunk([], issued_at_ms=10)


class ColabNotebooksStructureTests(unittest.TestCase):
    def test_all_five_notebooks_are_valid_and_rdkx5_compatible(self) -> None:
        nb_dir = ROOT / "model-lab" / "notebooks"
        tracks_dir = ROOT / "model-lab" / "tracks"
        expected = [
            ("01_lewm_sigreg_fast_spatial_shield.ipynb", "track1_lewm_sigreg_fast_shield.py"),
            ("02_shortcut_flow_world_model.ipynb", "track2_shortcut_flow_wm.py"),
            ("03_lerobot_pusht_act_pruning_qat.ipynb", "track3_lerobot_pusht_act_qat.py"),
            ("04_dreamer_cloud_to_tiny_actor.ipynb", "track4_cloud_dreamer_tiny_actor.py"),
            ("05_egocentric_rgbd_rtc_cbf_ood.ipynb", "track5_ego_rgbd_rtc_cbf_ood.py"),
        ]
        for fname, track_fname in expected:
            path = nb_dir / fname
            track_path = tracks_dir / track_fname
            self.assertTrue(path.is_file(), f"Missing notebook {fname}")
            self.assertTrue(track_path.is_file(), f"Missing track script {track_fname}")

            nb = json.loads(path.read_text(encoding="utf-8"))
            self.assertEqual(nb["nbformat"], 4)
            code_cells = [c for c in nb["cells"] if c["cell_type"] == "code"]
            self.assertGreaterEqual(len(code_cells), 2)

            setup_src = "".join(code_cells[0]["source"])
            ast.parse(setup_src.replace("!pip install", "# !pip install"), filename=f"{fname}:setup")
            self.assertIn("OMNI_PROFILE", setup_src)
            self.assertIn("L4_FAST", setup_src)
            self.assertIn("A100_FULL", setup_src)

            main_src = "".join(code_cells[-1]["source"])
            track_src = track_path.read_text(encoding="utf-8")
            self.assertEqual(main_src.rstrip("\n"), track_src.rstrip("\n"))

            for label, src in ((fname, main_src), (track_fname, track_src)):
                ast.parse(src, filename=label)
                # 双档超参切换 + 非法 Profile 拒收检查
                self.assertIn("PROFILE_CONFIGS", src, label)
                self.assertIn("OMNI_PROFILE", src, label)
                self.assertIn("L4_FAST", src, label)
                self.assertIn("A100_FULL", src, label)
                self.assertIn("if PROFILE not in PROFILE_CONFIGS:", src, label)
                self.assertIn("raise ValueError", src, label)
                # 自动对比消融实验
                self.assertIn("def run_ablation_suite", src, label)
                self.assertIn("ablation_results", src, label)
                # 一键打包导出 OpenExplorer 校准集与静态 ONNX
                self.assertIn("def export_openexplorer_bundle", src, label)
                self.assertIn("ZipFile", src, label)
                self.assertIn("bayes-e", src, label)
                self.assertIn("preprocess_on", src, label)
                self.assertIn("opset_version=11", src, label)
                self.assertIn("dynamo=False", src, label)
                self.assertIn("runtime.unassign()", src, label)

    def test_build_notebooks_stdlib_only(self) -> None:
        builder_path = ROOT / "model-lab" / "tools" / "build_notebooks.py"
        self.assertTrue(builder_path.is_file())
        tree = ast.parse(builder_path.read_text(encoding="utf-8"), filename=str(builder_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    root_mod = alias.name.split(".")[0]
                    self.assertIn(root_mod, sys.stdlib_module_names, f"Non-stdlib import: {alias.name}")
            elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                root_mod = node.module.split(".")[0]
                self.assertIn(root_mod, sys.stdlib_module_names, f"Non-stdlib import: {node.module}")

    def test_track5_contains_true_two_step_async_delay(self) -> None:
        track5_src = (ROOT / "model-lab" / "tracks" / "track5_ego_rgbd_rtc_cbf_ood.py").read_text(encoding="utf-8")
        nb5 = json.loads((ROOT / "model-lab" / "notebooks" / "05_egocentric_rgbd_rtc_cbf_ood.ipynb").read_text(encoding="utf-8"))
        nb5_main = "".join([c for c in nb5["cells"] if c["cell_type"] == "code"][-1]["source"])
        for src in (track5_src, nb5_main):
            self.assertIn('"infer_delay_steps": 2', src)
            self.assertIn("INFER_DELAY_STEPS", src)
            self.assertIn("CHUNK_SIZE = 8", src)
            self.assertIn("pending_arrival = step_i + delay", src)
            self.assertIn("if pending_chunk is not None and step_i == pending_arrival:", src)
            self.assertIn("pending_chunk[delay:]", src)
            self.assertIn('"cosine_blend_steps_applied": blend_applied_cnt', src)

        # 确定性验证 CHUNK_SIZE >= INFER_DELAY_STEPS + REPLAN_PERIOD + BLEND_STEPS 确保余弦混合绝非死代码
        chunk_size, delay, period, blend_steps = 8, 2, 4, 2
        self.assertGreaterEqual(chunk_size, delay + period + blend_steps)
        active_len = 0
        active_cursor = 0
        pending_arrival = -1
        blend_applied_cnt = 0
        for step_i in range(16):
            if step_i == pending_arrival:
                old_len = max(0, active_len - active_cursor)
                new_len = chunk_size - delay
                blend_applied_cnt += min(blend_steps, old_len, new_len)
                active_len = new_len
                active_cursor = 0
                pending_arrival = -1
            if step_i % period == 0:
                pending_arrival = step_i + delay
            if active_len > 0:
                active_cursor += 1
        self.assertGreater(blend_applied_cnt, 0)

    def test_track3_track5_flare_pruning_and_track4_bf16_bce_logits(self) -> None:
        t3_src = (ROOT / "model-lab" / "tracks" / "track3_lerobot_pusht_act_qat.py").read_text(encoding="utf-8")
        nb3 = json.loads((ROOT / "model-lab" / "notebooks" / "03_lerobot_pusht_act_pruning_qat.ipynb").read_text(encoding="utf-8"))
        nb3_main = "".join([c for c in nb3["cells"] if c["cell_type"] == "code"][-1]["source"])
        for src in (t3_src, nb3_main):
            self.assertIn("new_flare = nn.Linear(new_hid, new_vis_dim", src)
            self.assertIn("new_flare.weight.copy_(old_flare.weight[vis_idx][:, hid_idx])", src)
            self.assertIn("dst.flare_head.weight.copy_(net.flare_head.weight[prev_idx][:, kh2])", src)
            self.assertIn("dst.flare_head.bias.copy_(net.flare_head.bias[prev_idx])", src)

        t5_src = (ROOT / "model-lab" / "tracks" / "track5_ego_rgbd_rtc_cbf_ood.py").read_text(encoding="utf-8")
        nb5 = json.loads((ROOT / "model-lab" / "notebooks" / "05_egocentric_rgbd_rtc_cbf_ood.ipynb").read_text(encoding="utf-8"))
        nb5_main = "".join([c for c in nb5["cells"] if c["cell_type"] == "code"][-1]["source"])
        for src in (t5_src, nb5_main):
            self.assertIn("new_flare = nn.Linear(new_hid, new_feat_dim", src)
            self.assertIn("new_flare.weight.copy_(old_flare.weight[flat_idx][:, hid_idx])", src)
            self.assertIn("dst.flare_head.weight.copy_(net.flare_head.weight[flat_idx][:, kh2])", src)
            self.assertIn("dst.flare_head.bias.copy_(net.flare_head.bias[flat_idx])", src)

        t4_src = (ROOT / "model-lab" / "tracks" / "track4_cloud_dreamer_tiny_actor.py").read_text(encoding="utf-8")
        nb4 = json.loads((ROOT / "model-lab" / "notebooks" / "04_dreamer_cloud_to_tiny_actor.ipynb").read_text(encoding="utf-8"))
        nb4_main = "".join([c for c in nb4["cells"] if c["cell_type"] == "code"][-1]["source"])
        for src in (t4_src, nb4_main):
            self.assertIn("def imagine_step(self, z, a, return_logits: bool = False):", src)
            self.assertIn("return_logits=True", src)
            self.assertIn("F.binary_cross_entropy_with_logits(c_logits.float(), c.float())", src)
            self.assertNotIn("F.binary_cross_entropy(", src)


class CBFSafetyFilterAndWorldEvalTests(unittest.TestCase):
    def test_cbf_beats_scalar_shield_on_dynamic_oncoming_obstacle(self) -> None:
        res = cbf.run_scalar_vs_cbf_benchmark()
        self.assertGreater(res["scalar_shield_1d"]["collisions"], 0)
        self.assertEqual(res["cbf_filter_2d"]["collisions"], 0)
        self.assertGreater(res["cbf_filter_2d"]["min_clearance_m"], 0.0)

    def test_cbf_fail_closed_on_nan_and_infeasible_squeeze(self) -> None:
        flt = cbf.CBFSafetyFilter()
        bad = flt.filter_command(0.0, 0.0, math.nan, 0.5, 0.0, [])
        self.assertFalse(bad.feasible)
        self.assertEqual((bad.vx_m_s, bad.wz_rad_s), (0.0, 0.0))
        self.assertEqual(bad.reason, "FAIL_CLOSED_NON_FINITE_INPUT")

        # 前后夹击且极端高速逼近 -> 交集不可行，必 Fail-Closed 锁零
        squeeze = [
            cbf.DynamicObstacle(0.25, 0.0, vx_m_s=-5.0, radius_m=0.15),
            cbf.DynamicObstacle(-0.25, 0.0, vx_m_s=5.0, radius_m=0.15),
        ]
        inf_dec = flt.filter_command(0.0, 0.0, 0.0, 0.5, 0.0, squeeze)
        self.assertFalse(inf_dec.feasible)
        self.assertEqual((inf_dec.vx_m_s, inf_dec.wz_rad_s), (0.0, 0.0))

        with self.assertRaises(ValueError):
            cbf.DynamicObstacle(0.0, 0.0, radius_m=0.0)

    def test_world_eval_catches_hallucination_and_summarizes_ood(self) -> None:
        suite = weval.build_libero_pro_ood_suite()
        gt, wm_good, wm_bad = [], [], []
        for idx, pname in enumerate(("weak", "mid", "strong")):
            for sc in suite:
                succ = (idx == 2) or (idx == 1 and not sc.is_ood)
                coll = (idx == 0) or (idx == 1 and sc.is_ood)
                dist = 0.1 if succ else 0.7
                gt.append(weval.PolicyRolloutOutcome(pname, sc.scenario_id, succ, coll, dist, 0.4))
                wm_good.append(weval.PolicyRolloutOutcome(pname, sc.scenario_id, succ, coll, dist, 0.35))
                wm_bad.append(weval.PolicyRolloutOutcome(pname, sc.scenario_id, True, False, 0.1, 0.001))

        rep_ok = weval.audit_world_model_evaluator("Good", gt, wm_good)
        self.assertTrue(rep_ok.audit_passed)
        self.assertGreaterEqual(rep_ok.spearman_rank_corr, 0.99)

        rep_bad = weval.audit_world_model_evaluator("Bad", gt, wm_bad)
        self.assertFalse(rep_bad.audit_passed)
        self.assertIn("SUSPECT_WM_HALLUCINATION", rep_bad.flags)
        self.assertIn("ACTION_CAUSALITY_COLLAPSE", rep_bad.flags)

        ood_sum = weval.summarize_ood_degradation(suite, gt, "Sim")["Sim"]
        self.assertEqual(ood_sum["mid"]["id_success_rate"], 1.0)
        self.assertEqual(ood_sum["mid"]["ood_success_rate"], 0.0)
        self.assertEqual(ood_sum["mid"]["ood_drop"], 1.0)


class PowerThermalBudgetAndKBTests(unittest.TestCase):
    def test_default_power_thermal_scenarios_and_humanoid_share(self) -> None:
        reports = {r.scenario_name: r for r in ptb.build_default_scenarios()}
        self.assertEqual(len(reports), 8)
        for rep in reports.values():
            self.assertGreater(rep.runtime_hours, 0.5)
            self.assertLess(rep.runtime_hours, 12.0)
            self.assertLess(rep.steady_soc_temp_c, 120.0)

        amr_x5 = reports["2. Wheeled AMR + RDK X5 (M1-M3, 25C)"]
        amr_orin25 = reports["4. Wheeled AMR + Orin Nano 25W (25C)"]
        self.assertGreater(amr_x5.runtime_hours, amr_orin25.runtime_hours)
        self.assertGreater(amr_orin25.compute_share_pct, amr_x5.compute_share_pct)
        self.assertFalse(amr_x5.thermal_throttled)

        full_hum = reports["8. Full Humanoid + Thor 75W (Active Cool)"]
        self.assertGreater(full_hum.actuator_share_pct, 60.0)
        self.assertFalse(full_hum.slo_violated)

    def test_thermal_throttling_triggers_slo_violation_and_brownout_detection(self) -> None:
        bodies = ptb.build_embodiment_catalog()
        chips = ptb.build_compute_catalog()

        hot_rep = ptb.evaluate_power_thermal(
            bodies["OmniEdge Wheeled AMR (M1-M3)"],
            chips["Jetson Orin Nano Super (25W MAXN)"],
            ambient_c=40.0,
        )
        self.assertTrue(hot_rep.thermal_throttled)
        self.assertTrue(hot_rep.slo_violated)
        self.assertGreater(hot_rep.effective_infer_ms, hot_rep.control_slo_ms)
        self.assertIn("DVFS_THERMAL_THROTTLE", hot_rep.warnings)
        self.assertIn("CONTROL_SLO_VIOLATION", hot_rep.warnings)

        # 低放电倍率电芯遇到高堵转峰值负载时，必须准确检出 Brownout 风险
        weak_pack = ptb.EmbodimentProfile(
            name="WeakCellTestBody",
            body_class="wheeled_amr",
            battery_wh=148.0,
            bus_voltage_v=14.8,
            usable_dod=0.85,
            dcdc_efficiency=0.90,
            actuator_avg_w=22.0,
            actuator_peak_stall_w=150.0,
            sensor_comms_w=5.5,
            mcu_tcb_w=1.2,
            enclosure_r_theta_c_per_w=2.1,
            ambient_temp_c=25.0,
            control_slo_ms=20.0,
            max_battery_discharge_c=0.8,
        )
        brownout_rep = ptb.evaluate_power_thermal(weak_pack, chips["RDK X5 (8GB / bayes-e 10T)"])
        self.assertTrue(brownout_rep.brownout_risk)
        self.assertIn("STALL_BROWNOUT_RISK", brownout_rep.warnings)

    def test_invalid_power_thermal_inputs_rejected(self) -> None:
        bodies = ptb.build_embodiment_catalog()
        chips = ptb.build_compute_catalog()
        amr = bodies["OmniEdge Wheeled AMR (M1-M3)"]
        x5 = chips["RDK X5 (8GB / bayes-e 10T)"]

        with self.assertRaises(ValueError):
            ptb.EmbodimentProfile(
                name="ZeroBat",
                body_class="wheeled_amr",
                battery_wh=0.0,
                bus_voltage_v=14.8,
                usable_dod=0.85,
                dcdc_efficiency=0.90,
                actuator_avg_w=10.0,
                actuator_peak_stall_w=20.0,
                sensor_comms_w=2.0,
                mcu_tcb_w=1.0,
                enclosure_r_theta_c_per_w=2.0,
                ambient_temp_c=25.0,
                control_slo_ms=20.0,
                max_battery_discharge_c=2.0,
            )
        with self.assertRaises(ValueError):
            ptb.EmbodimentProfile(
                name="BadEff",
                body_class="wheeled_amr",
                battery_wh=100.0,
                bus_voltage_v=14.8,
                usable_dod=0.85,
                dcdc_efficiency=1.2,
                actuator_avg_w=10.0,
                actuator_peak_stall_w=20.0,
                sensor_comms_w=2.0,
                mcu_tcb_w=1.0,
                enclosure_r_theta_c_per_w=2.0,
                ambient_temp_c=25.0,
                control_slo_ms=20.0,
                max_battery_discharge_c=2.0,
            )
        with self.assertRaises(ValueError):
            ptb.EmbodimentProfile(
                name="BadDod",
                body_class="wheeled_amr",
                battery_wh=100.0,
                bus_voltage_v=14.8,
                usable_dod=1.5,
                dcdc_efficiency=0.9,
                actuator_avg_w=10.0,
                actuator_peak_stall_w=20.0,
                sensor_comms_w=2.0,
                mcu_tcb_w=1.0,
                enclosure_r_theta_c_per_w=2.0,
                ambient_temp_c=25.0,
                control_slo_ms=20.0,
                max_battery_discharge_c=2.0,
            )
        with self.assertRaises(ValueError):
            ptb.EmbodimentProfile(
                name="BadVolt",
                body_class="wheeled_amr",
                battery_wh=100.0,
                bus_voltage_v=-12.0,
                usable_dod=0.85,
                dcdc_efficiency=0.9,
                actuator_avg_w=10.0,
                actuator_peak_stall_w=20.0,
                sensor_comms_w=2.0,
                mcu_tcb_w=1.0,
                enclosure_r_theta_c_per_w=2.0,
                ambient_temp_c=25.0,
                control_slo_ms=20.0,
                max_battery_discharge_c=2.0,
            )
        with self.assertRaises(ValueError):
            ptb.evaluate_power_thermal(amr, x5, active_cooling_factor=0.0)
        with self.assertRaises(ValueError):
            ptb.evaluate_power_thermal(amr, x5, ambient_c=math.nan)

    def test_knowledge_base_files_exist_and_contain_tradeoffs(self) -> None:
        kb_dir = ROOT / "docs" / "kb"
        expected_all = [
            "README.md",
            "01-industry-big-picture-2026.md",
            "02-omni-incarnation-theory-and-boundaries.md",
            "03-power-thermal-electrical-engineering.md",
            "03b-power-thermal-simulation-matrix.md",
            "04-productization-bottlenecks-and-safety-cert.md",
            "05-omni-architecture-evolution-blueprint.md",
            "06-current-hardware-landing-playbook.md",
        ]
        for fname in expected_all:
            fpath = kb_dir / fname
            self.assertTrue(fpath.is_file(), f"Missing KB file: {fname}")
            text = fpath.read_text(encoding="utf-8")
            self.assertGreater(len(text), 400, f"KB file unexpectedly short: {fname}")
            if fname.startswith(("01-", "02-", "03-", "04-", "05-", "06-")):
                self.assertTrue(
                    ("权衡" in text) or ("Trade-off" in text),
                    f"Missing Design Trade-off section in {fname}",
                )


if __name__ == "__main__":
    unittest.main()
