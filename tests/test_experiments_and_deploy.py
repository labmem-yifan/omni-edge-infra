"""针对 R2/R4 部署工具链、M1.2 D-Cache 模拟器、M2 压测绘图与纯标准库红线的正负向单元测试。"""

from __future__ import annotations

import ast
import inspect
import json
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEPLOY_DIR = ROOT / "model-lab" / "deploy_rdkx5"
M1_2_DIR = ROOT / "experiments" / "m1_2_dcache_mpu"
M2_DIR = ROOT / "experiments" / "m2_container_stress"

for _sub in (DEPLOY_DIR, M1_2_DIR, M2_DIR):
    if str(_sub) not in sys.path:
        sys.path.insert(0, str(_sub))

import dcache_sim_verifier as dcache  # noqa: E402
import gen_ptq_calib as gpc  # noqa: E402
import plot_m2_results as m2plot  # noqa: E402


class ShellScriptsAndDryRunTests(unittest.TestCase):
    def test_shell_scripts_are_pure_lf_and_contain_dry_run_steps(self) -> None:
        convert_sh = DEPLOY_DIR / "convert_bayese.sh"
        stress_sh = M2_DIR / "run_m2_stress.sh"

        for sh in (convert_sh, stress_sh):
            self.assertTrue(sh.is_file(), f"Missing script: {sh}")
            raw = sh.read_bytes()
            self.assertNotIn(b"\r", raw, f"CRLF detected in {sh}")
            text = raw.decode("utf-8")
            self.assertTrue(text.startswith("#!/usr/bin/env bash\n"))
            self.assertIn("set -euo pipefail", text)
            self.assertIn("--dry-run", text)
            self.assertIn("DRY_RUN", text)

        c_text = convert_sh.read_text(encoding="utf-8")
        for token in (
            "gen_ptq_calib.py",
            "--validate-only --validate-yaml",
            "nash-e",
            "bernoulli2",
            "onnxsim",
            "hb_mapper checker --model-type onnx --march bayes-e",
            "hb_mapper makertbin --model-type onnx",
            "hb_perf",
            "convert_report.json",
        ):
            self.assertIn(token, c_text)

        s_text = stress_sh.read_text(encoding="utf-8")
        for token in (
            "baseline_a|fault_b|all",
            "bench_ipc.py",
            "IPC_LOCK",
            "SIGKILL",
            "omni_ai_perception",
            "omni_rt_gateway",
            "dry_run_plan.json",
        ):
            self.assertIn(token, s_text)

        # 在非 Windows POSIX 环境若存在 bash，实跑两个脚本的 --dry-run 流程
        if os.name != "nt" and shutil.which("bash"):
            with tempfile.TemporaryDirectory() as tmp:
                tmp_path = Path(tmp)
                out_c = tmp_path / "out_conv"
                res_c = subprocess.run(
                    [
                        "bash",
                        str(convert_sh),
                        "--config",
                        str(DEPLOY_DIR / "edge_act_bayese.yaml"),
                        "--bundle-dir",
                        str(DEPLOY_DIR),
                        "--out-dir",
                        str(out_c),
                        "--dry-run",
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(res_c.returncode, 0, res_c.stderr)
                conv_rep = json.loads((out_c / "convert_report.json").read_text(encoding="utf-8"))
                self.assertEqual(conv_rep["status"], "DRY_RUN_VALIDATED")
                self.assertEqual(len(conv_rep["planned_steps"]), 4)

                out_s = tmp_path / "out_stress"
                res_s = subprocess.run(
                    [
                        "bash",
                        str(stress_sh),
                        "--mode",
                        "all",
                        "--duration",
                        "5",
                        "--out-dir",
                        str(out_s),
                        "--dry-run",
                    ],
                    capture_output=True,
                    text=True,
                    check=False,
                )
                self.assertEqual(res_s.returncode, 0, res_s.stderr)
                plan = json.loads((out_s / "dry_run_plan.json").read_text(encoding="utf-8"))
                self.assertEqual(plan["status"], "DRY_RUN_READY")


class GenPtqCalibTests(unittest.TestCase):
    def test_generate_valid_npy_v1_f32_and_manifest_for_all_targets(self) -> None:
        targets = ("encoder", "dynamics", "tiny_actor", "edge_act", "ego_rgbd")
        with tempfile.TemporaryDirectory() as tmp:
            for tgt in targets:
                out_dir = Path(tmp) / tgt
                manifest = gpc.generate_calibration_bundle(target=tgt, count=3, seed=42, out_dir=out_dir)
                manifest_file = out_dir / "calib_manifest.json"
                self.assertTrue(manifest_file.is_file())
                loaded_manifest = json.loads(manifest_file.read_text(encoding="utf-8"))
                self.assertEqual(loaded_manifest["target"], tgt)
                self.assertEqual(loaded_manifest["count"], 3)
                self.assertGreater(len(manifest["datasets"]), 0)

                for dir_name, ds_meta in manifest["datasets"].items():
                    expected_shape = tuple(ds_meta["shape"])
                    npy_files = sorted((out_dir / dir_name).glob("*.npy"))
                    self.assertEqual(len(npy_files), 3)
                    for npy_path in npy_files:
                        raw = npy_path.read_bytes()
                        self.assertEqual(raw[:8], b"\x93NUMPY\x01\x00")
                        hlen = struct.unpack("<H", raw[8:10])[0]
                        self.assertEqual((10 + hlen) % 64, 0)
                        header_info = gpc.read_npy_header(npy_path)
                        self.assertEqual(header_info["descr"], "<f4")
                        self.assertEqual(tuple(header_info["shape"]), expected_shape)
                        expected_bytes = 10 + hlen + math.prod(expected_shape) * 4
                        self.assertEqual(len(raw), expected_bytes)

            # 校验 edge_act_bayese.yaml 与 ego_rgbd_bayese.yaml（含磁盘生成的 .npy 联查）
            rep_act = gpc.validate_yaml_config(
                DEPLOY_DIR / "edge_act_bayese.yaml",
                check_calib_files=True,
                calib_base_dir=Path(tmp) / "edge_act",
            )
            self.assertEqual(rep_act["march"], "bayes-e")
            self.assertFalse(rep_act["preprocess_on"])
            self.assertEqual(rep_act["status"], "PASS")

            rep_rgbd = gpc.validate_yaml_config(
                DEPLOY_DIR / "ego_rgbd_bayese.yaml",
                check_calib_files=True,
                calib_base_dir=Path(tmp) / "ego_rgbd",
            )
            self.assertEqual(rep_rgbd["march"], "bayes-e")
            self.assertFalse(rep_rgbd["preprocess_on"])
            self.assertEqual(rep_rgbd["status"], "PASS")

    def test_negative_tiny_actor_conflict_nash_e_and_bad_args(self) -> None:
        # tiny_actor_bayese.yaml 当前 preprocess_on: True + cal_data_type: float32 必须被拦截
        with self.assertRaises(ValueError) as ctx_tiny:
            gpc.validate_yaml_config(DEPLOY_DIR / "tiny_actor_bayese.yaml")
        self.assertIn("preprocess_on=True", str(ctx_tiny.exception))

        with tempfile.TemporaryDirectory() as tmp:
            bad_yaml = Path(tmp) / "bad_nash_e.yaml"
            bad_yaml.write_text(
                "model_parameters:\n"
                '  onnx_model: "m.onnx"\n'
                '  march: "nash-e"\n'
                "input_parameters:\n"
                '  input_name: "image"\n'
                '  input_shape: "1x3x64x64"\n'
                '  input_type_rt: "rgb"\n'
                '  norm_type: "no_preprocess"\n'
                "calibration_parameters:\n"
                '  cal_data_dir: "./calib"\n'
                '  cal_data_type: "float32"\n'
                "  preprocess_on: False\n",
                encoding="utf-8",
            )
            with self.assertRaises(ValueError) as ctx_nash:
                gpc.validate_yaml_config(bad_yaml)
            self.assertIn("bayes-e", str(ctx_nash.exception))

            with self.assertRaises(ValueError):
                gpc.generate_calibration_bundle("encoder", count=0, seed=42, out_dir=Path(tmp) / "o1")
            with self.assertRaises(ValueError):
                gpc.generate_calibration_bundle("encoder", count=-3, seed=42, out_dir=Path(tmp) / "o2")
            with self.assertRaises(ValueError):
                gpc.generate_calibration_bundle("encoder", count=2, seed=-1, out_dir=Path(tmp) / "o3")
            with self.assertRaises(ValueError):
                gpc.generate_calibration_bundle("encoder", count=2, seed=42, out_dir=Path("../escape"))

    def test_negative_quoted_preprocess_on_zero_dim_shape_and_yaml_cal_dir_traversal(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)

            # 1) 带引号字符串 preprocess_on: "True" + cal_data_type: "float32" 必须被拦截
            quoted_bool_yaml = tmp_path / "quoted_true.yaml"
            quoted_bool_yaml.write_text(
                "model_parameters:\n"
                '  onnx_model: "m.onnx"\n'
                '  march: "bayes-e"\n'
                "input_parameters:\n"
                '  input_name: "image"\n'
                '  input_shape: "1x3x64x64"\n'
                '  input_type_rt: "rgb"\n'
                '  norm_type: "data_scale"\n'
                "calibration_parameters:\n"
                '  cal_data_dir: "./calib"\n'
                '  cal_data_type: "float32"\n'
                '  preprocess_on: "True"\n',
                encoding="utf-8",
            )
            with self.assertRaises(ValueError) as ctx_q:
                gpc.validate_yaml_config(quoted_bool_yaml)
            self.assertIn("preprocess_on=True", str(ctx_q.exception))

            # 2) input_shape 存在 0 维度 ("1x3x0x64") 必须被拦截
            zero_dim_yaml = tmp_path / "zero_dim.yaml"
            zero_dim_yaml.write_text(
                "model_parameters:\n"
                '  onnx_model: "m.onnx"\n'
                '  march: "bayes-e"\n'
                "input_parameters:\n"
                '  input_name: "image"\n'
                '  input_shape: "1x3x0x64"\n'
                '  input_type_rt: "rgb"\n'
                '  norm_type: "no_preprocess"\n'
                "calibration_parameters:\n"
                '  cal_data_dir: "./calib"\n'
                '  cal_data_type: "float32"\n'
                "  preprocess_on: False\n",
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                gpc.validate_yaml_config(zero_dim_yaml)

            # 3) YAML 内 cal_data_dir: "../../outside" 路径穿越必须被拦截
            trav_yaml = tmp_path / "trav_cal_dir.yaml"
            trav_yaml.write_text(
                "model_parameters:\n"
                '  onnx_model: "m.onnx"\n'
                '  march: "bayes-e"\n'
                "input_parameters:\n"
                '  input_name: "image"\n'
                '  input_shape: "1x3x64x64"\n'
                '  input_type_rt: "rgb"\n'
                '  norm_type: "no_preprocess"\n'
                "calibration_parameters:\n"
                '  cal_data_dir: "../../outside"\n'
                '  cal_data_type: "float32"\n'
                "  preprocess_on: False\n",
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                gpc.validate_yaml_config(trav_yaml)


class DCacheSimVerifierTests(unittest.TestCase):
    def test_positive_modes_and_static_verification_pass(self) -> None:
        default_sim = dcache.CortexM7CacheSimulator()
        self.assertEqual(default_sim.cache_sets, 256)
        self.assertEqual(inspect.signature(dcache.run_simulation).parameters["cache_sets"].default, 256)

        rep = dcache.run_simulation("all")
        self.assertTrue(rep["bug_repro"]["stale_read_reproduced"])
        self.assertTrue(rep["bug_repro"]["dirty_eviction_reproduced"])
        self.assertGreater(rep["bug_repro"]["dirty_evictions_count"], 0)

        self.assertEqual(rep["sw_cache"]["data_errors"], 0)
        self.assertTrue(rep["sw_cache"]["passed"])

        self.assertEqual(rep["mpu_nocache"]["data_errors"], 0)
        self.assertTrue(rep["mpu_nocache"]["passed"])

        self.assertEqual(rep["dtcm_itcm"]["jitter_cycles"], 0)
        self.assertTrue(rep["dtcm_itcm"]["dtcm_dma_blocked"])
        self.assertTrue(rep["dtcm_itcm"]["passed"])

        static_res = dcache.verify_experiment_files(M1_2_DIR)
        self.assertEqual(static_res["static_gate"], "PASS")
        self.assertIn("CMakeLists.txt", static_res["checked_files"])
        self.assertIn("prj.conf", static_res["checked_files"])
        self.assertIn("boards\\nucleo_h723zg.overlay" if os.name == "nt" else "boards/nucleo_h723zg.overlay", static_res["checked_files"])

        prj_text = (M1_2_DIR / "prj.conf").read_text(encoding="utf-8")
        self.assertIn("CONFIG_NOCACHE_MEMORY=y", prj_text)

        overlay_text = (M1_2_DIR / "boards" / "nucleo_h723zg.overlay").read_text(encoding="utf-8")
        self.assertIn("/delete-node/ partitions;", overlay_text)
        self.assertIn("ATTR_MPU_RAM_NOCACHE", overlay_text)

        c_text = (M1_2_DIR / "src" / "exp_dcache_dma_main.c").read_text(encoding="utf-8")
        self.assertIn("STM32H7_MDMA_CH0_BASE", c_text)
        self.assertIn("evict_scratch[16384]", c_text)

        # 确认 verify_experiment_files 确实强校验 CONFIG_NOCACHE_MEMORY=y 与 MDMA/scratch 符号
        with tempfile.TemporaryDirectory() as tmp:
            clone_dir = Path(tmp) / "m1_2"
            shutil.copytree(M1_2_DIR, clone_dir)
            (clone_dir / "prj.conf").write_text(
                prj_text.replace("CONFIG_NOCACHE_MEMORY=y", "# disabled"), encoding="utf-8"
            )
            with self.assertRaises(ValueError):
                dcache.verify_experiment_files(clone_dir)

    def test_negative_unaligned_invd_and_invalid_inputs(self) -> None:
        neg_rep = dcache.run_simulation("unaligned_neg")
        self.assertTrue(neg_rep["unaligned_neg"]["neighbor_corrupted"])

        sim = dcache.CortexM7CacheSimulator()
        with self.assertRaises(ValueError):
            sim.clean_range(dcache.AXI_SRAM_BASE, 0)
        with self.assertRaises(ValueError):
            sim.invd_range(dcache.AXI_SRAM_BASE, -32)
        with self.assertRaises(ValueError):
            dcache.run_simulation("non_existent_mode")


class PlotM2ResultsTests(unittest.TestCase):
    def test_generate_demo_produces_valid_xml_svgs_and_reports(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            in_dir = Path(tmp) / "in"
            out_dir = Path(tmp) / "out"
            summary = m2plot.run_pipeline(in_dir, out_dir, generate_demo=True, seed=42)
            self.assertEqual(summary["data_source"], "SYNTHETIC_DEMO")

            svg1 = out_dir / "m2_rt_jitter_comparison.svg"
            svg2 = out_dir / "m2_fault_isolation_timeline.svg"
            report_md = out_dir / "m2_report.md"
            summary_json = out_dir / "m2_summary.json"
            for f in (svg1, svg2, report_md, summary_json):
                self.assertTrue(f.is_file(), f"Missing output artifact: {f}")

            for svg_path in (svg1, svg2):
                svg_text = svg_path.read_text(encoding="utf-8")
                self.assertIn("SYNTHETIC_DEMO", svg_text)
                root_el = ET.fromstring(svg_text)
                self.assertTrue(root_el.tag.endswith("svg"))

            parsed_sum = json.loads(summary_json.read_text(encoding="utf-8"))
            self.assertIn("baseline_a", parsed_sum)
            self.assertIn("fault_b", parsed_sum)
            self.assertIn("SYNTHETIC_DEMO", report_md.read_text(encoding="utf-8"))

    def test_negative_empty_dir_missing_logs_corrupt_json_and_nan_inf(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)

            # 1) 空目录
            empty_dir = tmp_path / "empty"
            empty_dir.mkdir()
            with self.assertRaises(FileNotFoundError):
                m2plot.run_pipeline(empty_dir, tmp_path / "out_empty")

            # 2) 缺失关键日志（仅有 fault_events.json）
            missing_dir = tmp_path / "missing_logs"
            missing_dir.mkdir()
            (missing_dir / "fault_events.json").write_text('{"events": []}', encoding="utf-8")
            with self.assertRaises(FileNotFoundError):
                m2plot.run_pipeline(missing_dir, tmp_path / "out_missing")

            # 3) 损坏 JSON
            corrupt_dir = tmp_path / "corrupt_json"
            corrupt_dir.mkdir()
            (corrupt_dir / "baseline_a_metrics.jsonl").write_text("{bad json\n", encoding="utf-8")
            with self.assertRaises(ValueError):
                m2plot.run_pipeline(corrupt_dir, tmp_path / "out_corrupt")

            # 4) 含 NaN / Inf 指标必须拒绝（不得产出假绿灯图表）
            nan_dir = tmp_path / "nan_metrics"
            nan_dir.mkdir()
            (nan_dir / "baseline_a_metrics.jsonl").write_text(
                '{"ts_s": 1.0, "group": "A1_tros_zero_copy", "e2e_latency_ms": NaN, '
                '"rt_jitter_us": 20.0, "ai_cpu_pct": 100.0, "rt_cpu_pct": 5.0}\n',
                encoding="utf-8",
            )
            out_nan = tmp_path / "out_nan"
            with self.assertRaises(ValueError):
                m2plot.run_pipeline(nan_dir, out_nan)
            self.assertFalse((out_nan / "m2_rt_jitter_comparison.svg").exists())

            inf_dir = tmp_path / "inf_metrics"
            inf_dir.mkdir()
            (inf_dir / "baseline_a_metrics.jsonl").write_text(
                '{"ts_s": 1.0, "group": "A1_tros_zero_copy", "e2e_latency_ms": 5.0, '
                '"rt_jitter_us": Infinity, "ai_cpu_pct": 100.0, "rt_cpu_pct": 5.0}\n',
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                m2plot.run_pipeline(inf_dir, tmp_path / "out_inf")

    def test_negative_fault_events_nan_and_string_boolean_rejected(self) -> None:
        valid_b_line = (
            '{"ts_s": 1.0, "phase": "B3_policy_x_kill_ai", "rt_jitter_us": 30.0, '
            '"cma_free_mb": 250.0, "ai_cpu_pct": 0.0, "rt_cpu_pct": 10.0, '
            '"can_drops": 0, "shield_vel_zero": true, "m7_fsm_state": "IDLE_LOCKED"}\n'
        )
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)

            # 1) fault_events.json 含 NaN 必须抛 ValueError
            d_nan = tmp_path / "ev_nan"
            d_nan.mkdir()
            (d_nan / "fault_b_timeline.jsonl").write_text(valid_b_line, encoding="utf-8")
            (d_nan / "fault_events.json").write_text(
                '{"cyclictest_max_us": NaN, "events": []}', encoding="utf-8"
            )
            with self.assertRaises(ValueError):
                m2plot.run_pipeline(d_nan, tmp_path / "out_ev_nan")

            # 2) fault_events.json 事件内布尔字段写成字符串 "false" 必须抛 ValueError
            d_str_bool = tmp_path / "ev_str_bool"
            d_str_bool.mkdir()
            (d_str_bool / "fault_b_timeline.jsonl").write_text(valid_b_line, encoding="utf-8")
            (d_str_bool / "fault_events.json").write_text(
                json.dumps(
                    {
                        "events": [
                            {
                                "ts_s": 1.0,
                                "name": "B3_POLICY_X_SIGKILL_AI",
                                "rt_gateway_survived": "false",
                            }
                        ]
                    }
                ),
                encoding="utf-8",
            )
            with self.assertRaises(ValueError):
                m2plot.run_pipeline(d_str_bool, tmp_path / "out_ev_str_bool")


class NewScriptsStdlibOnlyTests(unittest.TestCase):
    def test_all_new_python_scripts_use_only_stdlib_or_inrepo_stdlib_modules(self) -> None:
        targets = [
            ROOT / "model-lab" / "tools" / "build_notebooks.py",
            ROOT / "model-lab" / "deploy_rdkx5" / "gen_ptq_calib.py",
            ROOT / "experiments" / "m1_2_dcache_mpu" / "dcache_sim_verifier.py",
            ROOT / "experiments" / "m2_container_stress" / "plot_m2_results.py",
            ROOT / "tests" / "test_p0_reproductions.py",
            ROOT / "tests" / "test_model_lab.py",
            ROOT / "tests" / "test_experiments_and_deploy.py",
        ]
        allowed_inrepo_stdlib = {
            "omni_gateway",
            "ops_agent",
            "bench_ipc",
            "candecode",
            "check_all",
            "glassbox_harness",
            "control_service",
            "bpu_readiness_analyzer",
            "cbf_safety_filter",
            "math_ref_verifier",
            "mcap_to_lerobot_bridge",
            "power_thermal_budget",
            "rtc_chunk_scheduler",
            "world_eval_harness",
            "build_notebooks",
            "gen_ptq_calib",
            "dcache_sim_verifier",
            "plot_m2_results",
        }
        allowed_roots = sys.stdlib_module_names | allowed_inrepo_stdlib

        for py_file in targets:
            self.assertTrue(py_file.is_file(), f"Missing target python file: {py_file}")
            tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        root_mod = alias.name.split(".")[0]
                        self.assertIn(root_mod, allowed_roots, f"{py_file}:{node.lineno} disallowed import {alias.name}")
                elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                    root_mod = node.module.split(".")[0]
                    self.assertIn(root_mod, allowed_roots, f"{py_file}:{node.lineno} disallowed from-import {node.module}")
                elif isinstance(node, ast.Call):
                    if isinstance(node.func, ast.Name) and node.func.id == "__import__":
                        if node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str):
                            root_mod = node.args[0].value.split(".")[0]
                            self.assertIn(root_mod, allowed_roots, f"{py_file}:{node.lineno} disallowed __import__({root_mod})")
                    elif (
                        isinstance(node.func, ast.Attribute)
                        and isinstance(node.func.value, ast.Name)
                        and node.func.value.id == "importlib"
                        and node.func.attr == "import_module"
                    ):
                        if node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str):
                            root_mod = node.args[0].value.split(".")[0]
                            self.assertIn(root_mod, allowed_roots, f"{py_file}:{node.lineno} disallowed import_module({root_mod})")


if __name__ == "__main__":
    unittest.main()
