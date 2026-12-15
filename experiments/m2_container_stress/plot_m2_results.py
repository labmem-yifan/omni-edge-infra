#!/usr/bin/env python3
"""M2 RDK X5 三容器隔离压测指标解析与纯标准库矢量 SVG 绘图工具。

约束与防错：
  1. 严格纯 Python 3.12 标准库零第三方依赖（不导入 numpy / matplotlib）；
  2. 对空目录、缺失文件、损坏 JSON/CSV、含 NaN/Inf/负值指标全部显式抛 ValueError / FileNotFoundError，
     绝不静默跳过或画出假绿灯图；
  3. `--generate-demo` 仅用于离线全链路验证，所有产物显式标注 `SYNTHETIC_DEMO` 标签防止与真机数据混淆。
"""

from __future__ import annotations

import argparse
import csv
import html
import json
import math
import random
import sys
from pathlib import Path
from typing import Any


def validate_safe_path(raw: str | Path, label: str = "path") -> Path:
    text = str(raw)
    if not text or "\x00" in text:
        raise ValueError(f"非法 {label}: 路径为空或包含空字节")
    p = Path(text)
    if ".." in p.parts:
        raise ValueError(f"非法 {label} ({text}): 禁止包含 '..' 路径穿越片段")
    return p


def _reject_nonfinite_json_constant(const: str) -> Any:
    """严格拒绝 JSON 中的 NaN / Infinity / -Infinity 非标准浮点常量。"""
    raise ValueError(f"检测到非法非有限 JSON 常量: {const!r}")


def _require_bool(val: Any, field: str, source: str) -> bool:
    """严格校验布尔字段类型，禁止 bool('false') == True 假阳性放行。"""
    if not isinstance(val, bool):
        raise ValueError(f"{source} 字段 {field} 必须为 JSON 布尔值 (true/false)，收到 {val!r}")
    return val


def _require_finite_nonneg(val: Any, field: str, source: str) -> float:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError(f"{source} 字段 {field} 必须为数值，收到 {val!r}")
    fval = float(val)
    if not math.isfinite(fval) or fval < 0.0:
        raise ValueError(f"{source} 字段 {field} 非法 (NaN/Inf/负值): {val!r}")
    return fval


def percentile(sorted_vals: list[float], q: float) -> float:
    if not sorted_vals:
        raise ValueError("空序列无法计算分位数")
    if len(sorted_vals) == 1:
        return sorted_vals[0]
    pos = (len(sorted_vals) - 1) * q
    lo = int(math.floor(pos))
    hi = int(math.ceil(pos))
    if lo == hi:
        return sorted_vals[lo]
    frac = pos - lo
    return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac


def compute_stats(values: list[float], label: str) -> dict[str, float]:
    if not values:
        raise ValueError(f"指标 {label} 样本为空")
    s = sorted(values)
    return {
        "count": float(len(s)),
        "min": round(s[0], 3),
        "p50": round(percentile(s, 0.50), 3),
        "p95": round(percentile(s, 0.95), 3),
        "p99": round(percentile(s, 0.99), 3),
        "max": round(s[-1], 3),
        "mean": round(sum(s) / len(s), 3),
    }


def _load_records(jsonl_path: Path, csv_path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    if jsonl_path.is_file():
        lines = jsonl_path.read_text(encoding="utf-8").splitlines()
        for lineno, line in enumerate(lines, start=1):
            stripped = line.strip()
            if not stripped:
                continue
            try:
                obj = json.loads(stripped, parse_constant=_reject_nonfinite_json_constant)
            except json.JSONDecodeError as exc:
                raise ValueError(f"{jsonl_path}:{lineno} JSON 解析失败: {exc}") from exc
            if not isinstance(obj, dict):
                raise ValueError(f"{jsonl_path}:{lineno} 必须为 JSON 对象")
            rows.append(obj)
        if not rows:
            raise ValueError(f"{jsonl_path} 不包含任何有效数据行")
        return rows

    if csv_path.is_file():
        with csv_path.open("r", encoding="utf-8", newline="") as fp:
            reader = csv.DictReader(fp)
            for idx, row in enumerate(reader, start=2):
                parsed: dict[str, Any] = {}
                for k, v in row.items():
                    if v is None:
                        continue
                    vs = v.strip()
                    if vs.lower() in ("true", "false"):
                        parsed[k] = vs.lower() == "true"
                    else:
                        try:
                            parsed[k] = float(vs)
                        except ValueError:
                            parsed[k] = vs
                rows.append(parsed)
        if not rows:
            raise ValueError(f"{csv_path} 不包含任何有效 CSV 数据行")
        return rows

    return []


def generate_demo_dataset(out_dir: Path, seed: int = 42) -> None:
    """生成离线模拟压测数据集，用于验证全链路统计与矢量 SVG 输出。"""
    if seed < 0:
        raise ValueError(f"seed 必须 >= 0，收到 {seed}")
    rng = random.Random(seed)
    out_dir.mkdir(parents=True, exist_ok=True)

    # 1) 实验 A：TROS.B 零拷贝 (A1) vs 跨容器标准 Image 拷贝 (A2)
    a_rows: list[dict[str, Any]] = []
    for sec in range(1, 31):
        a_rows.append(
            {
                "ts_s": float(sec),
                "group": "A1_tros_zero_copy",
                "e2e_latency_ms": round(7.2 + rng.gauss(0.0, 0.55) + (1.4 if sec % 13 == 0 else 0.0), 3),
                "rt_jitter_us": round(max(12.0, 34.0 + rng.gauss(0.0, 6.0) + (11.0 if sec == 19 else 0.0)), 2),
                "ai_cpu_pct": round(118.0 + rng.gauss(0.0, 5.0), 2),
                "rt_cpu_pct": round(6.1 + rng.gauss(0.0, 0.6), 2),
                "rt_page_faults": 0,
                "dropped_frames": 0,
            }
        )
    for sec in range(1, 31):
        a_rows.append(
            {
                "ts_s": float(sec),
                "group": "A2_ros_image_copy",
                "e2e_latency_ms": round(29.5 + rng.gauss(0.0, 3.8) + (12.0 if sec % 9 == 0 else 0.0), 3),
                "rt_jitter_us": round(max(30.0, 142.0 + rng.gauss(0.0, 28.0) + (95.0 if sec == 14 else 0.0)), 2),
                "ai_cpu_pct": round(246.0 + rng.gauss(0.0, 14.0), 2),
                "rt_cpu_pct": round(49.5 + rng.gauss(0.0, 5.5), 2),
                "rt_page_faults": 2 if sec % 6 == 0 else 0,
                "dropped_frames": 1 if sec % 10 == 0 else 0,
            }
        )
    (out_dir / "baseline_a_metrics.jsonl").write_text(
        "\n".join(json.dumps(r, ensure_ascii=False) for r in a_rows) + "\n", encoding="utf-8"
    )

    # 2) 实验 B：10 TOPS BPU 满载 + 20MB 写卡 + 策略 X (杀 AI) + 策略 Y (杀 RT)
    b_rows: list[dict[str, Any]] = []
    phases = [
        ("B1_bpu_load", 10, 315.0, 10.5, 248.0, 96.0, 0.0, False, "ACTIVE", 41.0),
        ("B2_blackbox_burst", 8, 322.0, 11.2, 206.0, 98.0, 20.4, False, "ACTIVE", 48.0),
        ("B3_policy_x_kill_ai", 8, 0.0, 9.8, 258.0, 0.0, 14.2, True, "IDLE_LOCKED", 44.0),
        ("B4_policy_y_kill_rt", 4, 0.0, 0.0, 260.0, 0.0, 2.1, True, "SAFE_STOP", 0.0),
    ]
    t_cur = 0.0
    for phase, n_pts, ai_base, rt_base, cma_base, bpu_base, io_base, shield_z, fsm, jit_base in phases:
        for step in range(n_pts):
            t_cur += 1.0
            jit = 0.0 if jit_base == 0.0 else max(15.0, jit_base + rng.gauss(0.0, 6.5) + (14.0 if step == 3 else 0.0))
            b_rows.append(
                {
                    "ts_s": t_cur,
                    "phase": phase,
                    "rt_jitter_us": round(jit, 2),
                    "can_drops": 0,
                    "cma_free_mb": round(max(120.0, cma_base + rng.gauss(0.0, 4.0) - (12.0 if phase == "B2_blackbox_burst" and step == 2 else 0.0)), 2),
                    "ai_cpu_pct": 0.0 if ai_base == 0.0 else round(max(0.0, ai_base + rng.gauss(0.0, 9.0)), 2),
                    "rt_cpu_pct": 0.0 if rt_base == 0.0 else round(max(0.0, rt_base + rng.gauss(0.0, 0.8)), 2),
                    "bpu_util_pct": 0.0 if bpu_base == 0.0 else round(min(100.0, bpu_base + rng.gauss(0.0, 1.5)), 1),
                    "ops_io_mb_s": round(max(0.0, io_base + rng.gauss(0.0, 1.0)), 2),
                    "shield_vel_zero": shield_z,
                    "m7_fsm_state": fsm,
                }
            )
    (out_dir / "fault_b_timeline.jsonl").write_text(
        "\n".join(json.dumps(r, ensure_ascii=False) for r in b_rows) + "\n", encoding="utf-8"
    )

    events = {
        "data_source": "SYNTHETIC_DEMO",
        "cyclictest_max_us": 52.0,
        "events": [
            {"ts_s": 11.0, "name": "B2_OPS_BLACKBOX_20MB_BURST", "detail": "20MB atomic .mcap write"},
            {"ts_s": 19.0, "name": "B3_POLICY_X_SIGKILL_AI", "rt_gateway_survived": True, "recovery_ms": 84.0},
            {"ts_s": 27.0, "name": "B4_POLICY_Y_SIGKILL_RT", "m7_safe_stop_ms": 208.6},
        ],
    }
    (out_dir / "fault_events.json").write_text(json.dumps(events, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def analyze_stress_directory(input_dir: Path) -> dict[str, Any]:
    if not input_dir.is_dir():
        raise FileNotFoundError(f"找不到压测输入目录: {input_dir}")

    a_rows = _load_records(input_dir / "baseline_a_metrics.jsonl", input_dir / "baseline_a_metrics.csv")
    b_rows = _load_records(input_dir / "fault_b_timeline.jsonl", input_dir / "fault_b_timeline.csv")
    if not a_rows and not b_rows:
        raise FileNotFoundError(
            f"{input_dir} 内未找到 baseline_a_metrics.jsonl/csv 或 fault_b_timeline.jsonl/csv"
        )

    events_path = input_dir / "fault_events.json"
    events_obj: dict[str, Any] = {}
    if events_path.is_file():
        try:
            events_obj = json.loads(events_path.read_text(encoding="utf-8"), parse_constant=_reject_nonfinite_json_constant)
        except json.JSONDecodeError as exc:
            raise ValueError(f"{events_path} JSON 损坏: {exc}") from exc
        if not isinstance(events_obj, dict):
            raise ValueError(f"{events_path} 根结构必须为 JSON 对象")
        if events_obj.get("cyclictest_max_us") is not None:
            _require_finite_nonneg(events_obj["cyclictest_max_us"], "cyclictest_max_us", "fault_events.json")

    is_demo = str(events_obj.get("data_source", "")).upper() == "SYNTHETIC_DEMO"

    baseline_a_summary: dict[str, Any] = {}
    if a_rows:
        grouped: dict[str, list[dict[str, Any]]] = {}
        for idx, row in enumerate(a_rows, start=1):
            src = f"baseline_a[{idx}]"
            grp = str(row.get("group", "")).strip()
            if not grp:
                raise ValueError(f"{src} 缺少 group 字段")
            _require_finite_nonneg(row.get("ts_s"), "ts_s", src)
            row["_e2e"] = _require_finite_nonneg(row.get("e2e_latency_ms"), "e2e_latency_ms", src)
            row["_jit"] = _require_finite_nonneg(row.get("rt_jitter_us"), "rt_jitter_us", src)
            row["_ai_cpu"] = _require_finite_nonneg(row.get("ai_cpu_pct"), "ai_cpu_pct", src)
            row["_rt_cpu"] = _require_finite_nonneg(row.get("rt_cpu_pct"), "rt_cpu_pct", src)
            row["_drops"] = int(_require_finite_nonneg(row.get("dropped_frames", 0), "dropped_frames", src))
            row["_pf"] = int(_require_finite_nonneg(row.get("rt_page_faults", 0), "rt_page_faults", src))
            grouped.setdefault(grp, []).append(row)

        for grp, grows in grouped.items():
            baseline_a_summary[grp] = {
                "e2e_latency_ms": compute_stats([r["_e2e"] for r in grows], f"{grp}.e2e_latency_ms"),
                "rt_jitter_us": compute_stats([r["_jit"] for r in grows], f"{grp}.rt_jitter_us"),
                "ai_cpu_mean_pct": round(sum(r["_ai_cpu"] for r in grows) / len(grows), 2),
                "rt_cpu_mean_pct": round(sum(r["_rt_cpu"] for r in grows) / len(grows), 2),
                "dropped_frames": sum(r["_drops"] for r in grows),
                "rt_page_faults": sum(r["_pf"] for r in grows),
            }

    fault_b_summary: dict[str, Any] = {}
    parsed_b_rows: list[dict[str, Any]] = []
    if b_rows:
        by_phase: dict[str, list[dict[str, Any]]] = {}
        prev_ts = -1.0
        for idx, row in enumerate(b_rows, start=1):
            src = f"fault_b[{idx}]"
            phase = str(row.get("phase", "")).strip()
            if not phase:
                raise ValueError(f"{src} 缺少 phase 字段")
            ts_s = _require_finite_nonneg(row.get("ts_s"), "ts_s", src)
            if ts_s < prev_ts:
                raise ValueError(f"{src} 时间戳倒流: {ts_s} < {prev_ts}")
            prev_ts = ts_s

            jit = _require_finite_nonneg(row.get("rt_jitter_us"), "rt_jitter_us", src)
            cma = _require_finite_nonneg(row.get("cma_free_mb"), "cma_free_mb", src)
            ai_cpu = _require_finite_nonneg(row.get("ai_cpu_pct"), "ai_cpu_pct", src)
            rt_cpu = _require_finite_nonneg(row.get("rt_cpu_pct"), "rt_cpu_pct", src)
            drops = int(_require_finite_nonneg(row.get("can_drops", 0), "can_drops", src))

            shield_raw = row.get("shield_vel_zero", False)
            shield_zero = _require_bool(shield_raw, "shield_vel_zero", src)
            norm_row = {
                "ts_s": ts_s,
                "phase": phase,
                "rt_jitter_us": jit,
                "cma_free_mb": cma,
                "ai_cpu_pct": ai_cpu,
                "rt_cpu_pct": rt_cpu,
                "can_drops": drops,
                "shield_vel_zero": shield_zero,
                "m7_fsm_state": str(row.get("m7_fsm_state", "")),
            }
            parsed_b_rows.append(norm_row)
            by_phase.setdefault(phase, []).append(norm_row)

        phase_stats: dict[str, Any] = {}
        for phase, prows in by_phase.items():
            # B4 阶段 rt-gateway 已被 kill，抖动为 0 仅作阶段标注
            phase_stats[phase] = {
                "rt_jitter_us": compute_stats([r["rt_jitter_us"] for r in prows], f"{phase}.rt_jitter_us"),
                "can_drops": sum(r["can_drops"] for r in prows),
                "cma_free_min_mb": round(min(r["cma_free_mb"] for r in prows), 2),
                "ai_cpu_mean_pct": round(sum(r["ai_cpu_pct"] for r in prows) / len(prows), 2),
                "rt_cpu_mean_pct": round(sum(r["rt_cpu_pct"] for r in prows) / len(prows), 2),
            }

        policy_x_rec_ms = None
        policy_y_stop_ms = None
        rt_survived = True
        for idx, ev in enumerate(events_obj.get("events", []), start=1):
            if not isinstance(ev, dict):
                raise ValueError(f"fault_events.json events[{idx}] 必须为 JSON 对象")
            ev_ts = ev.get("ts_s")
            if ev_ts is not None:
                _require_finite_nonneg(ev_ts, "event.ts_s", "fault_events.json")
            if "m7_watchdog_tripped" in ev and ev["m7_watchdog_tripped"] is not None:
                _require_bool(ev["m7_watchdog_tripped"], "m7_watchdog_tripped", f"fault_events.json:events[{idx}]")
            if ev.get("name") == "B3_POLICY_X_SIGKILL_AI":
                if "rt_gateway_survived" in ev:
                    rt_survived = _require_bool(ev["rt_gateway_survived"], "rt_gateway_survived", f"fault_events.json:events[{idx}]")
                if ev.get("recovery_ms") is not None:
                    policy_x_rec_ms = _require_finite_nonneg(ev["recovery_ms"], "recovery_ms", "fault_events.json")
            if ev.get("name") == "B4_POLICY_Y_SIGKILL_RT" and ev.get("m7_safe_stop_ms") is not None:
                policy_y_stop_ms = _require_finite_nonneg(ev["m7_safe_stop_ms"], "m7_safe_stop_ms", "fault_events.json")

        fault_b_summary = {
            "phases": phase_stats,
            "cma_free_min_mb": round(min(r["cma_free_mb"] for r in parsed_b_rows), 2),
            "total_can_drops": sum(r["can_drops"] for r in parsed_b_rows),
            "policy_x_rt_survived": rt_survived,
            "policy_x_recovery_ms": policy_x_rec_ms,
            "policy_y_m7_safe_stop_ms": policy_y_stop_ms,
            "events": events_obj.get("events", []),
            "timeline_rows": parsed_b_rows,
        }

    return {
        "schema_version": "omni-m2-stress/v1",
        "data_source": "SYNTHETIC_DEMO" if is_demo else "MEASURED_LOGS",
        "baseline_a": baseline_a_summary,
        "fault_b": {k: v for k, v in fault_b_summary.items() if k != "timeline_rows"},
        "_timeline_rows": parsed_b_rows,
    }


def render_jitter_comparison_svg(summary: dict[str, Any], out_svg: Path) -> None:
    """纯标准库生成分组 RT 抖动箱线图 + 实验 A 零拷贝性能对比柱状图 (SVG 1.1)。"""
    w, h = 980, 520
    tag = summary["data_source"]
    ba = summary.get("baseline_a", {})
    fb_phases = summary.get("fault_b", {}).get("phases", {})

    box_series: list[tuple[str, dict[str, float], str]] = []
    if "A1_tros_zero_copy" in ba:
        box_series.append(("A1 Zero-Copy", ba["A1_tros_zero_copy"]["rt_jitter_us"], "#0f766e"))
    if "A2_ros_image_copy" in ba:
        box_series.append(("A2 Image Copy", ba["A2_ros_image_copy"]["rt_jitter_us"], "#dc2626"))
    for key, lbl, col in (
        ("B1_bpu_load", "B1 BPU 10T", "#2563eb"),
        ("B2_blackbox_burst", "B2 +20MB IO", "#7c3aed"),
        ("B3_policy_x_kill_ai", "B3 Kill AI", "#059669"),
    ):
        if key in fb_phases:
            box_series.append((lbl, fb_phases[key]["rt_jitter_us"], col))

    if not box_series:
        raise ValueError("缺少可用于绘制 m2_rt_jitter_comparison.svg 的抖动序列")

    max_jit = max(max(s["max"] for _, s, _ in box_series), 100.0) * 1.15
    lx0, ly0, lw, lh = 70, 95, 430, 340

    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        '<rect width="100%" height="100%" fill="#f8fafc"/>',
        f'<text x="36" y="40" font-family="Segoe UI, Arial, sans-serif" font-size="20" font-weight="700" fill="#0f172a">M2 RDK X5 Real-Time Jitter &amp; TROS.B Zero-Copy Comparison [{html.escape(tag)}]</text>',
        '<text x="36" y="64" font-family="Segoe UI, Arial, sans-serif" font-size="13" fill="#475569">Left: RT-Gateway 100Hz Jitter (min / p50-p95 box / p99 diamond / max whisker) | Right: A1 vs A2 E2E Latency &amp; RT CPU</text>',
        f'<rect x="{lx0}" y="{ly0}" width="{lw}" height="{lh}" fill="#ffffff" stroke="#cbd5e1" rx="6"/>',
        f'<text x="{lx0 + lw/2:.1f}" y="{ly0 - 12}" text-anchor="middle" font-family="Segoe UI, Arial, sans-serif" font-size="14" font-weight="600" fill="#1e293b">RT-Gateway 100Hz Jitter Distribution (us)</text>',
    ]

    # 网格与 Y 轴刻度
    for step in range(5):
        val = max_jit * step / 4.0
        yy = ly0 + lh - (val / max_jit) * lh
        parts.append(f'<line x1="{lx0}" y1="{yy:.1f}" x2="{lx0 + lw}" y2="{yy:.1f}" stroke="#e2e8f0" stroke-dasharray="3,3"/>')
        parts.append(f'<text x="{lx0 - 8}" y="{yy + 4:.1f}" text-anchor="end" font-family="monospace" font-size="11" fill="#475569">{val:.0f}</text>')

    # 200 us 参考警示线
    if 200.0 <= max_jit:
        y200 = ly0 + lh - (200.0 / max_jit) * lh
        parts.append(f'<line x1="{lx0}" y1="{y200:.1f}" x2="{lx0 + lw}" y2="{y200:.1f}" stroke="#f59e0b" stroke-width="1.5" stroke-dasharray="6,4"/>')
        parts.append(f'<text x="{lx0 + lw - 6}" y="{y200 - 5:.1f}" text-anchor="end" font-family="Segoe UI, Arial, sans-serif" font-size="10" fill="#b45309">200 us guard band</text>')

    col_w = lw / len(box_series)
    for idx, (lbl, st, color) in enumerate(box_series):
        cx = lx0 + col_w * (idx + 0.5)
        y_min = ly0 + lh - (st["min"] / max_jit) * lh
        y_p50 = ly0 + lh - (st["p50"] / max_jit) * lh
        y_p95 = ly0 + lh - (st["p95"] / max_jit) * lh
        y_p99 = ly0 + lh - (st["p99"] / max_jit) * lh
        y_max = ly0 + lh - (st["max"] / max_jit) * lh

        box_top = min(y_p50, y_p95)
        box_h = max(4.0, abs(y_p50 - y_p95))
        parts.append(f'<line x1="{cx:.1f}" y1="{y_max:.1f}" x2="{cx:.1f}" y2="{y_min:.1f}" stroke="{color}" stroke-width="2"/>')
        parts.append(f'<line x1="{cx - 10:.1f}" y1="{y_max:.1f}" x2="{cx + 10:.1f}" y2="{y_max:.1f}" stroke="{color}" stroke-width="2"/>')
        parts.append(f'<line x1="{cx - 10:.1f}" y1="{y_min:.1f}" x2="{cx + 10:.1f}" y2="{y_min:.1f}" stroke="{color}" stroke-width="2"/>')
        parts.append(f'<rect x="{cx - 16:.1f}" y="{box_top:.1f}" width="32" height="{box_h:.1f}" fill="{color}" fill-opacity="0.28" stroke="{color}" stroke-width="2" rx="2"/>')
        parts.append(f'<line x1="{cx - 16:.1f}" y1="{y_p50:.1f}" x2="{cx + 16:.1f}" y2="{y_p50:.1f}" stroke="{color}" stroke-width="3"/>')
        # p99 菱形点
        parts.append(f'<polygon points="{cx:.1f},{y_p99-5:.1f} {cx+5:.1f},{y_p99:.1f} {cx:.1f},{y_p99+5:.1f} {cx-5:.1f},{y_p99:.1f}" fill="{color}"/>')
        parts.append(f'<text x="{cx:.1f}" y="{y_max - 7:.1f}" text-anchor="middle" font-family="monospace" font-size="10" fill="#0f172a">max {st["max"]:.0f}</text>')
        parts.append(f'<text x="{cx:.1f}" y="{ly0 + lh + 18}" text-anchor="middle" font-family="Segoe UI, Arial, sans-serif" font-size="11" fill="#1e293b">{html.escape(lbl)}</text>')
        parts.append(f'<text x="{cx:.1f}" y="{ly0 + lh + 34}" text-anchor="middle" font-family="monospace" font-size="10" fill="#475569">p99={st["p99"]:.1f}</text>')

    # 右图：A1 vs A2 端到端延迟与 RT CPU 对比柱状图
    rx0, ry0, rw, rh = 555, 95, 385, 340
    parts.append(f'<rect x="{rx0}" y="{ry0}" width="{rw}" height="{rh}" fill="#ffffff" stroke="#cbd5e1" rx="6"/>')
    parts.append(f'<text x="{rx0 + rw/2:.1f}" y="{ry0 - 12}" text-anchor="middle" font-family="Segoe UI, Arial, sans-serif" font-size="14" font-weight="600" fill="#1e293b">Exp A: TROS.B Zero-Copy vs Image Copy</text>')

    if "A1_tros_zero_copy" in ba and "A2_ros_image_copy" in ba:
        a1, a2 = ba["A1_tros_zero_copy"], ba["A2_ros_image_copy"]
        metrics = [
            ("E2E p50 (ms)", a1["e2e_latency_ms"]["p50"], a2["e2e_latency_ms"]["p50"]),
            ("E2E p99 (ms)", a1["e2e_latency_ms"]["p99"], a2["e2e_latency_ms"]["p99"]),
            ("RT CPU (%)", a1["rt_cpu_mean_pct"], a2["rt_cpu_mean_pct"]),
        ]
        max_bar = max(max(v1, v2) for _, v1, v2 in metrics) * 1.2
        max_bar = max(max_bar, 10.0)
        for step in range(5):
            val = max_bar * step / 4.0
            yy = ry0 + rh - (val / max_bar) * rh
            parts.append(f'<line x1="{rx0}" y1="{yy:.1f}" x2="{rx0 + rw}" y2="{yy:.1f}" stroke="#e2e8f0" stroke-dasharray="3,3"/>')
            parts.append(f'<text x="{rx0 - 8}" y="{yy + 4:.1f}" text-anchor="end" font-family="monospace" font-size="11" fill="#475569">{val:.0f}</text>')

        g_w = rw / len(metrics)
        for idx, (m_lbl, v1, v2) in enumerate(metrics):
            gx = rx0 + g_w * (idx + 0.5)
            h1 = (v1 / max_bar) * rh
            h2 = (v2 / max_bar) * rh
            parts.append(f'<rect x="{gx - 28:.1f}" y="{ry0 + rh - h1:.1f}" width="24" height="{h1:.1f}" fill="#0f766e" rx="2"/>')
            parts.append(f'<text x="{gx - 16:.1f}" y="{ry0 + rh - h1 - 5:.1f}" text-anchor="middle" font-family="monospace" font-size="10" fill="#0f766e">{v1:.1f}</text>')
            parts.append(f'<rect x="{gx + 4:.1f}" y="{ry0 + rh - h2:.1f}" width="24" height="{h2:.1f}" fill="#dc2626" rx="2"/>')
            parts.append(f'<text x="{gx + 16:.1f}" y="{ry0 + rh - h2 - 5:.1f}" text-anchor="middle" font-family="monospace" font-size="10" fill="#dc2626">{v2:.1f}</text>')
            parts.append(f'<text x="{gx:.1f}" y="{ry0 + rh + 18}" text-anchor="middle" font-family="Segoe UI, Arial, sans-serif" font-size="11" fill="#1e293b">{html.escape(m_lbl)}</text>')

        parts.append(f'<rect x="{rx0 + 20}" y="{ry0 + 14}" width="12" height="12" fill="#0f766e" rx="2"/>')
        parts.append(f'<text x="{rx0 + 38}" y="{ry0 + 24}" font-family="Segoe UI, Arial, sans-serif" font-size="11" fill="#0f172a">A1: TROS.B ION Zero-Copy (&lt;100B IPC)</text>')
        parts.append(f'<rect x="{rx0 + 20}" y="{ry0 + 32}" width="12" height="12" fill="#dc2626" rx="2"/>')
        parts.append(f'<text x="{rx0 + 38}" y="{ry0 + 42}" font-family="Segoe UI, Arial, sans-serif" font-size="11" fill="#0f172a">A2: Cross-Container Image Copy</text>')
    else:
        parts.append(f'<text x="{rx0 + rw/2:.1f}" y="{ry0 + rh/2:.1f}" text-anchor="middle" font-family="Segoe UI, Arial, sans-serif" font-size="13" fill="#64748b">No Baseline A Data Provided</text>')

    parts.append("</svg>\n")
    out_svg.write_text("\n".join(parts), encoding="utf-8")


def render_fault_timeline_svg(summary: dict[str, Any], out_svg: Path) -> None:
    """纯标准库生成实验 B BPU 满载击杀策略 X/Y 与 CmaFree/CPU 时间线 SVG。"""
    rows = summary.get("_timeline_rows", [])
    if not rows:
        raise ValueError("缺少实验 B 时间线数据，无法绘制 m2_fault_isolation_timeline.svg")

    w, h = 980, 560
    tag = summary["data_source"]
    x0, gw = 75, 835
    y1, h1 = 90, 190
    y2, h2 = 340, 165

    min_t = rows[0]["ts_s"]
    max_t = max(rows[-1]["ts_s"], min_t + 1.0)
    max_jit = max(max(r["rt_jitter_us"] for r in rows), 100.0) * 1.2
    max_cma = max(max(r["cma_free_mb"] for r in rows), 100.0) * 1.15
    max_cpu = max(max(max(r["ai_cpu_pct"], r["rt_cpu_pct"]) for r in rows), 100.0) * 1.15

    def sx(t: float) -> float:
        return x0 + ((t - min_t) / (max_t - min_t)) * gw

    parts: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="{h}" viewBox="0 0 {w} {h}">',
        '<rect width="100%" height="100%" fill="#f8fafc"/>',
        f'<text x="36" y="40" font-family="Segoe UI, Arial, sans-serif" font-size="20" font-weight="700" fill="#0f172a">M2 Bulkhead Isolation Timeline (Policy X &amp; Policy Y) [{html.escape(tag)}]</text>',
        '<text x="36" y="64" font-family="Segoe UI, Arial, sans-serif" font-size="13" fill="#475569">Top: RT-Gateway 100Hz Jitter (us) &amp; CmaFree Watermark (MB) | Bottom: Container CPU Isolation (Core 2-5 vs Core 6-7)</text>',
        f'<rect x="{x0}" y="{y1}" width="{gw}" height="{h1}" fill="#ffffff" stroke="#cbd5e1" rx="6"/>',
        f'<rect x="{x0}" y="{y2}" width="{gw}" height="{h2}" fill="#ffffff" stroke="#cbd5e1" rx="6"/>',
    ]

    # 阶段背景着色与竖直事件线
    phase_colors = {
        "B1_bpu_load": "#eff6ff",
        "B2_blackbox_burst": "#f5f3ff",
        "B3_policy_x_kill_ai": "#ecfdf5",
        "B4_policy_y_kill_rt": "#fef2f2",
    }
    phase_spans: list[tuple[str, float, float]] = []
    cur_p = rows[0]["phase"]
    span_start = rows[0]["ts_s"]
    for r in rows[1:]:
        if r["phase"] != cur_p:
            phase_spans.append((cur_p, span_start, r["ts_s"]))
            cur_p = r["phase"]
            span_start = r["ts_s"]
    phase_spans.append((cur_p, span_start, rows[-1]["ts_s"]))

    for p_name, t_a, t_b in phase_spans:
        px1, px2 = sx(t_a), sx(t_b)
        pcol = phase_colors.get(p_name, "#f1f5f9")
        parts.append(f'<rect x="{px1:.1f}" y="{y1}" width="{max(1.0, px2 - px1):.1f}" height="{h1}" fill="{pcol}" fill-opacity="0.7"/>')
        parts.append(f'<rect x="{px1:.1f}" y="{y2}" width="{max(1.0, px2 - px1):.1f}" height="{h2}" fill="{pcol}" fill-opacity="0.7"/>')
        parts.append(f'<line x1="{px1:.1f}" y1="{y1}" x2="{px1:.1f}" y2="{y2 + h2}" stroke="#94a3b8" stroke-dasharray="4,4"/>')
        parts.append(f'<text x="{(px1 + px2)/2:.1f}" y="{y1 + 16}" text-anchor="middle" font-family="Segoe UI, Arial, sans-serif" font-size="11" font-weight="600" fill="#334155">{html.escape(p_name)}</text>')

    # 顶部子图：RT Jitter 与 CmaFree 折线
    jit_pts = " ".join(f'{sx(r["ts_s"]):.1f},{y1 + h1 - (r["rt_jitter_us"] / max_jit) * h1:.1f}' for r in rows)
    cma_pts = " ".join(f'{sx(r["ts_s"]):.1f},{y1 + h1 - (r["cma_free_mb"] / max_cma) * h1:.1f}' for r in rows)
    parts.append(f'<polyline fill="none" stroke="#2563eb" stroke-width="2.5" points="{jit_pts}"/>')
    parts.append(f'<polyline fill="none" stroke="#0d9488" stroke-width="2.2" stroke-dasharray="6,3" points="{cma_pts}"/>')

    for step in range(4):
        vj = max_jit * step / 3.0
        yy = y1 + h1 - (vj / max_jit) * h1
        parts.append(f'<text x="{x0 - 8}" y="{yy + 4:.1f}" text-anchor="end" font-family="monospace" font-size="10" fill="#2563eb">{vj:.0f}us</text>')
        vc = max_cma * step / 3.0
        parts.append(f'<text x="{x0 + gw + 8}" y="{yy + 4:.1f}" text-anchor="start" font-family="monospace" font-size="10" fill="#0d9488">{vc:.0f}MB</text>')

    cma_min = summary["fault_b"]["cma_free_min_mb"]
    parts.append(f'<text x="{x0 + 12}" y="{y1 + h1 - 10}" font-family="Segoe UI, Arial, sans-serif" font-size="11" fill="#0f766e">Blue: RT Jitter (us) | Teal dashed: CmaFree (MB, min={cma_min:.1f} MB)</text>')

    # 底部子图：AI-Perception CPU vs RT-Gateway CPU
    ai_pts = " ".join(f'{sx(r["ts_s"]):.1f},{y2 + h2 - (r["ai_cpu_pct"] / max_cpu) * h2:.1f}' for r in rows)
    rt_pts = " ".join(f'{sx(r["ts_s"]):.1f},{y2 + h2 - (r["rt_cpu_pct"] / max_cpu) * h2:.1f}' for r in rows)
    parts.append(f'<polyline fill="none" stroke="#ea580c" stroke-width="2.5" points="{ai_pts}"/>')
    parts.append(f'<polyline fill="none" stroke="#059669" stroke-width="2.5" points="{rt_pts}"/>')

    for step in range(4):
        vp = max_cpu * step / 3.0
        yy = y2 + h2 - (vp / max_cpu) * h2
        parts.append(f'<text x="{x0 - 8}" y="{yy + 4:.1f}" text-anchor="end" font-family="monospace" font-size="10" fill="#334155">{vp:.0f}%</text>')

    # X 轴时间刻度
    for t_tick in range(0, int(math.ceil(max_t)) + 1, max(1, int((max_t - min_t) // 6))):
        if min_t <= t_tick <= max_t:
            tx = sx(float(t_tick))
            parts.append(f'<text x="{tx:.1f}" y="{y2 + h2 + 18}" text-anchor="middle" font-family="monospace" font-size="11" fill="#475569">{t_tick}s</text>')

    parts.append(f'<text x="{x0 + 12}" y="{y2 + 20}" font-family="Segoe UI, Arial, sans-serif" font-size="11" fill="#ea580c">Orange: ai-perception CPU% (Core 2-5, killed in B3)</text>')
    parts.append(f'<text x="{x0 + 12}" y="{y2 + 36}" font-family="Segoe UI, Arial, sans-serif" font-size="11" fill="#059669">Green: rt-gateway CPU% (Core 6-7, steady until Policy Y B4)</text>')

    parts.append("</svg>\n")
    out_svg.write_text("\n".join(parts), encoding="utf-8")


def render_markdown_report(summary: dict[str, Any], out_md: Path) -> None:
    tag = summary["data_source"]
    lines = [
        f"# M2 RDK X5 三容器隔离压测统计报告 (`{tag}`)",
        "",
        "> 说明：若标注 `SYNTHETIC_DEMO`，表示该结果来自 `--generate-demo` 离线链路验证样本；真机上板后请用实机采集目录重新生成以覆盖本报告。",
        "",
    ]

    ba = summary.get("baseline_a", {})
    if ba:
        lines.extend([
            "## 一、实验 A：TROS.B ION 零拷贝 vs 跨容器标准 Image 拷贝",
            "",
            "| 对照组 | 端到端延迟 `p50 / p95 / p99 / max` (ms) | RT 抖动 `p50 / p99 / max` (μs) | `ai-perception` CPU (%) | `rt-gateway` CPU (%) | 丢帧 / 缺页 |",
            "| :--- | :---: | :---: | :---: | :---: | :---: |",
        ])
        for grp, st in ba.items():
            e = st["e2e_latency_ms"]
            j = st["rt_jitter_us"]
            lines.append(
                f"| `{grp}` | {e['p50']} / {e['p95']} / {e['p99']} / {e['max']} | "
                f"{j['p50']} / {j['p99']} / {j['max']} | {st['ai_cpu_mean_pct']}% | "
                f"{st['rt_cpu_mean_pct']}% | {st['dropped_frames']} / {st['rt_page_faults']} |"
            )
        lines.append("")

    fb = summary.get("fault_b", {})
    if fb:
        lines.extend([
            "## 二、实验 B：10 TOPS BPU 满载 + 20MB 写卡 + 策略 X / Y 击杀隔离",
            "",
            f"- **`CmaFree` 最低水位**：`{fb['cma_free_min_mb']} MB`",
            f"- **CAN-FD 总丢帧数**：`{fb['total_can_drops']}`",
            f"- **策略 X（击杀 `ai-perception` 后网关保活）**：`{fb['policy_x_rt_survived']}`（恢复零速接管耗时：`{fb['policy_x_recovery_ms']} ms`）",
            f"- **策略 Y（击杀 `rt-gateway` 后 M7 硬看门狗）**：`{fb['policy_y_m7_safe_stop_ms']} ms`（门禁 `<= 215 ms`）",
            "",
            "| 压测阶段 | RT 100Hz 抖动 `p50 / p95 / p99 / max` (μs) | CAN 丢帧 | `CmaFree` 最低 (MB) | `ai-perception` CPU (%) | `rt-gateway` CPU (%) |",
            "| :--- | :---: | :---: | :---: | :---: | :---: |",
        ])
        for phase, pst in fb.get("phases", {}).items():
            j = pst["rt_jitter_us"]
            lines.append(
                f"| `{phase}` | {j['p50']} / {j['p95']} / {j['p99']} / {j['max']} | "
                f"{pst['can_drops']} | {pst['cma_free_min_mb']} | {pst['ai_cpu_mean_pct']}% | {pst['rt_cpu_mean_pct']}% |"
            )
        lines.append("")

    lines.extend([
        "## 三、输出可视化图表",
        "- `m2_rt_jitter_comparison.svg`",
        "- `m2_fault_isolation_timeline.svg`",
    ])
    out_md.write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_pipeline(input_dir: Path, out_dir: Path, generate_demo: bool = False, seed: int = 42) -> dict[str, Any]:
    safe_in = validate_safe_path(input_dir, "input_dir")
    safe_out = validate_safe_path(out_dir, "out_dir")
    if generate_demo:
        generate_demo_dataset(safe_in, seed=seed)

    summary = analyze_stress_directory(safe_in)
    safe_out.mkdir(parents=True, exist_ok=True)

    if summary.get("baseline_a") or summary.get("fault_b", {}).get("phases"):
        render_jitter_comparison_svg(summary, safe_out / "m2_rt_jitter_comparison.svg")
    if summary.get("_timeline_rows"):
        render_fault_timeline_svg(summary, safe_out / "m2_fault_isolation_timeline.svg")

    public_summary = {k: v for k, v in summary.items() if not k.startswith("_")}
    (safe_out / "m2_summary.json").write_text(json.dumps(public_summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    render_markdown_report(public_summary, safe_out / "m2_report.md")
    return public_summary


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="M2 容器压测日志分析与纯标准库 SVG 绘图")
    parser.add_argument("--input-dir", required=True, help="包含 JSONL/CSV 压测日志的目录")
    parser.add_argument("--out-dir", default=None, help="SVG 与统计报告输出目录（默认同 --input-dir）")
    parser.add_argument("--generate-demo", action="store_true", help="生成离线模拟数据并跑通全链路输出")
    parser.add_argument("--seed", type=int, default=42, help="--generate-demo 随机种子 (>=0)")
    args = parser.parse_args(argv)

    try:
        in_dir = Path(args.input_dir)
        out_dir = Path(args.out_dir) if args.out_dir else in_dir
        summary = run_pipeline(in_dir, out_dir, generate_demo=args.generate_demo, seed=args.seed)
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 0
    except (ValueError, FileNotFoundError) as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
