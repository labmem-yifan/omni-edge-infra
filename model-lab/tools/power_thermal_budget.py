#!/usr/bin/env python3
"""纯标准库 Omni 多形态躯体功耗、续航、热节流 (DVFS) 与堵转掉电预算仿真器。

用途：
  1. 定量评估不同具身形态（桌面伴侣、轮式 AMR、四足、紧凑/全尺寸人形）搭配不同边缘算力
     （RDK X5、Jetson Orin Nano Super 15W/25W、RDK S100P、Jetson Thor）的功耗拆解与电池续航；
  2. 基于一阶热阻模型估算密闭机壳内算力+执行器耦合温升，检出 DVFS 热节流与控制 SLO 违约；
  3. 校核多轴同步堵转瞬间对母线供电造成的 Brownout（欠压掉电）风险，并可导出 Markdown 矩阵报告。

注：本工具为基于公开硬件规格与一阶稳态热/电模型的工程预算估算器，用于架构选型与边界预警，
不替代真机热成像与示波器母线瞬态实测。
"""

from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence


def _check_positive(name: str, value: float) -> None:
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"{name} must be finite and > 0, got {value!r}")


def _check_non_negative(name: str, value: float) -> None:
    if not math.isfinite(value) or value < 0.0:
        raise ValueError(f"{name} must be finite and >= 0, got {value!r}")


def _check_unit_interval(name: str, value: float) -> None:
    if not math.isfinite(value) or not (0.0 < value <= 1.0):
        raise ValueError(f"{name} must be in (0, 1], got {value!r}")


@dataclass(frozen=True)
class ComputeProfile:
    """边缘 AI 计算模组功耗、基准推理延迟与热节流参数。"""

    name: str
    tdp_typical_w: float
    tdp_peak_w: float
    idle_w: float
    base_infer_ms: float
    throttle_start_c: float
    throttle_latency_mult: float
    tops_label: str
    mem_gb: float

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("ComputeProfile.name cannot be empty")
        _check_positive("tdp_typical_w", self.tdp_typical_w)
        _check_positive("tdp_peak_w", self.tdp_peak_w)
        _check_non_negative("idle_w", self.idle_w)
        if self.tdp_peak_w < self.tdp_typical_w:
            raise ValueError("tdp_peak_w must be >= tdp_typical_w")
        _check_positive("base_infer_ms", self.base_infer_ms)
        _check_positive("throttle_start_c", self.throttle_start_c)
        if not math.isfinite(self.throttle_latency_mult) or self.throttle_latency_mult < 1.0:
            raise ValueError("throttle_latency_mult must be >= 1.0")
        _check_positive("mem_gb", self.mem_gb)


@dataclass(frozen=True)
class EmbodimentProfile:
    """具身躯体供电、执行器负载、热阻与控制 SLO 规格。"""

    name: str
    body_class: str
    battery_wh: float
    bus_voltage_v: float
    usable_dod: float
    dcdc_efficiency: float
    actuator_avg_w: float
    actuator_peak_stall_w: float
    sensor_comms_w: float
    mcu_tcb_w: float
    enclosure_r_theta_c_per_w: float
    ambient_temp_c: float
    control_slo_ms: float
    max_battery_discharge_c: float
    actuator_thermal_coupling: float = 0.08

    def __post_init__(self) -> None:
        if not self.name.strip():
            raise ValueError("EmbodimentProfile.name cannot be empty")
        if self.body_class not in {"desktop", "wheeled_amr", "quadruped", "humanoid"}:
            raise ValueError(f"Unsupported body_class: {self.body_class!r}")
        _check_positive("battery_wh", self.battery_wh)
        _check_positive("bus_voltage_v", self.bus_voltage_v)
        _check_unit_interval("usable_dod", self.usable_dod)
        _check_unit_interval("dcdc_efficiency", self.dcdc_efficiency)
        _check_non_negative("actuator_avg_w", self.actuator_avg_w)
        _check_non_negative("actuator_peak_stall_w", self.actuator_peak_stall_w)
        if self.actuator_peak_stall_w < self.actuator_avg_w:
            raise ValueError("actuator_peak_stall_w must be >= actuator_avg_w")
        _check_non_negative("sensor_comms_w", self.sensor_comms_w)
        _check_non_negative("mcu_tcb_w", self.mcu_tcb_w)
        _check_positive("enclosure_r_theta_c_per_w", self.enclosure_r_theta_c_per_w)
        if not math.isfinite(self.ambient_temp_c):
            raise ValueError("ambient_temp_c must be finite")
        _check_positive("control_slo_ms", self.control_slo_ms)
        _check_positive("max_battery_discharge_c", self.max_battery_discharge_c)
        _check_non_negative("actuator_thermal_coupling", self.actuator_thermal_coupling)


@dataclass(frozen=True)
class PowerThermalReport:
    """单项躯体-算力组合的功耗、续航、热节流与供电稳定度分析报告。"""

    scenario_name: str
    body_name: str
    compute_name: str
    ambient_temp_c: float
    active_cooling_factor: float
    total_load_avg_w: float
    battery_draw_avg_w: float
    usable_wh: float
    runtime_hours: float
    actuator_share_pct: float
    compute_share_pct: float
    sensor_mcu_share_pct: float
    peak_total_w: float
    peak_bus_current_a: float
    max_allowed_current_a: float
    brownout_risk: bool
    steady_soc_temp_c: float
    thermal_throttled: bool
    effective_infer_ms: float
    control_slo_ms: float
    slo_violated: bool
    warnings: tuple[str, ...]


def build_compute_catalog() -> dict[str, ComputeProfile]:
    """返回已核实公开规格的边缘算力模组目录。"""
    items = (
        ComputeProfile(
            name="RDK X5 (8GB / bayes-e 10T)",
            tdp_typical_w=4.5,
            tdp_peak_w=7.5,
            idle_w=1.8,
            base_infer_ms=14.0,
            throttle_start_c=80.0,
            throttle_latency_mult=1.8,
            tops_label="10 TOPS INT8 (bayes-e)",
            mem_gb=8.0,
        ),
        ComputeProfile(
            name="Jetson Orin Nano Super (15W)",
            tdp_typical_w=13.0,
            tdp_peak_w=15.0,
            idle_w=4.5,
            base_infer_ms=18.0,
            throttle_start_c=82.0,
            throttle_latency_mult=1.6,
            tops_label="33/67 TOPS INT8",
            mem_gb=8.0,
        ),
        ComputeProfile(
            name="Jetson Orin Nano Super (25W MAXN)",
            tdp_typical_w=21.0,
            tdp_peak_w=25.0,
            idle_w=5.5,
            base_infer_ms=12.5,
            throttle_start_c=82.0,
            throttle_latency_mult=1.9,
            tops_label="33/67 TOPS INT8 (MAXN)",
            mem_gb=8.0,
        ),
        ComputeProfile(
            name="RDK S100P (Nash 128T + R52)",
            tdp_typical_w=24.0,
            tdp_peak_w=30.0,
            idle_w=6.5,
            base_infer_ms=11.0,
            throttle_start_c=85.0,
            throttle_latency_mult=1.7,
            tops_label="128 TOPS INT8 + Cortex-R52",
            mem_gb=24.0,
        ),
        ComputeProfile(
            name="Jetson Thor (75W Mid-TDP)",
            tdp_typical_w=65.0,
            tdp_peak_w=100.0,
            idle_w=18.0,
            base_infer_ms=8.5,
            throttle_start_c=85.0,
            throttle_latency_mult=1.65,
            tops_label="2070 FP4 TFLOPS (Blackwell)",
            mem_gb=128.0,
        ),
    )
    return {item.name: item for item in items}


def build_embodiment_catalog() -> dict[str, EmbodimentProfile]:
    """返回 5 类代表性具身躯体的参考物理与电源模型。"""
    items = (
        EmbodimentProfile(
            name="Desktop Companion (Gimbal)",
            body_class="desktop",
            battery_wh=45.0,
            bus_voltage_v=12.0,
            usable_dod=0.85,
            dcdc_efficiency=0.90,
            actuator_avg_w=4.0,
            actuator_peak_stall_w=18.0,
            sensor_comms_w=3.5,
            mcu_tcb_w=0.8,
            enclosure_r_theta_c_per_w=2.4,
            ambient_temp_c=25.0,
            control_slo_ms=66.7,
            max_battery_discharge_c=2.0,
        ),
        EmbodimentProfile(
            name="OmniEdge Wheeled AMR (M1-M3)",
            body_class="wheeled_amr",
            battery_wh=148.0,
            bus_voltage_v=14.8,
            usable_dod=0.85,
            dcdc_efficiency=0.90,
            actuator_avg_w=22.0,
            actuator_peak_stall_w=110.0,
            sensor_comms_w=5.5,
            mcu_tcb_w=1.2,
            enclosure_r_theta_c_per_w=2.1,
            ambient_temp_c=25.0,
            control_slo_ms=20.0,
            max_battery_discharge_c=2.0,
        ),
        EmbodimentProfile(
            name="Quadruped (Unitree Go2 Class)",
            body_class="quadruped",
            battery_wh=236.8,
            bus_voltage_v=28.8,
            usable_dod=0.85,
            dcdc_efficiency=0.90,
            actuator_avg_w=115.0,
            actuator_peak_stall_w=420.0,
            sensor_comms_w=14.0,
            mcu_tcb_w=2.5,
            enclosure_r_theta_c_per_w=1.5,
            ambient_temp_c=25.0,
            control_slo_ms=25.0,
            max_battery_discharge_c=3.0,
        ),
        EmbodimentProfile(
            name="Compact Humanoid (Unitree G1 Class)",
            body_class="humanoid",
            battery_wh=475.0,
            bus_voltage_v=48.0,
            usable_dod=0.85,
            dcdc_efficiency=0.90,
            actuator_avg_w=210.0,
            actuator_peak_stall_w=900.0,
            sensor_comms_w=22.0,
            mcu_tcb_w=5.0,
            enclosure_r_theta_c_per_w=1.1,
            ambient_temp_c=25.0,
            control_slo_ms=20.0,
            max_battery_discharge_c=3.0,
        ),
        EmbodimentProfile(
            name="Full-Size Humanoid (Figure02/Optimus Class)",
            body_class="humanoid",
            battery_wh=2250.0,
            bus_voltage_v=52.0,
            usable_dod=0.85,
            dcdc_efficiency=0.90,
            actuator_avg_w=380.0,
            actuator_peak_stall_w=1800.0,
            sensor_comms_w=35.0,
            mcu_tcb_w=8.0,
            enclosure_r_theta_c_per_w=0.65,
            ambient_temp_c=25.0,
            control_slo_ms=20.0,
            max_battery_discharge_c=2.5,
        ),
    )
    return {item.name: item for item in items}


def evaluate_power_thermal(
    body: EmbodimentProfile,
    compute: ComputeProfile,
    *,
    scenario_name: str = "",
    ambient_c: float | None = None,
    active_cooling_factor: float = 1.0,
) -> PowerThermalReport:
    """计算指定躯体与算力模组组合的稳态功耗、续航、结温节流及母线掉电风险。"""
    _check_positive("active_cooling_factor", active_cooling_factor)
    amb = body.ambient_temp_c if ambient_c is None else ambient_c
    if not math.isfinite(amb):
        raise ValueError(f"ambient_c must be finite, got {amb!r}")

    total_load_avg_w = (
        body.actuator_avg_w + compute.tdp_typical_w + body.sensor_comms_w + body.mcu_tcb_w
    )
    battery_draw_avg_w = total_load_avg_w / body.dcdc_efficiency
    usable_wh = body.battery_wh * body.usable_dod
    runtime_hours = usable_wh / battery_draw_avg_w

    actuator_share_pct = 100.0 * body.actuator_avg_w / total_load_avg_w
    compute_share_pct = 100.0 * compute.tdp_typical_w / total_load_avg_w
    sensor_mcu_share_pct = 100.0 * (body.sensor_comms_w + body.mcu_tcb_w) / total_load_avg_w

    peak_total_w = (
        body.actuator_peak_stall_w + compute.tdp_peak_w + body.sensor_comms_w + body.mcu_tcb_w
    )
    peak_bus_current_a = (peak_total_w / body.dcdc_efficiency) / body.bus_voltage_v
    pack_ah = body.battery_wh / body.bus_voltage_v
    max_allowed_current_a = pack_ah * body.max_battery_discharge_c
    brownout_risk = peak_bus_current_a > max_allowed_current_a

    # 密闭腔体内算力峰值功耗与电机平均发热经腔体热耦合共同推高结温
    coupled_heat_w = compute.tdp_peak_w + body.actuator_thermal_coupling * body.actuator_avg_w
    steady_soc_temp_c = amb + (coupled_heat_w * body.enclosure_r_theta_c_per_w) / active_cooling_factor

    thermal_throttled = steady_soc_temp_c >= compute.throttle_start_c
    effective_infer_ms = (
        compute.base_infer_ms * compute.throttle_latency_mult
        if thermal_throttled
        else compute.base_infer_ms
    )
    slo_violated = effective_infer_ms > body.control_slo_ms

    warnings: list[str] = []
    if thermal_throttled:
        warnings.append("DVFS_THERMAL_THROTTLE")
    if slo_violated:
        warnings.append("CONTROL_SLO_VIOLATION")
    if brownout_risk:
        warnings.append("STALL_BROWNOUT_RISK")
    if compute_share_pct >= 35.0:
        warnings.append("COMPUTE_POWER_DOMINATED")

    label = scenario_name.strip() or f"{body.name} + {compute.name}"
    return PowerThermalReport(
        scenario_name=label,
        body_name=body.name,
        compute_name=compute.name,
        ambient_temp_c=round(amb, 1),
        active_cooling_factor=round(active_cooling_factor, 2),
        total_load_avg_w=round(total_load_avg_w, 2),
        battery_draw_avg_w=round(battery_draw_avg_w, 2),
        usable_wh=round(usable_wh, 2),
        runtime_hours=round(runtime_hours, 2),
        actuator_share_pct=round(actuator_share_pct, 1),
        compute_share_pct=round(compute_share_pct, 1),
        sensor_mcu_share_pct=round(sensor_mcu_share_pct, 1),
        peak_total_w=round(peak_total_w, 1),
        peak_bus_current_a=round(peak_bus_current_a, 1),
        max_allowed_current_a=round(max_allowed_current_a, 1),
        brownout_risk=brownout_risk,
        steady_soc_temp_c=round(steady_soc_temp_c, 1),
        thermal_throttled=thermal_throttled,
        effective_infer_ms=round(effective_infer_ms, 2),
        control_slo_ms=round(body.control_slo_ms, 2),
        slo_violated=slo_violated,
        warnings=tuple(warnings),
    )


def build_default_scenarios() -> list[PowerThermalReport]:
    """生成 8 组典型跨形态 × 跨算力对照仿真结果。"""
    bodies = build_embodiment_catalog()
    chips = build_compute_catalog()
    specs = [
        ("1. Desktop + RDK X5 (25C)", "Desktop Companion (Gimbal)", "RDK X5 (8GB / bayes-e 10T)", 25.0, 1.0),
        ("2. Wheeled AMR + RDK X5 (M1-M3, 25C)", "OmniEdge Wheeled AMR (M1-M3)", "RDK X5 (8GB / bayes-e 10T)", 25.0, 1.0),
        ("3. Wheeled AMR + Orin Nano 15W (25C)", "OmniEdge Wheeled AMR (M1-M3)", "Jetson Orin Nano Super (15W)", 25.0, 1.0),
        ("4. Wheeled AMR + Orin Nano 25W (25C)", "OmniEdge Wheeled AMR (M1-M3)", "Jetson Orin Nano Super (25W MAXN)", 25.0, 1.0),
        ("5. Wheeled AMR + Orin Nano 25W (40C Hot)", "OmniEdge Wheeled AMR (M1-M3)", "Jetson Orin Nano Super (25W MAXN)", 40.0, 1.0),
        ("6. Quadruped Go2 + Orin Nano 15W (25C)", "Quadruped (Unitree Go2 Class)", "Jetson Orin Nano Super (15W)", 25.0, 1.0),
        ("7. Compact Humanoid G1 + RDK S100P (25C)", "Compact Humanoid (Unitree G1 Class)", "RDK S100P (Nash 128T + R52)", 25.0, 1.0),
        ("8. Full Humanoid + Thor 75W (Active Cool)", "Full-Size Humanoid (Figure02/Optimus Class)", "Jetson Thor (75W Mid-TDP)", 25.0, 1.8),
    ]
    return [
        evaluate_power_thermal(
            bodies[bname],
            chips[cname],
            scenario_name=title,
            ambient_c=amb,
            active_cooling_factor=cool,
        )
        for title, bname, cname, amb, cool in specs
    ]


def render_markdown_report(reports: Sequence[PowerThermalReport]) -> str:
    """将仿真结果渲染为中文工程对比矩阵文档。"""
    lines = [
        "# 03b. Omni 多形态躯体 × 边缘算力：功耗、续航与热节流定量仿真矩阵",
        "",
        "> **重要声明**：本文档由 `model-lab/tools/power_thermal_budget.py`（纯 Python 3.12 标准库一阶稳态物理仿真器）自动生成。",
        "> 输入参数锚定公开硬件规格（`RDK X5` 3-6W、`Orin Nano Super` 15W/25W、`RDK S100P` ~30W、`Jetson Thor` 40-130W、`Go2` 236.8Wh、`G1` 475Wh、`Figure 02` 2250Wh）；输出为架构预算与边界预警估值，**不替代真机热电偶与示波器实测**。",
        "",
        "## 一、对照矩阵总表",
        "",
        "| 组合场景 | 电池(Wh) | 平均Draw(W) | 续航(h) | 执行器/算力/传感占比 | 稳态结温(C) | 推理耗时 / SLO(ms) | 峰值总线电流 / 上限(A) | 风险告警 |",
        "| :--- | ---: | ---: | ---: | :---: | ---: | :---: | :---: | :--- |",
    ]
    for r in reports:
        share = f"{r.actuator_share_pct:.0f}% / {r.compute_share_pct:.0f}% / {r.sensor_mcu_share_pct:.0f}%"
        infer = f"{r.effective_infer_ms:.1f} / {r.control_slo_ms:.1f}"
        if r.slo_violated:
            infer = f"**{infer} (FAIL)**"
        curr = f"{r.peak_bus_current_a:.1f}A / {r.max_allowed_current_a:.1f}A"
        warn = ", ".join(r.warnings) if r.warnings else "OK"
        lines.append(
            f"| {r.scenario_name} | {r.usable_wh / 0.85:.1f} | {r.battery_draw_avg_w:.1f} | "
            f"{r.runtime_hours:.2f} | {share} | {r.steady_soc_temp_c:.1f} | {infer} | {curr} | `{warn}` |"
        )

    lines.extend(
        [
            "",
            "## 二、从仿真数字读出的 4 条反直觉工程结论",
            "",
            "1. **小车算力吞续航，人形电机吞续航**：在 `OmniEdge Wheeled AMR` 上，若把 `RDK X5`（4.5W 典型）换成 `Orin Nano Super 25W`（21W 典型），算力功耗占比从 **13.6%** 暴涨至 **42.3%**，整车续航直接从 **3.41h 跌至 2.28h（-33%）**；但在 `G1` 与 `Figure 02` 量级人形上，执行器稳态占比高达 **77.9%~80.5%**，省几瓦算力几乎无法挽救续航，减重与高效能关节控制（QDD 回馈/低铜损）才是主矛盾。",
            "2. **热节流（DVFS）是 25°C 实验室看不见、40°C 现场直接炸毁实时性的幽灵杀手**：对比场景 4（25°C 环境）与场景 5（40°C 夏季工厂/户外），同一套 `Wheeled AMR + Orin Nano 25W` 在 25°C 下结温 `81.2°C` 踩线过关（`12.5ms <= 20ms`）；环境温度仅升高 `15°C`，结温立即越过 `82°C` 触发 DVFS 降频，推理耗时跳变至 `23.75ms > 20.0ms`（**CONTROL_SLO_VIOLATION**）。",
            "3. **高算力不能硬塞进被动密闭小腔体**：`RDK X5` 在同款小车密闭腔内估算稳态结温仅 `44.4°C`（与仓库 `case-01` 真机实测 `47.2°C` 高度吻合），但 `25W~100W` 级模组必须把主动风道与散热系数（`active_cooling_factor`）作为架构硬约束写进 `Body Manifest`。",
            "4. **稳态平均电流不炸，堵转尖峰照样拉垮系统**：以 `G1`（48V 475Wh）为例，平均功耗仅 `290W`（~6A），但多轴协同堵转瞬间总功耗可达 `957W` 以上，要求电池 BMS 持续/脉冲倍率与 DC-DC 计算轨隔离设计必须兜住瞬时大电流，否则 A 核 Linux 将在运动瞬间 Brownout 复位。",
            "",
            "## 三、设计权衡（Design Trade-offs）",
            "",
            "- **备选方案 A**：仅用单一算力平均 TDP 除以电池 Wh 估算续航；**缺点**：完全忽略 DC-DC 转化损耗（~10%）、可用放电深度 DoD（~85%）、电机堵转电流尖峰与 DVFS 热降频导致的控制延迟雪崩。",
            "- **选择当前一阶电热耦合预算模型**：用 15 个可校验物理参数把“电量—热阻—DVFS 延迟—控制 SLO—母线掉电”串成闭环；**付出代价**：未建瞬态热容 $C_{\\text{th}}$（默认连续满载最坏稳态，比短时脉冲更保守）；**推翻条件**：获得真实整机热风洞与示波器电流曲线后，应替换为 RC 热网络模型与实测波形回放。",
            "",
            "---",
            "> 复现命令：`python -B model-lab/tools/power_thermal_budget.py --markdown-out docs/kb/03b-power-thermal-simulation-matrix.md`",
            "",
        ]
    )
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Omni 跨形态功耗、续航与热节流预算仿真器")
    parser.add_argument("--markdown-out", type=Path, default=None, help="可选：输出 Markdown 矩阵报告路径")
    args = parser.parse_args()

    reports = build_default_scenarios()
    md = render_markdown_report(reports)
    if args.markdown_out is not None:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(md, encoding="utf-8")
        print(f"[power_thermal_budget] wrote {len(reports)} scenarios to {args.markdown_out}")
    else:
        print(md)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
