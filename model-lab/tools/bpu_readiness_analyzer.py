#!/usr/bin/env python3
"""纯标准库端侧模型 BPU/TensorRT 编译与资源预算静态分析器。

功能：
  1. 对声明式层图（Conv2d/DepthwiseConv2d/ConvTranspose2d/Linear/ReLU/GELU/LayerNorm/MHA/GRU 等）
     精确统计参数量、MACs/FLOPs、FP32/BF16/INT8 权重体积与峰值激活缓冲；
  2. 面向 D-Robotics RDK X5 (Sunrise 5 BPU `bayes-e`, 10 TOPS INT8) 评估算子原生支持率、
     CPU Fallback 风险告警（如 GRU、动态 Attention、LayerNorm/GELU 量化异常值）；
  3. 同步给出 NVIDIA Jetson Orin Nano Super (33 TOPS dense INT8, 102 GB/s) Roofline 延迟对比，
     并校验 omni-edge-infra `AI-Perception` 容器硬门禁（<= 3GB RAM，>= 15 Hz）。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
from pathlib import Path
from typing import Sequence


SUPPORTED_OP_TYPES = {
    "Conv2d",
    "DepthwiseConv2d",
    "ConvTranspose2d",
    "Linear",
    "ReLU",
    "GELU",
    "LayerNorm",
    "BatchNorm2d",
    "AdaptiveAvgPool2d",
    "MultiHeadAttention",
    "GRU",
}

# RDK X5 Sunrise 5 (bayes-e) BPU 算子原生友好度分类
BPU_NATIVE_OPS = {"Conv2d", "DepthwiseConv2d", "Linear", "ReLU", "BatchNorm2d", "AdaptiveAvgPool2d"}
BPU_CONDITIONAL_OPS = {"ConvTranspose2d", "LayerNorm", "GELU", "MultiHeadAttention"}
BPU_FALLBACK_OPS = {"GRU"}


@dataclass(frozen=True)
class LayerSpec:
    """声明式网络层规格。"""

    name: str
    op_type: str
    in_shape: tuple[int, ...]
    out_shape: tuple[int, ...]
    kernel_size: int = 1
    groups: int = 1
    num_heads: int = 1
    bias: bool = True

    def __post_init__(self) -> None:
        if self.op_type not in SUPPORTED_OP_TYPES:
            raise ValueError(f"Unsupported op_type: {self.op_type}")
        if not self.in_shape or not self.out_shape:
            raise ValueError(f"Layer {self.name} must define non-empty in_shape and out_shape")
        if any(dim <= 0 for dim in self.in_shape) or any(dim <= 0 for dim in self.out_shape):
            raise ValueError(f"Layer {self.name} shapes must all be positive")
        if self.kernel_size <= 0 or self.groups <= 0 or self.num_heads <= 0:
            raise ValueError(f"Layer {self.name} kernel_size/groups/num_heads must be > 0")


@dataclass(frozen=True)
class ModelSpec:
    """待分析的端侧模型图。"""

    name: str
    track: str
    variant: str
    layers: tuple[LayerSpec, ...]
    repeat_steps: int = 1
    runtime_overhead_mb: float = 180.0
    notes: str = ""

    def __post_init__(self) -> None:
        if not self.layers:
            raise ValueError("ModelSpec.layers cannot be empty")
        if self.repeat_steps <= 0:
            raise ValueError("repeat_steps must be > 0")
        if self.runtime_overhead_mb < 0:
            raise ValueError("runtime_overhead_mb must be >= 0")


@dataclass(frozen=True)
class ReadinessReport:
    """单模型端侧部署静态评估报告。"""

    model_name: str
    track: str
    variant: str
    total_params: int
    total_macs: int
    fp32_weights_mb: float
    int8_weights_mb: float
    peak_activation_mb: float
    estimated_container_ram_mb: float
    bpu_native_op_ratio: float
    rdk_x5_est_ms: float
    rdk_x5_est_fps: float
    orin_nano_super_est_ms: float
    orin_nano_super_est_fps: float
    fits_3gb_container: bool
    meets_15hz_rdkx5: bool
    warnings: tuple[str, ...] = field(default_factory=tuple)


def _numel(shape: Sequence[int]) -> int:
    total = 1
    for s in shape:
        total *= s
    return total


def _layer_stats(layer: LayerSpec) -> tuple[int, int]:
    """返回单层的 (params, macs)。"""
    op = layer.op_type
    in_s, out_s = layer.in_shape, layer.out_shape

    if op == "Conv2d":
        c_in = in_s[1] if len(in_s) >= 4 else in_s[0]
        c_out = out_s[1] if len(out_s) >= 4 else out_s[0]
        spatial = _numel(out_s[2:]) if len(out_s) >= 4 else 1
        k2 = layer.kernel_size * layer.kernel_size
        params = (c_in // layer.groups) * c_out * k2 + (c_out if layer.bias else 0)
        macs = spatial * c_out * (c_in // layer.groups) * k2
        return params, macs

    if op == "DepthwiseConv2d":
        c_out = out_s[1] if len(out_s) >= 4 else out_s[0]
        spatial = _numel(out_s[2:]) if len(out_s) >= 4 else 1
        k2 = layer.kernel_size * layer.kernel_size
        params = c_out * k2 + (c_out if layer.bias else 0)
        macs = spatial * c_out * k2
        return params, macs

    if op == "ConvTranspose2d":
        c_in = in_s[1] if len(in_s) >= 4 else in_s[0]
        c_out = out_s[1] if len(out_s) >= 4 else out_s[0]
        spatial = _numel(out_s[2:]) if len(out_s) >= 4 else 1
        k2 = layer.kernel_size * layer.kernel_size
        params = c_in * c_out * k2 + (c_out if layer.bias else 0)
        macs = spatial * c_out * c_in * k2
        return params, macs

    if op == "Linear":
        in_f = in_s[-1]
        out_f = out_s[-1]
        batch_tokens = _numel(out_s[:-1])
        params = in_f * out_f + (out_f if layer.bias else 0)
        macs = batch_tokens * in_f * out_f
        return params, macs

    if op == "MultiHeadAttention":
        # in_shape=(B, S, D), QKV + O 投影 + 注意力打分
        seq_len = in_s[1] if len(in_s) >= 3 else 1
        d_model = in_s[-1]
        params = 4 * d_model * d_model + (4 * d_model if layer.bias else 0)
        macs = 4 * seq_len * d_model * d_model + 2 * seq_len * seq_len * d_model
        return params, macs

    if op == "GRU":
        # in_shape=(B, T, D_in), out_shape=(B, T, D_hid)
        seq_len = in_s[1] if len(in_s) >= 3 else 1
        d_in = in_s[-1]
        d_hid = out_s[-1]
        params = 3 * (d_in * d_hid + d_hid * d_hid + (2 * d_hid if layer.bias else 0))
        macs = seq_len * 3 * (d_in * d_hid + d_hid * d_hid)
        return params, macs

    if op in ("BatchNorm2d", "LayerNorm"):
        c = out_s[1] if op == "BatchNorm2d" and len(out_s) >= 4 else out_s[-1]
        return 2 * c, 2 * _numel(out_s)

    # ReLU / GELU / AdaptiveAvgPool2d
    return 0, _numel(out_s)


def analyze_model(spec: ModelSpec) -> ReadinessReport:
    """对 ModelSpec 执行完整参数、算力、显存、BPU 算子覆盖率与双平台 Roofline 延迟分析。"""
    total_params = 0
    total_macs = 0
    peak_act_bytes = 0
    native_count = 0
    warnings: list[str] = []
    seen_warnings: set[str] = set()

    def _warn(msg: str) -> None:
        if msg not in seen_warnings:
            seen_warnings.add(msg)
            warnings.append(msg)

    fallback_penalty_ms_rdk = 0.0
    for layer in spec.layers:
        p, m = _layer_stats(layer)
        total_params += p
        total_macs += m
        act_bytes = (_numel(layer.in_shape) + _numel(layer.out_shape)) * 4
        if act_bytes > peak_act_bytes:
            peak_act_bytes = act_bytes

        if layer.op_type in BPU_NATIVE_OPS:
            native_count += 1
        elif layer.op_type in BPU_CONDITIONAL_OPS:
            if layer.op_type == "ConvTranspose2d":
                _warn("ConvTranspose2d 在部分 BPU 版本可能拆分为填充+Conv，建议检查 hb_perf")
            elif layer.op_type == "GELU":
                _warn("GELU 存在 INT8 激活长尾异常值风险，建议做 QAT 校准或换 ReLU/SiLU")
            elif layer.op_type == "LayerNorm":
                _warn("LayerNorm 会展开为 ReduceMean+Sub+Pow+Div，注意静态化对齐")
            elif layer.op_type == "MultiHeadAttention":
                _warn("MultiHeadAttention 需固定序列长度，避免动态 Shape 触发 CPU 回退")
            fallback_penalty_ms_rdk += 0.25
        else:
            native_count += 0
            _warn(f"算子 {layer.op_type} ({layer.name}) 极易回退到 Cortex-A55 CPU，严重拖慢延迟")
            fallback_penalty_ms_rdk += 1.8

    effective_macs = total_macs * spec.repeat_steps
    fp32_mb = total_params * 4 / (1024 * 1024)
    int8_mb = total_params * 1 / (1024 * 1024)
    peak_act_mb = peak_act_bytes / (1024 * 1024)
    container_ram_mb = spec.runtime_overhead_mb + int8_mb * 2.0 + peak_act_mb * 4.0

    # RDK X5: 10 TOPS INT8 (有效利用率取保守 ~25% = 2.5 TMAC/s 含调度与 DDR 开销), 约 12.8 GB/s DDR 带宽 + 固定唤醒开销
    rdk_compute_ms = (effective_macs * 2.0) / (2.5e12) * 1000.0
    rdk_bw_ms = ((total_params + peak_act_bytes) * spec.repeat_steps) / (12.8e9) * 1000.0
    rdk_base_ms = 0.65 * spec.repeat_steps
    rdk_est_ms = max(rdk_compute_ms, rdk_bw_ms) + rdk_base_ms + fallback_penalty_ms_rdk * spec.repeat_steps

    # Jetson Orin Nano Super: 33 TOPS dense INT8 (有效 ~35% = 11.55 TMAC/s), 102 GB/s LPDDR5
    orin_compute_ms = (effective_macs * 2.0) / (11.55e12) * 1000.0
    orin_bw_ms = ((total_params + peak_act_bytes) * spec.repeat_steps) / (102.0e9) * 1000.0
    orin_est_ms = max(orin_compute_ms, orin_bw_ms) + 0.35 * spec.repeat_steps

    bpu_ratio = native_count / len(spec.layers)
    rdk_fps = 1000.0 / max(rdk_est_ms, 1e-6)
    orin_fps = 1000.0 / max(orin_est_ms, 1e-6)

    if container_ram_mb > 3072.0:
        _warn(f"预估容器内存 {container_ram_mb:.1f} MB 超出 AI-Perception 3072 MB 硬配额!")
    if rdk_fps < 15.0:
        _warn(f"RDK X5 预估帧率 {rdk_fps:.1f} Hz 低于 15 Hz 端侧控制目标")

    return ReadinessReport(
        model_name=spec.name,
        track=spec.track,
        variant=spec.variant,
        total_params=total_params,
        total_macs=effective_macs,
        fp32_weights_mb=round(fp32_mb, 3),
        int8_weights_mb=round(int8_mb, 3),
        peak_activation_mb=round(peak_act_mb, 3),
        estimated_container_ram_mb=round(container_ram_mb, 1),
        bpu_native_op_ratio=round(bpu_ratio, 3),
        rdk_x5_est_ms=round(rdk_est_ms, 2),
        rdk_x5_est_fps=round(rdk_fps, 1),
        orin_nano_super_est_ms=round(orin_est_ms, 2),
        orin_nano_super_est_fps=round(orin_fps, 1),
        fits_3gb_container=container_ram_mb <= 3072.0,
        meets_15hz_rdkx5=rdk_fps >= 15.0,
        warnings=tuple(warnings),
    )


def _conv_bn_relu_layers(prefix: str, in_hw: int, channels: Sequence[int]) -> list[LayerSpec]:
    layers: list[LayerSpec] = []
    c_in = 3
    hw = in_hw
    for idx, c_out in enumerate(channels):
        next_hw = max(1, (hw + 1) // 2)
        layers.append(LayerSpec(f"{prefix}_conv{idx}", "Conv2d", (1, c_in, hw, hw), (1, c_out, next_hw, next_hw), 3, bias=False))
        layers.append(LayerSpec(f"{prefix}_bn{idx}", "BatchNorm2d", (1, c_out, next_hw, next_hw), (1, c_out, next_hw, next_hw)))
        layers.append(LayerSpec(f"{prefix}_relu{idx}", "ReLU", (1, c_out, next_hw, next_hw), (1, c_out, next_hw, next_hw)))
        c_in = c_out
        hw = next_hw
    return layers


def build_default_track_specs() -> list[ModelSpec]:
    """构建 4 条赛道（未剪枝 vs 压缩后）的端侧架构评估基线列表。"""
    # Track 1: Spatial Fast-LeWM (Encoder + Parallel Prefix Dynamics)
    t1_full = ModelSpec(
        name="Fast-LeWM Spatial (Full)",
        track="Track 1 (JEPA)",
        variant="Full",
        layers=tuple(
            _conv_bn_relu_layers("t1f", 112, (32, 64, 128, 256))
            + [
                LayerSpec("t1f_proj", "Conv2d", (1, 256, 7, 7), (1, 8, 7, 7), 1),
                LayerSpec("t1f_dyn1", "Linear", (1, 408), (1, 512)),
                LayerSpec("t1f_dyn_relu", "ReLU", (1, 512), (1, 512)),
                LayerSpec("t1f_dyn2", "Linear", (1, 512), (1, 3136)),
            ]
        ),
        runtime_overhead_mb=220.0,
        notes="7x7 空间网格 + 单次并行 H=8 前缀预测，无循环依赖",
    )
    t1_pruned = ModelSpec(
        name="Fast-LeWM Spatial (Pruned 50%)",
        track="Track 1 (JEPA)",
        variant="Pruned 50%",
        layers=tuple(
            _conv_bn_relu_layers("t1p", 112, (16, 32, 64, 128))
            + [
                LayerSpec("t1p_proj", "Conv2d", (1, 128, 7, 7), (1, 8, 7, 7), 1),
                LayerSpec("t1p_dyn1", "Linear", (1, 408), (1, 256)),
                LayerSpec("t1p_dyn_relu", "ReLU", (1, 256), (1, 256)),
                LayerSpec("t1p_dyn2", "Linear", (1, 256), (1, 3136)),
            ]
        ),
        runtime_overhead_mb=200.0,
        notes="100% RDK X5 BPU 原生算子，适合实时避障前瞻",
    )

    # Track 2: Shortcut Flow World Model (16-step vs 1-step Pruned UNet)
    t2_16step = ModelSpec(
        name="Shortcut Flow UNet (16-Step)",
        track="Track 2 (Flow WM)",
        variant="16-Step Baseline",
        layers=tuple(
            _conv_bn_relu_layers("t2b", 64, (64, 128, 256))
            + [
                LayerSpec("t2b_mid", "Conv2d", (1, 256, 8, 8), (1, 256, 8, 8), 3),
                LayerSpec("t2b_up1", "ConvTranspose2d", (1, 256, 8, 8), (1, 128, 16, 16), 4),
                LayerSpec("t2b_up2", "ConvTranspose2d", (1, 128, 16, 16), (1, 64, 32, 32), 4),
                LayerSpec("t2b_up3", "ConvTranspose2d", (1, 64, 32, 32), (1, 3, 64, 64), 4),
            ]
        ),
        repeat_steps=16,
        runtime_overhead_mb=260.0,
        notes="16 步迭代去噪基准（端侧太慢，仅供画质上界对比）",
    )
    t2_1step = ModelSpec(
        name="Shortcut Flow UNet (1-Step Pruned)",
        track="Track 2 (Flow WM)",
        variant="1-Step + Pruned 50%",
        layers=tuple(
            _conv_bn_relu_layers("t2p", 64, (32, 64, 128))
            + [
                LayerSpec("t2p_mid", "Conv2d", (1, 128, 8, 8), (1, 128, 8, 8), 3),
                LayerSpec("t2p_up1", "ConvTranspose2d", (1, 128, 8, 8), (1, 64, 16, 16), 4),
                LayerSpec("t2p_up2", "ConvTranspose2d", (1, 64, 16, 16), (1, 32, 32, 32), 4),
                LayerSpec("t2p_up3", "ConvTranspose2d", (1, 32, 32, 32), (1, 3, 64, 64), 4),
            ]
        ),
        repeat_steps=1,
        runtime_overhead_mb=240.0,
        notes="Shortcut d=1 单步跳跃生成 + 50% 通道剪枝",
    )

    # Track 3: Edge ACT (LeRobot PushT + FLARE + Pruning/QAT) vs SmolVLA 450M
    t3_edge_act = ModelSpec(
        name="Edge ACT + FLARE (Pruned 50% QAT)",
        track="Track 3 (LeRobot)",
        variant="Pruned 50% QAT",
        layers=tuple(
            _conv_bn_relu_layers("t3p", 96, (32, 64, 128, 128))
            + [
                LayerSpec("t3p_pool", "AdaptiveAvgPool2d", (1, 128, 6, 6), (1, 128, 1, 1)),
                LayerSpec("t3p_fc1", "Linear", (1, 130), (1, 256)),
                LayerSpec("t3p_relu", "ReLU", (1, 256), (1, 256)),
                LayerSpec("t3p_mha", "MultiHeadAttention", (1, 8, 256), (1, 8, 256), num_heads=4),
                LayerSpec("t3p_head", "Linear", (1, 8, 256), (1, 8, 2)),
            ]
        ),
        runtime_overhead_mb=220.0,
        notes="FLARE 辅助损失推理期零开销丢弃；固定 chunk=8 适配 BPU",
    )
    t3_smolvla = ModelSpec(
        name="SmolVLA-450M Reference",
        track="Track 3 (LeRobot)",
        variant="Unpruned 450M",
        layers=tuple(
            _conv_bn_relu_layers("sv_vis", 224, (64, 128, 256, 512))
            + [LayerSpec("sv_vocab_proj", "Linear", (1, 64, 49280), (1, 64, 960), bias=False)]
            + [LayerSpec(f"sv_blk{i}_ln", "LayerNorm", (1, 64, 960), (1, 64, 960)) for i in range(44)]
            + [LayerSpec(f"sv_blk{i}_mha", "MultiHeadAttention", (1, 64, 960), (1, 64, 960), num_heads=15) for i in range(44)]
            + [LayerSpec(f"sv_blk{i}_ff1", "Linear", (1, 64, 960), (1, 64, 2560)) for i in range(44)]
            + [LayerSpec(f"sv_blk{i}_gelu", "GELU", (1, 64, 2560), (1, 64, 2560)) for i in range(44)]
            + [LayerSpec(f"sv_blk{i}_ff2", "Linear", (1, 64, 2560), (1, 64, 960)) for i in range(44)]
        ),
        repeat_steps=10,
        runtime_overhead_mb=1400.0,
        notes="对照基线：仅适合 Jetson Orin Nano Super (~10Hz)，不适合 RDK X5",
    )

    # Track 4: Cloud Dreamer -> Tiny Edge Actor (<150K params)
    t4_tiny_actor = ModelSpec(
        name="Dreamer-Distilled Tiny Edge Actor",
        track="Track 4 (Dreamer->Actor)",
        variant="Tiny Actor (<150K)",
        layers=tuple(
            _conv_bn_relu_layers("t4", 112, (16, 32, 64, 64))
            + [
                LayerSpec("t4_pool", "AdaptiveAvgPool2d", (1, 64, 7, 7), (1, 64, 1, 1)),
                LayerSpec("t4_fc1", "Linear", (1, 64), (1, 64)),
                LayerSpec("t4_relu", "ReLU", (1, 64), (1, 64)),
                LayerSpec("t4_out", "Linear", (1, 64), (1, 2)),
            ]
        ),
        runtime_overhead_mb=150.0,
        notes="100% Conv+BN+ReLU+Linear，完美跑满 RDK X5 BPU 支持 100Hz 同步控制",
    )
    # Track 5: Egocentric 4-ch RGB-D Policy (FLARE + KI + Pruned 35%)
    t5_ego_rgbd = ModelSpec(
        name="Ego RGB-D Policy (4ch Pruned)",
        track="Track 5 (Ego RGB-D+CBF)",
        variant="Pruned 35%",
        layers=(
            LayerSpec("t5_conv0", "Conv2d", (1, 4, 64, 64), (1, 16, 32, 32), 3, bias=False),
            LayerSpec("t5_bn0", "BatchNorm2d", (1, 16, 32, 32), (1, 16, 32, 32)),
            LayerSpec("t5_relu0", "ReLU", (1, 16, 32, 32), (1, 16, 32, 32)),
            LayerSpec("t5_conv1", "Conv2d", (1, 16, 32, 32), (1, 32, 16, 16), 3, bias=False),
            LayerSpec("t5_bn1", "BatchNorm2d", (1, 32, 16, 16), (1, 32, 16, 16)),
            LayerSpec("t5_relu1", "ReLU", (1, 32, 16, 16), (1, 32, 16, 16)),
            LayerSpec("t5_conv2", "Conv2d", (1, 32, 16, 16), (1, 64, 8, 8), 3, bias=False),
            LayerSpec("t5_bn2", "BatchNorm2d", (1, 64, 8, 8), (1, 64, 8, 8)),
            LayerSpec("t5_relu2", "ReLU", (1, 64, 8, 8), (1, 64, 8, 8)),
            LayerSpec("t5_pool", "AdaptiveAvgPool2d", (1, 64, 8, 8), (1, 64, 2, 2)),
            LayerSpec("t5_fc1", "Linear", (1, 256), (1, 128)),
            LayerSpec("t5_relu_fc", "ReLU", (1, 128), (1, 128)),
            LayerSpec("t5_fc2", "Linear", (1, 128), (1, 128)),
            LayerSpec("t5_relu_fc2", "ReLU", (1, 128), (1, 128)),
            LayerSpec("t5_head", "Linear", (1, 128), (1, 12)),
        ),
        runtime_overhead_mb=180.0,
        notes="4通道 RGB+双目深度输入，100% RDK X5 BPU 原生算子 + 外部 2D CBF 护栏",
    )
    return [t1_full, t1_pruned, t2_16step, t2_1step, t3_edge_act, t3_smolvla, t4_tiny_actor, t5_ego_rgbd]


def render_markdown_matrix(reports: Sequence[ReadinessReport]) -> str:
    """生成可直接落盘的端侧可部署性评估 Markdown 表格。"""
    lines = [
        "# 端侧模型 BPU / TensorRT 可部署性静态评估矩阵",
        "",
        "> 由 `model-lab/tools/bpu_readiness_analyzer.py` 基于各赛道网络结构自动计算生成。",
        "> **约束基线**：`RDK X5` (`Sunrise 5 BPU bayes-e`, 10 TOPS INT8, `AI-Perception` 容器上限 `3072 MB`, 目标 `>= 15 Hz`)；`Orin Nano Super` (`33 TOPS dense INT8`, `102 GB/s`)。",
        "",
        "| 赛道 | 模型及变体 | 参数量 | MACs | INT8权重(MB) | 预估容器RAM(MB) | `bayes-e` 原生算子率 | RDK X5 预估(ms / Hz) | Orin Nano Super 预估(ms / Hz) | 通过3GB & 15Hz门禁 |",
        "| :--- | :--- | ---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: |",
    ]
    for r in reports:
        gate = "PASS" if (r.fits_3gb_container and r.meets_15hz_rdkx5) else "WARN/OVER"
        lines.append(
            f"| {r.track} | {r.model_name} | {r.total_params:,} | {r.total_macs:,} | "
            f"{r.int8_weights_mb:.3f} | {r.estimated_container_ram_mb:.1f} | "
            f"{r.bpu_native_op_ratio * 100:.0f}% | "
            f"{r.rdk_x5_est_ms:.2f}ms / {r.rdk_x5_est_fps:.1f}Hz | "
            f"{r.orin_nano_super_est_ms:.2f}ms / {r.orin_nano_super_est_fps:.1f}Hz | {gate} |"
        )
    lines.extend(["", "## 编译器风险与算子告警明细", ""])
    for r in reports:
        if r.warnings:
            lines.append(f"- **{r.model_name}**: " + "；".join(r.warnings))
    lines.append("")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Analyze edge model readiness for RDK X5 BPU & Orin Nano Super")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Optional path to write Markdown matrix")
    args = parser.parse_args(argv)

    reports = [analyze_model(spec) for spec in build_default_track_specs()]
    md = render_markdown_matrix(reports)
    if args.markdown_out is not None:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(md, encoding="utf-8")
        print(f"Wrote BPU readiness matrix to {args.markdown_out}")
    else:
        print(md)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
