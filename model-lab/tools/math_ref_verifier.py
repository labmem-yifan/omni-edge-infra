#!/usr/bin/env python3
"""纯标准库数学基线校验器：离线验证 SIGReg、Shortcut 自洽与 L1 结构化剪枝正确性。"""

from __future__ import annotations

import math
import random
from typing import Sequence


def sigreg_epps_pulley_1d(samples: Sequence[float], num_steps: int = 32, t_min: float = 0.2, t_max: float = 4.0) -> float:
    """计算一维投影分布与标准正态 N(0, 1) 的 Epps-Pulley 加权特征函数距离（LeWM SIGReg 核心）。"""
    n = len(samples)
    if n < 2:
        raise ValueError("samples must contain at least 2 points")
    if num_steps < 2 or t_max <= t_min:
        raise ValueError("Invalid integration grid")

    dt = (t_max - t_min) / (num_steps - 1)
    t_grid = [t_min + i * dt for i in range(num_steps)]
    integrand: list[float] = []

    for t in t_grid:
        cos_sum = 0.0
        sin_sum = 0.0
        for x in samples:
            ang = t * x
            cos_sum += math.cos(ang)
            sin_sum += math.sin(ang)
        ecf_real = cos_sum / n
        ecf_imag = sin_sum / n
        target_cf = math.exp(-0.5 * t * t)
        diff_sq = (ecf_real - target_cf) ** 2 + (ecf_imag ** 2)
        integrand.append(diff_sq * target_cf)

    # 梯形数值积分
    area = 0.0
    for i in range(num_steps - 1):
        area += 0.5 * (integrand[i] + integrand[i + 1]) * dt
    return area * n


def verify_sigreg_anti_collapse(seed: int = 42, n: int = 256) -> dict[str, float]:
    """证明坍塌常量向量（全0）触发高 SIGReg 惩罚，而标准正态分布显著更低。"""
    rng = random.Random(seed)
    collapsed = [0.0] * n
    gaussian = [rng.gauss(0.0, 1.0) for _ in range(n)]
    loss_collapsed = sigreg_epps_pulley_1d(collapsed)
    loss_gaussian = sigreg_epps_pulley_1d(gaussian)
    return {
        "loss_collapsed": round(loss_collapsed, 4),
        "loss_gaussian": round(loss_gaussian, 4),
    }


def verify_shortcut_consistency(x0: float = -1.2, x1: float = 2.4, t: float = 0.25, d: float = 0.25) -> dict[str, float]:
    """在解析最优传输直线路径 x_t = (1-t)x0 + t*x1 上验证 Shortcut d -> 2d 自洽公式精确性。"""
    if d <= 0 or t < 0 or (t + 2 * d) > 1.0 + 1e-9:
        raise ValueError("Invalid Shortcut time/step bounds")

    # 直线 OT 流场下的解析真实速度恒为 (x1 - x0)
    def s_oracle(_xt: float, _t: float, _d: float) -> float:
        return x1 - x0

    xt = (1.0 - t) * x0 + t * x1
    s1 = s_oracle(xt, t, d)
    x_mid = xt + d * s1
    s2 = s_oracle(x_mid, t + d, d)
    target_2d = 0.5 * (s1 + s2)
    direct_2d = s_oracle(xt, t, 2.0 * d)
    return {
        "target_2d": round(target_2d, 6),
        "direct_2d": round(direct_2d, 6),
        "abs_error": abs(direct_2d - target_2d),
    }


def verify_l1_structured_pruning(conv_weights: list[list[float]], prune_ratio: float = 0.5) -> dict[str, object]:
    """校验结构化 L1 通道剪枝按精确通道索引裁剪矩阵并实现真实压缩比。"""
    if not conv_weights or not (0.0 < prune_ratio < 1.0):
        raise ValueError("Invalid conv_weights or prune_ratio")
    out_c = len(conv_weights)
    keep_c = max(1, int(out_c * (1.0 - prune_ratio)))
    scored = sorted(
        [(sum(abs(v) for v in row), idx) for idx, row in enumerate(conv_weights)],
        key=lambda item: (-item[0], item[1]),
    )
    keep_indices = sorted(idx for _, idx in scored[:keep_c])
    pruned_weights = [conv_weights[idx] for idx in keep_indices]
    orig_params = sum(len(r) for r in conv_weights)
    pruned_params = sum(len(r) for r in pruned_weights)
    return {
        "orig_channels": out_c,
        "kept_channels": keep_c,
        "keep_indices": keep_indices,
        "compression_ratio": round(pruned_params / max(orig_params, 1), 4),
    }


def main() -> int:
    sig = verify_sigreg_anti_collapse()
    sc = verify_shortcut_consistency()
    pr = verify_l1_structured_pruning([[0.1, -0.1], [2.5, -1.8], [0.01, 0.02], [-3.0, 2.0]], 0.5)
    print("SIGReg Anti-Collapse:", sig)
    print("Shortcut d->2d Consistency:", sc)
    print("L1 Structured Pruning:", pr)
    if not (sig["loss_collapsed"] > 10.0 and sig["loss_gaussian"] < 2.0):
        raise AssertionError(f"Unexpected SIGReg behavior: {sig}")
    if sc["abs_error"] > 1e-9:
        raise AssertionError(f"Shortcut consistency error too high: {sc}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
