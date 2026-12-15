#!/usr/bin/env python3
"""RDK X5 (BPU bayes-e) PTQ 校准集纯标准库生成器与 YAML 一致性门禁校验器。

设计约束：
  1. 严格零第三方依赖（不导入 numpy / PyYAML），直接使用 Python 3.12 标准库 struct 写出标准
     NumPy `.npy` v1.0（little-endian IEEE-754 float32, 64 字节对齐头），可被 OpenExplorer
     `hb_mapper` 与板端 NumPy 无缝加载；
  2. 支持 `--validate-yaml` 对部署配置做离线强校验，拦截 `march != bayes-e`、路径穿越、
     以及 `preprocess_on: True` 搭配 `cal_data_type: float32`（`.npy` 二次 `/255` 量化坍缩）等致命坑。
"""

from __future__ import annotations

import argparse
import ast
import json
import math
import random
import struct
import sys
from pathlib import Path
from typing import Any

VALID_TARGETS = ("encoder", "dynamics", "tiny_actor", "edge_act", "ego_rgbd", "all")

# 每个校准目录对应唯一的张量形状与合成数据物理分布，严格对齐 deploy_rdkx5/*.yaml
CALIB_SPECS: dict[str, dict[str, Any]] = {
    "calib_images_112": {
        "shape": (1, 3, 112, 112),
        "kind": "rgb_image",
        "targets": ("encoder", "tiny_actor"),
    },
    "calib_latent_z0": {
        "shape": (1, 392),
        "kind": "latent_vec",
        "targets": ("dynamics",),
    },
    "calib_action_prefix": {
        "shape": (1, 16),
        "kind": "action_prefix",
        "targets": ("dynamics",),
    },
    "calib_images_96": {
        "shape": (1, 3, 96, 96),
        "kind": "rgb_image",
        "targets": ("edge_act",),
    },
    "calib_state_2": {
        "shape": (1, 2),
        "kind": "state_vec",
        "targets": ("edge_act",),
    },
    "calib_rgbd_rgb_64": {
        "shape": (1, 3, 64, 64),
        "kind": "rgb_image",
        "targets": ("ego_rgbd",),
    },
    "calib_rgbd_depth_64": {
        "shape": (1, 1, 64, 64),
        "kind": "depth_map",
        "targets": ("ego_rgbd",),
    },
}


def validate_safe_path(raw_path: str | Path, label: str = "path") -> Path:
    """拒绝空字节与显式 `..` 路径穿越片段，防止校准目录或配置校验越权读写。"""
    text = str(raw_path)
    if not text or "\x00" in text:
        raise ValueError(f"非法 {label}: 路径为空或包含空字节")
    p = Path(text)
    if ".." in p.parts:
        raise ValueError(f"非法 {label} ({text}): 禁止包含 '..' 路径穿越片段")
    return p


def write_npy_f32(path: Path, shape: tuple[int, ...], values: list[float]) -> None:
    """使用纯标准库 struct 写出符合 NumPy `.npy` v1.0 规范的 `<f4` 文件。"""
    expected_count = math.prod(shape)
    if expected_count <= 0:
        raise ValueError(f"无效张量形状 {shape}: 元素总数必须 > 0")
    if len(values) != expected_count:
        raise ValueError(f"张量元素数量 {len(values)} 与形状 {shape} ({expected_count}) 不匹配")
    for idx, val in enumerate(values):
        if not math.isfinite(val):
            raise ValueError(f"检测到非有限浮点值 (idx={idx}, val={val})，拒绝写入 {path}")

    # NumPy `.npy` v1.0 要求 (6B magic + 2B version + 2B header_len + header_bytes) 总长为 64 的倍数
    shape_repr = f"({shape[0]},)" if len(shape) == 1 else repr(shape)
    base_header = f"{{'descr': '<f4', 'fortran_order': False, 'shape': {shape_repr}, }}"
    raw_len = 10 + len(base_header.encode("latin1")) + 1  # +1 为结尾 '\n'
    pad_len = (64 - (raw_len % 64)) % 64
    header_bytes = (base_header + (" " * pad_len) + "\n").encode("latin1")

    payload = struct.pack(f"<{expected_count}f", *values)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as fp:
        fp.write(b"\x93NUMPY\x01\x00")
        fp.write(struct.pack("<H", len(header_bytes)))
        fp.write(header_bytes)
        fp.write(payload)


def read_npy_header(path: Path) -> dict[str, Any]:
    """轻量读取 `.npy` v1.0/v2.0 头信息，用于校验校准集 dtype 与 shape 一致性。"""
    with path.open("rb") as fp:
        magic = fp.read(6)
        if magic != b"\x93NUMPY":
            raise ValueError(f"{path} 不是合法的 .npy 文件 (magic={magic!r})")
        ver = fp.read(2)
        if ver == b"\x01\x00":
            hlen = struct.unpack("<H", fp.read(2))[0]
        elif ver == b"\x02\x00":
            hlen = struct.unpack("<I", fp.read(4))[0]
        else:
            raise ValueError(f"{path} 不支持的 .npy 版本: {ver!r}")
        header_str = fp.read(hlen).decode("latin1").strip()
    meta = ast.literal_eval(header_str)
    if not isinstance(meta, dict) or "descr" not in meta or "shape" not in meta:
        raise ValueError(f"{path} .npy 头字典格式异常: {header_str}")
    return meta


def parse_simple_yaml(yaml_path: Path) -> dict[str, dict[str, Any]]:
    """纯标准库解析 OpenExplorer 两级缩进 YAML 配置（保留布尔、数值与分号字符串）。"""
    sections: dict[str, dict[str, Any]] = {}
    current_section: str | None = None

    for lineno, raw_line in enumerate(yaml_path.read_text(encoding="utf-8").splitlines(), start=1):
        # 剥离行尾注释（仅处理引号外部的 #）
        in_quote: str | None = None
        cleaned_chars: list[str] = []
        for ch in raw_line:
            if ch in ("'", '"'):
                if in_quote is None:
                    in_quote = ch
                elif in_quote == ch:
                    in_quote = None
            if ch == "#" and in_quote is None:
                break
            cleaned_chars.append(ch)
        line = "".join(cleaned_chars).rstrip()
        if not line.strip():
            continue

        indent = len(line) - len(line.lstrip(" "))
        stripped = line.strip()
        if ":" not in stripped:
            raise ValueError(f"{yaml_path}:{lineno} 语法错误，缺少 ':' -> {raw_line}")
        key, val_raw = stripped.split(":", 1)
        key = key.strip()
        val_str = val_raw.strip()

        if indent == 0 and not val_str:
            current_section = key
            sections.setdefault(current_section, {})
            continue

        if current_section is None:
            sections.setdefault("_root", {})[key] = _coerce_yaml_scalar(val_str)
        else:
            sections[current_section][key] = _coerce_yaml_scalar(val_str)

    return sections


def _coerce_yaml_scalar(val_str: str) -> Any:
    if (val_str.startswith('"') and val_str.endswith('"')) or (val_str.startswith("'") and val_str.endswith("'")):
        unquoted = val_str[1:-1]
        low_u = unquoted.strip().lower()
        if low_u == "true":
            return True
        if low_u == "false":
            return False
        return unquoted
    low = val_str.lower()
    if low == "true":
        return True
    if low == "false":
        return False
    try:
        if "." in val_str or "e" in low:
            return float(val_str)
        return int(val_str)
    except ValueError:
        return val_str


def _parse_bool_flag(val: Any, field_name: str, yaml_path: Path) -> bool | None:
    if val is None:
        return None
    if isinstance(val, bool):
        return val
    if isinstance(val, str):
        low = val.strip().lower()
        if low == "true":
            return True
        if low == "false":
            return False
    raise ValueError(f"{yaml_path} 字段 {field_name} 必须为布尔值 (True/False)，收到 {val!r}")


def validate_yaml_config(
    yaml_path: Path,
    check_calib_files: bool = False,
    calib_base_dir: Path | None = None,
) -> dict[str, Any]:
    """校验 RDK X5 OpenExplorer YAML 契约与 PTQ 数值一致性，发现致命隐患直接抛 ValueError。"""
    safe_yaml = validate_safe_path(yaml_path, "yaml_path")
    if not safe_yaml.is_file():
        raise FileNotFoundError(f"找不到 YAML 配置文件: {safe_yaml}")

    cfg = parse_simple_yaml(safe_yaml)
    model_p = cfg.get("model_parameters", {})
    input_p = cfg.get("input_parameters", {})
    calib_p = cfg.get("calibration_parameters", {})

    march = str(model_p.get("march", "")).strip()
    if march != "bayes-e":
        raise ValueError(
            f"{safe_yaml} 硬件架构错误: march={march!r}。RDK X5 必须固定为 'bayes-e'，"
            "严禁使用 'nash-e' (S100/J6) 或 'bernoulli2' (X3)！"
        )

    names = [s.strip() for s in str(input_p.get("input_name", "")).split(";") if s.strip()]
    shapes = [s.strip() for s in str(input_p.get("input_shape", "")).split(";") if s.strip()]
    types_rt = [s.strip() for s in str(input_p.get("input_type_rt", "")).split(";") if s.strip()]
    norm_types = [s.strip() for s in str(input_p.get("norm_type", "")).split(";") if s.strip()]
    cal_dirs = [s.strip() for s in str(calib_p.get("cal_data_dir", "")).split(";") if s.strip()]
    cal_types = [s.strip() for s in str(calib_p.get("cal_data_type", "")).split(";") if s.strip()]
    preprocess_on = _parse_bool_flag(calib_p.get("preprocess_on", None), "preprocess_on", safe_yaml)

    if not names or not (len(names) == len(shapes) == len(types_rt) == len(cal_dirs) == len(cal_types)):
        raise ValueError(
            f"{safe_yaml} 多输入分号字段数量不对齐: "
            f"input_name={len(names)}, input_shape={len(shapes)}, input_type_rt={len(types_rt)}, "
            f"cal_data_dir={len(cal_dirs)}, cal_data_type={len(cal_types)}"
        )

    # 关键防坑门禁：校验每路 input_shape 维度必须全部为正整数 (>0)，并校验 cal_data_dir 禁止 '..' 路径穿越
    parsed_shapes: list[tuple[int, ...]] = []
    for idx, (rt_t, shp_s, cdir) in enumerate(zip(types_rt, shapes, cal_dirs)):
        validate_safe_path(cdir, f"cal_data_dir[{idx}]")
        try:
            dims = tuple(int(d) for d in shp_s.lower().split("x"))
        except ValueError as exc:
            raise ValueError(f"{safe_yaml} 第 {idx} 路输入 ({names[idx]}) input_shape={shp_s!r} 非法: {exc}") from exc
        if not dims or any(d <= 0 for d in dims):
            raise ValueError(
                f"{safe_yaml} 第 {idx} 路输入 ({names[idx]}) input_shape={shp_s!r} 存在非正维度，所有维度必须 > 0！"
            )
        parsed_shapes.append(dims)
        if rt_t == "nv12" and (len(dims) != 4 or dims[1] != 3):
            raise ValueError(
                f"{safe_yaml} 第 {idx} 路输入 ({names[idx]}) 将 {shp_s} 设为了 nv12，"
                "BPU 硬件 nv12->rgb 仅支持 1x3xHxW 图像输入！"
            )

    # 关键防坑门禁：检测 preprocess_on=True + cal_data_type=float32 导致的二次 /255 量化坍缩风险
    has_float32 = any(ct.lower() == "float32" for ct in cal_types)
    has_data_scale = any("data_scale" in nt for nt in norm_types)
    if preprocess_on is True and has_float32:
        raise ValueError(
            f"{safe_yaml} 存在致命 PTQ 二次归一化风险: preprocess_on=True 且 cal_data_type={cal_types!r}"
            f"{' (norm_type=' + ';'.join(norm_types) + ')' if has_data_scale else ''}。"
            "若校准目录存放的是已归一化到 [0,1] 的 float32 .npy 样本，hb_mapper 开启 preprocess_on=True "
            "会对其再做一次 data_scale (x/255)，导致 PTQ 激活全部坍缩到 ~0.0039！"
            "请将 preprocess_on 改为 False，或改用 uint8 [0,255] 原始校准图像并设 cal_data_type: uint8。"
        )

    calib_checks: list[dict[str, Any]] = []
    base_dir = calib_base_dir if calib_base_dir is not None else safe_yaml.parent
    for idx, (cdir, ctype, expected_shape) in enumerate(zip(cal_dirs, cal_types, parsed_shapes)):
        resolved_dir = (base_dir / cdir).resolve() if not Path(cdir).is_absolute() else Path(cdir)
        npy_files = sorted(resolved_dir.glob("*.npy")) if resolved_dir.is_dir() else []
        if check_calib_files:
            if not resolved_dir.is_dir():
                raise FileNotFoundError(f"{safe_yaml} 校准目录不存在: {resolved_dir}")
            if not npy_files:
                raise FileNotFoundError(f"{safe_yaml} 校准目录 {resolved_dir} 内未找到任何 .npy 文件")
            sample_meta = read_npy_header(npy_files[0])
            if tuple(sample_meta["shape"]) != expected_shape:
                raise ValueError(
                    f"{safe_yaml} 第 {idx} 路校准样本形状不匹配: 期望 {expected_shape}, 实际 {sample_meta['shape']}"
                )
            if ctype.lower() == "float32" and sample_meta["descr"] != "<f4":
                raise ValueError(
                    f"{safe_yaml} 第 {idx} 路校准样本 dtype 不匹配: 期望 '<f4', 实际 {sample_meta['descr']!r}"
                )
        calib_checks.append(
            {
                "input_name": names[idx],
                "expected_shape": list(expected_shape),
                "cal_data_dir": cdir,
                "cal_data_type": ctype,
                "dir_exists": resolved_dir.is_dir(),
                "npy_count": len(npy_files),
            }
        )

    return {
        "yaml": str(safe_yaml),
        "march": march,
        "preprocess_on": preprocess_on,
        "onnx_model": model_p.get("onnx_model"),
        "inputs": calib_checks,
        "status": "PASS",
    }


def _generate_sample_values(kind: str, shape: tuple[int, ...], rng: random.Random, sample_idx: int) -> list[float]:
    """为各赛道生成贴近真实物理分布的确定性校准样本，避免全零校准导致激活范围估计失效。"""
    n_elems = math.prod(shape)
    if kind == "rgb_image":
        _, c, h, w = shape
        # 生成带走廊边界梯度、随机障碍块与目标色块的合成视觉图（范围 [0, 1]）
        vals = [0.0] * n_elems
        ox = rng.randint(max(2, w // 6), max(3, w - w // 6))
        oy = rng.randint(max(2, h // 4), max(3, h - h // 5))
        box_r = max(3, min(h, w) // 10)
        gx = rng.randint(max(2, w // 6), max(3, w - w // 6))
        gy = rng.randint(max(2, h // 6), max(3, h // 3))
        phase = (sample_idx % 17) * 0.03
        for y in range(h):
            row_grad = 0.15 + 0.55 * (y / max(1, h - 1))
            for x in range(w):
                in_obs = abs(x - ox) <= box_r and abs(y - oy) <= box_r
                in_goal = abs(x - gx) <= box_r and abs(y - gy) <= box_r
                noise = rng.uniform(-0.04, 0.04)
                if in_obs:
                    r_v, g_v, b_v = 0.12, 0.25, 0.85
                elif in_goal:
                    r_v, g_v, b_v = 0.15, 0.88, 0.22
                else:
                    r_v = row_grad + phase + noise
                    g_v = row_grad * 0.92 + noise
                    b_v = row_grad * 0.85 + noise
                pix = (
                    min(1.0, max(0.0, r_v)),
                    min(1.0, max(0.0, g_v)),
                    min(1.0, max(0.0, b_v)),
                )
                for ch in range(c):
                    vals[(ch * h + y) * w + x] = round(pix[ch], 6)
        return vals

    if kind == "depth_map":
        _, _, h, w = shape
        vals = [0.0] * n_elems
        cx = rng.uniform(0.2 * w, 0.8 * w)
        cy = rng.uniform(0.25 * h, 0.75 * h)
        rad = rng.uniform(0.08 * w, 0.18 * w)
        obs_depth = rng.uniform(0.12, 0.65)
        for y in range(h):
            floor_d = 0.25 + 0.65 * (1.0 - y / max(1, h - 1))
            for x in range(w):
                # 模拟双目 GS130W 约 2% 边缘无效空洞 (depth = 0.0)
                if rng.random() < 0.02:
                    d_val = 0.0
                elif math.hypot(x - cx, y - cy) <= rad:
                    d_val = obs_depth + rng.gauss(0.0, 0.015)
                else:
                    d_val = floor_d + rng.gauss(0.0, 0.02)
                vals[y * w + x] = round(min(1.0, max(0.0, d_val)), 6)
        return vals

    if kind == "latent_vec":
        # 对齐 SIGReg 后的近似单位各向同性潜空间分布 N(0, 0.5^2)
        return [round(max(-3.5, min(3.5, rng.gauss(0.0, 0.5))), 6) for _ in range(n_elems)]

    if kind == "action_prefix":
        # 8 步 [vx, wz] 动作前缀：vx in [-0.3, 1.0], wz in [-2.0, 2.0]
        vals = []
        for i in range(n_elems):
            if i % 2 == 0:
                vals.append(round(rng.uniform(-0.3, 1.0), 6))
            else:
                vals.append(round(rng.uniform(-2.0, 2.0), 6))
        return vals

    if kind == "state_vec":
        # PushT / 底盘 2D 归一化状态 [-0.8, 0.8]
        return [round(rng.uniform(-0.8, 0.8), 6) for _ in range(n_elems)]

    raise ValueError(f"未知校准样本类型: {kind}")


def generate_calibration_bundle(
    target: str,
    count: int,
    seed: int,
    out_dir: Path,
    validate_yaml: Path | None = None,
    check_calib_files: bool = False,
) -> dict[str, Any]:
    """生成指定目标赛道的 `.npy` 校准数据集与 `calib_manifest.json` 清单。"""
    if target not in VALID_TARGETS:
        raise ValueError(f"无效 target={target!r}，必须为 {VALID_TARGETS} 之一")
    if count <= 0:
        raise ValueError(f"无效 count={count}: 校准样本数必须 > 0")
    if seed < 0:
        raise ValueError(f"无效 seed={seed}: 随机种子必须 >= 0")

    safe_out_dir = validate_safe_path(out_dir, "out_dir")
    yaml_report: dict[str, Any] | None = None
    if validate_yaml is not None:
        # 先验证 YAML 契约（若 preprocess_on/march 有致命错误立即阻断，避免生成无用文件）
        yaml_report = validate_yaml_config(validate_yaml, check_calib_files=False)

    selected_dirs = [
        dir_name
        for dir_name, spec in CALIB_SPECS.items()
        if target == "all" or target in spec["targets"]
    ]

    safe_out_dir.mkdir(parents=True, exist_ok=True)
    datasets_meta: dict[str, Any] = {}

    for dir_idx, dir_name in enumerate(selected_dirs):
        spec = CALIB_SPECS[dir_name]
        shape: tuple[int, ...] = spec["shape"]
        kind: str = spec["kind"]
        subdir = safe_out_dir / dir_name
        subdir.mkdir(parents=True, exist_ok=True)

        # 为每个目录派生独立确定性种子，确保单独生成某赛道与 --target all 产出完全一致
        rng = random.Random(seed + dir_idx * 10007)
        global_min = math.inf
        global_max = -math.inf
        total_sum = 0.0
        total_elems = 0
        files_written: list[str] = []

        for idx in range(count):
            values = _generate_sample_values(kind, shape, rng, idx)
            fname = f"sample_{idx:04d}.npy"
            write_npy_f32(subdir / fname, shape, values)
            files_written.append(fname)
            local_min = min(values)
            local_max = max(values)
            if local_min < global_min:
                global_min = local_min
            if local_max > global_max:
                global_max = local_max
            total_sum += sum(values)
            total_elems += len(values)

        datasets_meta[dir_name] = {
            "path": str(subdir),
            "targets": list(spec["targets"]),
            "shape": list(shape),
            "dtype": "float32",
            "count": count,
            "files_preview": files_written[:3],
            "stats": {
                "min": round(global_min, 6),
                "max": round(global_max, 6),
                "mean": round(total_sum / max(1, total_elems), 6),
            },
        }

    if validate_yaml is not None and check_calib_files:
        yaml_report = validate_yaml_config(validate_yaml, check_calib_files=True, calib_base_dir=safe_out_dir)

    manifest = {
        "schema_version": "omni-ptq-calib/v1",
        "target": target,
        "count": count,
        "seed": seed,
        "out_dir": str(safe_out_dir),
        "datasets": datasets_meta,
        "yaml_validation": yaml_report,
    }
    manifest_path = safe_out_dir / "calib_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return manifest


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="RDK X5 (bayes-e) PTQ 校准集纯标准库生成器与 YAML 校验器")
    parser.add_argument("--target", default="all", choices=VALID_TARGETS, help="目标模型赛道")
    parser.add_argument("--count", type=int, default=100, help="每个输入目录生成的 .npy 样本数 (>0)")
    parser.add_argument("--seed", type=int, default=42, help="确定性随机种子 (>=0)")
    parser.add_argument("--out-dir", default=".", help="校准集输出根目录")
    parser.add_argument("--validate-yaml", default=None, help="待校验的 OpenExplorer YAML 文件路径")
    parser.add_argument("--validate-only", action="store_true", help="仅校验 YAML 不生成校准文件")
    parser.add_argument("--check-files", action="store_true", help="校验 YAML 时同步检查磁盘 .npy 形状与 dtype")
    args = parser.parse_args(argv)

    try:
        if args.validate_only:
            if not args.validate_yaml:
                raise ValueError("--validate-only 必须配合 --validate-yaml 使用")
            report = validate_yaml_config(Path(args.validate_yaml), check_calib_files=args.check_files)
            print(json.dumps(report, indent=2, ensure_ascii=False))
            return 0

        manifest = generate_calibration_bundle(
            target=args.target,
            count=args.count,
            seed=args.seed,
            out_dir=Path(args.out_dir),
            validate_yaml=Path(args.validate_yaml) if args.validate_yaml else None,
            check_calib_files=args.check_files,
        )
        print(json.dumps(manifest, indent=2, ensure_ascii=False))
        return 0
    except (ValueError, FileNotFoundError) as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
