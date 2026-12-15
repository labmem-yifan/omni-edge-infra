#!/usr/bin/env python3
"""纯标准库 nbformat v4 生成器：将 5 个赛道脚本打包为可一键拖拽进 Colab 的 .ipynb 笔记本，并执行 AST 语法校验。"""

from __future__ import annotations

import ast
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TRACKS_DIR = ROOT / "tracks"
NOTEBOOKS_DIR = ROOT / "notebooks"


NOTEBOOK_SPECS = [
    {
        "src": "track1_lewm_sigreg_fast_shield.py",
        "out": "01_lewm_sigreg_fast_spatial_shield.ipynb",
        "title": "# Track 1: LeWorldModel (SIGReg) + Fast-LeWM + 7x7 空间网格 + DepGraph 剪枝 + SafetyShield",
        "desc": (
            "1. 右上角 **更改运行时类型 → 选择 `L4` 或 `A100`**；\n"
            "2. 点击 **全部运行**，授权 Google Drive 后即可后台托管（末尾自带 `runtime.unassign()` 自动关机）；\n"
            "3. 产物保存在 `MyDrive/omni_model_lab/track1_lewm_fast/`（含 `perfetto_trace.json`、`track1_fast_lewm_vs_shield.gif` 与静态 `opset=11` ONNX）。"
        ),
        "pip": "timm imageio onnx onnxsim torch-pruning",
    },
    {
        "src": "track2_shortcut_flow_wm.py",
        "out": "02_shortcut_flow_world_model.ipynb",
        "title": "# Track 2: 1~2 步 Shortcut Flow-Matching 扩散世界模型 + UNet 结构化剪枝",
        "desc": (
            "1. 验证 `Shortcut Models` 单阶段自洽步长跳跃（`16 步 → 4 步 → 2 步 → 1 步`）；\n"
            "2. 对比 `ms/frame` 与 `PSNR`，生成 `16/2/1` 步同屏对比 GIF 与静态 1-step ONNX；\n"
            "3. 产物保存在 `MyDrive/omni_model_lab/track2_shortcut_flow/`。"
        ),
        "pip": "imageio onnx torch-pruning",
    },
    {
        "src": "track3_lerobot_pusht_act_qat.py",
        "out": "03_lerobot_pusht_act_pruning_qat.ipynb",
        "title": "# Track 3: LeRobot `pusht` + Edge ACT + FLARE 未来对齐 + 帕累托剪枝 + STE INT8 QAT",
        "desc": (
            "1. 加载 HuggingFace `lerobot/pusht` 数据集，训练融合 **FLARE** 隐式世界对齐的 Edge ACT；\n"
            "2. 跑通 `0% / 30% / 50%` DepGraph 帕累托剪枝扫频 + STE INT8 QAT 微调；\n"
            "3. 产物保存在 `MyDrive/omni_model_lab/track3_lerobot_act_qat/`。"
        ),
        "pip": "lerobot datasets onnx torch-pruning",
    },
    {
        "src": "track4_cloud_dreamer_tiny_actor.py",
        "out": "04_dreamer_cloud_to_tiny_actor.ipynb",
        "title": "# Track 4: 云端世界模型“做梦” -> 端侧极小 `<150K` Tiny Actor 策略蒸馏",
        "desc": (
            "1. 在云端 GPU 训练高容量世界模型后冻结，在可微潜空间梦境中练出 `<150K` 参数极简前馈策略；\n"
            "2. 验证 RDK X5 BPU `<1ms`（100Hz 同频）上机可行性与 `LocalSafetyShield` 闭环；\n"
            "3. 产物保存在 `MyDrive/omni_model_lab/track4_dreamer_tiny_actor/`。"
        ),
        "pip": "imageio onnx",
    },
    {
        "src": "track5_ego_rgbd_rtc_cbf_ood.py",
        "out": "05_egocentric_rgbd_rtc_cbf_ood.ipynb",
        "title": "# Track 5 (Tier-1 差距补齐): 第一视角 RGB-D + FLARE/KI + 异步 RTC + 2D CBF + OOD 评测",
        "desc": (
            "1. 跳出 2D 俯视理想地图，使用第一视角 3D 光线投射走廊（64x64 4通道 RGB-D 含双目噪点/空洞）；\n"
            "2. 融合 `FLARE` + `Knowledge Insulation` 梯度隔离训练，在 OOD 障碍物偏移 + 2 步异步延迟下对比 `Sync Raw` vs `RTC+标量护栏` vs `RTC+2D CBF`；\n"
            "3. 产物保存在 `MyDrive/omni_model_lab/track5_ego_rgbd_rtc_cbf/`。"
        ),
        "pip": "imageio onnx torch-pruning",
    },
]


def _to_source_lines(text: str) -> list[str]:
    return [line + "\n" for line in text.splitlines()]


def build_notebook(spec: dict[str, str]) -> Path:
    src_path = TRACKS_DIR / spec["src"]
    code = src_path.read_text(encoding="utf-8")
    ast.parse(code, filename=str(src_path))

    setup_code = (
        "import os\n"
        "# 双档实验配置: 'L4_FAST' (Colab L4 快速验证 ~10-15min) 或 'A100_FULL' (A100 满血多随机种子消融)\n"
        "os.environ['OMNI_PROFILE'] = os.environ.get('OMNI_PROFILE', 'L4_FAST')\n\n"
        "from google.colab import drive\n"
        "drive.mount('/content/drive')\n\n"
        f"!pip install -q {spec['pip']}\n"
        "import torch\n"
        "gpu_name = torch.cuda.get_device_name(0) if torch.cuda.is_available() else 'CPU'\n"
        "vram_gb = round(torch.cuda.get_device_properties(0).total_memory / 1e9, 1) if torch.cuda.is_available() else 0.0\n"
        "print(f'OMNI_PROFILE={os.environ[\"OMNI_PROFILE\"]} | GPU={gpu_name} ({vram_gb} GB)')\n"
    )
    ast.parse(setup_code.replace("!pip install", "# !pip install"), filename="setup_cell")

    nb = {
        "nbformat": 4,
        "nbformat_minor": 5,
        "metadata": {
            "kernelspec": {"display_name": "Python 3", "language": "python", "name": "python3"},
            "language_info": {"name": "python", "version": "3.12"},
        },
        "cells": [
            {
                "cell_type": "markdown",
                "id": "intro",
                "metadata": {},
                "source": _to_source_lines(f"{spec['title']}\n\n{spec['desc']}"),
            },
            {
                "cell_type": "code",
                "id": "setup",
                "execution_count": None,
                "metadata": {},
                "outputs": [],
                "source": _to_source_lines(setup_code),
            },
            {
                "cell_type": "code",
                "id": "train_main",
                "execution_count": None,
                "metadata": {},
                "outputs": [],
                "source": _to_source_lines(code),
            },
        ],
    }

    NOTEBOOKS_DIR.mkdir(parents=True, exist_ok=True)
    out_path = NOTEBOOKS_DIR / spec["out"]
    out_path.write_text(json.dumps(nb, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return out_path


def main() -> int:
    for spec in NOTEBOOK_SPECS:
        out = build_notebook(spec)
        print(f"Generated valid notebook: {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
