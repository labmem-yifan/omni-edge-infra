"""
Track 3 (2026 SOTA): 真实 `lerobot/pusht` 数据集 + Edge ACT + FLARE 未来潜表征对齐 + DepGraph 帕累托剪枝 + STE INT8 QAT
=================================================================================================================
核心前沿融合：
  1. 双档超参切换 (OMNI_PROFILE = L4_FAST | A100_FULL)：显式校验环境开关，支持 TF32/BF16 与 torch.compile 对比；
  2. 数据集：直接对接 HuggingFace `lerobot/pusht`（`observation.image` 96x96x3, `observation.state`, `action`, `delta_timestamps`）；
     若无网络/环境失败自动切入确定性合成 PushT 退避数据集，保证脚本 100% 可跑通；
  3. 自动消融实验：对比 Baseline_No_FLARE vs With_FLARE + 0%/30%/50% DepGraph 帕累托剪枝扫频 + FP32 vs Naive PTQ vs STE QAT；
  4. 导出 PyTorch Profiler Perfetto Trace (`perfetto_trace.json`) + 帕累托对比图 + 静态 opset=11 ONNX + OpenExplorer 校准集打包。
"""

import copy
import json
import os
import shutil
import time
import zipfile

import matplotlib.pyplot as plt
import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset

try:
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    HAS_LEROBOT = True
except Exception:
    try:
        from lerobot.common.datasets.lerobot_dataset import LeRobotDataset
        HAS_LEROBOT = True
    except Exception:
        HAS_LEROBOT = False

try:
    import torch_pruning as tp
    HAS_TP = True
except ImportError:
    HAS_TP = False

# ==================== 双档实验配置 (L4_FAST / A100_FULL) ====================
PROFILE_CONFIGS = {
    "L4_FAST": {
        "max_samples": 4000,
        "max_episodes": 25,
        "batch_size": 64,
        "epochs_base": 18,
        "epochs_prune_ft": 10,
        "epochs_qat": 8,
        "seeds": [42],
        "calib_samples": 64,
        "use_bf16": True,
        "use_tf32": True,
        "run_compile_bench": True,
    },
    "A100_FULL": {
        "max_samples": 12000,
        "max_episodes": 80,
        "batch_size": 128,
        "epochs_base": 35,
        "epochs_prune_ft": 18,
        "epochs_qat": 14,
        "seeds": [42, 1024, 2026],
        "calib_samples": 256,
        "use_bf16": True,
        "use_tf32": True,
        "run_compile_bench": True,
    },
}

PROFILE = os.environ.get("OMNI_PROFILE", "L4_FAST")
if PROFILE not in PROFILE_CONFIGS:
    raise ValueError(f"Unsupported OMNI_PROFILE={PROFILE!r}; expected one of {tuple(PROFILE_CONFIGS)}")
CFG = PROFILE_CONFIGS[PROFILE]

OUT_DIR = "/content/drive/MyDrive/omni_model_lab/track3_lerobot_act_qat"
os.makedirs(OUT_DIR, exist_ok=True)

SEED = CFG["seeds"][0]
IMG_SIZE = 96
CHUNK_SIZE = 8
BATCH_SIZE = CFG["batch_size"]
EPOCHS_BASE = CFG["epochs_base"]
EPOCHS_PRUNE_FT = CFG["epochs_prune_ft"]
EPOCHS_QAT = CFG["epochs_qat"]
AUTO_SHUTDOWN = True
# ==============================================================================

torch.manual_seed(SEED)
np.random.seed(SEED)
device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
if device.type == "cuda":
    torch.backends.cuda.matmul.allow_tf32 = CFG["use_tf32"]
    torch.backends.cudnn.allow_tf32 = CFG["use_tf32"]
    torch.backends.cudnn.benchmark = True

AMP_ENABLED = (device.type == "cuda") and CFG["use_bf16"]
print(f"[Config] Track 3 | Profile={PROFILE} | Device={device} | BF16={AMP_ENABLED} | TF32={CFG['use_tf32']} | Seeds={CFG['seeds']}")


def load_pusht_tensors(max_samples=4000, max_episodes=25):
    """加载真实 HuggingFace lerobot/pusht，失败则回退到同构合成数据集。"""
    if HAS_LEROBOT:
        try:
            print("[Phase 1] 从 HuggingFace 加载真实数据集 lerobot/pusht ...")
            delta_ts = {
                "observation.image": [0.0, 0.4],
                "action": [i * 0.1 for i in range(CHUNK_SIZE)],
            }
            ds = LeRobotDataset("lerobot/pusht", episodes=list(range(max_episodes)), delta_timestamps=delta_ts)
            num_w = 2 if os.name != "nt" else 0
            loader = DataLoader(ds, batch_size=256, shuffle=False, num_workers=num_w)
            imgs_now, imgs_fut, states, chunks = [], [], [], []
            total = 0
            for b in loader:
                im = b["observation.image"]
                imgs_now.append(im[:, 0])
                imgs_fut.append(im[:, 1])
                states.append(b["observation.state"].float() / 512.0 * 2.0 - 1.0)
                chunks.append(b["action"].float() / 512.0 * 2.0 - 1.0)
                total += len(im)
                if total >= max_samples:
                    break
            print(f"  成功加载真实 lerobot/pusht 样本数: {min(total, max_samples)}")
            return (
                torch.cat(imgs_now)[:max_samples],
                torch.cat(imgs_fut)[:max_samples],
                torch.cat(states)[:max_samples],
                torch.cat(chunks)[:max_samples],
                "lerobot/pusht(real)",
            )
        except Exception as exc:
            print(f"  [WARN] 加载 lerobot/pusht 失败 ({exc})，启用合成 PushT 退避数据...")

    N = min(max_samples, 2048 if PROFILE == "L4_FAST" else 4096)
    g = torch.Generator().manual_seed(SEED)
    states = torch.empty(N, 2).uniform_(-0.8, 0.8, generator=g)
    vel = torch.empty(N, 2).uniform_(-0.15, 0.15, generator=g)
    t_steps = torch.arange(CHUNK_SIZE).view(1, CHUNK_SIZE, 1).float() * 0.3
    chunks = (states.unsqueeze(1) + vel.unsqueeze(1) * t_steps).clamp(-1.0, 1.0)
    imgs_now = torch.zeros(N, 3, IMG_SIZE, IMG_SIZE)
    imgs_fut = torch.zeros(N, 3, IMG_SIZE, IMG_SIZE)
    for i in range(N):
        px, py = int((states[i, 0].item() + 1) * 40 + 8), int((states[i, 1].item() + 1) * 40 + 8)
        fx, fy = int((chunks[i, -1, 0].item() + 1) * 40 + 8), int((chunks[i, -1, 1].item() + 1) * 40 + 8)
        imgs_now[i, 0, max(0, py - 4):py + 4, max(0, px - 4):px + 4] = 1.0
        imgs_fut[i, 0, max(0, fy - 4):fy + 4, max(0, fx - 4):fx + 4] = 1.0
    return imgs_now, imgs_fut, states, chunks, "synthetic_pusht_fallback"


im_now, im_fut, st_all, act_all, ds_tag = load_pusht_tensors(CFG["max_samples"], CFG["max_episodes"])
n_train = int(len(im_now) * 0.85)
train_loader = DataLoader(
    TensorDataset(im_now[:n_train], im_fut[:n_train], st_all[:n_train], act_all[:n_train]),
    batch_size=BATCH_SIZE, shuffle=True, pin_memory=(device.type == "cuda"), drop_last=True,
)
val_loader = DataLoader(
    TensorDataset(im_now[n_train:], im_fut[n_train:], st_all[n_train:], act_all[n_train:]),
    batch_size=BATCH_SIZE, shuffle=False,
)


class FakeQuantINT8(nn.Module):
    """STE（直通估计器）QAT 假量化节点，模拟 RDK X5 INT8 对称截断误差。"""
    def __init__(self, enabled=False):
        super().__init__()
        self.enabled = enabled

    def forward(self, x):
        if not self.enabled:
            return x
        scale = x.detach().abs().max().clamp(min=1e-5) / 127.0
        q = torch.clamp(torch.round(x / scale), -127.0, 127.0)
        return x + (q * scale - x).detach()


class EdgeACTWithFLARE(nn.Module):
    """BPU 友好 Edge ACT + FLARE 未来潜表征对齐（推理期仅需 forward()，0 额外算力）。"""
    def __init__(self, chunk_size=CHUNK_SIZE, vis_channels=(32, 64, 128, 128), hidden_dim=192):
        super().__init__()
        self.chunk_size = chunk_size
        self.vis_channels = list(vis_channels)
        self.hidden_dim = hidden_dim
        self.vis = nn.Sequential(
            nn.Conv2d(3, vis_channels[0], 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(vis_channels[0]), nn.ReLU(inplace=True),
            nn.Conv2d(vis_channels[0], vis_channels[1], 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(vis_channels[1]), nn.ReLU(inplace=True),
            nn.Conv2d(vis_channels[1], vis_channels[2], 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(vis_channels[2]), nn.ReLU(inplace=True),
            nn.Conv2d(vis_channels[2], vis_channels[3], 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(vis_channels[3]), nn.ReLU(inplace=True),
            nn.AdaptiveAvgPool2d(1),
        )
        self.q_act = FakeQuantINT8(enabled=False)
        self.policy_mlp = nn.Sequential(
            nn.Linear(vis_channels[-1] + 2, hidden_dim),
            nn.ReLU(inplace=True),
            nn.Linear(hidden_dim, hidden_dim),
            nn.ReLU(inplace=True),
        )
        self.action_head = nn.Linear(hidden_dim, chunk_size * 2)
        self.flare_head = nn.Linear(hidden_dim, vis_channels[-1])

    def encode_vis(self, img):
        return self.q_act(self.vis(img).flatten(1))

    def forward(self, img, state):
        v = self.encode_vis(img)
        h = self.q_act(self.policy_mlp(torch.cat([v, state], dim=-1)))
        return self.action_head(h).view(-1, self.chunk_size, 2)


def deployable_param_count(net: EdgeACTWithFLARE) -> int:
    return (
        sum(p.numel() for p in net.vis.parameters())
        + sum(p.numel() for p in net.policy_mlp.parameters())
        + sum(p.numel() for p in net.action_head.parameters())
    )


@torch.no_grad()
def evaluate_val(net: EdgeACTWithFLARE):
    net.eval()
    total_l1, total_flare_mse, cnt_act, cnt_batches = 0.0, 0.0, 0, 0
    for im0, im1, st, ch in val_loader:
        im0, im1, st, ch = im0.to(device), im1.to(device), st.to(device), ch.to(device)
        v_now = net.encode_vis(im0)
        v_fut = net.vis(im1).flatten(1)
        h = net.q_act(net.policy_mlp(torch.cat([v_now, st], dim=-1)))
        pred = net.action_head(h).view(-1, net.chunk_size, 2)
        pred_flare = net.flare_head(h)
        total_l1 += F.l1_loss(pred, ch, reduction="sum").item()
        total_flare_mse += F.mse_loss(pred_flare, v_fut).item()
        cnt_act += ch.numel()
        cnt_batches += 1
    return {
        "val_l1": round(total_l1 / max(cnt_act, 1), 5),
        "val_flare_mse": round(total_flare_mse / max(cnt_batches, 1), 5),
    }


@torch.no_grad()
def bench_infer_ms(net: EdgeACTWithFLARE) -> float:
    net.eval()
    im = torch.randn(1, 3, IMG_SIZE, IMG_SIZE, device=device)
    st = torch.randn(1, 2, device=device)
    for _ in range(5):
        _ = net(im, st)
    if device.type == "cuda":
        torch.cuda.synchronize()
    t0 = time.perf_counter()
    for _ in range(50):
        _ = net(im, st)
    if device.type == "cuda":
        torch.cuda.synchronize()
    return round((time.perf_counter() - t0) / 50 * 1000.0, 3)


def train_act(net: EdgeACTWithFLARE, epochs: int, lr: float, tag: str, flare_weight: float = 0.15, use_amp: bool = True):
    opt = torch.optim.AdamW(net.parameters(), lr=lr, fused=(device.type == "cuda"))
    for ep in range(1, epochs + 1):
        net.train()
        for im0, im1, st, ch in train_loader:
            im0 = im0.to(device, non_blocking=True)
            im1 = im1.to(device, non_blocking=True)
            st = st.to(device, non_blocking=True)
            ch = ch.to(device, non_blocking=True)
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=(AMP_ENABLED and use_amp and not net.q_act.enabled)):
                v_now = net.encode_vis(im0)
                with torch.no_grad():
                    v_fut = net.vis(im1).flatten(1)
                h = net.q_act(net.policy_mlp(torch.cat([v_now, st], dim=-1)))
                pred_ch = net.action_head(h).view(-1, CHUNK_SIZE, 2)
                pred_flare = net.flare_head(h)
                loss = F.l1_loss(pred_ch, ch) + flare_weight * F.mse_loss(pred_flare, v_fut)
            loss.backward()
            opt.step()
        if ep == 1 or ep % 5 == 0 or ep == epochs:
            m = evaluate_val(net)
            print(f"  [{tag}] Ep {ep:02d}/{epochs} | val_L1={m['val_l1']:.5f} flare_mse={m['val_flare_mse']:.5f}")


def prune_edge_act(net: EdgeACTWithFLARE, ratio: float) -> EdgeACTWithFLARE:
    if ratio <= 0.0:
        return net
    net.eval()
    if HAS_TP:
        old_vis_bn_var = net.vis[10].running_var.detach().clone()
        old_mlp2_bias = net.policy_mlp[2].bias.detach().clone()
        old_flare = net.flare_head
        ex_in = (torch.randn(1, 3, IMG_SIZE, IMG_SIZE, device=device), torch.randn(1, 2, device=device))
        pruner = tp.pruner.MagnitudePruner(
            net, ex_in,
            importance=tp.importance.MagnitudeImportance(p=2),
            pruning_ratio=ratio,
            ignored_layers=[net.action_head, net.flare_head],
        )
        pruner.step()
        # forward() 未调用 flare_head，需同步裁剪其输入/输出维度以匹配 policy_mlp[-2] 与 vis 末层卷积
        new_hid = net.policy_mlp[2].out_features
        new_vis_dim = net.vis[9].out_channels
        new_flare = nn.Linear(new_hid, new_vis_dim, bias=(old_flare.bias is not None)).to(device)
        with torch.no_grad():
            new_vis_var = net.vis[10].running_var.detach()
            new_mlp2_bias = net.policy_mlp[2].bias.detach()
            vis_idx = torch.tensor(
                [int(torch.argmin(torch.abs(old_vis_bn_var - v)).item()) for v in new_vis_var],
                device=device, dtype=torch.long,
            )
            hid_idx = torch.tensor(
                [int(torch.argmin(torch.abs(old_mlp2_bias - b)).item()) for b in new_mlp2_bias],
                device=device, dtype=torch.long,
            )
            new_flare.weight.copy_(old_flare.weight[vis_idx][:, hid_idx])
            if old_flare.bias is not None:
                new_flare.bias.copy_(old_flare.bias[vis_idx])
        net.flare_head = new_flare
        assert net.flare_head.in_features == net.action_head.in_features
        assert net.flare_head.out_features == net.vis[9].out_channels
        return net

    # 纯 PyTorch L1 通道结构化裁剪后备实现
    new_vis_ch = [max(8, int(round(c * (1.0 - ratio)))) for c in net.vis_channels]
    new_hid = max(32, int(round(net.hidden_dim * (1.0 - ratio))))
    dst = EdgeACTWithFLARE(chunk_size=net.chunk_size, vis_channels=new_vis_ch, hidden_dim=new_hid).to(device)
    s_convs = [m for m in net.vis if isinstance(m, nn.Conv2d)]
    s_bns = [m for m in net.vis if isinstance(m, nn.BatchNorm2d)]
    d_convs = [m for m in dst.vis if isinstance(m, nn.Conv2d)]
    d_bns = [m for m in dst.vis if isinstance(m, nn.BatchNorm2d)]
    prev_idx = torch.arange(3, device=device)
    with torch.no_grad():
        for sc, sb, dc, db, nc in zip(s_convs, s_bns, d_convs, d_bns, new_vis_ch):
            keep = torch.topk(sc.weight.abs().sum(dim=(1, 2, 3)), nc).indices.sort().values
            dc.weight.copy_(sc.weight[keep][:, prev_idx])
            db.weight.copy_(sb.weight[keep])
            db.bias.copy_(sb.bias[keep])
            db.running_mean.copy_(sb.running_mean[keep])
            db.running_var.copy_(sb.running_var[keep])
            prev_idx = keep
        vis_out_idx = torch.cat([prev_idx, torch.tensor([net.vis_channels[-1], net.vis_channels[-1] + 1], device=device)])
        s_l1, s_l2 = net.policy_mlp[0], net.policy_mlp[2]
        d_l1, d_l2 = dst.policy_mlp[0], dst.policy_mlp[2]
        kh1 = torch.topk(s_l1.weight.abs().sum(dim=1), new_hid).indices.sort().values
        d_l1.weight.copy_(s_l1.weight[kh1][:, vis_out_idx])
        d_l1.bias.copy_(s_l1.bias[kh1])
        kh2 = torch.topk(s_l2.weight.abs().sum(dim=1), new_hid).indices.sort().values
        d_l2.weight.copy_(s_l2.weight[kh2][:, kh1])
        d_l2.bias.copy_(s_l2.bias[kh2])
        dst.action_head.weight.copy_(net.action_head.weight[:, kh2])
        dst.action_head.bias.copy_(net.action_head.bias)
        dst.flare_head.weight.copy_(net.flare_head.weight[prev_idx][:, kh2])
        dst.flare_head.bias.copy_(net.flare_head.bias[prev_idx])
    return dst


def run_gpu_profiling():
    print("[Phase 2] 运行 PyTorch Profiler (FP32 vs BF16 vs BF16+torch.compile + Perfetto Trace)...")
    im0, im1, st, ch = [t.to(device) for t in next(iter(train_loader))]
    prof_res = {}
    activities = [torch.profiler.ProfilerActivity.CPU] + (
        [torch.profiler.ProfilerActivity.CUDA] if device.type == "cuda" else []
    )
    configs = [("FP32_Baseline", False, False, False)]
    if device.type == "cuda":
        configs.append(("BF16_Fused", True, False, True))
        if CFG["run_compile_bench"]:
            configs.append(("BF16_Compiled", True, True, False))
    else:
        configs[0] = ("CPU_Baseline", False, False, True)

    for name, bf16, comp, save_tr in configs:
        bm = EdgeACTWithFLARE().to(device)
        if comp:
            try:
                bm = torch.compile(bm)
            except Exception as exc:
                print(f"  [WARN] torch.compile 不可用 ({exc})，跳过 {name}")
                continue
        opt = torch.optim.AdamW(bm.parameters(), lr=1e-3, fused=(device.type == "cuda" and bf16))
        for _ in range(3):
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=(device.type == "cuda" and bf16)):
                pred = bm(im0, st)
                loss = F.l1_loss(pred, ch)
            loss.backward()
            opt.step()
        if save_tr:
            with torch.profiler.profile(
                activities=activities,
                schedule=torch.profiler.schedule(wait=1, warmup=1, active=3, repeat=1),
                record_shapes=True, profile_memory=True,
            ) as prof:
                for _ in range(5):
                    opt.zero_grad(set_to_none=True)
                    with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=(device.type == "cuda" and bf16)):
                        pred = bm(im0, st)
                        loss = F.l1_loss(pred, ch)
                    loss.backward()
                    opt.step()
                    prof.step()
            prof.export_chrome_trace(f"{OUT_DIR}/perfetto_trace.json")
        if device.type == "cuda":
            torch.cuda.synchronize()
        t0 = time.perf_counter()
        for _ in range(15):
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=(device.type == "cuda" and bf16)):
                pred = bm(im0, st)
                loss = F.l1_loss(pred, ch)
            loss.backward()
            opt.step()
        if device.type == "cuda":
            torch.cuda.synchronize()
        prof_res[name] = {
            "ms_per_step": round((time.perf_counter() - t0) / 15 * 1000, 2),
            "peak_mem_mb": round(torch.cuda.max_memory_allocated() / 1e6, 1) if device.type == "cuda" else 0.0,
        }
        if device.type == "cuda":
            torch.cuda.reset_peak_memory_stats()
        print(f"  {name:16s} | {prof_res[name]}")
        del bm, opt
        if device.type == "cuda":
            torch.cuda.empty_cache()
    return prof_res


def run_ablation_suite():
    print(f"[Phase 3] 在 {ds_tag} 上运行消融: No_FLARE vs With_FLARE + Pareto 0/30/50% + FP32 vs STE_QAT...")
    ablation = {
        "dataset": ds_tag,
        "seeds": CFG["seeds"],
        "flare_comparison": {},
        "pareto_sweep": [],
        "quantization_comparison": {},
        "seed_runs": [],
    }
    primary_qat = None

    for seed in CFG["seeds"]:
        torch.manual_seed(seed)
        np.random.seed(seed)

        # 1) Baseline_No_FLARE
        m_no_flare = EdgeACTWithFLARE().to(device)
        train_act(m_no_flare, EPOCHS_BASE, 1e-3, f"No_FLARE-s{seed}", flare_weight=0.0)
        val_no_flare = evaluate_val(m_no_flare)

        # 2) With_FLARE
        m_flare = EdgeACTWithFLARE().to(device)
        train_act(m_flare, EPOCHS_BASE, 1e-3, f"With_FLARE-s{seed}", flare_weight=0.15)
        val_flare = evaluate_val(m_flare)

        # 3) 帕累托剪枝扫频 0% / 30% / 50%
        pareto_entries = []
        best_model = None
        for ratio in (0.0, 0.30, 0.50):
            m = copy.deepcopy(m_flare).to(device)
            if ratio > 0.0:
                m = prune_edge_act(m, ratio)
                train_act(m, EPOCHS_PRUNE_FT, 6e-4, f"ACT-{int(ratio*100)}%-s{seed}", flare_weight=0.15)
            vm = evaluate_val(m)
            params = deployable_param_count(m)
            lat_ms = bench_infer_ms(m)
            pareto_entries.append({
                "prune_ratio": ratio,
                "params": params,
                "val_l1_fp32": vm["val_l1"],
                "val_flare_mse": vm["val_flare_mse"],
                "infer_ms": lat_ms,
            })
            best_model = m

        # 4) FP32 vs Naive PTQ vs STE INT8 QAT (on 50%-pruned Edge ACT)
        fp32_eval = evaluate_val(best_model)
        best_model.q_act.enabled = True
        naive_ptq_eval = evaluate_val(best_model)
        train_act(best_model, EPOCHS_QAT, 3e-4, f"ACT-50%-STE-QAT-s{seed}", flare_weight=0.15, use_amp=False)
        ste_qat_eval = evaluate_val(best_model)
        pareto_entries[-1]["val_l1_ptq_naive"] = naive_ptq_eval["val_l1"]
        pareto_entries[-1]["val_l1_qat_int8"] = ste_qat_eval["val_l1"]

        ablation["seed_runs"].append({
            "seed": seed,
            "No_FLARE_val_l1": val_no_flare["val_l1"],
            "With_FLARE_val_l1": val_flare["val_l1"],
            "Pruned50_FP32_val_l1": fp32_eval["val_l1"],
            "Pruned50_Naive_PTQ_val_l1": naive_ptq_eval["val_l1"],
            "Pruned50_STE_QAT_val_l1": ste_qat_eval["val_l1"],
        })

        if seed == CFG["seeds"][0]:
            primary_qat = best_model
            ablation["flare_comparison"] = {
                "Baseline_No_FLARE": {"params": deployable_param_count(m_no_flare), **val_no_flare},
                "With_FLARE": {"params": deployable_param_count(m_flare), **val_flare},
            }
            ablation["pareto_sweep"] = pareto_entries
            ablation["quantization_comparison"] = {
                "FP32": {"params": pareto_entries[-1]["params"], "val_l1": fp32_eval["val_l1"]},
                "Naive_PTQ_INT8": {"params": pareto_entries[-1]["params"], "val_l1": naive_ptq_eval["val_l1"]},
                "STE_QAT_INT8": {"params": pareto_entries[-1]["params"], "val_l1": ste_qat_eval["val_l1"]},
            }

    # 画消融 + 帕累托 + 轨迹预测对比图
    pareto = ablation["pareto_sweep"]
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2))
    fl_names = ["Baseline_No_FLARE", "With_FLARE"]
    fl_vals = [ablation["flare_comparison"][k]["val_l1"] for k in fl_names]
    axes[0].bar(fl_names, fl_vals, color=["#64748b", "#2563eb"])
    axes[0].set_ylabel("Validation Action L1 (Lower Better)")
    axes[0].set_title("FLARE Auxiliary Alignment Ablation"); axes[0].grid(True, alpha=0.3)

    axes[1].plot([e["params"] / 1000 for e in pareto], [e["val_l1_fp32"] for e in pareto], "o-", label="FP32 Pruned")
    axes[1].scatter([pareto[-1]["params"] / 1000], [pareto[-1]["val_l1_ptq_naive"]], color="orange", s=70, zorder=5, label="50% + Naive PTQ")
    axes[1].scatter([pareto[-1]["params"] / 1000], [pareto[-1]["val_l1_qat_int8"]], color="red", s=80, zorder=6, label="50% + STE QAT INT8")
    axes[1].set_xlabel("Deployable Params (K)"); axes[1].set_ylabel("Validation Action L1")
    axes[1].set_title("Pareto Pruning (0/30/50%) & QAT"); axes[1].legend(); axes[1].grid(True, alpha=0.3)

    im0, _, st, ch = next(iter(val_loader))
    with torch.no_grad():
        pred = primary_qat(im0[:1].to(device), st[:1].to(device))[0].cpu().numpy()
    gt = ch[0].numpy()
    axes[2].plot(gt[:, 0], gt[:, 1], "g-o", label="Ground Truth Chunk")
    axes[2].plot(pred[:, 0], pred[:, 1], "r--x", label="Pruned+STE-QAT Pred")
    axes[2].set_title("Action Chunk Trajectory Sample"); axes[2].legend(); axes[2].grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/track3_pareto_and_trajectory.png", dpi=150)
    plt.close()

    return ablation, primary_qat


def export_openexplorer_bundle(qat_model: EdgeACTWithFLARE, out_dir: str, calib_count: int):
    print("[Phase 4] 打包 OpenExplorer (bayes-e) 校准集 + opset=11 静态 ONNX...")
    bundle_dir = os.path.join(out_dir, "openexplorer_bundle")
    d_img = os.path.join(bundle_dir, "calib_image")
    d_st = os.path.join(bundle_dir, "calib_state")
    for d in (bundle_dir, d_img, d_st):
        os.makedirs(d, exist_ok=True)

    export_model = copy.deepcopy(qat_model).cpu().eval()
    export_model.q_act.enabled = False
    onnx_bundle = os.path.join(bundle_dir, "track3_edge_act_pruned_qat_static.onnx")
    torch.onnx.export(
        export_model,
        (torch.randn(1, 3, IMG_SIZE, IMG_SIZE), torch.randn(1, 2)),
        onnx_bundle,
        opset_version=11, dynamo=False,
        input_names=["image", "state"], output_names=["action_chunk"],
    )
    shutil.copy2(onnx_bundle, os.path.join(out_dir, "track3_edge_act_pruned_qat_static.onnx"))

    val_imgs = im_now[n_train:].cpu().numpy().astype(np.float32)
    val_sts = st_all[n_train:].cpu().numpy().astype(np.float32)
    n_save = min(calib_count, len(val_imgs))
    for i in range(n_save):
        np.save(os.path.join(d_img, f"sample_{i:04d}.npy"), val_imgs[i:i + 1])
        np.save(os.path.join(d_st, f"sample_{i:04d}.npy"), val_sts[i:i + 1])

    yaml_text = (
        "# RDK X5 (bayes-e) Track 3 Edge ACT Pruned+QAT Compile Config\n"
        "model_parameters:\n"
        '  onnx_model: "track3_edge_act_pruned_qat_static.onnx"\n'
        '  march: "bayes-e"\n'
        '  working_dir: "./out_edge_act_bayese"\n'
        '  output_model_file_prefix: "track3_edge_act_bayese"\n\n'
        "input_parameters:\n"
        '  input_name: "image;state"\n'
        '  input_type_rt: "rgb;featuremap"\n'
        '  input_layout_rt: "NCHW;NC"\n'
        '  input_type_train: "rgb;featuremap"\n'
        '  input_layout_train: "NCHW;NC"\n'
        f'  input_shape: "1x3x{IMG_SIZE}x{IMG_SIZE};1x2"\n'
        '  norm_type: "no_preprocess;no_preprocess"\n\n'
        "calibration_parameters:\n"
        '  cal_data_dir: "./calib_image;./calib_state"\n'
        '  cal_data_type: "float32;float32"\n'
        "  preprocess_on: False\n"
        '  calibration_type: "max"\n\n'
        "compiler_parameters:\n"
        '  compile_mode: "latency"\n'
        '  optimize_level: "O3"\n'
        "  debug: False\n"
    )
    with open(os.path.join(bundle_dir, "edge_act_bayese.yaml"), "w", encoding="utf-8") as f:
        f.write(yaml_text)

    manifest = {
        "track": "track3_lerobot_pusht_act_qat",
        "profile": PROFILE,
        "dataset": ds_tag,
        "march": "bayes-e",
        "opset_version": 11,
        "onnx_files": ["track3_edge_act_pruned_qat_static.onnx"],
        "yaml_files": ["edge_act_bayese.yaml"],
        "calib_dirs": {
            "calib_image": {"dir": "calib_image", "num_samples": n_save, "shape": [1, 3, IMG_SIZE, IMG_SIZE], "dtype": "float32"},
            "calib_state": {"dir": "calib_state", "num_samples": n_save, "shape": [1, 2], "dtype": "float32"},
        },
        "input_shapes": {
            "image": [1, 3, IMG_SIZE, IMG_SIZE],
            "state": [1, 2],
        },
        "design_tradeoffs": [
            "FLARE 辅助未来特征对齐头仅在训练期保留，导出 ONNX 前剥离以实现推理期 0 额外 BPU 算力成本；代价是无法在板端在线自监督更新。",
            "50% DepGraph 结构化通道剪枝 + STE INT8 QAT 对抗回归头量化精度跌落；代价是需多一轮 QAT 微调且关闭了训练尾轮 BF16 以稳住 STE 梯度。",
            "导出静态 ONNX 时关闭 FakeQuant 节点，把实际 INT8 量化标定交由 OpenExplorer + 同分布 float32 .npy 校准集完成，保证 bayes-e 算子白名单全匹配。",
        ],
    }
    with open(os.path.join(bundle_dir, "bundle_manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)

    zip_path = os.path.join(out_dir, "track3_openexplorer_bundle.zip")
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for root, _, files in os.walk(bundle_dir):
            for fn in sorted(files):
                full_p = os.path.join(root, fn)
                zf.write(full_p, os.path.relpath(full_p, bundle_dir))
    return {"bundle_dir": bundle_dir, "bundle_zip": zip_path, "calib_samples": n_save}


gpu_prof = run_gpu_profiling()
ablation_results, qat_model = run_ablation_suite()
bundle_info = export_openexplorer_bundle(qat_model, OUT_DIR, CFG["calib_samples"])

summary = {
    "profile": PROFILE,
    "dataset": ds_tag,
    "gpu_profiling": gpu_prof,
    "pareto_sweep": ablation_results["pareto_sweep"],
    "ablation_results": ablation_results,
    "openexplorer_bundle": bundle_info,
}
with open(f"{OUT_DIR}/track3_summary.json", "w", encoding="utf-8") as f:
    json.dump(summary, f, indent=2, ensure_ascii=False)
print(json.dumps(summary, indent=2, ensure_ascii=False))

if AUTO_SHUTDOWN:
    time.sleep(3)
    try:
        from google.colab import runtime
        runtime.unassign()
    except ImportError:
        pass
