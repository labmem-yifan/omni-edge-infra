"""
Track 2 (2026 SOTA): 1~2 步 Shortcut Flow-Matching 交互式扩散世界模型 + UNet 结构化剪枝
============================================================================================
核心前沿论文：One Step Diffusion via Shortcut Models (Frans, Hafner, Levine, Abbeel)
核心机理：
  1. 双档超参切换 (OMNI_PROFILE = L4_FAST | A100_FULL)：显式校验环境开关，支持 TF32/BF16 与 torch.compile 对比；
  2. 动作条件化轻量 UNet 速度场网络 s_theta(x_t, ctx_frame, action_vx_wz, t, d)，显式输入目标跳跃步长 d；
  3. 自动消融实验：对比 Flow_Only_d0 (纯流匹配基线) vs Shortcut_SelfConsistency_Full vs Shortcut_Pruned_35%，
     横跨 1 / 2 / 4 / 16 步 PSNR、L1 与 ms/frame，生成多步对比 GIF 与折线图；
  4. 导出静态 1-step opset=11 ONNX + 一键打包 OpenExplorer (bayes-e) 校准集与编译配置。
"""

import copy
import json
import math
import os
import shutil
import time
import zipfile

import imageio
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset

try:
    import torch_pruning as tp
    HAS_TP = True
except ImportError:
    HAS_TP = False

# ==================== 双档实验配置 (L4_FAST / A100_FULL) ====================
PROFILE_CONFIGS = {
    "L4_FAST": {
        "num_episodes": 400,
        "seq_len": 24,
        "batch_size": 64,
        "epochs_full": 32,
        "epochs_pruned": 15,
        "seeds": [42],
        "val_episodes": 20,
        "calib_samples": 64,
        "use_bf16": True,
        "use_tf32": True,
        "run_compile_bench": True,
    },
    "A100_FULL": {
        "num_episodes": 1000,
        "seq_len": 30,
        "batch_size": 128,
        "epochs_full": 50,
        "epochs_pruned": 25,
        "seeds": [42, 1024, 2026],
        "val_episodes": 40,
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

OUT_DIR = "/content/drive/MyDrive/omni_model_lab/track2_shortcut_flow"
os.makedirs(OUT_DIR, exist_ok=True)

SEED = CFG["seeds"][0]
IMG_SIZE = 64
NUM_EPISODES = CFG["num_episodes"]
VAL_EPISODES = CFG["val_episodes"]
SEQ_LEN = CFG["seq_len"]
BATCH_SIZE = CFG["batch_size"]
EPOCHS = CFG["epochs_full"]
EPOCHS_PRUNED = CFG["epochs_pruned"]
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
print(f"[Config] Track 2 | Profile={PROFILE} | Device={device} | BF16={AMP_ENABLED} | TF32={CFG['use_tf32']} | Seeds={CFG['seeds']}")


class SimpleDriveEnv64:
    def __init__(self, img_size=64):
        self.img_size = img_size
        self.obstacles = [(-0.35, 0.25, 0.16), (0.30, -0.20, 0.18), (0.0, 0.45, 0.13)]
        self.goal = (0.65, 0.65)
        self.reset()

    def reset(self, seed=None):
        rng = np.random.default_rng(seed) if seed is not None else np.random
        self.x = float(rng.uniform(-0.7, 0.7))
        self.y = float(rng.uniform(-0.7, 0.7))
        self.theta = float(rng.uniform(-math.pi, math.pi))
        return self.render()

    def step(self, vx, wz, dt=0.2):
        self.theta = (self.theta + wz * dt + math.pi) % (2 * math.pi) - math.pi
        nx = float(np.clip(self.x + vx * math.cos(self.theta) * dt, -0.85, 0.85))
        ny = float(np.clip(self.y + vx * math.sin(self.theta) * dt, -0.85, 0.85))
        self.x, self.y = nx, ny
        return self.render()

    def _to_px(self, x, y):
        s = self.img_size
        return int((x + 1.0) * 0.5 * s), int((1.0 - (y + 1.0) * 0.5) * s)

    def render(self):
        s = self.img_size
        img = Image.new("RGB", (s, s), (235, 238, 242))
        d = ImageDraw.Draw(img)
        gx, gy = self._to_px(*self.goal)
        r_g = max(2, int(0.09 * s * 0.5))
        d.ellipse([gx - r_g, gy - r_g, gx + r_g, gy + r_g], fill=(34, 197, 94))
        for ox, oy, r in self.obstacles:
            px, py = self._to_px(ox, oy)
            rp = max(3, int(r * s * 0.5))
            d.ellipse([px - rp, py - rp, px + rp, py + rp], fill=(30, 58, 138))
        rx, ry = self._to_px(self.x, self.y)
        rr = max(2, int(0.09 * s * 0.5))
        d.ellipse([rx - rr, ry - rr, rx + rr, ry + rr], fill=(220, 38, 38))
        return np.asarray(img, dtype=np.uint8).copy()


print("[Phase 1] 生成 64x64 动作条件帧对数据集...")
env = SimpleDriveEnv64(IMG_SIZE)
ctx_list, tgt_list, act_list = [], [], []
val_seqs_f, val_seqs_a = [], []
for ep in range(NUM_EPISODES):
    f0 = env.reset(seed=SEED + ep)
    ep_f, ep_a = [f0], []
    vx, wz = np.random.uniform(0.2, 0.9), np.random.uniform(-1.8, 1.8)
    for t in range(SEQ_LEN):
        if t % 4 == 0:
            vx = np.clip(vx + np.random.normal(0, 0.35), -0.2, 1.0)
            wz = np.clip(wz + np.random.normal(0, 0.9), -2.0, 2.0)
        f1 = env.step(vx, wz)
        ep_f.append(f1)
        ep_a.append([vx, wz])
        if ep < NUM_EPISODES - VAL_EPISODES:
            ctx_list.append(f0)
            tgt_list.append(f1)
            act_list.append([vx, wz])
        f0 = f1
    if ep >= NUM_EPISODES - VAL_EPISODES:
        val_seqs_f.append(np.stack(ep_f))
        val_seqs_a.append(np.array(ep_a, dtype=np.float32))

ctx_t = torch.from_numpy(np.stack(ctx_list)).permute(0, 3, 1, 2).float() / 127.5 - 1.0
tgt_t = torch.from_numpy(np.stack(tgt_list)).permute(0, 3, 1, 2).float() / 127.5 - 1.0
act_t = torch.from_numpy(np.array(act_list, dtype=np.float32))
train_loader = DataLoader(
    TensorDataset(ctx_t, tgt_t, act_t),
    batch_size=BATCH_SIZE, shuffle=True, pin_memory=(device.type == "cuda"), drop_last=True,
)


class CondBlock(nn.Module):
    def __init__(self, in_c, out_c, cond_dim, stride=1):
        super().__init__()
        self.conv = nn.Conv2d(in_c, out_c, 3, stride=stride, padding=1, bias=False)
        self.bn = nn.BatchNorm2d(out_c)
        self.cond_proj = nn.Linear(cond_dim, out_c)
        self.act = nn.ReLU(inplace=True)

    def forward(self, x, cond):
        h = self.bn(self.conv(x))
        h = h + self.cond_proj(cond).unsqueeze(-1).unsqueeze(-1)
        return self.act(h)


class ShortcutFlowUNet(nn.Module):
    """支持 step size d 条件化的轻量动作条件 UNet (BPU 友好纯 Conv/Linear/ReLU)。"""
    def __init__(self, base_c=48, cond_dim=64, channels=None):
        super().__init__()
        c1, c2, c3 = channels if channels is not None else (base_c, base_c * 2, base_c * 4)
        self.channels = (c1, c2, c3)
        self.cond_dim = cond_dim
        self.cond_mlp = nn.Sequential(
            nn.Linear(4, cond_dim),  # [vx, wz, t, d]
            nn.ReLU(inplace=True),
            nn.Linear(cond_dim, cond_dim),
            nn.ReLU(inplace=True),
        )
        self.enc1 = CondBlock(6, c1, cond_dim, stride=2)
        self.enc2 = CondBlock(c1, c2, cond_dim, stride=2)
        self.mid = CondBlock(c2, c3, cond_dim, stride=2)
        self.up1 = nn.ConvTranspose2d(c3, c2, 4, stride=2, padding=1)
        self.dec1 = CondBlock(c2 * 2, c2, cond_dim, stride=1)
        self.up2 = nn.ConvTranspose2d(c2, c1, 4, stride=2, padding=1)
        self.dec2 = CondBlock(c1 * 2, c1, cond_dim, stride=1)
        self.up3 = nn.ConvTranspose2d(c1, c1, 4, stride=2, padding=1)
        self.out_conv = nn.Conv2d(c1, 3, 3, padding=1)

    def forward(self, x_t, ctx, action, t, d):
        cond = self.cond_mlp(torch.cat([action, t.view(-1, 1), d.view(-1, 1)], dim=-1))
        e1 = self.enc1(torch.cat([x_t, ctx], dim=1), cond)
        e2 = self.enc2(e1, cond)
        m = self.mid(e2, cond)
        d1 = self.dec1(torch.cat([F.relu(self.up1(m)), e2], dim=1), cond)
        d2 = self.dec2(torch.cat([F.relu(self.up2(d1)), e1], dim=1), cond)
        return self.out_conv(F.relu(self.up3(d2)))


def update_ema(target, source, decay=0.995):
    with torch.no_grad():
        for tp_p, sp_p in zip(target.parameters(), source.parameters()):
            tp_p.data.mul_(decay).add_(sp_p.data, alpha=1.0 - decay)


def compute_shortcut_loss(model, ema_model, ctx, x1, act, step_choices, enable_shortcut: bool):
    B = ctx.shape[0]
    x0 = torch.randn_like(x1)
    if not enable_shortcut:
        t_fm = torch.rand(B, device=ctx.device)
        d_zero = torch.zeros(B, device=ctx.device)
        xt_fm = (1.0 - t_fm.view(-1, 1, 1, 1)) * x0 + t_fm.view(-1, 1, 1, 1) * x1
        v_pred = model(xt_fm, ctx, act, t_fm, d_zero)
        loss_fm = F.mse_loss(v_pred, x1 - x0)
        return loss_fm, loss_fm, x1.new_zeros(())

    b_sc = B // 4
    b_fm = B - b_sc
    t_fm = torch.rand(b_fm, device=ctx.device)
    d_zero = torch.zeros(b_fm, device=ctx.device)
    xt_fm = (1.0 - t_fm.view(-1, 1, 1, 1)) * x0[:b_fm] + t_fm.view(-1, 1, 1, 1) * x1[:b_fm]
    v_pred = model(xt_fm, ctx[:b_fm], act[:b_fm], t_fm, d_zero)
    loss_fm = F.mse_loss(v_pred, x1[:b_fm] - x0[:b_fm])

    d_half = step_choices[torch.randint(0, len(step_choices), (b_sc,), device=ctx.device)]
    t_sc = torch.rand(b_sc, device=ctx.device) * (1.0 - 2.0 * d_half).clamp(min=1e-4)
    xt_sc = (1.0 - t_sc.view(-1, 1, 1, 1)) * x0[b_fm:] + t_sc.view(-1, 1, 1, 1) * x1[b_fm:]
    with torch.no_grad():
        s1 = ema_model(xt_sc, ctx[b_fm:], act[b_fm:], t_sc, d_half)
        x_mid = xt_sc + d_half.view(-1, 1, 1, 1) * s1
        s2 = ema_model(x_mid, ctx[b_fm:], act[b_fm:], t_sc + d_half, d_half)
        s_target = 0.5 * (s1 + s2)
    s_2d = model(xt_sc, ctx[b_fm:], act[b_fm:], t_sc, 2.0 * d_half)
    loss_sc = F.mse_loss(s_2d, s_target)
    return loss_fm + 0.8 * loss_sc, loss_fm, loss_sc


def train_shortcut(model, ema_model, epochs, lr, tag, enable_shortcut=True):
    opt = torch.optim.AdamW(model.parameters(), lr=lr, fused=(device.type == "cuda"))
    step_choices = torch.tensor([1 / 16, 1 / 8, 1 / 4, 1 / 2], device=device)
    for ep in range(1, epochs + 1):
        model.train()
        tot_fm, tot_sc = 0.0, 0.0
        for ctx, x1, act in train_loader:
            ctx = ctx.to(device, non_blocking=True)
            x1 = x1.to(device, non_blocking=True)
            act = act.to(device, non_blocking=True)
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=AMP_ENABLED):
                loss, loss_fm, loss_sc = compute_shortcut_loss(model, ema_model, ctx, x1, act, step_choices, enable_shortcut)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
            update_ema(ema_model, model)
            tot_fm += loss_fm.item()
            tot_sc += loss_sc.item()
        if ep == 1 or ep % 5 == 0 or ep == epochs:
            print(f"  [{tag}] Ep {ep:02d}/{epochs} | flow_d0={tot_fm/len(train_loader):.4f} shortcut_2d={tot_sc/len(train_loader):.4f}")


def prune_unet_35pct(model):
    model.eval()
    if HAS_TP:
        ex_args = (
            torch.randn(1, 3, IMG_SIZE, IMG_SIZE, device=device),
            torch.randn(1, 3, IMG_SIZE, IMG_SIZE, device=device),
            torch.randn(1, 2, device=device),
            torch.tensor([0.0], device=device),
            torch.tensor([1.0], device=device),
        )
        pruner = tp.pruner.MagnitudePruner(
            model, ex_args,
            importance=tp.importance.MagnitudeImportance(p=2),
            pruning_ratio=0.35,
            ignored_layers=[model.out_conv, model.cond_mlp],
        )
        pruner.step()
        return model

    # 纯 PyTorch L1 通道结构化裁剪后备实现（保持 UNet 跳跃连接通道严格对齐）
    c1, c2, c3 = model.channels
    nc = (max(16, int(round(c1 * 0.65))), max(32, int(round(c2 * 0.65))), max(64, int(round(c3 * 0.65))))
    dst = ShortcutFlowUNet(cond_dim=model.cond_dim, channels=nc).to(device)
    with torch.no_grad():
        dst.cond_mlp.load_state_dict(model.cond_mlp.state_dict())
        k1 = torch.topk(model.enc1.conv.weight.abs().sum(dim=(1, 2, 3)), nc[0]).indices.sort().values
        k2 = torch.topk(model.enc2.conv.weight.abs().sum(dim=(1, 2, 3)), nc[1]).indices.sort().values
        k3 = torch.topk(model.mid.conv.weight.abs().sum(dim=(1, 2, 3)), nc[2]).indices.sort().values

        def _copy_block(sb, db, in_idx, out_idx):
            db.conv.weight.copy_(sb.conv.weight[out_idx][:, in_idx])
            db.bn.weight.copy_(sb.bn.weight[out_idx])
            db.bn.bias.copy_(sb.bn.bias[out_idx])
            db.bn.running_mean.copy_(sb.bn.running_mean[out_idx])
            db.bn.running_var.copy_(sb.bn.running_var[out_idx])
            db.cond_proj.weight.copy_(sb.cond_proj.weight[out_idx])
            db.cond_proj.bias.copy_(sb.cond_proj.bias[out_idx])

        _copy_block(model.enc1, dst.enc1, torch.arange(6, device=device), k1)
        _copy_block(model.enc2, dst.enc2, k1, k2)
        _copy_block(model.mid, dst.mid, k2, k3)
        dst.up1.weight.copy_(model.up1.weight[k3][:, k2])
        dst.up1.bias.copy_(model.up1.bias[k2])
        _copy_block(model.dec1, dst.dec1, torch.cat([k2, c2 + k2]), k2)
        dst.up2.weight.copy_(model.up2.weight[k2][:, k1])
        dst.up2.bias.copy_(model.up2.bias[k1])
        _copy_block(model.dec2, dst.dec2, torch.cat([k1, c1 + k1]), k1)
        dst.up3.weight.copy_(model.up3.weight[k1][:, k1])
        dst.up3.bias.copy_(model.up3.bias[k1])
        dst.out_conv.weight.copy_(model.out_conv.weight[:, k1])
        dst.out_conv.bias.copy_(model.out_conv.bias)
    return dst


def run_gpu_profiling():
    print("[Phase 2] 运行 GPU Profiling (FP32 vs BF16 vs BF16+torch.compile + Perfetto)...")
    sample_ctx, sample_x1, sample_act = [t.to(device) for t in next(iter(train_loader))]
    step_choices = torch.tensor([1 / 16, 1 / 8, 1 / 4, 1 / 2], device=device)
    prof_res = {}
    if device.type != "cuda":
        return prof_res
    configs = [("FP32_Baseline", False, False, False), ("BF16_Fused", True, False, True)]
    if CFG["run_compile_bench"]:
        configs.append(("BF16_Compiled", True, True, False))
    for name, bf16, comp, save_tr in configs:
        bm = ShortcutFlowUNet(base_c=48).to(device)
        b_ema = copy.deepcopy(bm).eval()
        if comp:
            try:
                bm = torch.compile(bm)
            except Exception as exc:
                print(f"  [WARN] torch.compile 不可用 ({exc})，跳过 {name}")
                continue
        opt = torch.optim.AdamW(bm.parameters(), lr=1e-3, fused=bf16)
        for _ in range(4):
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=bf16):
                loss, _, _ = compute_shortcut_loss(bm, b_ema, sample_ctx, sample_x1, sample_act, step_choices, True)
            loss.backward()
            opt.step()
        if save_tr:
            with torch.profiler.profile(
                activities=[torch.profiler.ProfilerActivity.CPU, torch.profiler.ProfilerActivity.CUDA],
                schedule=torch.profiler.schedule(wait=1, warmup=1, active=3, repeat=1),
                record_shapes=True, profile_memory=True,
            ) as prof:
                for _ in range(5):
                    opt.zero_grad(set_to_none=True)
                    with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=bf16):
                        loss, _, _ = compute_shortcut_loss(bm, b_ema, sample_ctx, sample_x1, sample_act, step_choices, True)
                    loss.backward()
                    opt.step()
                    prof.step()
            prof.export_chrome_trace(f"{OUT_DIR}/perfetto_trace.json")
        torch.cuda.synchronize()
        t0 = time.time()
        for _ in range(15):
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=bf16):
                loss, _, _ = compute_shortcut_loss(bm, b_ema, sample_ctx, sample_x1, sample_act, step_choices, True)
            loss.backward()
            opt.step()
        torch.cuda.synchronize()
        prof_res[name] = {
            "ms_per_step": round((time.time() - t0) / 15 * 1000, 2),
            "peak_mem_mb": round(torch.cuda.max_memory_allocated() / 1e6, 1),
        }
        torch.cuda.reset_peak_memory_stats()
        print(f"  {name:16s} | {prof_res[name]}")
        del bm, b_ema, opt
        torch.cuda.empty_cache()
    return prof_res


@torch.no_grad()
def sample_next_frame(net, ctx, act, steps: int):
    x = torch.randn_like(ctx)
    dt = 1.0 / steps
    d_vec = torch.full((ctx.shape[0],), dt, device=ctx.device)
    for k in range(steps):
        t_vec = torch.full((ctx.shape[0],), k * dt, device=ctx.device)
        x = x + dt * net(x, ctx, act, t_vec, d_vec)
    return x.clamp(-1.0, 1.0)


def bench_steps(net, steps_list=(1, 2, 4, 16), num_val_seqs=None):
    net.eval()
    n_seqs = min(len(val_seqs_f), num_val_seqs or len(val_seqs_f))
    val_ctx = torch.cat([torch.from_numpy(val_seqs_f[i][:-1]) for i in range(n_seqs)], dim=0).permute(0, 3, 1, 2).float().to(device) / 127.5 - 1.0
    val_tgt = torch.cat([torch.from_numpy(val_seqs_f[i][1:]) for i in range(n_seqs)], dim=0).permute(0, 3, 1, 2).float().to(device) / 127.5 - 1.0
    val_act = torch.cat([torch.from_numpy(val_seqs_a[i]) for i in range(n_seqs)], dim=0).to(device)
    res = {}
    bench_n = min(32, len(val_ctx))
    for st in steps_list:
        _ = sample_next_frame(net, val_ctx[:1], val_act[:1], st)
        if device.type == "cuda":
            torch.cuda.synchronize()
        t0 = time.time()
        for i in range(bench_n):
            _ = sample_next_frame(net, val_ctx[i:i + 1], val_act[i:i + 1], st)
        if device.type == "cuda":
            torch.cuda.synchronize()
        ms_frame = (time.time() - t0) / bench_n * 1000.0
        pred = sample_next_frame(net, val_ctx, val_act, st)
        pred01 = (pred + 1.0) * 0.5
        tgt01 = (val_tgt + 1.0) * 0.5
        mse = F.mse_loss(pred01, tgt01).item()
        l1 = F.l1_loss(pred01, tgt01).item()
        psnr = 10.0 * math.log10(1.0 / max(mse, 1e-8))
        res[f"{st}_step"] = {
            "ms_per_frame": round(ms_frame, 2),
            "psnr_db": round(psnr, 2),
            "l1_error": round(l1, 4),
        }
    return res


def run_ablation_suite():
    print("[Phase 3] 运行消融实验: Flow_Only_d0 vs Shortcut_SelfConsistency_Full vs Shortcut_Pruned_35%...")
    ablation = {"variants": {}, "seeds": CFG["seeds"], "seed_runs": []}
    primary = {}

    for seed in CFG["seeds"]:
        torch.manual_seed(seed)
        np.random.seed(seed)

        # 1) Flow_Only_d0 (关闭 d -> 2d 自洽跳跃损失)
        m_flow = ShortcutFlowUNet(base_c=48).to(device)
        ema_flow = copy.deepcopy(m_flow).eval()
        train_shortcut(m_flow, ema_flow, EPOCHS, 1e-3, f"Flow_Only_d0-s{seed}", enable_shortcut=False)
        bench_flow = bench_steps(ema_flow)
        params_flow = sum(p.numel() for p in m_flow.parameters())

        # 2) Shortcut_SelfConsistency_Full
        m_sc = ShortcutFlowUNet(base_c=48).to(device)
        ema_sc = copy.deepcopy(m_sc).eval()
        train_shortcut(m_sc, ema_sc, EPOCHS, 1e-3, f"Shortcut_Full-s{seed}", enable_shortcut=True)
        bench_full = bench_steps(ema_sc)
        params_full = sum(p.numel() for p in m_sc.parameters())

        # 3) Shortcut_Pruned_35%
        m_pruned = prune_unet_35pct(copy.deepcopy(m_sc).to(device))
        params_pruned = sum(p.numel() for p in m_pruned.parameters())
        ema_pruned = copy.deepcopy(m_pruned).eval()
        train_shortcut(m_pruned, ema_pruned, EPOCHS_PRUNED, 6e-4, f"Shortcut_Pruned35-s{seed}", enable_shortcut=True)
        bench_pruned = bench_steps(ema_pruned)

        ablation["seed_runs"].append({
            "seed": seed,
            "Flow_Only_d0_1step_psnr": bench_flow["1_step"]["psnr_db"],
            "Shortcut_Full_1step_psnr": bench_full["1_step"]["psnr_db"],
            "Shortcut_Pruned35_1step_psnr": bench_pruned["1_step"]["psnr_db"],
        })

        if seed == CFG["seeds"][0]:
            primary = {
                "ema_flow": ema_flow,
                "ema_full": ema_sc,
                "ema_pruned": ema_pruned,
                "full_params": params_full,
                "pruned_params": params_pruned,
                "bench_flow": bench_flow,
                "bench_full": bench_full,
                "bench_pruned": bench_pruned,
            }
            ablation["variants"]["Flow_Only_d0"] = {"params": params_flow, "steps": bench_flow}
            ablation["variants"]["Shortcut_SelfConsistency_Full"] = {"params": params_full, "steps": bench_full}
            ablation["variants"]["Shortcut_Pruned_35%"] = {
                "params": params_pruned,
                "compression_ratio": round(params_pruned / max(params_full, 1), 3),
                "steps": bench_pruned,
            }

    # 生成对比 GIF: [GT | FlowOnly-1step | Shortcut-16step | Shortcut-2step | Shortcut-1step]
    gif_frames = []
    gt_seq = val_seqs_f[0][:13]
    act_seq = val_seqs_a[0][:12]
    cur_flow1 = torch.from_numpy(gt_seq[0]).permute(2, 0, 1).unsqueeze(0).float().to(device) / 127.5 - 1.0
    cur_16, cur_2, cur_1 = cur_flow1.clone(), cur_flow1.clone(), cur_flow1.clone()
    with torch.no_grad():
        for t in range(13):
            def _to_img(ten):
                return (((ten[0].permute(1, 2, 0).cpu().numpy() + 1.0) * 0.5).clip(0, 1) * 255).astype(np.uint8)
            gif_frames.append(np.concatenate([
                gt_seq[t], _to_img(cur_flow1), _to_img(cur_16), _to_img(cur_2), _to_img(cur_1),
            ], axis=1))
            if t < 12:
                a_t = torch.from_numpy(act_seq[t:t + 1]).to(device)
                cur_flow1 = sample_next_frame(primary["ema_flow"], cur_flow1, a_t, 1)
                cur_16 = sample_next_frame(primary["ema_pruned"], cur_16, a_t, 16)
                cur_2 = sample_next_frame(primary["ema_pruned"], cur_2, a_t, 2)
                cur_1 = sample_next_frame(primary["ema_pruned"], cur_1, a_t, 1)
    imageio.mimsave(f"{OUT_DIR}/track2_shortcut_rollout_gt_16_2_1.gif", gif_frames, fps=4)

    # 画 1 / 2 / 4 / 16 步 PSNR 与推理耗时对比图
    steps_x = [1, 2, 4, 16]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for label, style in [
        ("Flow_Only_d0", "s--"),
        ("Shortcut_SelfConsistency_Full", "o-"),
        ("Shortcut_Pruned_35%", "^-"),
    ]:
        st_dict = ablation["variants"][label]["steps"]
        axes[0].plot(steps_x, [st_dict[f"{s}_step"]["psnr_db"] for s in steps_x], style, label=label)
        axes[1].plot(steps_x, [st_dict[f"{s}_step"]["ms_per_frame"] for s in steps_x], style, label=label)
    axes[0].set_xscale("log", base=2); axes[0].set_xticks(steps_x); axes[0].set_xticklabels([str(s) for s in steps_x])
    axes[0].set_xlabel("Inference Steps"); axes[0].set_ylabel("PSNR (dB, Higher Better)")
    axes[0].set_title("Shortcut Self-Consistency Quality vs Steps"); axes[0].legend(); axes[0].grid(True, alpha=0.3)

    axes[1].set_xscale("log", base=2); axes[1].set_xticks(steps_x); axes[1].set_xticklabels([str(s) for s in steps_x])
    axes[1].set_xlabel("Inference Steps"); axes[1].set_ylabel("Latency (ms/frame, Lower Better)")
    axes[1].set_title("Inference Speed vs Steps"); axes[1].legend(); axes[1].grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/track2_ablation_steps_psnr.png", dpi=150)
    plt.close()

    return ablation, primary


class OneStepShortcutWrapper(nn.Module):
    """封装固定单步 d=1, t=0 推理图，便于直接导出静态 opset=11 ONNX 给边缘编译器体检。"""
    def __init__(self, core):
        super().__init__()
        self.core = core

    def forward(self, noise_x0, ctx_frame, action):
        t0 = torch.zeros(1, device=noise_x0.device, dtype=noise_x0.dtype)
        d1 = torch.ones(1, device=noise_x0.device, dtype=noise_x0.dtype)
        return torch.clamp(noise_x0 + self.core(noise_x0, ctx_frame, action, t0, d1), -1.0, 1.0)


def export_openexplorer_bundle(ema_model, out_dir: str, calib_count: int):
    print("[Phase 4] 打包 OpenExplorer (bayes-e) 1-step 校准集 + opset=11 静态 ONNX...")
    bundle_dir = os.path.join(out_dir, "openexplorer_bundle")
    d_x0 = os.path.join(bundle_dir, "calib_noise_x0")
    d_ctx = os.path.join(bundle_dir, "calib_ctx_frame")
    d_act = os.path.join(bundle_dir, "calib_action")
    for d in (bundle_dir, d_x0, d_ctx, d_act):
        os.makedirs(d, exist_ok=True)

    wrapper = OneStepShortcutWrapper(copy.deepcopy(ema_model).cpu().eval())
    onnx_bundle = os.path.join(bundle_dir, "track2_shortcut_1step_static.onnx")
    torch.onnx.export(
        wrapper,
        (torch.randn(1, 3, IMG_SIZE, IMG_SIZE), torch.randn(1, 3, IMG_SIZE, IMG_SIZE), torch.randn(1, 2)),
        onnx_bundle,
        opset_version=11, dynamo=False,
        input_names=["noise_x0", "ctx_frame", "action_vx_wz"],
        output_names=["next_frame"],
    )
    shutil.copy2(onnx_bundle, os.path.join(out_dir, "track2_shortcut_1step_static.onnx"))

    rng = np.random.default_rng(SEED)
    saved = 0
    for seq_f, seq_a in zip(val_seqs_f, val_seqs_a):
        for t in range(len(seq_a)):
            if saved >= calib_count:
                break
            x0_np = rng.standard_normal((1, 3, IMG_SIZE, IMG_SIZE)).astype(np.float32)
            ctx_np = (seq_f[t].transpose(2, 0, 1)[None].astype(np.float32) / 127.5 - 1.0)
            act_np = seq_a[t:t + 1].astype(np.float32)
            np.save(os.path.join(d_x0, f"sample_{saved:04d}.npy"), x0_np)
            np.save(os.path.join(d_ctx, f"sample_{saved:04d}.npy"), ctx_np)
            np.save(os.path.join(d_act, f"sample_{saved:04d}.npy"), act_np)
            saved += 1
        if saved >= calib_count:
            break

    yaml_text = (
        "# RDK X5 (bayes-e) Track 2 1-Step Shortcut Flow UNet Compile Config\n"
        "model_parameters:\n"
        '  onnx_model: "track2_shortcut_1step_static.onnx"\n'
        '  march: "bayes-e"\n'
        '  working_dir: "./out_shortcut_1step_bayese"\n'
        '  output_model_file_prefix: "track2_shortcut_1step_bayese"\n\n'
        "input_parameters:\n"
        '  input_name: "noise_x0;ctx_frame;action_vx_wz"\n'
        '  input_type_rt: "featuremap;featuremap;featuremap"\n'
        '  input_layout_rt: "NCHW;NCHW;NC"\n'
        '  input_type_train: "featuremap;featuremap;featuremap"\n'
        '  input_layout_train: "NCHW;NCHW;NC"\n'
        f'  input_shape: "1x3x{IMG_SIZE}x{IMG_SIZE};1x3x{IMG_SIZE}x{IMG_SIZE};1x2"\n'
        '  norm_type: "no_preprocess;no_preprocess;no_preprocess"\n\n'
        "calibration_parameters:\n"
        '  cal_data_dir: "./calib_noise_x0;./calib_ctx_frame;./calib_action"\n'
        '  cal_data_type: "float32;float32;float32"\n'
        "  preprocess_on: False\n"
        '  calibration_type: "max"\n\n'
        "compiler_parameters:\n"
        '  compile_mode: "latency"\n'
        '  optimize_level: "O3"\n'
        "  debug: False\n"
    )
    with open(os.path.join(bundle_dir, "shortcut_1step_bayese.yaml"), "w", encoding="utf-8") as f:
        f.write(yaml_text)

    manifest = {
        "track": "track2_shortcut_flow_wm",
        "profile": PROFILE,
        "march": "bayes-e",
        "opset_version": 11,
        "onnx_files": ["track2_shortcut_1step_static.onnx"],
        "yaml_files": ["shortcut_1step_bayese.yaml"],
        "calib_dirs": {
            "calib_noise_x0": {"dir": "calib_noise_x0", "num_samples": saved, "shape": [1, 3, IMG_SIZE, IMG_SIZE], "dtype": "float32"},
            "calib_ctx_frame": {"dir": "calib_ctx_frame", "num_samples": saved, "shape": [1, 3, IMG_SIZE, IMG_SIZE], "dtype": "float32"},
            "calib_action": {"dir": "calib_action", "num_samples": saved, "shape": [1, 2], "dtype": "float32"},
        },
        "input_shapes": {
            "noise_x0": [1, 3, IMG_SIZE, IMG_SIZE],
            "ctx_frame": [1, 3, IMG_SIZE, IMG_SIZE],
            "action_vx_wz": [1, 2],
        },
        "design_tradeoffs": [
            "Shortcut Self-Consistency 用单阶段 EMA 自蒸馏取代额外教师精馏模型，实现 16->4->2->1 步无缝切换；代价是训练期每步需 2 次 EMA 前向（仅云端训练成本）。",
            "采用 ConvTranspose2d 轻量 UNet 替换 Transformer 扩散骨干以适配 RDK X5 BPU bayes-e 算子白名单；代价是高分辨率纹理细节受限于 64x64 像素空间，若升级到 256x256 需切入潜空间 VAE。",
            "导出固定 d=1, t=0 的 OneStepShortcutWrapper 为静态 opset=11 ONNX，消除推理期循环与条件分支。",
        ],
    }
    with open(os.path.join(bundle_dir, "bundle_manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)

    zip_path = os.path.join(out_dir, "track2_openexplorer_bundle.zip")
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for root, _, files in os.walk(bundle_dir):
            for fn in sorted(files):
                full_p = os.path.join(root, fn)
                zf.write(full_p, os.path.relpath(full_p, bundle_dir))
    return {"bundle_dir": bundle_dir, "bundle_zip": zip_path, "calib_samples": saved}


gpu_prof = run_gpu_profiling()
ablation_results, primary = run_ablation_suite()
bundle_info = export_openexplorer_bundle(primary["ema_pruned"], OUT_DIR, CFG["calib_samples"])

summary = {
    "profile": PROFILE,
    "gpu_profiling": gpu_prof,
    "full_params": primary["full_params"],
    "pruned_params": primary["pruned_params"],
    "step_benchmark_full": primary["bench_full"],
    "step_benchmark_pruned": primary["bench_pruned"],
    "ablation_results": ablation_results,
    "openexplorer_bundle": bundle_info,
}
with open(f"{OUT_DIR}/track2_summary.json", "w", encoding="utf-8") as f:
    json.dump(summary, f, indent=2, ensure_ascii=False)
print(json.dumps(summary, indent=2, ensure_ascii=False))

if AUTO_SHUTDOWN:
    time.sleep(3)
    try:
        from google.colab import runtime
        runtime.unassign()
    except ImportError:
        pass
