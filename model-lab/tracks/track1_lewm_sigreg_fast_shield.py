"""
Track 1 (2026 SOTA): LeWorldModel (SIGReg) + Fast-LeWM 并行前缀 + 7x7 空间网格 + DepGraph 结构化剪枝 + LocalSafetyShield
=================================================================================================================
核心前沿升级：
  1. 双档超参切换 (OMNI_PROFILE = L4_FAST | A100_FULL)：显式校验环境开关，支持 TF32/BF16 与 torch.compile 对比；
  2. SIGRegLoss（Sketched Isotropic Gaussian Regularizer）：对比 No_SIGReg vs SIGReg_Full vs SIGReg_Pruned_50% 表征防坍塌效果；
  3. Fast-LeWM 并行动作前缀预测头：单次前向直接并行预测未来 H=8 步潜状态与碰撞风险，无循环控制流；
  4. SpatialBPUConvEncoder（7x7 空间潜网格，纯 Conv-BN-ReLU）+ DepGraph (torch-pruning) 50% 结构化通道剪枝；
  5. CEM 规划闭环对比（Pure_CEM vs CEM_Plus_LocalSafetyShield）+ PyTorch Profiler Perfetto Trace + 一键打包 OpenExplorer 校准集。
"""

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
import timm
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, Dataset

try:
    import torch_pruning as tp
    HAS_TP = True
except ImportError:
    HAS_TP = False

try:
    import onnx
    from onnxsim import simplify as onnx_simplify
    HAS_ONNXSIM = True
except ImportError:
    HAS_ONNXSIM = False

# ==================== 双档实验配置 (L4_FAST / A100_FULL) ====================
PROFILE_CONFIGS = {
    "L4_FAST": {
        "num_episodes": 700,
        "seq_len": 36,
        "batch_size": 128,
        "epochs_full": 24,
        "epochs_pruned": 16,
        "epochs_ablation": 16,
        "seeds": [42],
        "eval_rollouts": 6,
        "calib_samples": 64,
        "use_bf16": True,
        "use_tf32": True,
        "run_compile_bench": True,
    },
    "A100_FULL": {
        "num_episodes": 1600,
        "seq_len": 40,
        "batch_size": 256,
        "epochs_full": 40,
        "epochs_pruned": 25,
        "epochs_ablation": 25,
        "seeds": [42, 1024, 2026],
        "eval_rollouts": 15,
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

OUT_DIR = "/content/drive/MyDrive/omni_model_lab/track1_lewm_fast"
os.makedirs(OUT_DIR, exist_ok=True)

SEED = CFG["seeds"][0]
IMG_SIZE = 112
GRID_HW = 7
GRID_CH = 8
LATENT_DIM = GRID_HW * GRID_HW * GRID_CH  # 392
HORIZON = 8
NUM_EPISODES = CFG["num_episodes"]
SEQ_LEN = CFG["seq_len"]
BATCH_SIZE = CFG["batch_size"]
EPOCHS_FULL = CFG["epochs_full"]
EPOCHS_PRUNED = CFG["epochs_pruned"]
EPOCHS_ABLATION = CFG["epochs_ablation"]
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
print(f"[Config] Track 1 | Profile={PROFILE} | Device={device} | BF16={AMP_ENABLED} | TF32={CFG['use_tf32']} | Seeds={CFG['seeds']}")


class OmniDiffDrive2D:
    def __init__(self, img_size=112):
        self.img_size = img_size
        self.obstacles = [(-0.35, 0.25, 0.16), (0.30, -0.20, 0.18), (0.0, 0.45, 0.13)]
        self.goal = (0.65, 0.65)
        self.car_r = 0.08
        self.reset()

    def reset(self, seed=None):
        rng = np.random.default_rng(seed) if seed is not None else np.random
        while True:
            self.x = float(rng.uniform(-0.75, 0.75))
            self.y = float(rng.uniform(-0.75, 0.75))
            if not self._check_collision(self.x, self.y):
                break
        self.theta = float(rng.uniform(-math.pi, math.pi))
        return self.render()

    def min_obstacle_clearance(self, x=None, y=None) -> float:
        cx = self.x if x is None else x
        cy = self.y if y is None else y
        wall_dist = min(0.96 - abs(cx), 0.96 - abs(cy)) - self.car_r
        obs_dists = [math.hypot(cx - ox, cy - oy) - (r + self.car_r) for ox, oy, r in self.obstacles]
        return float(min([wall_dist] + obs_dists))

    def _check_collision(self, x, y) -> bool:
        return self.min_obstacle_clearance(x, y) <= 0.0

    def step(self, vx: float, wz: float, dt: float = 0.18):
        self.theta = (self.theta + wz * dt + math.pi) % (2 * math.pi) - math.pi
        nx = self.x + vx * math.cos(self.theta) * dt
        ny = self.y + vx * math.sin(self.theta) * dt
        coll = self._check_collision(nx, ny)
        if not coll:
            self.x, self.y = nx, ny
        dist_goal = math.hypot(self.x - self.goal[0], self.y - self.goal[1])
        return self.render(), float(coll), dist_goal

    def _to_px(self, x, y):
        s = self.img_size
        return int((x + 1.0) * 0.5 * s), int((1.0 - (y + 1.0) * 0.5) * s)

    def render(self):
        s = self.img_size
        img = Image.new("RGB", (s, s), (235, 238, 242))
        d = ImageDraw.Draw(img)
        for g in np.linspace(-0.8, 0.8, 5):
            gx, gy = self._to_px(g, g)
            d.line([(gx, 0), (gx, s)], fill=(215, 220, 226), width=1)
            d.line([(0, gy), (s, gy)], fill=(215, 220, 226), width=1)
        gx, gy = self._to_px(*self.goal)
        r_g = int(0.09 * s * 0.5)
        d.ellipse([gx - r_g, gy - r_g, gx + r_g, gy + r_g], fill=(34, 197, 94))
        for ox, oy, r in self.obstacles:
            px, py = self._to_px(ox, oy)
            rp = int(r * s * 0.5)
            d.ellipse([px - rp, py - rp, px + rp, py + rp], fill=(30, 58, 138))
        rx, ry = self._to_px(self.x, self.y)
        rr = int(self.car_r * s * 0.5)
        d.ellipse([rx - rr, ry - rr, rx + rr, ry + rr], fill=(220, 38, 38))
        hx = rx + int(math.cos(self.theta) * rr * 1.4)
        hy = ry - int(math.sin(self.theta) * rr * 1.4)
        d.line([(rx, ry), (hx, hy)], fill=(250, 204, 21), width=2)
        return np.asarray(img, dtype=np.uint8).copy()


def local_safety_shield(env: OmniDiffDrive2D, vx: float, wz: float, dt: float = 0.18):
    clearance_now = env.min_obstacle_clearance()
    if not math.isfinite(clearance_now) or clearance_now <= 0.02:
        return 0.0, float(np.clip(wz if abs(wz) > 0.3 else 1.5, -2.0, 2.0)), True
    nt = env.theta + wz * dt
    nx = env.x + vx * math.cos(nt) * dt
    ny = env.y + vx * math.sin(nt) * dt
    c_next = env.min_obstacle_clearance(nx, ny)
    if c_next <= 0.03:
        best_wz, best_clear = wz, c_next
        for cand_wz in (-2.0, -1.2, 1.2, 2.0):
            ct = env.theta + cand_wz * dt
            cx = env.x + 0.15 * math.cos(ct) * dt
            cy = env.y + 0.15 * math.sin(ct) * dt
            cc = env.min_obstacle_clearance(cx, cy)
            if cc > best_clear:
                best_clear, best_wz = cc, cand_wz
        return (0.15 if best_clear > 0.03 else 0.0), float(best_wz), True
    if c_next < 0.14 and vx > 0.0:
        scale = max(0.2, (c_next - 0.03) / 0.11)
        return float(vx * scale), float(wz), True
    return float(vx), float(wz), False


class SIGRegLoss(nn.Module):
    """LeWorldModel (2026) 提出的 Sketched Isotropic Gaussian Regularizer。"""
    def __init__(self, sketch_dim=64, num_integration_steps=32, t_min=0.2, t_max=4.0):
        super().__init__()
        self.sketch_dim = sketch_dim
        t = torch.linspace(t_min, t_max, num_integration_steps)
        self.register_buffer("t", t)
        self.register_buffer("gauss_cf", torch.exp(-0.5 * t ** 2))

    def forward(self, z: torch.Tensor) -> torch.Tensor:
        N, D = z.shape
        A = torch.randn(D, self.sketch_dim, device=z.device, dtype=z.dtype)
        A = A / (A.norm(p=2, dim=0, keepdim=True) + 1e-6)
        proj = torch.matmul(z, A)
        args = proj.unsqueeze(2) * self.t.view(1, 1, -1)
        ecf_real = torch.cos(args).mean(dim=0)
        ecf_imag = torch.sin(args).mean(dim=0)
        target_cf = self.gauss_cf.unsqueeze(0)
        diff_sq = (ecf_real - target_cf) ** 2 + ecf_imag ** 2
        weighted_diff = diff_sq * target_cf
        slice_losses = torch.trapz(weighted_diff, self.t, dim=1)
        return slice_losses.mean() * N


class SpatialBPUConvEncoder(nn.Module):
    def __init__(self, channels=(32, 64, 128, 256), grid_ch=GRID_CH):
        super().__init__()
        self.channels = list(channels)
        self.grid_ch = grid_ch
        self.backbone = nn.Sequential(
            nn.Conv2d(3, channels[0], 3, stride=2, padding=1, bias=False),
            nn.BatchNorm2d(channels[0]),
            nn.ReLU(inplace=True),
            nn.Conv2d(channels[0], channels[1], 3, stride=2, padding=1, bias=False),
            nn.BatchNorm2d(channels[1]),
            nn.ReLU(inplace=True),
            nn.Conv2d(channels[1], channels[2], 3, stride=2, padding=1, bias=False),
            nn.BatchNorm2d(channels[2]),
            nn.ReLU(inplace=True),
            nn.Conv2d(channels[2], channels[3], 3, stride=2, padding=1, bias=False),
            nn.BatchNorm2d(channels[3]),
            nn.ReLU(inplace=True),
        )
        self.proj = nn.Conv2d(channels[-1], grid_ch, kernel_size=1, bias=True)

    def forward(self, x):
        return self.proj(self.backbone(x)).flatten(1)


class FastPrefixPredictor(nn.Module):
    """Fast-LeWM (2026) 并行动作前缀预测头：单次前向直出未来 H 步潜状态与碰撞风险，无循环控制流。"""
    def __init__(self, latent_dim=LATENT_DIM, horizon=HORIZON, action_dim=2, hidden_dim=512):
        super().__init__()
        self.latent_dim = latent_dim
        self.horizon = horizon
        self.net = nn.Sequential(
            nn.Linear(latent_dim + horizon * action_dim, hidden_dim),
            nn.ReLU(inplace=True),
            nn.Linear(hidden_dim, hidden_dim),
            nn.ReLU(inplace=True),
            nn.Linear(hidden_dim, horizon * latent_dim),
        )
        self.coll_head = nn.Linear(horizon * latent_dim, horizon)

    def forward(self, z0, act_seq_flat):
        delta_all = self.net(torch.cat([z0, act_seq_flat], dim=-1))
        z_seq = z0.unsqueeze(1) + delta_all.view(-1, self.horizon, self.latent_dim)
        coll_logits = self.coll_head(z_seq.flatten(1))
        return z_seq, coll_logits


class LeWMFastWorldModel(nn.Module):
    def __init__(self, pos_weight=5.0, sigreg_weight=0.05, kd_weight=1.0):
        super().__init__()
        self.encoder = SpatialBPUConvEncoder()
        self.predictor = FastPrefixPredictor()
        self.teacher_proj = nn.Conv2d(64, GRID_CH, kernel_size=1)
        self.sigreg = SIGRegLoss(sketch_dim=64)
        self.sigreg_weight = float(sigreg_weight)
        self.kd_weight = float(kd_weight)
        self.register_buffer("pos_weight", torch.tensor([pos_weight], dtype=torch.float32))

    def forward_loss(self, imgs, acts, cls_, tfeat):
        B, Hp1 = imgs.shape[:2]
        z_all = self.encoder(imgs.reshape(B * Hp1, 3, IMG_SIZE, IMG_SIZE)).reshape(B, Hp1, -1)
        t_proj = self.teacher_proj(tfeat.reshape(B * Hp1, 64, GRID_HW, GRID_HW)).reshape(B, Hp1, -1)

        loss_kd = F.mse_loss(z_all, t_proj)
        z_pred_seq, coll_logits = self.predictor(z_all[:, 0], acts.reshape(B, -1))
        loss_dyn = F.mse_loss(z_pred_seq, z_all[:, 1:].detach())
        loss_coll = F.binary_cross_entropy_with_logits(coll_logits, cls_, pos_weight=self.pos_weight)
        loss_sigreg = self.sigreg(z_all.reshape(-1, LATENT_DIM).float()) if self.sigreg_weight > 0.0 else z_all.new_zeros(())

        z_flat = z_all.reshape(-1, LATENT_DIM).float()
        per_dim_std = torch.sqrt(z_flat.var(dim=0) + 1e-6)
        std = per_dim_std.mean()
        dead_ratio = (per_dim_std < 0.05).float().mean()
        total = self.kd_weight * loss_kd + 2.5 * loss_dyn + 0.6 * loss_coll + self.sigreg_weight * loss_sigreg
        return total, {
            "total": total.item(),
            "kd": loss_kd.item(),
            "dyn": loss_dyn.item(),
            "sigreg": loss_sigreg.item(),
            "latent_std": std.item(),
            "dead_dim_ratio": dead_ratio.item(),
        }


print("[Phase 1] 本地 SSD 生成数据 & 提取 DINOv2-Small 7x7 Spatial Tokens...")
env = OmniDiffDrive2D(IMG_SIZE)
frames = np.zeros((NUM_EPISODES, SEQ_LEN + 1, IMG_SIZE, IMG_SIZE, 3), dtype=np.uint8)
actions = np.zeros((NUM_EPISODES, SEQ_LEN, 2), dtype=np.float32)
colls = np.zeros((NUM_EPISODES, SEQ_LEN), dtype=np.float32)
for ep in range(NUM_EPISODES):
    frames[ep, 0] = env.reset(seed=SEED + ep)
    vx, wz = np.random.uniform(0.1, 0.9), np.random.uniform(-1.8, 1.8)
    for t in range(SEQ_LEN):
        if t % 3 == 0:
            vx = np.clip(vx + np.random.normal(0, 0.35), -0.3, 1.0)
            wz = np.clip(wz + np.random.normal(0, 1.0), -2.0, 2.0)
        actions[ep, t] = [vx, wz]
        frames[ep, t + 1], colls[ep, t], _ = env.step(vx, wz)

coll_rate = float(colls.mean())
pos_w = min(12.0, max(1.0, (1.0 - coll_rate) / max(coll_rate, 1e-4)))

try:
    teacher = timm.create_model(
        "vit_small_patch14_dinov2.lvd142m", pretrained=True, dynamic_img_size=True, num_classes=0
    ).to(device).eval()
except Exception as exc:
    print(f"  [WARN] 无法下载 DINOv2 预训练权重 ({exc})，降级为随机初始化空间特征教师...")
    teacher = timm.create_model(
        "vit_small_patch14_dinov2.lvd142m", pretrained=False, dynamic_img_size=True, num_classes=0
    ).to(device).eval()

MEAN = torch.tensor([0.485, 0.456, 0.406], device=device).view(1, 3, 1, 1)
STD = torch.tensor([0.229, 0.224, 0.225], device=device).view(1, 3, 1, 1)
flat = frames.reshape(-1, IMG_SIZE, IMG_SIZE, 3)
teacher_spatial = np.zeros((len(flat), 64, GRID_HW, GRID_HW), dtype=np.float16)
with torch.no_grad(), torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=AMP_ENABLED):
    for i in range(0, len(flat), 256):
        b = torch.from_numpy(flat[i:i + 256]).to(device, non_blocking=True).permute(0, 3, 1, 2).float() / 255.0
        toks = teacher.forward_features((b - MEAN) / STD)[:, -64:, :].permute(0, 2, 1).reshape(-1, 384, 8, 8)
        teacher_spatial[i:i + 256] = F.adaptive_avg_pool2d(toks[:, :64], (GRID_HW, GRID_HW)).float().cpu().numpy().astype(np.float16)
teacher_spatial = teacher_spatial.reshape(NUM_EPISODES, SEQ_LEN + 1, 64, GRID_HW, GRID_HW)
del teacher
if device.type == "cuda":
    torch.cuda.empty_cache()

split = int(NUM_EPISODES * 0.9)


class PrefixDataset(Dataset):
    def __init__(self, f, a, c, tf, horizon=HORIZON):
        self.f, self.a, self.c, self.tf, self.h = f, a, c, tf, horizon
        self.T = a.shape[1] - horizon + 1

    def __len__(self):
        return self.a.shape[0] * self.T

    def __getitem__(self, idx):
        ep, t = idx // self.T, idx % self.T
        return (
            torch.from_numpy(self.f[ep, t:t + self.h + 1].copy()).permute(0, 3, 1, 2).float() / 255.0,
            torch.from_numpy(self.a[ep, t:t + self.h].copy()),
            torch.from_numpy(self.c[ep, t:t + self.h].copy()),
            torch.from_numpy(self.tf[ep, t:t + self.h + 1].astype(np.float32).copy()),
        )


num_workers = 2 if os.name != "nt" else 0
train_loader = DataLoader(
    PrefixDataset(frames[:split], actions[:split], colls[:split], teacher_spatial[:split]),
    batch_size=BATCH_SIZE, shuffle=True, num_workers=num_workers,
    pin_memory=(device.type == "cuda"), persistent_workers=(num_workers > 0), drop_last=True,
)
val_loader = DataLoader(
    PrefixDataset(frames[split:], actions[split:], colls[split:], teacher_spatial[split:]),
    batch_size=BATCH_SIZE, shuffle=False, num_workers=0, drop_last=False,
)

# ------------------------------------------------------
# Phase 2: GPU Profiling (FP32 vs BF16 vs BF16+Compile + Perfetto)
# ------------------------------------------------------
print("[Phase 2] 运行 GPU Profiling (FP32 vs BF16 vs BF16+torch.compile)...")
sample_batch = [x.to(device, non_blocking=True) for x in next(iter(train_loader))]
prof_results = {}
if device.type == "cuda":
    configs = [("FP32_Baseline", False, False, False), ("BF16_Fused", True, False, True)]
    if CFG["run_compile_bench"]:
        configs.append(("BF16_Compiled", True, True, False))
    for name, bf16, comp, save_tr in configs:
        bm = LeWMFastWorldModel(pos_w).to(device)
        if comp:
            try:
                bm = torch.compile(bm)
            except Exception as exc:
                print(f"  [WARN] torch.compile 不可用 ({exc})，跳过 {name}")
                continue
        bopt = torch.optim.AdamW(bm.parameters(), lr=1e-3, fused=bf16)
        for _ in range(4):
            bopt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=bf16):
                bloss, _ = bm.forward_loss(*sample_batch)
            bloss.backward()
            bopt.step()
        if save_tr:
            with torch.profiler.profile(
                activities=[torch.profiler.ProfilerActivity.CPU, torch.profiler.ProfilerActivity.CUDA],
                schedule=torch.profiler.schedule(wait=1, warmup=1, active=3, repeat=1),
                record_shapes=True, profile_memory=True,
            ) as prof:
                for _ in range(5):
                    bopt.zero_grad(set_to_none=True)
                    with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=bf16):
                        bloss, _ = bm.forward_loss(*sample_batch)
                    bloss.backward()
                    bopt.step()
                    prof.step()
            prof.export_chrome_trace(f"{OUT_DIR}/perfetto_trace.json")
        torch.cuda.synchronize()
        t0 = time.time()
        for _ in range(15):
            bopt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=bf16):
                bloss, _ = bm.forward_loss(*sample_batch)
            bloss.backward()
            bopt.step()
        torch.cuda.synchronize()
        prof_results[name] = {
            "ms_per_step": round((time.time() - t0) / 15 * 1000, 2),
            "peak_mem_mb": round(torch.cuda.max_memory_allocated() / 1e6, 1),
        }
        torch.cuda.reset_peak_memory_stats()
        print(f"  {name:16s} | {prof_results[name]}")
        del bm, bopt
        torch.cuda.empty_cache()


# ------------------------------------------------------
# 训练、验证与结构化剪枝工具函数
# ------------------------------------------------------
def train_epochs(model, epochs, lr, tag):
    opt = torch.optim.AdamW(model.parameters(), lr=lr, fused=(device.type == "cuda"))
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=max(1, epochs))
    hist = []
    for ep in range(1, epochs + 1):
        model.train()
        agg = {"total": 0.0, "kd": 0.0, "dyn": 0.0, "sigreg": 0.0, "latent_std": 0.0, "dead_dim_ratio": 0.0}
        for imgs, acts, cls_, tf in train_loader:
            imgs = imgs.to(device, non_blocking=True)
            acts = acts.to(device, non_blocking=True)
            cls_ = cls_.to(device, non_blocking=True)
            tf = tf.to(device, non_blocking=True)
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=AMP_ENABLED):
                loss, m = model.forward_loss(imgs, acts, cls_, tf)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
            for k in agg:
                agg[k] += m[k]
        sched.step()
        for k in agg:
            agg[k] /= max(1, len(train_loader))
        hist.append(agg)
        if ep == 1 or ep % 5 == 0 or ep == epochs:
            print(f"  [{tag}] Ep {ep:02d}/{epochs} | dyn={agg['dyn']:.4f} sigreg={agg['sigreg']:.4f} std={agg['latent_std']:.3f}")
    return hist


@torch.no_grad()
def evaluate_world_model(model):
    model.eval()
    agg = {"total": 0.0, "kd": 0.0, "dyn": 0.0, "sigreg": 0.0, "latent_std": 0.0, "dead_dim_ratio": 0.0}
    cnt = 0
    for imgs, acts, cls_, tf in val_loader:
        imgs = imgs.to(device, non_blocking=True)
        acts = acts.to(device, non_blocking=True)
        cls_ = cls_.to(device, non_blocking=True)
        tf = tf.to(device, non_blocking=True)
        with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=AMP_ENABLED):
            _, m = model.forward_loss(imgs, acts, cls_, tf)
        for k in agg:
            agg[k] += m[k]
        cnt += 1
    return {k: round(v / max(1, cnt), 4) for k, v in agg.items()}


def apply_structured_pruning(model, ratio=0.5):
    model.eval()
    if HAS_TP:
        ex_in = torch.randn(1, 3, IMG_SIZE, IMG_SIZE, device=device)
        pruner = tp.pruner.MagnitudePruner(
            model.encoder, ex_in,
            importance=tp.importance.MagnitudeImportance(p=2),
            pruning_ratio=ratio,
            ignored_layers=[model.encoder.proj],
        )
        pruner.step()
    else:
        convs = [m for m in model.encoder.backbone if isinstance(m, nn.Conv2d)]
        bns = [m for m in model.encoder.backbone if isinstance(m, nn.BatchNorm2d)]
        new_ch = [max(8, int(round(c * (1.0 - ratio)))) for c in model.encoder.channels]
        pruned_enc = SpatialBPUConvEncoder(channels=new_ch, grid_ch=GRID_CH).to(device)
        p_convs = [m for m in pruned_enc.backbone if isinstance(m, nn.Conv2d)]
        p_bns = [m for m in pruned_enc.backbone if isinstance(m, nn.BatchNorm2d)]
        prev_idx = torch.arange(3, device=device)
        with torch.no_grad():
            for sc, sb, dc, db, nc in zip(convs, bns, p_convs, p_bns, new_ch):
                keep = torch.topk(sc.weight.abs().sum(dim=(1, 2, 3)), nc).indices.sort().values
                dc.weight.copy_(sc.weight[keep][:, prev_idx])
                db.weight.copy_(sb.weight[keep])
                db.bias.copy_(sb.bias[keep])
                db.running_mean.copy_(sb.running_mean[keep])
                db.running_var.copy_(sb.running_var[keep])
                prev_idx = keep
            pruned_enc.proj.weight.copy_(model.encoder.proj.weight[:, prev_idx])
            pruned_enc.proj.bias.copy_(model.encoder.proj.bias)
        model.encoder = pruned_enc


def plan_fast_cem(model, z_cur, z_goal, pop=128, iters=3, elite=16):
    mu = torch.zeros(HORIZON, 2, device=device)
    mu[:, 0] = 0.5
    std = torch.tensor([0.45, 1.3], device=device).unsqueeze(0).expand(HORIZON, 2).clone()
    z0 = z_cur.expand(pop, -1)
    zg = z_goal.expand(pop, -1)
    for _ in range(iters):
        cand = mu.unsqueeze(0) + torch.randn(pop, HORIZON, 2, device=device) * std.unsqueeze(0)
        cand[:, :, 0].clamp_(-0.15, 1.0)
        cand[:, :, 1].clamp_(-2.0, 2.0)
        z_seq, coll_logits = model.predictor(z0, cand.reshape(pop, -1))
        risk = torch.sigmoid(coll_logits).sum(dim=-1)
        final_dist = F.mse_loss(z_seq[:, -1], zg, reduction="none").mean(dim=-1)
        mid_dist = F.mse_loss(z_seq, zg.unsqueeze(1).expand(-1, HORIZON, -1), reduction="none").mean(dim=(1, 2))
        cost = 2.0 * final_dist + 0.4 * mid_dist + 4.0 * risk
        elites = cand[torch.topk(-cost, elite).indices]
        mu = elites.mean(dim=0)
        std = elites.std(dim=0).clamp(min=0.08)
    return mu[0].detach().cpu().numpy()


def eval_closedloop_single(model, use_shield: bool, seed: int = 777):
    ge = OmniDiffDrive2D(IMG_SIZE)
    ge.x, ge.y, ge.theta = ge.goal[0], ge.goal[1], 0.0
    model.eval()
    with torch.no_grad():
        zg = model.encoder(torch.from_numpy(ge.render()).permute(2, 0, 1).unsqueeze(0).float().to(device) / 255.0)
    ev = OmniDiffDrive2D(IMG_SIZE)
    obs = ev.reset(seed=seed)
    gif, colls_cnt, shield_cnt, d_goal = [], 0, 0, 999.0
    with torch.no_grad():
        for _ in range(55):
            gif.append(obs)
            zc = model.encoder(torch.from_numpy(obs).permute(2, 0, 1).unsqueeze(0).float().to(device) / 255.0)
            act = plan_fast_cem(model, zc, zg)
            vx, wz = float(act[0]), float(act[1])
            if use_shield:
                vx, wz, hit = local_safety_shield(ev, vx, wz)
                shield_cnt += int(hit)
            obs, c, d_goal = ev.step(vx, wz)
            colls_cnt += int(c)
            if d_goal < 0.16:
                gif.append(obs)
                break
    return gif, {
        "steps": len(gif),
        "collisions": colls_cnt,
        "shield_hits": shield_cnt,
        "success": int(d_goal < 0.16),
        "final_dist": round(d_goal, 3),
    }


def eval_closedloop_suite(model, use_shield: bool, base_seed: int = 777, num_rollouts: int = 6):
    metrics = []
    first_gif = []
    for i in range(num_rollouts):
        gif, m = eval_closedloop_single(model, use_shield=use_shield, seed=base_seed + i * 17)
        if i == 0:
            first_gif = gif
        metrics.append(m)
    return first_gif, {
        "rollouts": num_rollouts,
        "success_rate": round(float(np.mean([m["success"] for m in metrics])), 3),
        "mean_collisions": round(float(np.mean([m["collisions"] for m in metrics])), 3),
        "total_collisions": int(sum(m["collisions"] for m in metrics)),
        "mean_final_dist": round(float(np.mean([m["final_dist"] for m in metrics])), 3),
        "mean_steps": round(float(np.mean([m["steps"] for m in metrics])), 2),
        "mean_shield_hits": round(float(np.mean([m["shield_hits"] for m in metrics])), 2),
    }


@torch.no_grad()
def bench_encoder_ms(enc):
    enc.eval()
    x = torch.randn(1, 3, IMG_SIZE, IMG_SIZE, device=device)
    for _ in range(5):
        _ = enc(x)
    if device.type == "cuda":
        torch.cuda.synchronize()
    t0 = time.perf_counter()
    for _ in range(50):
        _ = enc(x)
    if device.type == "cuda":
        torch.cuda.synchronize()
    return round((time.perf_counter() - t0) / 50 * 1000.0, 3)


def run_ablation_suite():
    print("[Phase 3] 运行自动消融套件: No_SIGReg vs SIGReg_Full vs SIGReg_Pruned_50% & Pure_CEM vs Shield...")
    ablation = {"variants": {}, "closedloop_comparison": {}, "seeds": CFG["seeds"]}
    primary_models = {}

    for seed in CFG["seeds"]:
        torch.manual_seed(seed)
        np.random.seed(seed)

        # 1) No_SIGReg (关闭 SIGRegLoss + 较低 KD 约束以观测潜空间坍塌风险)
        wm_no_sig = LeWMFastWorldModel(pos_w, sigreg_weight=0.0, kd_weight=0.1).to(device)
        train_epochs(wm_no_sig, EPOCHS_ABLATION, 1.2e-3, f"No_SIGReg-s{seed}")
        val_no_sig = evaluate_world_model(wm_no_sig)
        _, cl_no_sig_raw = eval_closedloop_suite(wm_no_sig, use_shield=False, base_seed=777, num_rollouts=CFG["eval_rollouts"])
        _, cl_no_sig_shd = eval_closedloop_suite(wm_no_sig, use_shield=True, base_seed=777, num_rollouts=CFG["eval_rollouts"])

        # 2) SIGReg_Full
        wm_full = LeWMFastWorldModel(pos_w, sigreg_weight=0.05, kd_weight=1.0).to(device)
        train_epochs(wm_full, EPOCHS_FULL, 1.2e-3, f"SIGReg_Full-s{seed}")
        full_params = sum(p.numel() for p in wm_full.encoder.parameters())
        val_full = evaluate_world_model(wm_full)
        _, cl_full_raw = eval_closedloop_suite(wm_full, use_shield=False, base_seed=777, num_rollouts=CFG["eval_rollouts"])
        _, cl_full_shd = eval_closedloop_suite(wm_full, use_shield=True, base_seed=777, num_rollouts=CFG["eval_rollouts"])
        full_enc_ms = bench_encoder_ms(wm_full.encoder)

        # 3) SIGReg_Pruned_50%
        import copy
        wm_pruned = copy.deepcopy(wm_full).to(device)
        apply_structured_pruning(wm_pruned, ratio=0.5)
        pruned_params = sum(p.numel() for p in wm_pruned.encoder.parameters())
        train_epochs(wm_pruned, EPOCHS_PRUNED, 8e-4, f"SIGReg_Pruned50-s{seed}")
        val_pruned = evaluate_world_model(wm_pruned)
        gif_raw, cl_pruned_raw = eval_closedloop_suite(wm_pruned, use_shield=False, base_seed=777, num_rollouts=CFG["eval_rollouts"])
        gif_shd, cl_pruned_shd = eval_closedloop_suite(wm_pruned, use_shield=True, base_seed=777, num_rollouts=CFG["eval_rollouts"])
        pruned_enc_ms = bench_encoder_ms(wm_pruned.encoder)

        if seed == CFG["seeds"][0]:
            primary_models = {
                "no_sigreg": wm_no_sig,
                "full": wm_full,
                "pruned": wm_pruned,
                "gif_raw": gif_raw,
                "gif_shd": gif_shd,
                "full_enc_params": full_params,
                "pruned_enc_params": pruned_params,
            }
            ablation["variants"]["No_SIGReg"] = {
                "encoder_params": full_params,
                "val_metrics": val_no_sig,
                "Pure_CEM": cl_no_sig_raw,
                "CEM_Plus_LocalSafetyShield": cl_no_sig_shd,
            }
            ablation["variants"]["SIGReg_Full"] = {
                "encoder_params": full_params,
                "encoder_infer_ms": full_enc_ms,
                "val_metrics": val_full,
                "Pure_CEM": cl_full_raw,
                "CEM_Plus_LocalSafetyShield": cl_full_shd,
            }
            ablation["variants"]["SIGReg_Pruned_50%"] = {
                "encoder_params": pruned_params,
                "encoder_infer_ms": pruned_enc_ms,
                "compression_ratio": round(pruned_params / max(full_params, 1), 3),
                "val_metrics": val_pruned,
                "Pure_CEM": cl_pruned_raw,
                "CEM_Plus_LocalSafetyShield": cl_pruned_shd,
            }
            ablation["seed_runs"] = []

        ablation["seed_runs"].append({
            "seed": seed,
            "No_SIGReg_dyn": val_no_sig["dyn"],
            "No_SIGReg_std": val_no_sig["latent_std"],
            "SIGReg_Full_dyn": val_full["dyn"],
            "SIGReg_Full_std": val_full["latent_std"],
            "SIGReg_Pruned_dyn": val_pruned["dyn"],
            "Pure_CEM_collisions": cl_pruned_raw["mean_collisions"],
            "Shield_collisions": cl_pruned_shd["mean_collisions"],
            "Shield_success_rate": cl_pruned_shd["success_rate"],
        })

    ablation["closedloop_comparison"] = {
        "Pure_CEM": ablation["variants"]["SIGReg_Pruned_50%"]["Pure_CEM"],
        "CEM_Plus_LocalSafetyShield": ablation["variants"]["SIGReg_Pruned_50%"]["CEM_Plus_LocalSafetyShield"],
    }

    # 保存对比 GIF 与消融图表
    gif_raw = primary_models["gif_raw"]
    gif_shd = primary_models["gif_shd"]
    combo = [
        np.concatenate([gif_raw[min(i, len(gif_raw) - 1)], gif_shd[min(i, len(gif_shd) - 1)]], axis=1)
        for i in range(max(len(gif_raw), len(gif_shd)))
    ]
    imageio.mimsave(f"{OUT_DIR}/track1_fast_lewm_vs_shield.gif", combo, fps=6)

    names = ["No_SIGReg", "SIGReg_Full", "SIGReg_Pruned_50%"]
    dyn_vals = [ablation["variants"][n]["val_metrics"]["dyn"] for n in names]
    std_vals = [ablation["variants"][n]["val_metrics"]["latent_std"] for n in names]
    cem_colls = [ablation["variants"][n]["Pure_CEM"]["mean_collisions"] for n in names]
    shd_colls = [ablation["variants"][n]["CEM_Plus_LocalSafetyShield"]["mean_collisions"] for n in names]

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    x = np.arange(len(names))
    axes[0].bar(x - 0.18, dyn_vals, width=0.35, label="Val Dynamics MSE")
    axes[0].bar(x + 0.18, std_vals, width=0.35, label="Latent Std (Anti-Collapse)")
    axes[0].set_xticks(x); axes[0].set_xticklabels(names, rotation=12)
    axes[0].set_title("SIGReg Anti-Collapse & Pruning Ablation"); axes[0].legend(); axes[0].grid(True, alpha=0.3)

    axes[1].bar(x - 0.18, cem_colls, width=0.35, label="Pure_CEM Collisions")
    axes[1].bar(x + 0.18, shd_colls, width=0.35, label="CEM + LocalSafetyShield")
    axes[1].set_xticks(x); axes[1].set_xticklabels(names, rotation=12)
    axes[1].set_title("Closed-Loop Safety Ablation"); axes[1].legend(); axes[1].grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/track1_ablation_comparison.png", dpi=150)
    plt.close()

    return ablation, primary_models


def export_openexplorer_bundle(model, out_dir: str, calib_count: int):
    print("[Phase 4] 打包 OpenExplorer (bayes-e) 校准集 + opset=11 静态 ONNX...")
    bundle_dir = os.path.join(out_dir, "openexplorer_bundle")
    calib_img_dir = os.path.join(bundle_dir, "calib_image")
    calib_z0_dir = os.path.join(bundle_dir, "calib_latent_z0")
    calib_act_dir = os.path.join(bundle_dir, "calib_action_prefix")
    for d in (bundle_dir, calib_img_dir, calib_z0_dir, calib_act_dir):
        os.makedirs(d, exist_ok=True)

    # 1) 导出静态 opset=11 ONNX
    model.cpu().eval()
    enc_onnx_bundle = os.path.join(bundle_dir, "track1_encoder_static.onnx")
    dyn_onnx_bundle = os.path.join(bundle_dir, "track1_fast_predictor_static.onnx")
    torch.onnx.export(
        model.encoder, torch.randn(1, 3, IMG_SIZE, IMG_SIZE), enc_onnx_bundle,
        opset_version=11, dynamo=False, input_names=["image"], output_names=["spatial_latent_z"],
    )
    torch.onnx.export(
        model.predictor, (torch.randn(1, LATENT_DIM), torch.randn(1, HORIZON * 2)), dyn_onnx_bundle,
        opset_version=11, dynamo=False, input_names=["latent_z0", "action_prefix_flat"],
        output_names=["pred_latent_seq", "pred_coll_logits"],
    )
    if HAS_ONNXSIM:
        for p in (enc_onnx_bundle, dyn_onnx_bundle):
            m_simp, ok = onnx_simplify(onnx.load(p))
            if ok:
                onnx.save(m_simp, p)

    shutil.copy2(enc_onnx_bundle, os.path.join(out_dir, "track1_encoder_static.onnx"))
    shutil.copy2(dyn_onnx_bundle, os.path.join(out_dir, "track1_fast_predictor_static.onnx"))

    # 2) 抽取真实同分布验证集校准样本 (float32 npy, 与 preprocess_on: False 契约严格一致)
    val_frames = frames[split:]
    val_acts = actions[split:]
    saved = 0
    with torch.no_grad():
        for ep_i in range(len(val_frames)):
            for t_i in range(val_acts.shape[1] - HORIZON + 1):
                if saved >= calib_count:
                    break
                img_np = (val_frames[ep_i, t_i].transpose(2, 0, 1)[None].astype(np.float32)) / 255.0
                z0_np = model.encoder(torch.from_numpy(img_np)).numpy().astype(np.float32)
                act_np = val_acts[ep_i, t_i:t_i + HORIZON].reshape(1, HORIZON * 2).astype(np.float32)
                np.save(os.path.join(calib_img_dir, f"sample_{saved:04d}.npy"), img_np)
                np.save(os.path.join(calib_z0_dir, f"sample_{saved:04d}.npy"), z0_np)
                np.save(os.path.join(calib_act_dir, f"sample_{saved:04d}.npy"), act_np)
                saved += 1
            if saved >= calib_count:
                break

    # 3) 写出 bayes-e 编译 YAML
    enc_yaml = (
        "# RDK X5 (bayes-e) Track 1 Encoder Compile Config\n"
        "model_parameters:\n"
        '  onnx_model: "track1_encoder_static.onnx"\n'
        '  march: "bayes-e"\n'
        '  working_dir: "./out_encoder_bayese"\n'
        '  output_model_file_prefix: "track1_encoder_bayese"\n\n'
        "input_parameters:\n"
        '  input_name: "image"\n'
        '  input_type_rt: "rgb"\n'
        '  input_layout_rt: "NCHW"\n'
        '  input_type_train: "rgb"\n'
        '  input_layout_train: "NCHW"\n'
        f'  input_shape: "1x3x{IMG_SIZE}x{IMG_SIZE}"\n'
        '  norm_type: "no_preprocess"\n\n'
        "calibration_parameters:\n"
        '  cal_data_dir: "./calib_image"\n'
        '  cal_data_type: "float32"\n'
        "  preprocess_on: False\n"
        '  calibration_type: "default"\n\n'
        "compiler_parameters:\n"
        '  compile_mode: "latency"\n'
        '  optimize_level: "O3"\n'
        "  debug: False\n"
    )
    dyn_yaml = (
        "# RDK X5 (bayes-e) Track 1 Fast Prefix Predictor Compile Config\n"
        "model_parameters:\n"
        '  onnx_model: "track1_fast_predictor_static.onnx"\n'
        '  march: "bayes-e"\n'
        '  working_dir: "./out_fast_predictor_bayese"\n'
        '  output_model_file_prefix: "track1_fast_predictor_bayese"\n\n'
        "input_parameters:\n"
        '  input_name: "latent_z0;action_prefix_flat"\n'
        '  input_type_rt: "featuremap;featuremap"\n'
        '  input_layout_rt: "NC;NC"\n'
        '  input_type_train: "featuremap;featuremap"\n'
        '  input_layout_train: "NC;NC"\n'
        f'  input_shape: "1x{LATENT_DIM};1x{HORIZON * 2}"\n'
        '  norm_type: "no_preprocess;no_preprocess"\n\n'
        "calibration_parameters:\n"
        '  cal_data_dir: "./calib_latent_z0;./calib_action_prefix"\n'
        '  cal_data_type: "float32;float32"\n'
        "  preprocess_on: False\n"
        '  calibration_type: "max"\n\n'
        "compiler_parameters:\n"
        '  compile_mode: "latency"\n'
        '  optimize_level: "O3"\n'
        "  debug: False\n"
    )
    with open(os.path.join(bundle_dir, "encoder_bayese.yaml"), "w", encoding="utf-8") as f:
        f.write(enc_yaml)
    with open(os.path.join(bundle_dir, "fast_predictor_bayese.yaml"), "w", encoding="utf-8") as f:
        f.write(dyn_yaml)

    # 4) 写出 bundle_manifest.json 并打包 zip
    manifest = {
        "track": "track1_lewm_sigreg_fast_shield",
        "profile": PROFILE,
        "march": "bayes-e",
        "opset_version": 11,
        "onnx_files": ["track1_encoder_static.onnx", "track1_fast_predictor_static.onnx"],
        "yaml_files": ["encoder_bayese.yaml", "fast_predictor_bayese.yaml"],
        "calib_dirs": {
            "calib_image": {"dir": "calib_image", "num_samples": saved, "shape": [1, 3, IMG_SIZE, IMG_SIZE], "dtype": "float32"},
            "calib_latent_z0": {"dir": "calib_latent_z0", "num_samples": saved, "shape": [1, LATENT_DIM], "dtype": "float32"},
            "calib_action_prefix": {"dir": "calib_action_prefix", "num_samples": saved, "shape": [1, HORIZON * 2], "dtype": "float32"},
        },
        "input_shapes": {
            "image": [1, 3, IMG_SIZE, IMG_SIZE],
            "latent_z0": [1, LATENT_DIM],
            "action_prefix_flat": [1, HORIZON * 2],
        },
        "design_tradeoffs": [
            "FastPrefixPredictor 用单次 MLP 并行直出 H=8 步潜状态，消除 RNN 循环控制流以便 BPU bayes-e 全图编译，代价是失去逐帧隐状态反馈；若未来视野超过 16 步需重评估分块预测。",
            "SIGRegLoss 以 64 维随机投影+特征函数替代 VICReg 手调协方差正则，防止潜表征坍塌；代价是引入少量投影计算（仅训练期开销，推理期零开销）。",
            "calib_*.npy 采用与 ONNX 推理完全一致的 float32 NCHW/NC 分布并设置 preprocess_on: False，避免离线量化与训练预处理失配。",
        ],
    }
    with open(os.path.join(bundle_dir, "bundle_manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)

    zip_path = os.path.join(out_dir, "track1_openexplorer_bundle.zip")
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for root, _, files in os.walk(bundle_dir):
            for fn in sorted(files):
                full_p = os.path.join(root, fn)
                zf.write(full_p, os.path.relpath(full_p, bundle_dir))
    return {"bundle_dir": bundle_dir, "bundle_zip": zip_path, "calib_samples": saved}


ablation_results, primary = run_ablation_suite()
wm = primary["pruned"]
bundle_info = export_openexplorer_bundle(wm, OUT_DIR, CFG["calib_samples"])

summary = {
    "profile": PROFILE,
    "gpu_profiling": prof_results,
    "full_encoder_params": primary["full_enc_params"],
    "pruned_encoder_params": primary["pruned_enc_params"],
    "compression_ratio": round(primary["pruned_enc_params"] / max(primary["full_enc_params"], 1), 3),
    "final_sigreg_loss": ablation_results["variants"]["SIGReg_Pruned_50%"]["val_metrics"]["sigreg"],
    "final_dyn_loss": ablation_results["variants"]["SIGReg_Pruned_50%"]["val_metrics"]["dyn"],
    "pure_fast_lewm_cem": ablation_results["variants"]["SIGReg_Pruned_50%"]["Pure_CEM"],
    "fast_lewm_plus_safety_shield": ablation_results["variants"]["SIGReg_Pruned_50%"]["CEM_Plus_LocalSafetyShield"],
    "ablation_results": ablation_results,
    "openexplorer_bundle": bundle_info,
}
with open(f"{OUT_DIR}/track1_summary.json", "w", encoding="utf-8") as f:
    json.dump(summary, f, indent=2, ensure_ascii=False)
print(json.dumps(summary, indent=2, ensure_ascii=False))

if AUTO_SHUTDOWN:
    time.sleep(3)
    try:
        from google.colab import runtime
        runtime.unassign()
    except ImportError:
        pass
