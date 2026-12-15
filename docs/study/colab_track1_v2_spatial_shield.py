"""
Google Colab Track 1 V2：空间网格 JEPA 世界模型 + CEM 规划 + 确定性 LocalSafetyShield 对照实验
针对 V1 中 "mpc_collisions: 42" 的三大根因全面升级：
  1. 去掉拍扁空间坐标的 GlobalAvgPool，保留 7x7 空间潜网格 (Spatial Latent Grid) 并做压缩投影，让障碍物相对方位清晰可辨；
  2. 动力学预测器引入正样本加权 (pos_weight) 修复碰撞预测稀疏不平衡，并加长前瞻与 CEM 迭代规划 (H=10)；
  3. 显式实现与 omni-edge-infra 同构的确定性几何 LocalSafetyShield（L1 安全护栏），同屏对比「纯世界模型 MPC」vs「世界模型 + SafetyShield」的碰撞率与到达率。

Colab 用法：
  Cell 1: 挂载 Google Drive 并安装依赖 (`!pip install -q timm imageio onnx`)
  Cell 2: 整段粘贴本脚本直接运行（支持 L4 / A100 / H100，跑完自动落盘并释放运行时防空烧）
"""

import json
import math
import os
import time

import imageio
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw
import timm
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, Dataset

# ==================== 实验总控旋钮 ====================
OUT_DIR = "/content/drive/MyDrive/omni_wm_track1_v2"
os.makedirs(OUT_DIR, exist_ok=True)

SEED = 42
IMG_SIZE = 112        # 同时被 DINOv2(14) 与 Conv stride-16(7x7) 整除
GRID_HW = 7           # 保留 7x7 空间网格，不再拍扁成 1x1!
GRID_CH = 8           # 每格压缩到 8 维 -> 总潜状态 7*7*8 = 392 维
LATENT_DIM = GRID_HW * GRID_HW * GRID_CH
NUM_EPISODES = 700    # 700条 * 36步 = 25200帧（含高比例近障绕行样本）
SEQ_LEN = 36
BATCH_SIZE = 128
EPOCHS_STUDENT = 30
EPOCHS_PRUNED = 22
EPOCHS_DECODER = 18
AUTO_SHUTDOWN = True  # 跑完自动释放 Colab GPU，防止睡觉空烧 Compute Units
# ======================================================

torch.manual_seed(SEED)
np.random.seed(SEED)
device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
if device.type == "cuda":
    torch.backends.cuda.matmul.allow_tf32 = True
    torch.backends.cudnn.benchmark = True


# ------------------------------------------------------
# 1. 2D 差速车仿真器（带可观测几何距离接口，模拟 GS130W 双目 min_dist）
# ------------------------------------------------------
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
        """模拟双目/雷达测得的最近障碍物表面净空（归一化米制）。"""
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
    """
    对应 omni-edge-infra L1 LocalSafetyShield：
    基于当前精确几何观测与 1 步运动学前瞻，在发生碰撞前硬裁剪前进速度并引导转向脱离，
    确保任何 L3 世界模型规划异常都不会导致真实碰撞。
    """
    clearance_now = env.min_obstacle_clearance()
    if not math.isfinite(clearance_now) or clearance_now <= 0.02:
        # Fail-Closed：极近距离禁止前进，仅允许原地微转脱离
        return 0.0, float(np.clip(wz if abs(wz) > 0.3 else 1.5, -2.0, 2.0)), True

    next_theta = env.theta + wz * dt
    nx = env.x + vx * math.cos(next_theta) * dt
    ny = env.y + vx * math.sin(next_theta) * dt
    clearance_next = env.min_obstacle_clearance(nx, ny)
    if clearance_next <= 0.03:
        # 优先尝试纯减速 + 扩大转向角找可行脱离方向，全部不可行则硬锁零前进
        best_wz = wz
        best_clear = clearance_next
        for cand_wz in (-2.0, -1.2, 1.2, 2.0):
            nt = env.theta + cand_wz * dt
            cx = env.x + 0.15 * math.cos(nt) * dt
            cy = env.y + 0.15 * math.sin(nt) * dt
            c_next = env.min_obstacle_clearance(cx, cy)
            if c_next > best_clear:
                best_clear = c_next
                best_wz = cand_wz
        safe_vx = 0.15 if best_clear > 0.03 else 0.0
        return safe_vx, float(best_wz), True

    # 安全缩放带：净空 < 0.14 时按比例柔和限速
    if clearance_next < 0.14 and vx > 0.0:
        scale = max(0.2, (clearance_next - 0.03) / 0.11)
        return float(vx * scale), float(wz), True
    return float(vx), float(wz), False


print("[Phase 1] 本地 SSD 生成含近障绕行样本的轨迹数据集...")
t0 = time.time()
env = OmniDiffDrive2D(IMG_SIZE)
frames = np.zeros((NUM_EPISODES, SEQ_LEN + 1, IMG_SIZE, IMG_SIZE, 3), dtype=np.uint8)
actions = np.zeros((NUM_EPISODES, SEQ_LEN, 2), dtype=np.float32)
colls = np.zeros((NUM_EPISODES, SEQ_LEN), dtype=np.float32)

for ep in range(NUM_EPISODES):
    frames[ep, 0] = env.reset()
    vx, wz = np.random.uniform(0.1, 0.9), np.random.uniform(-1.8, 1.8)
    for t in range(SEQ_LEN):
        if t % 3 == 0:
            vx = np.clip(vx + np.random.normal(0, 0.35), -0.3, 1.0)
            wz = np.clip(wz + np.random.normal(0, 1.0), -2.0, 2.0)
        actions[ep, t] = [vx, wz]
        f_next, c, _ = env.step(vx, wz)
        frames[ep, t + 1] = f_next
        colls[ep, t] = c

coll_rate = float(colls.mean())
pos_weight_val = min(12.0, max(1.0, (1.0 - coll_rate) / max(coll_rate, 1e-4)))
print(f"  完成: {frames.shape} | 碰撞样本占比={coll_rate:.3f} | BCE pos_weight={pos_weight_val:.2f} | {time.time()-t0:.1f}s")

# ------------------------------------------------------
# 2. 提取冻结 Teacher (DINOv2-Small) 的前 49 个 Spatial Patch Tokens (7x7x384)!
# ------------------------------------------------------
print("[Phase 1.5] 提取 DINOv2-Small 7x7 空间 Patch Tokens (保留精细空间坐标)...")
teacher = timm.create_model(
    "vit_small_patch14_dinov2.lvd142m", pretrained=True, dynamic_img_size=True, num_classes=0
).to(device).eval()

IMAGENET_MEAN = torch.tensor([0.485, 0.456, 0.406], device=device).view(1, 3, 1, 1)
IMAGENET_STD = torch.tensor([0.229, 0.224, 0.225], device=device).view(1, 3, 1, 1)

# 112x112 / patch14 -> 8x8 patches，通过自适应池化压到 7x7x64 空间语义特征（省存储同时保留完整方位）
flat_frames = frames.reshape(-1, IMG_SIZE, IMG_SIZE, 3)
teacher_spatial = np.zeros((len(flat_frames), 64, GRID_HW, GRID_HW), dtype=np.float16)
with torch.no_grad(), torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=(device.type == "cuda")):
    for i in range(0, len(flat_frames), 256):
        batch = torch.from_numpy(flat_frames[i:i + 256]).to(device, non_blocking=True)
        batch = batch.permute(0, 3, 1, 2).float() / 255.0
        batch = (batch - IMAGENET_MEAN) / IMAGENET_STD
        toks = teacher.forward_features(batch)  # (B, 1 + N_reg + 64, 384)
        patch_toks = toks[:, -64:, :].permute(0, 2, 1).reshape(-1, 384, 8, 8)
        pooled = F.adaptive_avg_pool2d(patch_toks[:, :64, :, :], (GRID_HW, GRID_HW))
        teacher_spatial[i:i + 256] = pooled.float().cpu().numpy().astype(np.float16)
teacher_spatial = teacher_spatial.reshape(NUM_EPISODES, SEQ_LEN + 1, 64, GRID_HW, GRID_HW)
del teacher
if device.type == "cuda":
    torch.cuda.empty_cache()

split = int(NUM_EPISODES * 0.9)


class RolloutDataset(Dataset):
    def __init__(self, f, a, c, tf, horizon=8):
        self.f, self.a, self.c, self.tf, self.h = f, a, c, tf, horizon
        self.n_ep, self.T = a.shape[0], a.shape[1] - horizon + 1

    def __len__(self):
        return self.n_ep * self.T

    def __getitem__(self, idx):
        ep, t = idx // self.T, idx % self.T
        imgs = torch.from_numpy(self.f[ep, t:t + self.h + 1].copy()).permute(0, 3, 1, 2).float() / 255.0
        acts = torch.from_numpy(self.a[ep, t:t + self.h].copy())
        cls_ = torch.from_numpy(self.c[ep, t:t + self.h].copy())
        tfeat = torch.from_numpy(self.tf[ep, t:t + self.h + 1].astype(np.float32).copy())
        return imgs, acts, cls_, tfeat


train_ds = RolloutDataset(frames[:split], actions[:split], colls[:split], teacher_spatial[:split], horizon=8)
train_loader = DataLoader(
    train_ds, batch_size=BATCH_SIZE, shuffle=True,
    num_workers=2, pin_memory=True, persistent_workers=True, drop_last=True
)


# ------------------------------------------------------
# 3. V2 空间网格编码器 + 动力学预测器（100% RDK X5 BPU 友好）
# ------------------------------------------------------
class SpatialBPUConvEncoder(nn.Module):
    """保留 7x7 空间网格（通过 1x1 卷积压通道而非全局池化拍扁），BPU 100% 原生支持。"""
    def __init__(self, channels=(32, 64, 128, 256), grid_ch=GRID_CH):
        super().__init__()
        self.channels = list(channels)
        self.grid_ch = grid_ch
        layers = []
        in_c = 3
        for out_c in channels:
            layers.append(nn.Sequential(
                nn.Conv2d(in_c, out_c, 3, stride=2, padding=1, bias=False),
                nn.BatchNorm2d(out_c),
                nn.ReLU(inplace=True),
            ))
            in_c = out_c
        self.stages = nn.ModuleList(layers)
        self.proj = nn.Conv2d(channels[-1], grid_ch, kernel_size=1, bias=True)

    def forward(self, x):
        for s in self.stages:
            x = s(x)
        # (B, grid_ch, 7, 7) -> (B, 392)
        return self.proj(x).flatten(1)


class SpatialDynamicsMLP(nn.Module):
    def __init__(self, latent_dim=LATENT_DIM, action_dim=2, hidden_dim=384):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(latent_dim + action_dim, hidden_dim),
            nn.ReLU(inplace=True),
            nn.Linear(hidden_dim, hidden_dim),
            nn.ReLU(inplace=True),
            nn.Linear(hidden_dim, latent_dim),
        )
        self.coll_head = nn.Sequential(
            nn.Linear(latent_dim, 64),
            nn.ReLU(inplace=True),
            nn.Linear(64, 1),
        )

    def forward(self, z, a):
        z_next = z + self.net(torch.cat([z, a], dim=-1))
        coll_logit = self.coll_head(z_next).squeeze(-1)
        return z_next, coll_logit


class SpatialJEPAWorldModel(nn.Module):
    def __init__(self, channels=(32, 64, 128, 256), grid_ch=GRID_CH, hidden_dim=384, pos_weight=5.0):
        super().__init__()
        self.encoder = SpatialBPUConvEncoder(channels, grid_ch)
        self.dynamics = SpatialDynamicsMLP(GRID_HW * GRID_HW * grid_ch, 2, hidden_dim)
        self.teacher_proj = nn.Conv2d(64, grid_ch, kernel_size=1)
        self.register_buffer("pos_weight", torch.tensor([pos_weight], dtype=torch.float32))

    def forward_loss(self, imgs, acts, cls_, tfeat):
        B, Hp1 = imgs.shape[:2]
        H = Hp1 - 1
        z_all = self.encoder(imgs.reshape(B * Hp1, 3, IMG_SIZE, IMG_SIZE)).reshape(B, Hp1, -1)

        t_proj = self.teacher_proj(tfeat.reshape(B * Hp1, 64, GRID_HW, GRID_HW)).reshape(B, Hp1, -1)
        loss_kd = F.mse_loss(z_all, t_proj)

        z_pred = z_all[:, 0]
        loss_dyn, loss_coll = 0.0, 0.0
        for t in range(H):
            z_pred, coll_logit = self.dynamics(z_pred, acts[:, t])
            loss_dyn = loss_dyn + F.mse_loss(z_pred, z_all[:, t + 1].detach())
            loss_coll = loss_coll + F.binary_cross_entropy_with_logits(
                coll_logit, cls_[:, t], pos_weight=self.pos_weight
            )
        loss_dyn /= H
        loss_coll /= H

        std = torch.sqrt(z_all.reshape(-1, z_all.shape[-1]).var(dim=0) + 1e-4)
        loss_var = F.relu(1.0 - std).mean()

        total = loss_kd + 2.5 * loss_dyn + 0.6 * loss_coll + 1.0 * loss_var
        return total, {
            "total": total.item(), "kd": loss_kd.item(),
            "dyn": loss_dyn.item(), "coll": loss_coll.item(),
            "latent_std": std.mean().item(),
        }


def structured_l1_prune_spatial_encoder(src_enc: SpatialBPUConvEncoder, ratio=0.5) -> SpatialBPUConvEncoder:
    new_ch = [max(8, int(c * (1.0 - ratio))) for c in src_enc.channels]
    dst = SpatialBPUConvEncoder(channels=new_ch, grid_ch=src_enc.grid_ch).to(device)
    prev_idx = torch.arange(3, device=device)
    with torch.no_grad():
        for i, (s_blk, d_blk) in enumerate(zip(src_enc.stages, dst.stages)):
            s_conv, s_bn = s_blk[0], s_blk[1]
            d_conv, d_bn = d_blk[0], d_blk[1]
            importance = s_conv.weight.abs().sum(dim=(1, 2, 3))
            keep_idx = torch.topk(importance, new_ch[i]).indices.sort().values
            d_conv.weight.copy_(s_conv.weight[keep_idx][:, prev_idx])
            d_bn.weight.copy_(s_bn.weight[keep_idx])
            d_bn.bias.copy_(s_bn.bias[keep_idx])
            d_bn.running_mean.copy_(s_bn.running_mean[keep_idx])
            d_bn.running_var.copy_(s_bn.running_var[keep_idx])
            prev_idx = keep_idx
        dst.proj.weight.copy_(src_enc.proj.weight[:, prev_idx])
        dst.proj.bias.copy_(src_enc.proj.bias)
    return dst


class SpatialDiagnosticDecoder(nn.Module):
    def __init__(self, grid_ch=GRID_CH):
        super().__init__()
        self.grid_ch = grid_ch
        self.deconv = nn.Sequential(
            nn.ConvTranspose2d(grid_ch, 64, 4, stride=2, padding=1), nn.ReLU(True),
            nn.ConvTranspose2d(64, 32, 4, stride=2, padding=1), nn.ReLU(True),
            nn.ConvTranspose2d(32, 16, 4, stride=2, padding=1), nn.ReLU(True),
            nn.ConvTranspose2d(16, 3, 4, stride=2, padding=1), nn.Sigmoid(),
        )

    def forward(self, z):
        return self.deconv(z.view(-1, self.grid_ch, GRID_HW, GRID_HW))


# ------------------------------------------------------
# 4. 训练 + 50% 结构化剪枝
# ------------------------------------------------------
def train_wm(model, epochs, lr=1e-3, tag="Full"):
    opt = torch.optim.AdamW(model.parameters(), lr=lr, fused=(device.type == "cuda"))
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)
    hist = []
    for ep in range(1, epochs + 1):
        model.train()
        agg = {"total": 0.0, "kd": 0.0, "dyn": 0.0, "coll": 0.0, "latent_std": 0.0}
        for imgs, acts, cls_, tfeat in train_loader:
            imgs = imgs.to(device, non_blocking=True)
            acts = acts.to(device, non_blocking=True)
            cls_ = cls_.to(device, non_blocking=True)
            tfeat = tfeat.to(device, non_blocking=True)
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=(device.type == "cuda")):
                loss, m = model.forward_loss(imgs, acts, cls_, tfeat)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
            for k in agg:
                agg[k] += m[k]
        sched.step()
        for k in agg:
            agg[k] /= len(train_loader)
        hist.append(agg)
        if ep == 1 or ep % 5 == 0 or ep == epochs:
            print(f"  [{tag}] Ep {ep:02d}/{epochs} | dyn={agg['dyn']:.4f} coll={agg['coll']:.4f} std={agg['latent_std']:.3f}")
    return hist


print("[Phase 2] 训练 V2 空间网格 JEPA 世界模型 (Full -> 50% Pruned)...")
full_wm = SpatialJEPAWorldModel(pos_weight=pos_weight_val).to(device)
hist_full = train_wm(full_wm, EPOCHS_STUDENT, lr=1.2e-3, tag="V2-Full")

pruned_wm = SpatialJEPAWorldModel(channels=(16, 32, 64, 128), hidden_dim=256, pos_weight=pos_weight_val).to(device)
pruned_wm.encoder = structured_l1_prune_spatial_encoder(full_wm.encoder, ratio=0.5)
pruned_wm.teacher_proj.load_state_dict(full_wm.teacher_proj.state_dict())
hist_pruned = train_wm(pruned_wm, EPOCHS_PRUNED, lr=8e-4, tag="V2-Pruned50%")

print("[Phase 3] 训练 z.detach() 诊断 Decoder...")
decoder = SpatialDiagnosticDecoder().to(device)
dec_opt = torch.optim.AdamW(decoder.parameters(), lr=2e-3, fused=(device.type == "cuda"))
pruned_wm.eval()
for _ in range(EPOCHS_DECODER):
    for imgs, _, _, _ in train_loader:
        x = imgs[:, 0].to(device, non_blocking=True)
        with torch.no_grad():
            z = pruned_wm.encoder(x)
        dec_opt.zero_grad(set_to_none=True)
        with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=(device.type == "cuda")):
            loss = F.l1_loss(decoder(z.detach()), x)
        loss.backward()
        dec_opt.step()

# ------------------------------------------------------
# 5. CEM 迭代规划器 + 对照评测（纯世界模型 MPC vs 世界模型 + LocalSafetyShield）
# ------------------------------------------------------
def plan_cem(model, z_cur, z_goal, horizon=10, pop=128, elite=16, iters=3):
    mu = torch.zeros(horizon, 2, device=device)
    mu[:, 0] = 0.5
    std = torch.tensor([0.45, 1.3], device=device).unsqueeze(0).expand(horizon, 2).clone()

    for _ in range(iters):
        eps = torch.randn(pop, horizon, 2, device=device)
        cand = mu.unsqueeze(0) + eps * std.unsqueeze(0)
        cand[:, :, 0].clamp_(-0.15, 1.0)
        cand[:, :, 1].clamp_(-2.0, 2.0)

        z_sim = z_cur.expand(pop, -1)
        risk = torch.zeros(pop, device=device)
        step_dist = torch.zeros(pop, device=device)
        for h in range(horizon):
            z_sim, c_logit = model.dynamics(z_sim, cand[:, h])
            risk += torch.sigmoid(c_logit)
            step_dist += F.mse_loss(z_sim, z_goal.expand(pop, -1), reduction="none").mean(dim=-1)
        final_dist = F.mse_loss(z_sim, z_goal.expand(pop, -1), reduction="none").mean(dim=-1)
        cost = 2.0 * final_dist + 0.3 * (step_dist / horizon) + 4.0 * risk

        elite_idx = torch.topk(-cost, elite).indices
        elites = cand[elite_idx]
        mu = elites.mean(dim=0)
        std = elites.std(dim=0).clamp(min=0.08)
    return mu[0].detach().cpu().numpy()


def run_closedloop_eval(use_shield: bool, seed: int = 777):
    goal_env = OmniDiffDrive2D(IMG_SIZE)
    goal_env.x, goal_env.y, goal_env.theta = goal_env.goal[0], goal_env.goal[1], 0.0
    with torch.no_grad():
        z_goal = pruned_wm.encoder(
            torch.from_numpy(goal_env.render()).permute(2, 0, 1).unsqueeze(0).float().to(device) / 255.0
        )
    ev = OmniDiffDrive2D(IMG_SIZE)
    obs = ev.reset(seed=seed)
    gif, colls_cnt, shield_cnt = [], 0, 0
    d_goal = 999.0
    with torch.no_grad():
        for _ in range(55):
            gif.append(obs)
            z_cur = pruned_wm.encoder(
                torch.from_numpy(obs).permute(2, 0, 1).unsqueeze(0).float().to(device) / 255.0
            )
            act = plan_cem(pruned_wm, z_cur, z_goal)
            vx, wz = float(act[0]), float(act[1])
            if use_shield:
                vx, wz, clamped = local_safety_shield(ev, vx, wz)
                shield_cnt += int(clamped)
            obs, c, d_goal = ev.step(vx, wz)
            colls_cnt += int(c)
            if d_goal < 0.16:
                gif.append(obs)
                break
    return gif, colls_cnt, shield_cnt, round(d_goal, 3)


print("[Phase 4] 闭环对照测试：Pure WM CEM vs WM + LocalSafetyShield...")
gif_raw, coll_raw, _, dist_raw = run_closedloop_eval(use_shield=False, seed=777)
gif_shd, coll_shd, shield_hits, dist_shd = run_closedloop_eval(use_shield=True, seed=777)

# 拼接双通道对照 GIF（左：纯世界模型 CEM；右：世界模型 + 确定性安全护栏）
max_len = max(len(gif_raw), len(gif_shd))
combo_gif = []
for i in range(max_len):
    f1 = gif_raw[min(i, len(gif_raw) - 1)]
    f2 = gif_shd[min(i, len(gif_shd) - 1)]
    combo_gif.append(np.concatenate([f1, f2], axis=1))
imageio.mimsave(f"{OUT_DIR}/v2_mpc_vs_shield_compare.gif", combo_gif, fps=6)

# 导出静态 ONNX（dynamo=False 最兼容地瓜 OpenExplorer）
pruned_wm.cpu().eval()
torch.onnx.export(
    pruned_wm.encoder, torch.randn(1, 3, IMG_SIZE, IMG_SIZE),
    f"{OUT_DIR}/v2_spatial_pruned_encoder_static.onnx",
    opset_version=13, dynamo=False,
    input_names=["image"], output_names=["spatial_latent_z"],
)
torch.onnx.export(
    pruned_wm.dynamics, (torch.randn(1, LATENT_DIM), torch.randn(1, 2)),
    f"{OUT_DIR}/v2_spatial_pruned_dynamics_static.onnx",
    opset_version=13, dynamo=False,
    input_names=["spatial_latent_z", "action_vx_wz"],
    output_names=["next_spatial_latent_z", "collision_logit"],
)

summary = {
    "v2_params_full_encoder": sum(p.numel() for p in full_wm.encoder.parameters()),
    "v2_params_pruned_encoder": sum(p.numel() for p in pruned_wm.encoder.parameters()),
    "v2_final_pruned_dyn_loss": round(hist_pruned[-1]["dyn"], 4),
    "pure_wm_cem": {"steps": len(gif_raw), "collisions": coll_raw, "final_dist": dist_raw},
    "wm_plus_local_safety_shield": {
        "steps": len(gif_shd), "collisions": coll_shd,
        "shield_interventions": shield_hits, "final_dist": dist_shd,
    },
}
with open(f"{OUT_DIR}/v2_summary.json", "w") as f:
    json.dump(summary, f, indent=2)

print("\n========== V2 对照实验完成 ==========")
print(json.dumps(summary, indent=2))

if AUTO_SHUTDOWN:
    time.sleep(3)
    try:
        from google.colab import runtime
        runtime.unassign()
    except ImportError:
        pass
