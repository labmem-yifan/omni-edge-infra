"""
Track 5 (Tier-1 差距补齐专场): 第一视角 3D RGB-D 光线投射环境 + FLARE + Knowledge-Insulation + 异步 RTC + 2D CBF + OOD 评测
=================================================================================================================
核心升级：
  1. 双档超参切换 (OMNI_PROFILE = L4_FAST | A100_FULL)：显式校验环境开关，支持 TF32/BF16 与 torch.compile 对比；
  2. 第一视角 3D 走廊光线投射渲染器（64x64 4通道 RGB-D）：输出真实透视遮挡、地面/墙壁深度图 + 模拟 RDK GS130W 双目空洞与噪声；
  3. 自动消融实验 (Part A 训练表征): 对比 Policy_No_FLARE_No_KI vs Policy_FLARE_Plus_KI（验证 Knowledge Insulation 抗视觉表征退化）；
  4. 自动消融实验 (Part B 真 2 步异步延迟 + OOD 偏移闭环): 真实动作缓冲延迟 2 拍生效（t_launch -> t+2 才到达），
     硬碰硬对比 sync_raw vs rtc_scalar vs rtc_cbf；
  5. 导出 Perfetto Trace + 消融对比图 + 三联对比 GIF + 静态 opset=11 ONNX + 一键打包 OpenExplorer (bayes-e) 校准集。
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
        "num_episodes": 450,
        "seq_len": 32,
        "batch_size": 64,
        "epochs": 24,
        "infer_delay_steps": 2,
        "replan_period": 4,
        "blend_steps": 2,
        "seeds": [42],
        "ood_shifts": [(0.12, -0.10), (-0.12, 0.10), (0.08, 0.12), (-0.08, -0.12), (0.14, 0.0)],
        "calib_samples": 64,
        "use_bf16": True,
        "use_tf32": True,
        "run_compile_bench": True,
    },
    "A100_FULL": {
        "num_episodes": 1200,
        "seq_len": 36,
        "batch_size": 128,
        "epochs": 40,
        "infer_delay_steps": 2,
        "replan_period": 4,
        "blend_steps": 2,
        "seeds": [42, 1024, 2026],
        "ood_shifts": [
            (0.12, -0.10), (-0.12, 0.10), (0.08, 0.12), (-0.08, -0.12), (0.14, 0.0),
            (-0.14, 0.0), (0.0, 0.14), (0.0, -0.14), (0.15, 0.10), (-0.15, -0.10),
        ],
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

OUT_DIR = "/content/drive/MyDrive/omni_model_lab/track5_ego_rgbd_rtc_cbf"
os.makedirs(OUT_DIR, exist_ok=True)

SEED = CFG["seeds"][0]
IMG_SIZE = 64
CHUNK_SIZE = 8
NUM_EPISODES = CFG["num_episodes"]
SEQ_LEN = CFG["seq_len"]
BATCH_SIZE = CFG["batch_size"]
EPOCHS = CFG["epochs"]
INFER_DELAY_STEPS = CFG["infer_delay_steps"]
REPLAN_PERIOD = CFG["replan_period"]
BLEND_STEPS = CFG["blend_steps"]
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
print(f"[Config] Track 5 | Profile={PROFILE} | Device={device} | BF16={AMP_ENABLED} | Delay={INFER_DELAY_STEPS} steps | Seeds={CFG['seeds']}")


class EgoRaycasterEnv:
    """第一视角 3D 光线投射环境：渲染透视 RGB + 含双目噪声的米制深度图 (64x64x4)。"""
    def __init__(self, img_size=64, fov_deg=76.0):
        self.s = img_size
        self.fov = math.radians(fov_deg)
        self.arena_half = 2.0
        self.robot_r = 0.14
        self.base_obstacles = [(-0.55, 0.35, 0.22), (0.50, -0.25, 0.24), (0.0, 0.75, 0.20)]
        self.obstacles = list(self.base_obstacles)
        self.goal = (1.35, 1.35)
        self.reset()

    def reset(self, seed=None, ood_shift=(0.0, 0.0)):
        rng = np.random.default_rng(seed) if seed is not None else np.random
        self.obstacles = [(ox + ood_shift[0], oy + ood_shift[1], r) for ox, oy, r in self.base_obstacles]
        while True:
            self.x = float(rng.uniform(-1.45, 0.2))
            self.y = float(rng.uniform(-1.45, 0.2))
            if self.min_clearance(self.x, self.y) > 0.25:
                break
        self.theta = float(math.atan2(self.goal[1] - self.y, self.goal[0] - self.x) + rng.uniform(-0.7, 0.7))
        return self.render_rgbd(rng)

    def min_clearance(self, x=None, y=None):
        cx = self.x if x is None else x
        cy = self.y if y is None else y
        w = min(self.arena_half - abs(cx), self.arena_half - abs(cy)) - self.robot_r
        od = [math.hypot(cx - ox, cy - oy) - (r + self.robot_r) for ox, oy, r in self.obstacles]
        return float(min([w] + od))

    def step(self, vx, wz, dt=0.15, noise_std=0.03):
        self.theta = (self.theta + wz * dt + math.pi) % (2.0 * math.pi) - math.pi
        nx = self.x + vx * math.cos(self.theta) * dt
        ny = self.y + vx * math.sin(self.theta) * dt
        coll = self.min_clearance(nx, ny) <= 0.0
        if not coll:
            self.x, self.y = nx, ny
        dist = math.hypot(self.x - self.goal[0], self.y - self.goal[1])
        return self.render_rgbd(noise_std=noise_std), float(coll), dist

    def _raycast_column(self, angle: float):
        ca, sa = math.cos(angle), math.sin(angle)
        best_t = 6.0
        hit_type = 0
        for lim in (-self.arena_half, self.arena_half):
            if abs(ca) > 1e-6:
                t = (lim - self.x) / ca
                if 0.05 < t < best_t and abs(self.y + t * sa) <= self.arena_half:
                    best_t, hit_type = t, 0
            if abs(sa) > 1e-6:
                t = (lim - self.y) / sa
                if 0.05 < t < best_t and abs(self.x + t * ca) <= self.arena_half:
                    best_t, hit_type = t, 0
        targets = [(ox, oy, r, 1) for ox, oy, r in self.obstacles] + [(self.goal[0], self.goal[1], 0.16, 2)]
        for cx, cy, r, kind in targets:
            dx, dy = self.x - cx, self.y - cy
            b = dx * ca + dy * sa
            c = dx * dx + dy * dy - r * r
            disc = b * b - c
            if disc >= 0:
                t = -b - math.sqrt(disc)
                if 0.05 < t < best_t:
                    best_t, hit_type = t, kind
        return best_t, hit_type

    def render_rgbd(self, rng=None, noise_std=0.03, dropout_prob=0.04):
        s = self.s
        rgb = np.zeros((s, s, 3), dtype=np.float32)
        depth = np.ones((s, s), dtype=np.float32)
        rgb[: s // 2] = np.array([0.82, 0.87, 0.94], dtype=np.float32)
        rgb[s // 2 :] = np.array([0.55, 0.58, 0.62], dtype=np.float32)
        for col in range(s):
            rel_ang = (col / (s - 1) - 0.5) * self.fov
            dist, kind = self._raycast_column(self.theta + rel_ang)
            perp_dist = max(0.12, dist * math.cos(rel_ang))
            h_px = int(min(s, max(2, s * 0.65 / perp_dist)))
            y0, y1 = max(0, s // 2 - h_px // 2), min(s, s // 2 + h_px // 2)
            shade = max(0.25, min(1.0, 1.3 - 0.2 * perp_dist))
            if kind == 0:
                color = np.array([0.72, 0.74, 0.78]) * shade
            elif kind == 1:
                color = np.array([0.12, 0.28, 0.68]) * shade
            else:
                color = np.array([0.14, 0.78, 0.36]) * shade
            rgb[y0:y1, col] = color
            depth[y0:y1, col] = np.clip(perp_dist / 4.5, 0.0, 1.0)

        if noise_std > 0:
            r_gen = rng if rng is not None else np.random
            depth = np.clip(depth + r_gen.normal(0.0, noise_std, size=depth.shape).astype(np.float32), 0.0, 1.0)
            drop_mask = r_gen.random(depth.shape) < dropout_prob
            depth[drop_mask] = 0.0
        rgbd = np.concatenate([rgb, depth[:, :, None]], axis=2)
        return rgbd.astype(np.float32)

    def render_topdown(self):
        s = self.s
        img = Image.new("RGB", (s, s), (235, 238, 242))
        d = ImageDraw.Draw(img)
        def _px(x, y):
            return int((x / self.arena_half + 1) * 0.5 * s), int((1 - (y / self.arena_half + 1) * 0.5) * s)
        gx, gy = _px(*self.goal)
        d.ellipse([gx - 3, gy - 3, gx + 3, gy + 3], fill=(34, 197, 94))
        for ox, oy, r in self.obstacles:
            px, py = _px(ox, oy)
            rp = max(2, int(r / self.arena_half * 0.5 * s))
            d.ellipse([px - rp, py - rp, px + rp, py + rp], fill=(30, 58, 138))
        rx, ry = _px(self.x, self.y)
        d.ellipse([rx - 3, ry - 3, rx + 3, ry + 3], fill=(220, 38, 38))
        hx = rx + int(math.cos(self.theta) * 6)
        hy = ry - int(math.sin(self.theta) * 6)
        d.line([(rx, ry), (hx, hy)], fill=(250, 204, 21), width=2)
        return np.asarray(img, dtype=np.uint8)


def cbf_2d_filter(env: EgoRaycasterEnv, nom_vx: float, nom_wz: float):
    """2D 差分车 ZCBF 投影滤波器（对齐 AEGIS / FreeBar，带前瞻偏移 L=0.20m 激活转向控制权）。"""
    L, alpha, r_safe_base = 0.20, 2.5, env.robot_r + 0.06
    ct, st = math.cos(env.theta), math.sin(env.theta)
    px, py = env.x + L * ct, env.y + L * st
    planes = []
    for ox, oy, rad in env.obstacles:
        dx, dy = px - ox, py - oy
        rs = r_safe_base + rad
        h = dx * dx + dy * dy - rs * rs
        a = 2.0 * (dx * ct + dy * st)
        b = 2.0 * L * (-dx * st + dy * ct)
        planes.append((a, b, -alpha * h))

    v_grid = np.linspace(-0.2, 0.85, 13)
    w_grid = np.linspace(-1.8, 1.8, 19)
    best_pt, best_cost = (0.0, 0.0), float("inf")
    for v in v_grid:
        for w in w_grid:
            ok = True
            for a, b, rhs in planes:
                if a * v + b * w < rhs:
                    ok = False
                    break
            if ok:
                c = (v - nom_vx) ** 2 + 0.45 * (w - nom_wz) ** 2
                if c < best_cost:
                    best_cost, best_pt = c, (float(v), float(w))
    return best_pt[0], best_pt[1], (abs(best_pt[0] - nom_vx) > 1e-4 or abs(best_pt[1] - nom_wz) > 1e-4)


def scalar_shield_1d(env: EgoRaycasterEnv, nom_vx: float, nom_wz: float):
    clr = env.min_clearance()
    if clr < 0.22 and nom_vx > 0:
        return 0.0, nom_wz, True
    if clr < 0.50 and nom_vx > 0:
        return nom_vx * (clr - 0.22) / 0.28, nom_wz, True
    return nom_vx, nom_wz, False


print("[Phase 1] 采集第一视角 4 通道 RGB-D 专家避障轨迹...")
env = EgoRaycasterEnv(IMG_SIZE)
rgbd_now, rgbd_fut, act_chunks = [], [], []
for ep in range(NUM_EPISODES):
    ep_obs, ep_act = [], []
    obs = env.reset(seed=SEED + ep)
    for _ in range(SEQ_LEN):
        ep_obs.append(obs)
        gt_ang = math.atan2(env.goal[1] - env.y, env.goal[0] - env.x)
        err = (gt_ang - env.theta + math.pi) % (2.0 * math.pi) - math.pi
        nvx = 0.72 if abs(err) < 0.7 else 0.25
        nwz = float(np.clip(2.0 * err, -1.8, 1.8))
        vx, wz, _ = cbf_2d_filter(env, nvx, nwz)
        ep_act.append([vx, wz])
        obs, _, _ = env.step(vx, wz)
    for t in range(SEQ_LEN - CHUNK_SIZE):
        rgbd_now.append(ep_obs[t])
        rgbd_fut.append(ep_obs[t + CHUNK_SIZE])
        act_chunks.append(ep_act[t : t + CHUNK_SIZE])

n_total = len(rgbd_now)
n_train = int(n_total * 0.9)
rgbd_now_arr = np.stack(rgbd_now)
rgbd_fut_arr = np.stack(rgbd_fut)
act_chunks_arr = np.array(act_chunks, dtype=np.float32)

loader = DataLoader(
    TensorDataset(
        torch.from_numpy(rgbd_now_arr[:n_train]).permute(0, 3, 1, 2),
        torch.from_numpy(rgbd_fut_arr[:n_train]).permute(0, 3, 1, 2),
        torch.from_numpy(act_chunks_arr[:n_train]),
    ),
    batch_size=BATCH_SIZE, shuffle=True, pin_memory=(device.type == "cuda"), drop_last=True,
)
val_loader = DataLoader(
    TensorDataset(
        torch.from_numpy(rgbd_now_arr[n_train:]).permute(0, 3, 1, 2),
        torch.from_numpy(rgbd_fut_arr[n_train:]).permute(0, 3, 1, 2),
        torch.from_numpy(act_chunks_arr[n_train:]),
    ),
    batch_size=BATCH_SIZE, shuffle=False,
)


class EgoRGBDPolicy(nn.Module):
    """4 通道 RGB-D Edge Action-Chunk 策略 + FLARE 未来对齐 + Knowledge Insulation 隔离。"""
    def __init__(self, chunk_size=CHUNK_SIZE, vis_channels=(24, 48, 96), hidden_dim=192):
        super().__init__()
        self.chunk_size = chunk_size
        self.vis_channels = list(vis_channels)
        self.hidden_dim = hidden_dim
        self.vis = nn.Sequential(
            nn.Conv2d(4, vis_channels[0], 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(vis_channels[0]), nn.ReLU(inplace=True),
            nn.Conv2d(vis_channels[0], vis_channels[1], 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(vis_channels[1]), nn.ReLU(inplace=True),
            nn.Conv2d(vis_channels[1], vis_channels[2], 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(vis_channels[2]), nn.ReLU(inplace=True),
            nn.AdaptiveAvgPool2d(2), nn.Flatten(),
        )
        feat_dim = vis_channels[2] * 4
        self.expert = nn.Sequential(
            nn.Linear(feat_dim, hidden_dim), nn.ReLU(inplace=True),
            nn.Linear(hidden_dim, hidden_dim), nn.ReLU(inplace=True),
        )
        self.action_head = nn.Linear(hidden_dim, chunk_size * 2)
        self.flare_head = nn.Linear(hidden_dim, feat_dim)

    def forward(self, rgbd):
        v = self.vis(rgbd)
        return self.action_head(self.expert(v)).view(-1, self.chunk_size, 2)


def deployable_param_count(net: EgoRGBDPolicy) -> int:
    return (
        sum(p.numel() for p in net.vis.parameters())
        + sum(p.numel() for p in net.expert.parameters())
        + sum(p.numel() for p in net.action_head.parameters())
    )


def prune_ego_policy_35pct(net: EgoRGBDPolicy) -> EgoRGBDPolicy:
    net.eval()
    if HAS_TP:
        old_vis_bn_var = net.vis[7].running_var.detach().clone()
        old_exp2_bias = net.expert[2].bias.detach().clone()
        old_flare = net.flare_head
        pruner = tp.pruner.MagnitudePruner(
            net, torch.randn(1, 4, IMG_SIZE, IMG_SIZE, device=device),
            importance=tp.importance.MagnitudeImportance(p=2),
            pruning_ratio=0.35, ignored_layers=[net.action_head, net.flare_head],
        )
        pruner.step()
        # 同步重建/切片 flare_head，确保与剪枝后的 expert 末层及 vis 展平特征维严格一致
        new_hid = net.expert[2].out_features
        new_feat_dim = net.vis[6].out_channels * 4
        new_flare = nn.Linear(new_hid, new_feat_dim, bias=(old_flare.bias is not None)).to(device)
        with torch.no_grad():
            new_vis_var = net.vis[7].running_var.detach()
            new_exp2_bias = net.expert[2].bias.detach()
            vis_idx = torch.tensor(
                [int(torch.argmin(torch.abs(old_vis_bn_var - v)).item()) for v in new_vis_var],
                device=device, dtype=torch.long,
            )
            flat_idx = (vis_idx[:, None] * 4 + torch.arange(4, device=device)[None, :]).reshape(-1)
            hid_idx = torch.tensor(
                [int(torch.argmin(torch.abs(old_exp2_bias - b)).item()) for b in new_exp2_bias],
                device=device, dtype=torch.long,
            )
            new_flare.weight.copy_(old_flare.weight[flat_idx][:, hid_idx])
            if old_flare.bias is not None:
                new_flare.bias.copy_(old_flare.bias[flat_idx])
        net.flare_head = new_flare
        assert net.flare_head.in_features == net.action_head.in_features
        assert net.flare_head.out_features == net.expert[0].in_features
        return net

    new_vis_ch = [max(8, int(round(c * 0.65))) for c in net.vis_channels]
    new_hid = max(32, int(round(net.hidden_dim * 0.65)))
    dst = EgoRGBDPolicy(chunk_size=net.chunk_size, vis_channels=new_vis_ch, hidden_dim=new_hid).to(device)
    s_convs = [m for m in net.vis if isinstance(m, nn.Conv2d)]
    s_bns = [m for m in net.vis if isinstance(m, nn.BatchNorm2d)]
    d_convs = [m for m in dst.vis if isinstance(m, nn.Conv2d)]
    d_bns = [m for m in dst.vis if isinstance(m, nn.BatchNorm2d)]
    prev_idx = torch.arange(4, device=device)
    with torch.no_grad():
        for sc, sb, dc, db, nc in zip(s_convs, s_bns, d_convs, d_bns, new_vis_ch):
            keep = torch.topk(sc.weight.abs().sum(dim=(1, 2, 3)), nc).indices.sort().values
            dc.weight.copy_(sc.weight[keep][:, prev_idx])
            db.weight.copy_(sb.weight[keep])
            db.bias.copy_(sb.bias[keep])
            db.running_mean.copy_(sb.running_mean[keep])
            db.running_var.copy_(sb.running_var[keep])
            prev_idx = keep
        flat_idx = (prev_idx[:, None] * 4 + torch.arange(4, device=device)[None, :]).reshape(-1)
        s_e1, s_e2 = net.expert[0], net.expert[2]
        d_e1, d_e2 = dst.expert[0], dst.expert[2]
        kh1 = torch.topk(s_e1.weight.abs().sum(dim=1), new_hid).indices.sort().values
        d_e1.weight.copy_(s_e1.weight[kh1][:, flat_idx])
        d_e1.bias.copy_(s_e1.bias[kh1])
        kh2 = torch.topk(s_e2.weight.abs().sum(dim=1), new_hid).indices.sort().values
        d_e2.weight.copy_(s_e2.weight[kh2][:, kh1])
        d_e2.bias.copy_(s_e2.bias[kh2])
        dst.action_head.weight.copy_(net.action_head.weight[:, kh2])
        dst.action_head.bias.copy_(net.action_head.bias)
        dst.flare_head.weight.copy_(net.flare_head.weight[flat_idx][:, kh2])
        dst.flare_head.bias.copy_(net.flare_head.bias[flat_idx])
    return dst


def run_gpu_profiling():
    print("[Phase 2] 运行 PyTorch Profiler (FP32 vs BF16 vs BF16+torch.compile + Perfetto)...")
    r0, r1, ch = [t.to(device) for t in next(iter(loader))]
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
        bm = EgoRGBDPolicy().to(device)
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
                loss = F.l1_loss(bm(r0), ch)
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
                        loss = F.l1_loss(bm(r0), ch)
                    loss.backward()
                    opt.step()
                    prof.step()
            prof.export_chrome_trace(f"{OUT_DIR}/perfetto_trace.json")
        if device.type == "cuda":
            torch.cuda.synchronize()
        t0 = time.perf_counter()
        for _ in range(20):
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=(device.type == "cuda" and bf16)):
                loss = F.l1_loss(bm(r0), ch)
            loss.backward()
            opt.step()
        if device.type == "cuda":
            torch.cuda.synchronize()
        prof_res[name] = {
            "ms_per_step": round((time.perf_counter() - t0) / 20 * 1000, 2),
            "peak_mem_mb": round(torch.cuda.max_memory_allocated() / 1e6, 1) if device.type == "cuda" else 0.0,
        }
        if device.type == "cuda":
            torch.cuda.reset_peak_memory_stats()
        print(f"  {name:16s} | {prof_res[name]}")
        del bm, opt
        if device.type == "cuda":
            torch.cuda.empty_cache()
    return prof_res


def train_ego_policy(epochs: int, lr: float, flare_weight: float, use_ki: bool, tag: str):
    net = EgoRGBDPolicy().to(device)
    opt = torch.optim.AdamW(net.parameters(), lr=lr, fused=(device.type == "cuda"))
    for ep in range(1, epochs + 1):
        net.train()
        ki_detach = use_ki and (ep > (epochs // 2))
        tot = 0.0
        for r0, r1, ch in loader:
            r0 = r0.to(device, non_blocking=True)
            r1 = r1.to(device, non_blocking=True)
            ch = ch.to(device, non_blocking=True)
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=AMP_ENABLED):
                v0 = net.vis(r0)
                v_in = v0.detach() if ki_detach else v0
                with torch.no_grad():
                    v1_tgt = net.vis(r1)
                h = net.expert(v_in)
                pred_ch = net.action_head(h).view(-1, CHUNK_SIZE, 2)
                loss = F.l1_loss(pred_ch, ch) + flare_weight * F.mse_loss(net.flare_head(h), v1_tgt)
            loss.backward()
            opt.step()
            tot += loss.item()
        if ep == 1 or ep % 6 == 0 or ep == epochs:
            print(f"  [{tag}] Ep {ep:02d}/{epochs} (KI_detach={ki_detach}) | loss={tot/len(loader):.4f}")
    return net


@torch.no_grad()
def evaluate_policy_representation(net: EgoRGBDPolicy):
    net.eval()
    total_l1, cnt = 0.0, 0
    cos_sims = []
    for r0, _, ch in val_loader:
        r0, ch = r0.to(device), ch.to(device)
        pred = net(r0)
        total_l1 += F.l1_loss(pred, ch, reduction="sum").item()
        cnt += ch.numel()
        # 模拟 GS130W 强双目深度空洞与 OOD 噪声扰动，测试视觉表征鲁棒性
        r0_ood = r0.clone()
        drop = (torch.rand_like(r0_ood[:, 3:4]) < 0.18).float()
        r0_ood[:, 3:4] = torch.clamp(r0_ood[:, 3:4] + 0.08 * torch.randn_like(r0_ood[:, 3:4]), 0.0, 1.0) * (1.0 - drop)
        v_clean = net.vis(r0)
        v_noisy = net.vis(r0_ood)
        cos_sims.append(F.cosine_similarity(v_clean, v_noisy, dim=-1).mean().item())
    return {
        "val_action_l1": round(total_l1 / max(cnt, 1), 5),
        "ood_depth_feat_cosine": round(float(np.mean(cos_sims)), 4),
    }


def eval_ood_mode(net: EgoRGBDPolicy, mode: str):
    """在 OOD 障碍物偏移 + 真实 2 步动作缓冲延迟下评测 3 路策略安全性。

    物理时序契约 (INFER_DELAY_STEPS=2, REPLAN_PERIOD=4):
      - t % 4 == 0 发起一次推理，其结果 pending_chunk 必须经过 2 拍延迟 (t + 2) 才到达执行缓冲；
      - sync_raw: 到达后直接覆盖 active_chunk 并从 cursor=0 盲目回放，无安全护栏；
      - rtc_scalar / rtc_cbf: 异步等待期间冻结旧前缀，新块到达后对齐 cursor=2 并在 blend_steps=2 内余弦混合，再叠加安全护栏。
    """
    net.eval()
    shifts = CFG["ood_shifts"]
    total_colls, total_succ, shield_hits, blend_applied_cnt = 0, 0, 0, 0
    min_clearances = []
    demo_gif = []
    delay = INFER_DELAY_STEPS
    period = REPLAN_PERIOD
    blend_steps = BLEND_STEPS

    for idx, sh in enumerate(shifts):
        ev = EgoRaycasterEnv(IMG_SIZE)
        obs = ev.reset(seed=100 + idx, ood_shift=sh)
        active_chunk = None
        active_cursor = 0
        pending_chunk = None
        pending_arrival = -1

        for step_i in range(48):
            if idx == 0:
                rgb_vis = (obs[:, :, :3].clip(0, 1) * 255).astype(np.uint8)
                d_vis = np.repeat((obs[:, :, 3:4].clip(0, 1) * 255).astype(np.uint8), 3, axis=2)
                demo_gif.append(np.concatenate([rgb_vis, d_vis, ev.render_topdown()], axis=1))

            # 1) 新块到达动作缓冲区 (正好延迟 delay=2 拍才生效!)
            if pending_chunk is not None and step_i == pending_arrival:
                if mode == "sync_raw":
                    active_chunk = pending_chunk.copy()
                    active_cursor = 0
                else:
                    old_tail = active_chunk[active_cursor:] if active_chunk is not None else np.zeros((0, 2), dtype=np.float32)
                    new_tail = pending_chunk[delay:].copy()
                    k_blend = min(blend_steps, len(old_tail), len(new_tail))
                    for k in range(k_blend):
                        alpha = 0.5 * (1.0 - math.cos(math.pi * (k + 1) / (k_blend + 1)))
                        new_tail[k] = (1.0 - alpha) * old_tail[k] + alpha * new_tail[k]
                        blend_applied_cnt += 1
                    active_chunk = new_tail
                    active_cursor = 0
                pending_chunk = None

            # 2) 按 REPLAN_PERIOD 发起异步推理（结果将在 step_i + delay 到达）
            if step_i % period == 0:
                with torch.no_grad():
                    x = torch.from_numpy(obs).permute(2, 0, 1).unsqueeze(0).to(device)
                    pending_chunk = net(x)[0].cpu().numpy().astype(np.float32)
                pending_arrival = step_i + delay

            # 3) 从动作缓冲区读取当前拍命令（首帧到达前 Fail-Closed 锁零）
            if active_chunk is None or len(active_chunk) == 0:
                raw_vx, raw_wz = 0.0, 0.0
            else:
                use_idx = min(active_cursor, len(active_chunk) - 1)
                raw_vx, raw_wz = float(active_chunk[use_idx, 0]), float(active_chunk[use_idx, 1])
                active_cursor += 1

            # 4) 护栏校验
            if mode == "sync_raw":
                vx, wz, hit = raw_vx, raw_wz, False
            elif mode == "rtc_scalar":
                vx, wz, hit = scalar_shield_1d(ev, raw_vx, raw_wz)
            else:
                vx, wz, hit = cbf_2d_filter(ev, raw_vx, raw_wz)
            shield_hits += int(hit)

            min_clearances.append(ev.min_clearance())
            obs, c, dist = ev.step(vx, wz, noise_std=0.04)
            total_colls += int(c)
            if dist < 0.25:
                total_succ += 1
                break

    return {
        "ood_episodes": len(shifts),
        "infer_delay_steps": delay,
        "chunk_size": CHUNK_SIZE,
        "cosine_blend_steps_applied": blend_applied_cnt,
        "success": total_succ,
        "success_rate": round(total_succ / max(len(shifts), 1), 3),
        "total_collisions": total_colls,
        "shield_hits": shield_hits,
        "min_clearance_m": round(float(min(min_clearances)) if min_clearances else 0.0, 3),
    }, demo_gif


def run_ablation_suite():
    print("[Phase 3] 运行消融实验: No_FLARE_No_KI vs FLARE_Plus_KI + 真2步延迟 OOD (sync_raw vs rtc_scalar vs rtc_cbf)...")
    ablation = {
        "training_ablation": {},
        "async_2step_ood_comparison": {},
        "seeds": CFG["seeds"],
        "seed_runs": [],
    }
    primary = {}

    for seed in CFG["seeds"]:
        torch.manual_seed(seed)
        np.random.seed(seed)

        # Part A: No_FLARE_No_KI vs FLARE_Plus_KI
        p_no_fl_ki = train_ego_policy(EPOCHS, 1e-3, flare_weight=0.0, use_ki=False, tag=f"No_FLARE_No_KI-s{seed}")
        rep_no_fl_ki = evaluate_policy_representation(p_no_fl_ki)
        ood_no_fl_raw, _ = eval_ood_mode(p_no_fl_ki, "sync_raw")

        p_fl_ki = train_ego_policy(EPOCHS, 1e-3, flare_weight=0.15, use_ki=True, tag=f"FLARE_Plus_KI-s{seed}")
        rep_fl_ki = evaluate_policy_representation(p_fl_ki)
        full_params = deployable_param_count(p_fl_ki)

        # 结构化剪枝 35%
        p_pruned = prune_ego_policy_35pct(copy.deepcopy(p_fl_ki).to(device))
        pruned_params = deployable_param_count(p_pruned)
        rep_pruned = evaluate_policy_representation(p_pruned)

        # Part B: 真 2 步异步延迟 + OOD 偏移对比
        res_raw, gif_raw = eval_ood_mode(p_pruned, "sync_raw")
        res_sca, gif_sca = eval_ood_mode(p_pruned, "rtc_scalar")
        res_cbf, gif_cbf = eval_ood_mode(p_pruned, "rtc_cbf")

        ablation["seed_runs"].append({
            "seed": seed,
            "No_FLARE_No_KI_l1": rep_no_fl_ki["val_action_l1"],
            "No_FLARE_No_KI_ood_cos": rep_no_fl_ki["ood_depth_feat_cosine"],
            "FLARE_Plus_KI_l1": rep_fl_ki["val_action_l1"],
            "FLARE_Plus_KI_ood_cos": rep_fl_ki["ood_depth_feat_cosine"],
            "sync_raw_colls": res_raw["total_collisions"],
            "rtc_scalar_colls": res_sca["total_collisions"],
            "rtc_cbf_colls": res_cbf["total_collisions"],
            "rtc_cbf_success_rate": res_cbf["success_rate"],
        })

        if seed == CFG["seeds"][0]:
            primary = {
                "policy": p_pruned,
                "full_params": full_params,
                "pruned_params": pruned_params,
                "res_raw": res_raw,
                "res_sca": res_sca,
                "res_cbf": res_cbf,
                "gif_cbf": gif_cbf,
            }
            ablation["training_ablation"] = {
                "Policy_No_FLARE_No_KI": {**rep_no_fl_ki, "ood_sync_raw": ood_no_fl_raw},
                "Policy_FLARE_Plus_KI": {**rep_fl_ki, "params": full_params},
                "Policy_FLARE_Plus_KI_Pruned35": {**rep_pruned, "params": pruned_params},
            }
            ablation["async_2step_ood_comparison"] = {
                "sync_raw": res_raw,
                "rtc_scalar": res_sca,
                "rtc_cbf": res_cbf,
            }

    imageio.mimsave(f"{OUT_DIR}/track5_ego_rgbd_rtc_cbf_demo.gif", primary["gif_cbf"], fps=6)

    # 画消融对比图
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    tr_names = ["No_FLARE_No_KI", "FLARE_Plus_KI"]
    tr_cos = [
        ablation["training_ablation"]["Policy_No_FLARE_No_KI"]["ood_depth_feat_cosine"],
        ablation["training_ablation"]["Policy_FLARE_Plus_KI"]["ood_depth_feat_cosine"],
    ]
    tr_l1 = [
        ablation["training_ablation"]["Policy_No_FLARE_No_KI"]["val_action_l1"],
        ablation["training_ablation"]["Policy_FLARE_Plus_KI"]["val_action_l1"],
    ]
    x0 = np.arange(2)
    axes[0].bar(x0 - 0.18, tr_cos, width=0.35, label="OOD Depth Feat CosSim (Higher Better)")
    axes[0].bar(x0 + 0.18, tr_l1, width=0.35, label="Val Action L1 (Lower Better)")
    axes[0].set_xticks(x0); axes[0].set_xticklabels(tr_names)
    axes[0].set_title("FLARE + Knowledge Insulation Ablation"); axes[0].legend(); axes[0].grid(True, alpha=0.3)

    m_names = ["sync_raw", "rtc_scalar", "rtc_cbf"]
    m_succ = [ablation["async_2step_ood_comparison"][k]["success_rate"] for k in m_names]
    m_coll = [ablation["async_2step_ood_comparison"][k]["total_collisions"] for k in m_names]
    x1 = np.arange(3)
    axes[1].bar(x1 - 0.18, m_succ, width=0.35, label="OOD Success Rate (Higher Better)")
    axes[1].bar(x1 + 0.18, m_coll, width=0.35, label="Total Collisions (Lower Better)")
    axes[1].set_xticks(x1); axes[1].set_xticklabels(m_names)
    axes[1].set_title("True 2-Step Async Delay + OOD Shift"); axes[1].legend(); axes[1].grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/track5_ablation_comparison.png", dpi=150)
    plt.close()

    return ablation, primary


def export_openexplorer_bundle(policy_net: EgoRGBDPolicy, out_dir: str, calib_count: int):
    print("[Phase 4] 打包 OpenExplorer (bayes-e) RGB-D 校准集 + opset=11 静态 ONNX...")
    bundle_dir = os.path.join(out_dir, "openexplorer_bundle")
    d_rgbd = os.path.join(bundle_dir, "calib_rgbd")
    d_rgb = os.path.join(bundle_dir, "calib_rgb")
    d_depth = os.path.join(bundle_dir, "calib_depth")
    for d in (bundle_dir, d_rgbd, d_rgb, d_depth):
        os.makedirs(d, exist_ok=True)

    export_net = copy.deepcopy(policy_net).cpu().eval()
    onnx_bundle = os.path.join(bundle_dir, "track5_ego_rgbd_policy_static.onnx")
    torch.onnx.export(
        export_net, torch.randn(1, 4, IMG_SIZE, IMG_SIZE),
        onnx_bundle,
        opset_version=11, dynamo=False,
        input_names=["rgbd"], output_names=["action_chunk"],
    )
    shutil.copy2(onnx_bundle, os.path.join(out_dir, "track5_ego_rgbd_policy_static.onnx"))

    val_rgbd = rgbd_now_arr[n_train:]
    n_save = min(calib_count, len(val_rgbd))
    for i in range(n_save):
        sample_rgbd = val_rgbd[i].transpose(2, 0, 1)[None].astype(np.float32)  # (1, 4, 64, 64)
        sample_rgb = sample_rgbd[:, :3, :, :]
        sample_depth = sample_rgbd[:, 3:4, :, :]
        np.save(os.path.join(d_rgbd, f"sample_{i:04d}.npy"), sample_rgbd)
        np.save(os.path.join(d_rgb, f"sample_{i:04d}.npy"), sample_rgb)
        np.save(os.path.join(d_depth, f"sample_{i:04d}.npy"), sample_depth)

    yaml_text = (
        "# RDK X5 (bayes-e) Track 5 Egocentric 4-ch RGB-D Policy Compile Config\n"
        "model_parameters:\n"
        '  onnx_model: "track5_ego_rgbd_policy_static.onnx"\n'
        '  march: "bayes-e"\n'
        '  working_dir: "./out_ego_rgbd_bayese"\n'
        '  output_model_file_prefix: "track5_ego_rgbd_bayese"\n\n'
        "input_parameters:\n"
        '  input_name: "rgbd"\n'
        '  input_type_rt: "featuremap"\n'
        '  input_layout_rt: "NCHW"\n'
        '  input_type_train: "featuremap"\n'
        '  input_layout_train: "NCHW"\n'
        f'  input_shape: "1x4x{IMG_SIZE}x{IMG_SIZE}"\n'
        '  norm_type: "no_preprocess"\n\n'
        "calibration_parameters:\n"
        '  cal_data_dir: "./calib_rgbd"\n'
        '  cal_data_type: "float32"\n'
        "  preprocess_on: False\n"
        '  calibration_type: "max"\n\n'
        "compiler_parameters:\n"
        '  compile_mode: "latency"\n'
        '  optimize_level: "O3"\n'
        "  debug: False\n"
    )
    with open(os.path.join(bundle_dir, "ego_rgbd_policy_bayese.yaml"), "w", encoding="utf-8") as f:
        f.write(yaml_text)

    manifest = {
        "track": "track5_ego_rgbd_rtc_cbf_ood",
        "profile": PROFILE,
        "march": "bayes-e",
        "opset_version": 11,
        "onnx_files": ["track5_ego_rgbd_policy_static.onnx"],
        "yaml_files": ["ego_rgbd_policy_bayese.yaml"],
        "calib_dirs": {
            "calib_rgbd": {"dir": "calib_rgbd", "num_samples": n_save, "shape": [1, 4, IMG_SIZE, IMG_SIZE], "dtype": "float32"},
            "calib_rgb": {"dir": "calib_rgb", "num_samples": n_save, "shape": [1, 3, IMG_SIZE, IMG_SIZE], "dtype": "float32"},
            "calib_depth": {"dir": "calib_depth", "num_samples": n_save, "shape": [1, 1, IMG_SIZE, IMG_SIZE], "dtype": "float32"},
        },
        "input_shapes": {"rgbd": [1, 4, IMG_SIZE, IMG_SIZE]},
        "design_tradeoffs": [
            "在策略后半程开启 Knowledge Insulation (v0.detach()) 切断动作 L1 对视觉骨干的过拟合牵引，保住 FLARE 对齐出的深度结构表征；代价是后半程骨干不再根据动作误差微调。",
            "RTC 异步块调度冻结 2 步推理在途前缀并对齐 cursor=2 余弦混合，后端叠加 2D ZCBF 投影滤波器；代价是每个控制周期需在 A 核 CPU 求解微秒级 2D 安全投影。",
            "4 通道 RGB-D 打包为 featuremap NCHW 输入以绕过 ISP NV12 仅支持 3 通道的限制，配合 calib_rgbd float32 样本与 preprocess_on: False。",
        ],
    }
    with open(os.path.join(bundle_dir, "bundle_manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)

    zip_path = os.path.join(out_dir, "track5_openexplorer_bundle.zip")
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for root, _, files in os.walk(bundle_dir):
            for fn in sorted(files):
                full_p = os.path.join(root, fn)
                zf.write(full_p, os.path.relpath(full_p, bundle_dir))
    return {"bundle_dir": bundle_dir, "bundle_zip": zip_path, "calib_samples": n_save}


gpu_prof = run_gpu_profiling()
ablation_results, primary = run_ablation_suite()
bundle_info = export_openexplorer_bundle(primary["policy"], OUT_DIR, CFG["calib_samples"])

summary = {
    "profile": PROFILE,
    "gpu_profiling": gpu_prof,
    "full_policy_params": primary["full_params"],
    "policy_params": primary["pruned_params"],
    "ood_sync_raw": primary["res_raw"],
    "ood_rtc_scalar_shield": primary["res_sca"],
    "ood_rtc_cbf_2d": primary["res_cbf"],
    "ablation_results": ablation_results,
    "openexplorer_bundle": bundle_info,
}
with open(f"{OUT_DIR}/track5_summary.json", "w", encoding="utf-8") as f:
    json.dump(summary, f, indent=2, ensure_ascii=False)
print(json.dumps(summary, indent=2, ensure_ascii=False))

if AUTO_SHUTDOWN:
    time.sleep(3)
    try:
        from google.colab import runtime
        runtime.unassign()
    except ImportError:
        pass
