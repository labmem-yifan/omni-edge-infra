"""
Track 4 (DreamerV3/Dreamer4 范式): 云端重世界模型“做梦” -> 端侧极小 Tiny Actor (<150K 参数) 策略蒸馏
=================================================================================================================
核心思想：
  1. 双档超参切换 (OMNI_PROFILE = L4_FAST | A100_FULL)：显式校验环境开关，支持 TF32/BF16 与 torch.compile 对比；
  2. 在 GPU 上训练高容量 CloudWorldModel 后冻结，在可微“潜空间梦境”里梯度反传练出 <150K 参数纯 Conv+BN+ReLU+Linear TinyEdgeActor；
  3. 自动消融实验：对比 Direct_Pixel_BC_TinyActor (<150K 直接像素行为克隆) vs Dreamer_Imagination_Distilled_TinyActor (<150K 梦境蒸馏)，
     并在闭环测试中对比 Raw vs LocalSafetyShield 碰撞率与目标到达成功率；
  4. 导出静态 opset=11 ONNX + 一键打包 OpenExplorer (bayes-e) 校准集与编译配置。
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
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset

# ==================== 双档实验配置 (L4_FAST / A100_FULL) ====================
PROFILE_CONFIGS = {
    "L4_FAST": {
        "num_episodes": 600,
        "seq_len": 32,
        "batch_size": 128,
        "epochs_wm": 22,
        "epochs_dream": 18,
        "epochs_bc": 18,
        "imagine_horizon": 8,
        "seeds": [42],
        "eval_rollouts": 8,
        "calib_samples": 64,
        "use_bf16": True,
        "use_tf32": True,
        "run_compile_bench": True,
    },
    "A100_FULL": {
        "num_episodes": 1500,
        "seq_len": 36,
        "batch_size": 256,
        "epochs_wm": 40,
        "epochs_dream": 32,
        "epochs_bc": 32,
        "imagine_horizon": 10,
        "seeds": [42, 1024, 2026],
        "eval_rollouts": 20,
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

OUT_DIR = "/content/drive/MyDrive/omni_model_lab/track4_dreamer_tiny_actor"
os.makedirs(OUT_DIR, exist_ok=True)

SEED = CFG["seeds"][0]
IMG_SIZE = 112
LATENT_DIM = 192
NUM_EPISODES = CFG["num_episodes"]
SEQ_LEN = CFG["seq_len"]
BATCH_SIZE = CFG["batch_size"]
EPOCHS_WM = CFG["epochs_wm"]
EPOCHS_DREAM = CFG["epochs_dream"]
EPOCHS_BC = CFG["epochs_bc"]
IMAGINE_HORIZON = CFG["imagine_horizon"]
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
print(f"[Config] Track 4 | Profile={PROFILE} | Device={device} | BF16={AMP_ENABLED} | TF32={CFG['use_tf32']} | Seeds={CFG['seeds']}")


class OmniGoalDrive2D:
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
            if self.min_clearance(self.x, self.y) > 0.05:
                break
        self.theta = float(rng.uniform(-math.pi, math.pi))
        return self.render()

    def min_clearance(self, x=None, y=None):
        cx = self.x if x is None else x
        cy = self.y if y is None else y
        w = min(0.96 - abs(cx), 0.96 - abs(cy)) - self.car_r
        od = [math.hypot(cx - ox, cy - oy) - (r + self.car_r) for ox, oy, r in self.obstacles]
        return float(min([w] + od))

    def step(self, vx, wz, dt=0.18):
        self.theta = (self.theta + wz * dt + math.pi) % (2 * math.pi) - math.pi
        nx = self.x + vx * math.cos(self.theta) * dt
        ny = self.y + vx * math.sin(self.theta) * dt
        coll = self.min_clearance(nx, ny) <= 0.0
        if not coll:
            self.x, self.y = nx, ny
        dist = math.hypot(self.x - self.goal[0], self.y - self.goal[1])
        reward = -dist - (2.0 if coll else 0.0)
        return self.render(), float(coll), float(reward), dist

    def _to_px(self, x, y):
        s = self.img_size
        return int((x + 1.0) * 0.5 * s), int((1.0 - (y + 1.0) * 0.5) * s)

    def render(self):
        s = self.img_size
        img = Image.new("RGB", (s, s), (235, 238, 242))
        d = ImageDraw.Draw(img)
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


def local_safety_shield(env: OmniGoalDrive2D, vx: float, wz: float, dt: float = 0.18):
    if env.min_clearance() <= 0.02:
        return 0.0, float(np.clip(wz if abs(wz) > 0.3 else 1.5, -2.0, 2.0)), True
    nt = env.theta + wz * dt
    nx = env.x + vx * math.cos(nt) * dt
    ny = env.y + vx * math.sin(nt) * dt
    if env.min_clearance(nx, ny) <= 0.03:
        best_wz, best_c = wz, -99.0
        for cwz in (-2.0, -1.2, 1.2, 2.0):
            ct = env.theta + cwz * dt
            cc = env.min_clearance(env.x + 0.15 * math.cos(ct) * dt, env.y + 0.15 * math.sin(ct) * dt)
            if cc > best_c:
                best_c, best_wz = cc, cwz
        return (0.15 if best_c > 0.03 else 0.0), float(best_wz), True
    return float(vx), float(wz), False


print("[Phase 1] 采集云端离线混合探索轨迹数据集...")
env = OmniGoalDrive2D(IMG_SIZE)
obs0, obs1, acts, rews, colls = [], [], [], [], []
for ep in range(NUM_EPISODES):
    f0 = env.reset(seed=SEED + ep)
    vx, wz = np.random.uniform(0.1, 0.9), np.random.uniform(-1.8, 1.8)
    goal_guided = (ep % 4 == 0)
    for t in range(SEQ_LEN):
        if goal_guided:
            gt_ang = math.atan2(env.goal[1] - env.y, env.goal[0] - env.x)
            err = (gt_ang - env.theta + math.pi) % (2.0 * math.pi) - math.pi
            vx = float(np.clip(0.65 + np.random.normal(0, 0.15), -0.2, 1.0))
            wz = float(np.clip(1.6 * err + np.random.normal(0, 0.35), -2.0, 2.0))
        elif t % 3 == 0:
            vx = float(np.clip(vx + np.random.normal(0, 0.35), -0.2, 1.0))
            wz = float(np.clip(wz + np.random.normal(0, 1.0), -2.0, 2.0))
        f1, c, r, _ = env.step(vx, wz)
        obs0.append(f0); obs1.append(f1); acts.append([vx, wz]); rews.append(r); colls.append(c)
        f0 = f1

n_total = len(obs0)
n_train = int(n_total * 0.9)
obs0_arr = np.stack(obs0)
obs1_arr = np.stack(obs1)
acts_arr = np.array(acts, dtype=np.float32)
rews_arr = np.array(rews, dtype=np.float32)
colls_arr = np.array(colls, dtype=np.float32)

loader = DataLoader(
    TensorDataset(
        torch.from_numpy(obs0_arr[:n_train]).permute(0, 3, 1, 2).float() / 255.0,
        torch.from_numpy(obs1_arr[:n_train]).permute(0, 3, 1, 2).float() / 255.0,
        torch.from_numpy(acts_arr[:n_train]),
        torch.from_numpy(rews_arr[:n_train]),
        torch.from_numpy(colls_arr[:n_train]),
    ),
    batch_size=BATCH_SIZE, shuffle=True, pin_memory=(device.type == "cuda"), drop_last=True,
)
val_obs0_t = torch.from_numpy(obs0_arr[n_train:]).permute(0, 3, 1, 2).float() / 255.0


class CloudWorldModel(nn.Module):
    """云端重世界模型（不下端侧）：编码器 + 动力学 + 奖励/碰撞预测头 + 像素自监督。"""
    def __init__(self):
        super().__init__()
        self.enc = nn.Sequential(
            nn.Conv2d(3, 48, 3, stride=2, padding=1), nn.ReLU(True),
            nn.Conv2d(48, 96, 3, stride=2, padding=1), nn.ReLU(True),
            nn.Conv2d(96, 192, 3, stride=2, padding=1), nn.ReLU(True),
            nn.Conv2d(192, 192, 3, stride=2, padding=1), nn.ReLU(True),
            nn.AdaptiveAvgPool2d(1), nn.Flatten(),
            nn.Linear(192, LATENT_DIM),
        )
        self.dyn = nn.Sequential(
            nn.Linear(LATENT_DIM + 2, 384), nn.ReLU(True),
            nn.Linear(384, 384), nn.ReLU(True),
            nn.Linear(384, LATENT_DIM),
        )
        self.rew_head = nn.Linear(LATENT_DIM, 1)
        self.coll_head = nn.Linear(LATENT_DIM, 1)
        self.dec = nn.Sequential(
            nn.Linear(LATENT_DIM, 128 * 7 * 7), nn.Unflatten(1, (128, 7, 7)),
            nn.ConvTranspose2d(128, 64, 4, 2, 1), nn.ReLU(True),
            nn.ConvTranspose2d(64, 32, 4, 2, 1), nn.ReLU(True),
            nn.ConvTranspose2d(32, 16, 4, 2, 1), nn.ReLU(True),
            nn.ConvTranspose2d(16, 3, 4, 2, 1), nn.Sigmoid(),
        )

    def imagine_step(self, z, a, return_logits: bool = False):
        z_next = z + self.dyn(torch.cat([z, a], dim=-1))
        rew = self.rew_head(z_next).squeeze(-1)
        coll_logits = self.coll_head(z_next).squeeze(-1)
        if return_logits:
            return z_next, rew, torch.sigmoid(coll_logits), coll_logits
        return z_next, rew, torch.sigmoid(coll_logits)


class TinyEdgeActor(nn.Module):
    """真正上 RDK X5 的超轻量策略网络（<150K 参数，100% Conv+BN+ReLU+Linear，BPU <1ms）。"""
    def __init__(self):
        super().__init__()
        self.backbone = nn.Sequential(
            nn.Conv2d(3, 16, 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(16), nn.ReLU(inplace=True),
            nn.Conv2d(16, 32, 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(32), nn.ReLU(inplace=True),
            nn.Conv2d(32, 64, 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(64), nn.ReLU(inplace=True),
            nn.Conv2d(64, 64, 3, stride=2, padding=1, bias=False), nn.BatchNorm2d(64), nn.ReLU(inplace=True),
            nn.AdaptiveAvgPool2d(1),
            nn.Flatten(),
        )
        self.head = nn.Sequential(
            nn.Linear(64, 64),
            nn.ReLU(inplace=True),
            nn.Linear(64, 2),
        )

    def forward(self, img):
        raw = self.head(self.backbone(img))
        vx = 0.4 + 0.6 * torch.tanh(raw[:, 0:1])
        wz = 2.0 * torch.tanh(raw[:, 1:2])
        return torch.cat([vx, wz], dim=-1)


def run_gpu_profiling():
    print("[Phase 2] 运行 PyTorch Profiler (TinyActor & CloudWM: FP32 vs BF16 vs BF16+torch.compile)...")
    im0, im1, a, r, c = [t.to(device) for t in next(iter(loader))]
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
        bm = TinyEdgeActor().to(device)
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
                loss = F.l1_loss(bm(im0), a)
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
                        loss = F.l1_loss(bm(im0), a)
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
                loss = F.l1_loss(bm(im0), a)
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


def train_cloud_world_model(epochs: int, seed: int):
    wm = CloudWorldModel().to(device)
    wm_opt = torch.optim.AdamW(wm.parameters(), lr=1e-3, fused=(device.type == "cuda"))
    for ep in range(1, epochs + 1):
        wm.train()
        tot_loss = 0.0
        for im0, im1, a, r, c in loader:
            im0, im1 = im0.to(device, non_blocking=True), im1.to(device, non_blocking=True)
            a, r, c = a.to(device, non_blocking=True), r.to(device, non_blocking=True), c.to(device, non_blocking=True)
            wm_opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=AMP_ENABLED):
                z0 = wm.enc(im0)
                z1 = wm.enc(im1)
                z1_pred, r_pred, _, c_logits = wm.imagine_step(z0, a, return_logits=True)
                loss = (
                    F.mse_loss(z1_pred, z1.detach())
                    + 0.5 * F.mse_loss(wm.dec(z0), im0)
                    + F.mse_loss(r_pred, r)
                    + F.binary_cross_entropy_with_logits(c_logits.float(), c.float())
                )
            loss.backward()
            wm_opt.step()
            tot_loss += loss.item()
        if ep == 1 or ep % 5 == 0 or ep == epochs:
            print(f"  [Cloud-WM-s{seed}] Ep {ep:02d}/{epochs} | loss={tot_loss/len(loader):.4f}")
    return wm


def train_dreamer_tiny_actor(wm: CloudWorldModel, epochs: int, seed: int):
    for p in wm.parameters():
        p.requires_grad_(False)
    wm.eval()
    actor = TinyEdgeActor().to(device)
    act_opt = torch.optim.AdamW(actor.parameters(), lr=1.5e-3, fused=(device.type == "cuda"))
    for ep in range(1, epochs + 1):
        actor.train()
        tot_ret = 0.0
        for im0, _, _, _, _ in loader:
            im_cur = im0.to(device, non_blocking=True)
            act_opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=AMP_ENABLED):
                z = wm.enc(im_cur)
                dream_ret = 0.0
                for h in range(IMAGINE_HORIZON):
                    im_dream = wm.dec(z) if h > 0 else im_cur
                    a_pred = actor(im_dream)
                    z, r_pred, c_prob = wm.imagine_step(z, a_pred)
                    dream_ret = dream_ret + (0.95 ** h) * (r_pred - 1.5 * c_prob)
                loss = -dream_ret.mean()
            loss.backward()
            act_opt.step()
            tot_ret += dream_ret.mean().item()
        if ep == 1 or ep % 5 == 0 or ep == epochs:
            print(f"  [Dreamer-TinyActor-s{seed}] Ep {ep:02d}/{epochs} | imagined_return={tot_ret/len(loader):.3f}")
    return actor


def train_direct_bc_tiny_actor(epochs: int, seed: int):
    actor = TinyEdgeActor().to(device)
    opt = torch.optim.AdamW(actor.parameters(), lr=1.5e-3, fused=(device.type == "cuda"))
    for ep in range(1, epochs + 1):
        actor.train()
        tot_l1 = 0.0
        for im0, _, a, _, _ in loader:
            im0, a = im0.to(device, non_blocking=True), a.to(device, non_blocking=True)
            opt.zero_grad(set_to_none=True)
            with torch.amp.autocast("cuda", dtype=torch.bfloat16, enabled=AMP_ENABLED):
                loss = F.l1_loss(actor(im0), a)
            loss.backward()
            opt.step()
            tot_l1 += loss.item()
        if ep == 1 or ep % 5 == 0 or ep == epochs:
            print(f"  [Direct-BC-TinyActor-s{seed}] Ep {ep:02d}/{epochs} | bc_l1={tot_l1/len(loader):.4f}")
    return actor


@torch.no_grad()
def eval_actor_closedloop(actor: TinyEdgeActor, use_shield: bool, num_rollouts: int, base_seed: int = 777):
    actor.eval()
    steps_list, colls_list, succ_list, dist_list, hits_list, inf_ms_list = [], [], [], [], [], []
    first_gif = []
    for i in range(num_rollouts):
        ev = OmniGoalDrive2D(IMG_SIZE)
        obs = ev.reset(seed=base_seed + i * 19)
        gif, colls_cnt, shield_cnt, dist = [], 0, 0, 999.0
        for _ in range(55):
            gif.append(obs)
            x = torch.from_numpy(obs).permute(2, 0, 1).unsqueeze(0).float().to(device) / 255.0
            t0 = time.perf_counter()
            a = actor(x)[0].cpu().numpy()
            inf_ms_list.append((time.perf_counter() - t0) * 1000.0)
            vx, wz = float(a[0]), float(a[1])
            if use_shield:
                vx, wz, hit = local_safety_shield(ev, vx, wz)
                shield_cnt += int(hit)
            obs, c, _, dist = ev.step(vx, wz)
            colls_cnt += int(c)
            if dist < 0.16:
                gif.append(obs)
                break
        if i == 0:
            first_gif = gif
        steps_list.append(len(gif))
        colls_list.append(colls_cnt)
        succ_list.append(int(dist < 0.16))
        dist_list.append(dist)
        hits_list.append(shield_cnt)
    return first_gif, {
        "rollouts": num_rollouts,
        "success_rate": round(float(np.mean(succ_list)), 3),
        "collision_rate": round(float(np.mean([c > 0 for c in colls_list])), 3),
        "mean_collisions": round(float(np.mean(colls_list)), 3),
        "total_collisions": int(sum(colls_list)),
        "mean_final_dist": round(float(np.mean(dist_list)), 3),
        "mean_steps": round(float(np.mean(steps_list)), 2),
        "mean_shield_hits": round(float(np.mean(hits_list)), 2),
        "avg_gpu_infer_ms": round(float(np.mean(inf_ms_list)), 3),
    }


def run_ablation_suite():
    print("[Phase 3] 运行消融实验: Direct_Pixel_BC vs Dreamer_Imagination_Distilled & Raw vs LocalSafetyShield...")
    ablation = {"variants": {}, "seeds": CFG["seeds"], "seed_runs": []}
    primary = {}

    for seed in CFG["seeds"]:
        torch.manual_seed(seed)
        np.random.seed(seed)

        # 1) Direct_Pixel_BC_TinyActor (<150K)
        bc_actor = train_direct_bc_tiny_actor(EPOCHS_BC, seed)
        bc_params = sum(p.numel() for p in bc_actor.parameters())
        assert bc_params < 150_000, f"BC TinyEdgeActor params {bc_params} >= 150K"
        gif_bc_raw, m_bc_raw = eval_actor_closedloop(bc_actor, use_shield=False, num_rollouts=CFG["eval_rollouts"])
        _, m_bc_shd = eval_actor_closedloop(bc_actor, use_shield=True, num_rollouts=CFG["eval_rollouts"])

        # 2) Dreamer_Imagination_Distilled_TinyActor (<150K)
        wm = train_cloud_world_model(EPOCHS_WM, seed)
        dream_actor = train_dreamer_tiny_actor(wm, EPOCHS_DREAM, seed)
        dream_params = sum(p.numel() for p in dream_actor.parameters())
        assert dream_params < 150_000, f"Dreamer TinyEdgeActor params {dream_params} >= 150K"
        gif_dr_raw, m_dr_raw = eval_actor_closedloop(dream_actor, use_shield=False, num_rollouts=CFG["eval_rollouts"])
        gif_dr_shd, m_dr_shd = eval_actor_closedloop(dream_actor, use_shield=True, num_rollouts=CFG["eval_rollouts"])

        ablation["seed_runs"].append({
            "seed": seed,
            "Direct_BC_Raw_success": m_bc_raw["success_rate"],
            "Direct_BC_Raw_coll": m_bc_raw["mean_collisions"],
            "Dreamer_Raw_success": m_dr_raw["success_rate"],
            "Dreamer_Raw_coll": m_dr_raw["mean_collisions"],
            "Dreamer_Shield_success": m_dr_shd["success_rate"],
            "Dreamer_Shield_coll": m_dr_shd["mean_collisions"],
        })

        if seed == CFG["seeds"][0]:
            primary = {
                "dream_actor": dream_actor,
                "actor_params": dream_params,
                "m_dr_shd": m_dr_shd,
                "gif_bc_raw": gif_bc_raw,
                "gif_dr_raw": gif_dr_raw,
                "gif_dr_shd": gif_dr_shd,
            }
            ablation["variants"]["Direct_Pixel_BC_TinyActor"] = {
                "params": bc_params,
                "under_150k_gate": bc_params < 150_000,
                "Raw": m_bc_raw,
                "LocalSafetyShield": m_bc_shd,
            }
            ablation["variants"]["Dreamer_Imagination_Distilled_TinyActor"] = {
                "params": dream_params,
                "under_150k_gate": dream_params < 150_000,
                "Raw": m_dr_raw,
                "LocalSafetyShield": m_dr_shd,
            }

    # 生成三联对比 GIF: [Direct_BC_Raw | Dreamer_Raw | Dreamer_Plus_Shield]
    g1, g2, g3 = primary["gif_bc_raw"], primary["gif_dr_raw"], primary["gif_dr_shd"]
    max_len = max(len(g1), len(g2), len(g3))
    combo = [
        np.concatenate([g1[min(i, len(g1) - 1)], g2[min(i, len(g2) - 1)], g3[min(i, len(g3) - 1)]], axis=1)
        for i in range(max_len)
    ]
    imageio.mimsave(f"{OUT_DIR}/track4_tiny_actor_closedloop.gif", combo, fps=6)

    # 画对比柱状图
    labels = ["Direct_BC\n(Raw)", "Direct_BC\n(+Shield)", "Dreamer_Distill\n(Raw)", "Dreamer_Distill\n(+Shield)"]
    v_bc = ablation["variants"]["Direct_Pixel_BC_TinyActor"]
    v_dr = ablation["variants"]["Dreamer_Imagination_Distilled_TinyActor"]
    succ_vals = [v_bc["Raw"]["success_rate"], v_bc["LocalSafetyShield"]["success_rate"],
                 v_dr["Raw"]["success_rate"], v_dr["LocalSafetyShield"]["success_rate"]]
    coll_vals = [v_bc["Raw"]["mean_collisions"], v_bc["LocalSafetyShield"]["mean_collisions"],
                 v_dr["Raw"]["mean_collisions"], v_dr["LocalSafetyShield"]["mean_collisions"]]

    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    axes[0].bar(labels, succ_vals, color=["#94a3b8", "#64748b", "#3b82f6", "#16a34a"])
    axes[0].set_ylim(0, 1.05); axes[0].set_ylabel("Goal Success Rate (Higher Better)")
    axes[0].set_title("Direct Pixel BC vs Dreamer Latent Distillation (<150K)"); axes[0].grid(True, alpha=0.3)

    axes[1].bar(labels, coll_vals, color=["#f87171", "#fb923c", "#ef4444", "#22c55e"])
    axes[1].set_ylabel("Mean Collisions per Episode (Lower Better)")
    axes[1].set_title("Raw Policy vs LocalSafetyShield Closed-Loop Safety"); axes[1].grid(True, alpha=0.3)
    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/track4_ablation_comparison.png", dpi=150)
    plt.close()

    return ablation, primary


def export_openexplorer_bundle(actor: TinyEdgeActor, out_dir: str, calib_count: int):
    print("[Phase 4] 打包 OpenExplorer (bayes-e) 校准集 + opset=11 静态 ONNX...")
    bundle_dir = os.path.join(out_dir, "openexplorer_bundle")
    d_img = os.path.join(bundle_dir, "calib_image")
    os.makedirs(d_img, exist_ok=True)

    actor_cpu = TinyEdgeActor()
    actor_cpu.load_state_dict(actor.state_dict())
    actor_cpu.cpu().eval()
    onnx_bundle = os.path.join(bundle_dir, "track4_tiny_actor_static.onnx")
    torch.onnx.export(
        actor_cpu, torch.randn(1, 3, IMG_SIZE, IMG_SIZE),
        onnx_bundle,
        opset_version=11, dynamo=False,
        input_names=["image"], output_names=["action_vx_wz"],
    )
    shutil.copy2(onnx_bundle, os.path.join(out_dir, "track4_tiny_actor_static.onnx"))

    val_imgs = val_obs0_t.numpy().astype(np.float32)
    n_save = min(calib_count, len(val_imgs))
    for i in range(n_save):
        np.save(os.path.join(d_img, f"sample_{i:04d}.npy"), val_imgs[i:i + 1])

    yaml_text = (
        "# RDK X5 (bayes-e) Track 4 Dreamer Distilled Tiny Edge Actor (<150K) Compile Config\n"
        "model_parameters:\n"
        '  onnx_model: "track4_tiny_actor_static.onnx"\n'
        '  march: "bayes-e"\n'
        '  working_dir: "./out_tiny_actor_bayese"\n'
        '  output_model_file_prefix: "track4_tiny_actor_bayese"\n\n'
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
        '  calibration_type: "max"\n\n'
        "compiler_parameters:\n"
        '  compile_mode: "latency"\n'
        '  optimize_level: "O3"\n'
        "  debug: False\n"
    )
    with open(os.path.join(bundle_dir, "tiny_actor_bayese.yaml"), "w", encoding="utf-8") as f:
        f.write(yaml_text)

    manifest = {
        "track": "track4_cloud_dreamer_tiny_actor",
        "profile": PROFILE,
        "march": "bayes-e",
        "opset_version": 11,
        "onnx_files": ["track4_tiny_actor_static.onnx"],
        "yaml_files": ["tiny_actor_bayese.yaml"],
        "calib_dirs": {
            "calib_image": {"dir": "calib_image", "num_samples": n_save, "shape": [1, 3, IMG_SIZE, IMG_SIZE], "dtype": "float32"},
        },
        "input_shapes": {"image": [1, 3, IMG_SIZE, IMG_SIZE]},
        "design_tradeoffs": [
            "将高容量 CloudWorldModel 与可微梦境反传留在云端 GPU，仅部署 <150K 纯 Conv-BN-ReLU-Linear TinyEdgeActor 到 RDK X5，换取 <1ms 100Hz 同频推理。",
            "代价是端侧策略仅保留反应式前馈视野，因此必须在 RT-Gateway 后端叠加 LocalSafetyShield/ZCBF 作为确定性安全兜底。",
            "calib_image/*.npy 严格保存与训练/ONNX 一致的 [0,1] float32 NCHW 分布并配 preprocess_on: False。",
        ],
    }
    with open(os.path.join(bundle_dir, "bundle_manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)

    zip_path = os.path.join(out_dir, "track4_openexplorer_bundle.zip")
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        for root, _, files in os.walk(bundle_dir):
            for fn in sorted(files):
                full_p = os.path.join(root, fn)
                zf.write(full_p, os.path.relpath(full_p, bundle_dir))
    return {"bundle_dir": bundle_dir, "bundle_zip": zip_path, "calib_samples": n_save}


gpu_prof = run_gpu_profiling()
ablation_results, primary = run_ablation_suite()
bundle_info = export_openexplorer_bundle(primary["dream_actor"], OUT_DIR, CFG["calib_samples"])

summary = {
    "profile": PROFILE,
    "gpu_profiling": gpu_prof,
    "tiny_actor_params": primary["actor_params"],
    "avg_gpu_infer_ms": primary["m_dr_shd"]["avg_gpu_infer_ms"],
    "closedloop_steps": primary["m_dr_shd"]["mean_steps"],
    "closedloop_collisions": primary["m_dr_shd"]["total_collisions"],
    "shield_interventions": primary["m_dr_shd"]["mean_shield_hits"],
    "final_dist_to_goal": primary["m_dr_shd"]["mean_final_dist"],
    "ablation_results": ablation_results,
    "openexplorer_bundle": bundle_info,
}
with open(f"{OUT_DIR}/track4_summary.json", "w", encoding="utf-8") as f:
    json.dump(summary, f, indent=2, ensure_ascii=False)
print(json.dumps(summary, indent=2, ensure_ascii=False))

if AUTO_SHUTDOWN:
    time.sleep(3)
    try:
        from google.colab import runtime
        runtime.unassign()
    except ImportError:
        pass
