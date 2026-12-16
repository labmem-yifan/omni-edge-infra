#!/usr/bin/env python3
"""纯标准库连续动作空间 MPPI 轨迹规划器 + 2D 动态 ZCBF 安全认证器。

彻底淘汰离散动作原语（approach/backup/halt/orbit_left）：
  1. 在连续速度-角速度空间 (vx, wz) 上做 H=10 步 (1.0s) 独轮车运动学推演（Action Chunking）；
  2. 基于 36 扇区极坐标扫描 + 3D α-β 跟踪动态目标做 K=32 路温启动 MPPI 加权寻优；
  3. 逐拍经 model-lab/tools/cbf_safety_filter.py (2D 动态 ZCBF QP) 投影认证，
     盲区或 QP 不可行时触发 Fail-Closed 全轨迹锁零。
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from pathlib import Path
import random
import sys
import time
from typing import Any, Sequence

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[1]
_MODEL_TOOLS = str(_REPO_ROOT / "model-lab" / "tools")
if _MODEL_TOOLS not in sys.path:
    sys.path.insert(0, _MODEL_TOOLS)

from cbf_safety_filter import CBFConfig, CBFSafetyFilter, DynamicObstacle  # noqa: E402
from polar_world_state import PolarScan, TrackedObject3D  # noqa: E402

VALID_GOAL_MODES = ("free_space", "track_semantic", "waypoint")


@dataclass(frozen=True)
class ContinuousGoal:
    """连续控制目标描述（仅允许空间坐标/语义追踪参数，严禁离散枚举）。"""

    mode: str = "free_space"
    target_label: str = "person"
    standoff_m: float = 0.90
    goal_x_m: float = 1.50
    goal_y_m: float = 0.0
    max_vx_m_s: float = 0.45

    def __post_init__(self) -> None:
        if self.mode not in VALID_GOAL_MODES:
            raise ValueError(f"Invalid continuous goal mode: {self.mode!r}")
        nums = (self.standoff_m, self.goal_x_m, self.goal_y_m, self.max_vx_m_s)
        if not all(math.isfinite(v) for v in nums):
            raise ValueError("ContinuousGoal numerical fields must be finite")
        if not (0.35 <= self.standoff_m <= 5.0):
            raise ValueError("standoff_m must be in [0.35, 5.0]")
        if not (0.0 <= self.max_vx_m_s <= 0.80):
            raise ValueError("max_vx_m_s must be in [0.0, 0.80]")


def parse_goal_dict(body: Any) -> ContinuousGoal:
    """校验并构造 ContinuousGoal；任何非法字段/非有限数值均显式抛 ValueError。"""
    if not isinstance(body, dict):
        raise ValueError("Goal payload must be a JSON object")

    mode = str(body.get("mode", "free_space")).strip()
    target_label = str(body.get("target_label", "person")).strip() or "person"
    if len(target_label) > 48:
        raise ValueError("target_label too long")

    def _num(key: str, default: float) -> float:
        raw = body.get(key, default)
        if isinstance(raw, bool) or not isinstance(raw, (int, float)):
            raise ValueError(f"Field {key!r} must be numeric")
        val = float(raw)
        if not math.isfinite(val):
            raise ValueError(f"Field {key!r} must be finite")
        return val

    return ContinuousGoal(
        mode=mode,
        target_label=target_label,
        standoff_m=_num("standoff_m", 0.90),
        goal_x_m=_num("goal_x_m", 1.50),
        goal_y_m=_num("goal_y_m", 0.0),
        max_vx_m_s=_num("max_vx_m_s", 0.45),
    )


@dataclass(frozen=True)
class MPPIPlannerConfig:
    """MPPI 采样分布、代价权重与 ZCBF 安全边界配置。"""

    horizon_steps: int = 10
    dt_s: float = 0.10
    num_rollouts: int = 32
    temperature: float = 0.90
    std_vx: float = 0.16
    std_wz: float = 0.48
    vx_min_m_s: float = -0.25
    vx_max_m_s: float = 0.60
    wz_max_rad_s: float = 1.25
    safety_margin_m: float = 0.36
    obstacle_radius_m: float = 0.14
    max_mppi_obstacles: int = 12
    max_cbf_obstacles: int = 6
    seed: int = 42


@dataclass(frozen=True)
class ContinuousActionChunk:
    """可序列化下发给 100Hz 执行器的 1.0s ZCBF 认证连续动作块。"""

    created_ts_ms: int
    dt_ms: int
    steps: tuple[tuple[float, float], ...]
    nominal_v0_m_s: float
    nominal_w0_rad_s: float
    cbf_safe_v0_m_s: float
    cbf_safe_w0_rad_s: float
    cbf_intervened: bool
    cbf_reason: str
    min_h: float
    goal_mode: str
    target_point_2d: tuple[float, float]
    active_target_id: int | None
    min_dist_m: float | None
    forward_min_dist_m: float | None
    solve_ms: float

    def to_dict(self) -> dict[str, Any]:
        d = asdict(self)
        d["steps"] = [[round(v, 4), round(w, 4)] for v, w in self.steps]
        d["target_point_2d"] = [round(self.target_point_2d[0], 3), round(self.target_point_2d[1], 3)]
        return d


def _normalize_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


class ContinuousMPPIPlanner:
    """连续轨迹 MPPI 规划器 + 2D 动态 ZCBF 安全滤波器。"""

    def __init__(
        self,
        config: MPPIPlannerConfig | None = None,
        cbf_config: CBFConfig | None = None,
    ) -> None:
        self.cfg = config or MPPIPlannerConfig()
        self._cbf = CBFSafetyFilter(
            cbf_config
            or CBFConfig(
                robot_radius_m=0.14,
                safety_margin_m=0.06,
                lookahead_m=0.18,
                alpha=2.5,
                vx_min_m_s=self.cfg.vx_min_m_s,
                vx_max_m_s=self.cfg.vx_max_m_s,
                wz_max_rad_s=self.cfg.wz_max_rad_s,
            )
        )
        self._rng = random.Random(self.cfg.seed)

    def _select_target_point(
        self,
        scan: PolarScan,
        tracked: Sequence[TrackedObject3D],
        goal: ContinuousGoal,
    ) -> tuple[float, float, int | None, float]:
        """将连续高层目标转为本体系 2D 引导点 (gx, gy) 与期望朝向角 desire_yaw。"""
        if goal.mode == "waypoint":
            yaw = math.atan2(goal.goal_y_m, max(0.05, abs(goal.goal_x_m))) if goal.goal_x_m >= 0 else _normalize_angle(math.atan2(goal.goal_y_m, goal.goal_x_m))
            return goal.goal_x_m, goal.goal_y_m, None, yaw

        if goal.mode == "track_semantic":
            matches = [t for t in tracked if t.label.lower() == goal.target_label.lower()]
            if matches:
                best = max(matches, key=lambda t: (t.hits, t.score, -t.x_m))
                dist = math.hypot(best.x_m, best.y_m)
                yaw = math.atan2(best.y_m, max(0.05, best.x_m))
                if dist > 1e-3:
                    ux = best.x_m / dist
                    uy = best.y_m / dist
                    gx = best.x_m - goal.standoff_m * ux
                    gy = best.y_m - goal.standoff_m * uy
                else:
                    gx, gy = -goal.standoff_m, 0.0
                return gx, gy, best.track_id, yaw

        # free_space（或 semantic 目标暂未进入视野时自动降级到最开阔可行走廊探索，而非枚举原地旋转）
        n_sec = len(scan.sector_ranges_m)
        best_ang = 0.0
        best_score = -1e9
        for i, (ang, _r_m) in enumerate(zip(scan.sector_angles_rad, scan.sector_ranges_m)):
            # 取 +-3 扇区 (~+-9 deg) 车身宽度走廊窗口的最小前方投影深度，避免擦边撞角
            lo_idx = max(0, i - 3)
            hi_idx = min(n_sec, i + 4)
            win = [scan.sector_ranges_m[j] for j in range(lo_idx, hi_idx)]
            valid_win = [v for v in win if v is not None]
            if not valid_win or len(valid_win) < len(win):
                eff_fwd = 0.25
            else:
                r_win = min(valid_win)
                eff_fwd = min(2.2, r_win * max(0.2, math.cos(ang)))
            score = eff_fwd - 0.35 * abs(ang)
            if score > best_score:
                best_score = score
                best_ang = ang
        look_r = 1.6
        return look_r * math.cos(best_ang), look_r * math.sin(best_ang), None, best_ang

    def _build_obstacle_sets(
        self,
        scan: PolarScan,
        tracked: Sequence[TrackedObject3D],
        exclude_track_id: int | None,
    ) -> tuple[list[tuple[float, float, float, float]], list[DynamicObstacle]]:
        """剪枝得到用于 MPPI 的 (x, y, vx, vy) 与用于 ZCBF 的 DynamicObstacle 集合。"""
        cfg = self.cfg
        mppi_obs: list[tuple[float, float, float, float, float]] = []
        cbf_candidates: list[tuple[float, DynamicObstacle]] = []

        # 优先加入已估计出连续速度的 3D 跟踪物体
        for tr in tracked:
            if tr.x_m <= 0.0 or tr.x_m > 3.5:
                continue
            d = math.hypot(tr.x_m, tr.y_m)
            # 若处于跟踪某物体模式且未进入过近危险区，仍将其作为动态障碍供 ZCBF 保证不撞上
            obs_r = cfg.obstacle_radius_m + (0.04 if exclude_track_id == tr.track_id else 0.0)
            mppi_obs.append((d, tr.x_m, tr.y_m, tr.vx_m_s, tr.vy_m_s))
            if d <= 2.2:
                cbf_candidates.append((d, DynamicObstacle(tr.x_m, tr.y_m, tr.vx_m_s, tr.vy_m_s, radius_m=obs_r)))

        # 补充最近极坐标静态射线点，覆盖未识别到语义框的墙体/桌腿/杂物（px, py 为表面点，外推圆心 +obs_radius）
        for px, py in scan.obstacle_points_2d:
            d = math.hypot(px, py)
            if d <= 1e-4 or d > 3.2:
                continue
            cx = px + cfg.obstacle_radius_m * (px / d)
            cy = py + cfg.obstacle_radius_m * (py / d)
            dc = d + cfg.obstacle_radius_m
            mppi_obs.append((dc, cx, cy, 0.0, 0.0))
            if d <= 2.0:
                cbf_candidates.append((dc, DynamicObstacle(cx, cy, 0.0, 0.0, radius_m=cfg.obstacle_radius_m)))

        mppi_obs.sort(key=lambda item: item[0])
        cbf_candidates.sort(key=lambda item: item[0])
        return (
            [(x, y, vx, vy) for _d, x, y, vx, vy in mppi_obs[: cfg.max_mppi_obstacles]],
            [obs for _d, obs in cbf_candidates[: cfg.max_cbf_obstacles]],
        )

    def _fail_closed_chunk(
        self,
        now_ms: int,
        scan: PolarScan,
        goal: ContinuousGoal,
        reason: str,
        min_h: float,
        t_start: float,
    ) -> ContinuousActionChunk:
        zeros = tuple((0.0, 0.0) for _ in range(self.cfg.horizon_steps))
        return ContinuousActionChunk(
            created_ts_ms=now_ms,
            dt_ms=int(round(self.cfg.dt_s * 1000.0)),
            steps=zeros,
            nominal_v0_m_s=0.0,
            nominal_w0_rad_s=0.0,
            cbf_safe_v0_m_s=0.0,
            cbf_safe_w0_rad_s=0.0,
            cbf_intervened=True,
            cbf_reason=reason,
            min_h=min_h,
            goal_mode=goal.mode,
            target_point_2d=(0.0, 0.0),
            active_target_id=None,
            min_dist_m=scan.min_dist_m,
            forward_min_dist_m=scan.forward_min_dist_m,
            solve_ms=round((time.perf_counter() - t_start) * 1000.0, 3),
        )

    def plan(
        self,
        scan: PolarScan,
        tracked_objects: Sequence[TrackedObject3D],
        goal: ContinuousGoal,
        prev_chunk: ContinuousActionChunk | None = None,
        now_ms: int = 0,
    ) -> ContinuousActionChunk:
        """规划 1.0s 连续速度轨迹并经 2D ZCBF QP 逐拍安全投影。"""
        t0 = time.perf_counter()
        cfg = self.cfg
        if scan.min_dist_m is None or scan.valid_pixel_ratio < 0.05:
            return self._fail_closed_chunk(now_ms, scan, goal, "FAIL_CLOSED_BLIND_DEPTH", -1.0, t0)

        gx, gy, active_tid, desire_yaw = self._select_target_point(scan, tracked_objects, goal)
        mppi_obs, cbf_obs = self._build_obstacle_sets(scan, tracked_objects, active_tid)

        vx_hi = min(cfg.vx_max_m_s, goal.max_vx_m_s)
        vx_lo = cfg.vx_min_m_s

        # 温启动参考控制序列：将上一帧 Action Chunk 左移 1 步，无上一帧则按目标比例平滑初始化
        if prev_chunk is not None and len(prev_chunk.steps) == cfg.horizon_steps:
            base_u = list(prev_chunk.steps[1:]) + [prev_chunk.steps[-1]]
        else:
            dist_g = math.hypot(gx, gy)
            init_v = _clamp(0.45 * gx, vx_lo, vx_hi) if dist_g > 0.08 else 0.0
            init_w = _clamp(1.2 * desire_yaw, -cfg.wz_max_rad_s, cfg.wz_max_rad_s)
            base_u = [(init_v, init_w) for _ in range(cfg.horizon_steps)]

        rollouts: list[list[tuple[float, float]]] = []
        costs: list[float] = []
        h_steps = cfg.horizon_steps
        dt = cfg.dt_s

        for k in range(cfg.num_rollouts):
            traj_u: list[tuple[float, float]] = []
            rx, ry, rth = 0.0, 0.0, 0.0
            total_cost = 0.0
            prev_v, prev_w = base_u[0]
            # 第 0 条保留纯标称基线轨迹，防止零扰动退化
            noise_scale = 0.0 if k == 0 else 1.0

            for t in range(h_steps):
                bv, bw = base_u[t]
                nv = _clamp(bv + noise_scale * self._rng.gauss(0.0, cfg.std_vx), vx_lo, vx_hi)
                nw = _clamp(bw + noise_scale * self._rng.gauss(0.0, cfg.std_wz), -cfg.wz_max_rad_s, cfg.wz_max_rad_s)
                # 时间轴轻微低通平滑，避免 Action Chunk 内相邻拍剧烈震荡
                if t > 0:
                    nv = 0.7 * nv + 0.3 * prev_v
                    nw = 0.7 * nw + 0.3 * prev_w
                traj_u.append((nv, nw))

                rth = _normalize_angle(rth + nw * dt)
                rx += nv * math.cos(rth) * dt
                ry += nv * math.sin(rth) * dt

                # 目标贴近代价 + 朝向角对齐代价 + 控制平滑代价
                d_goal = math.hypot(gx - rx, gy - ry)
                yaw_err = abs(_normalize_angle(desire_yaw - rth))
                total_cost += 1.6 * d_goal + 0.35 * yaw_err
                total_cost += 0.25 * (nv - prev_v) ** 2 + 0.15 * (nw - prev_w) ** 2
                if nv < 0.0:
                    total_cost += 0.4 * abs(nv)

                # 动态预测障碍排斥势垒
                t_sec = (t + 1) * dt
                for ox, oy, ovx, ovy in mppi_obs:
                    px = ox + ovx * t_sec
                    py = oy + ovy * t_sec
                    clr = math.hypot(rx - px, ry - py)
                    if clr < cfg.safety_margin_m:
                        pen = cfg.safety_margin_m - clr
                        total_cost += 45.0 + 120.0 * pen * pen
                    elif clr < (cfg.safety_margin_m + 0.30):
                        total_cost += 3.5 / max(0.05, clr - cfg.safety_margin_m + 0.08)

                prev_v, prev_w = nv, nw

            total_cost += 4.5 * math.hypot(gx - rx, gy - ry)
            rollouts.append(traj_u)
            costs.append(total_cost)

        # Boltzmann Softmax 权重融合连续最优 Action Chunk
        min_cost = min(costs)
        inv_temp = 1.0 / max(0.05, cfg.temperature)
        weights = [math.exp(-(c - min_cost) * inv_temp) for c in costs]
        w_sum = sum(weights) or 1.0
        norm_w = [w / w_sum for w in weights]

        nom_chunk: list[tuple[float, float]] = []
        for t in range(h_steps):
            sv = sum(norm_w[k] * rollouts[k][t][0] for k in range(cfg.num_rollouts))
            sw = sum(norm_w[k] * rollouts[k][t][1] for k in range(cfg.num_rollouts))
            nom_chunk.append((_clamp(sv, vx_lo, vx_hi), _clamp(sw, -cfg.wz_max_rad_s, cfg.wz_max_rad_s)))

        # 逐拍过 2D 动态 ZCBF QP 安全护栏认证整条 Action Chunk
        safe_steps: list[tuple[float, float]] = []
        rx, ry, rth = 0.0, 0.0, 0.0
        step0_dec = None
        cbf_stopped_tail = False
        for t, (nv, nw) in enumerate(nom_chunk):
            if cbf_stopped_tail:
                safe_steps.append((0.0, 0.0))
                continue
            t_sec = t * dt
            prop_obs = [
                DynamicObstacle(
                    o.x_m + o.vx_m_s * t_sec,
                    o.y_m + o.vy_m_s * t_sec,
                    o.vx_m_s,
                    o.vy_m_s,
                    o.radius_m,
                )
                for o in cbf_obs
            ]
            dec = self._cbf.filter_command(rx, ry, rth, nv, nw, prop_obs)
            if t == 0:
                step0_dec = dec
                if not dec.feasible:
                    return self._fail_closed_chunk(now_ms, scan, goal, dec.reason, dec.min_h, t0)
            if not dec.feasible:
                safe_steps.append((0.0, 0.0))
                cbf_stopped_tail = True
                continue
            safe_steps.append((round(dec.vx_m_s, 4), round(dec.wz_rad_s, 4)))
            rth = _normalize_angle(rth + dec.wz_rad_s * dt)
            rx += dec.vx_m_s * math.cos(rth) * dt
            ry += dec.vx_m_s * math.sin(rth) * dt

        assert step0_dec is not None
        nom_v0, nom_w0 = nom_chunk[0]
        return ContinuousActionChunk(
            created_ts_ms=now_ms,
            dt_ms=int(round(dt * 1000.0)),
            steps=tuple(safe_steps),
            nominal_v0_m_s=round(nom_v0, 4),
            nominal_w0_rad_s=round(nom_w0, 4),
            cbf_safe_v0_m_s=safe_steps[0][0],
            cbf_safe_w0_rad_s=safe_steps[0][1],
            cbf_intervened=step0_dec.intervened,
            cbf_reason=step0_dec.reason,
            min_h=step0_dec.min_h,
            goal_mode=goal.mode,
            target_point_2d=(round(gx, 3), round(gy, 3)),
            active_target_id=active_tid,
            min_dist_m=scan.min_dist_m,
            forward_min_dist_m=scan.forward_min_dist_m,
            solve_ms=round((time.perf_counter() - t0) * 1000.0, 3),
        )
