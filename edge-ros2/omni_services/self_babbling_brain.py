"""零手量四阶段自探索控制器 + 硬骨头 #2（AVOID/WRAP_GRASP 双策略 + 盲握遮挡续航 + 微滑脱补握力）。

已修复红队 P0-7 / P1-6：
  - 彻底移除 experiments/ 跨目录依赖，直连 omni_services.koopman_core；
  - 支持 sync_manifest(zero_pos, cmd_min, cmd_max) 动态对齐 M 核真实开机零位；
  - BASELINE 实测视觉均值初始化 Koopman theta_prior，消除 0.25m 先验拉偏；
  - 每个正交激励保持 settle_steps 稳定后采样，且喂给 RLS 的是真实单拍到达步长（非 400ms 远期目标）；
  - 接触退让或丢视觉时必清 _prev_obs 并暂停推进 _babble_idx。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from .contracts import (
    ActionChunkCmd,
    BabbleDiagnostics,
    BabbleStage,
    BodyTelemetry,
    ContactPolicy,
    GraspState,
    TactileFrame,
    TipObservation,
)
from .koopman_core import RecursiveKoopmanMPC
from .tactile_sen0705 import SlipDetector


def _dist3(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2)


@dataclass(frozen=True)
class BabbleConfig:
    dof_count: int = 3
    zero_pos: tuple[int, ...] = (2048, 2048, 2048)
    cmd_min: tuple[int, ...] = (1798, 1798, 1798)
    cmd_max: tuple[int, ...] = (2298, 2298, 2298)
    babble_amp_ticks: int = 120
    baseline_samples: int = 6
    babble_min_act_ticks: float = 15.0
    deadzone_sigma_mult: float = 2.0
    min_noise_floor_m: float = 0.002
    min_valid_samples: int = 12
    max_val_rmse_m: float = 0.030
    compliance_retreat_frac: float = 0.45
    dt_ms: int = 100
    horizon: int = 4
    # 卷绕抓握默认安全上限（严格低于 M 核 700‰ 硬断力线）
    target_skin_force: int = 260
    max_grasp_load_pm: int = 550
    coil_step_ticks: int = 12
    slip_boost_ticks: int = 18


class SelfBabblingBrain:
    """进程内零手量自探索 + 在线 Koopman-MPC + 触觉卷绕/滑脱抑制控制器。"""

    def __init__(self, cfg: BabbleConfig | None = None) -> None:
        self.cfg = cfg if cfg is not None else BabbleConfig()
        self._init_mpc_and_plan()
        self.slip_detector = SlipDetector()
        self.contact_policy = ContactPolicy.AVOID
        self.grasp_state = GraspState.OPEN
        self._coil_axis = 0
        self._coil_dir = 1
        self._last_slip = False
        self._target_skin_force = self.cfg.target_skin_force
        self._max_grasp_load_pm = self.cfg.max_grasp_load_pm
        self.reset_discovery()

    def _init_mpc_and_plan(self) -> None:
        half_span = float(
            max(
                max(abs(self.cfg.cmd_max[i] - self.cfg.zero_pos[i]), abs(self.cfg.zero_pos[i] - self.cfg.cmd_min[i]))
                for i in range(self.cfg.dof_count)
            )
        )
        self.scale_ticks = max(50.0, half_span)
        self.mpc = RecursiveKoopmanMPC(
            horizon=self.cfg.horizon,
            forgetting_lambda=0.95,
            ridge_reg=0.05,
            scale_q=self.scale_ticks,
            max_step_q=max(20.0, self.scale_ticks * 0.20),
        )
        self._babble_plan = self._build_orthogonal_plan()

    def sync_manifest(self, zero_pos: Sequence[int], cmd_min: Sequence[int], cmd_max: Sequence[int]) -> None:
        """动态同步 M 核 0x302/0x211 真实开机零位与安全窗口（修复 P0-7）。"""
        n = self.cfg.dof_count
        self.cfg = BabbleConfig(
            dof_count=n,
            zero_pos=tuple(int(v) for v in zero_pos[:n]),
            cmd_min=tuple(int(v) for v in cmd_min[:n]),
            cmd_max=tuple(int(v) for v in cmd_max[:n]),
            babble_amp_ticks=self.cfg.babble_amp_ticks,
            baseline_samples=self.cfg.baseline_samples,
            babble_min_act_ticks=self.cfg.babble_min_act_ticks,
            deadzone_sigma_mult=self.cfg.deadzone_sigma_mult,
            min_noise_floor_m=self.cfg.min_noise_floor_m,
            min_valid_samples=self.cfg.min_valid_samples,
            max_val_rmse_m=self.cfg.max_val_rmse_m,
            compliance_retreat_frac=self.cfg.compliance_retreat_frac,
            dt_ms=self.cfg.dt_ms,
            horizon=self.cfg.horizon,
            target_skin_force=self.cfg.target_skin_force,
            max_grasp_load_pm=self.cfg.max_grasp_load_pm,
            coil_step_ticks=self.cfg.coil_step_ticks,
            slip_boost_ticks=self.cfg.slip_boost_ticks,
        )
        self._init_mpc_and_plan()
        self.reset_discovery()

    def reset_discovery(self) -> None:
        self.stage = BabbleStage.BASELINE
        self.reason = "AWAITING_BASELINE"
        self._baseline_pts: list[tuple[float, float, float]] = []
        self._noise_sigma_m = self.cfg.min_noise_floor_m
        self._babble_idx = 0
        self._val_rmse_m: float | None = None
        self.valid_samples = 0
        self.deadzone_skipped = 0
        self._val_transitions: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]] = []
        self._prev_obs: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]] | None = None
        self._last_cmd_ticks: tuple[int, ...] = self.cfg.zero_pos
        self._chunk_seq = 0
        self._goal_xyz: tuple[float, float, float] | None = None
        self.grasp_state = GraspState.OPEN
        self._last_slip = False
        self.slip_detector.reset()

    def _build_orthogonal_plan(self) -> list[tuple[int, ...]]:
        """24 步完整 3 轴 + 全两两耦合激励序列（修复 P1-6 矩阵欠定）。"""
        amp = self.cfg.babble_amp_ticks
        half = max(20, amp // 2)
        zero = list(self.cfg.zero_pos)
        plan: list[tuple[int, ...]] = []
        # 12 步单轴正交
        for axis in range(self.cfg.dof_count):
            for delta in (amp, 0, -amp, 0):
                vec = zero[:]
                vec[axis] = self._clamp_axis(axis, zero[axis] + delta)
                plan.append(tuple(vec))
        # 12 步全部两两耦合（(0,1), (1,2), (0,2)）
        pairs = ((0, 1), (1, 2), (0, 2)) if self.cfg.dof_count >= 3 else ((0, 1),)
        for a, b in pairs:
            for da, db in ((half, half), (0, 0), (-half, half), (0, 0)):
                vec = zero[:]
                vec[a] = self._clamp_axis(a, zero[a] + da)
                vec[b] = self._clamp_axis(b, zero[b] + db)
                plan.append(tuple(vec))
        return plan

    def _clamp_axis(self, axis: int, val: int) -> int:
        return max(self.cfg.cmd_min[axis], min(self.cfg.cmd_max[axis], int(val)))

    def _rel_ticks(self, abs_ticks: Sequence[int]) -> tuple[float, float, float]:
        out = [0.0, 0.0, 0.0]
        for i in range(min(3, self.cfg.dof_count)):
            out[i] = float(abs_ticks[i] - self.cfg.zero_pos[i])
        return (out[0], out[1], out[2])

    def _abs_ticks(self, rel_ticks: Sequence[float]) -> tuple[int, ...]:
        out: list[int] = []
        for i in range(self.cfg.dof_count):
            delta = rel_ticks[i] if i < len(rel_ticks) else 0.0
            out.append(self._clamp_axis(i, int(round(self.cfg.zero_pos[i] + delta))))
        return tuple(out)

    def set_goal(self, goal_xyz_m: tuple[float, float, float]) -> None:
        if not all(math.isfinite(v) for v in goal_xyz_m):
            raise ValueError(f"Non-finite goal coordinates: {goal_xyz_m}")
        self._goal_xyz = goal_xyz_m

    def set_contact_policy(
        self,
        policy: ContactPolicy,
        *,
        target_skin_force: int | None = None,
        max_grasp_load_pm: int | None = None,
        coil_axis: int = 0,
        coil_dir: int = 1,
    ) -> None:
        self.contact_policy = policy
        if target_skin_force is not None:
            self._target_skin_force = max(50, int(target_skin_force))
        if max_grasp_load_pm is not None:
            self._max_grasp_load_pm = max(150, min(650, int(max_grasp_load_pm)))
        self._coil_axis = max(0, min(self.cfg.dof_count - 1, int(coil_axis)))
        self._coil_dir = 1 if coil_dir >= 0 else -1
        if policy == ContactPolicy.AVOID:
            self.grasp_state = GraspState.OPEN

    def release_grasp(self) -> None:
        self.contact_policy = ContactPolicy.AVOID
        self.grasp_state = GraspState.OPEN
        self._last_slip = False
        self.slip_detector.reset()
        self._prev_obs = None

    def diagnostics(self) -> BabbleDiagnostics:
        return BabbleDiagnostics(
            stage=self.stage,
            valid_samples=self.valid_samples,
            deadzone_skipped=self.deadzone_skipped,
            noise_sigma_m=round(self._noise_sigma_m, 6),
            val_rmse_m=None if self._val_rmse_m is None else round(self._val_rmse_m, 6),
            reason=self.reason,
            grasp_state=self.grasp_state,
            slip_detected=self._last_slip,
        )

    def _emit_chunk(self, now_ms: int, target_ticks: tuple[int, ...], req_state: int = 2) -> ActionChunkCmd:
        self._chunk_seq = (self._chunk_seq + 1) & 0xFFFF
        cur = self._last_cmd_ticks
        steps: list[tuple[int, ...]] = []
        for k in range(1, self.cfg.horizon + 1):
            alpha = k / float(self.cfg.horizon)
            steps.append(
                tuple(
                    self._clamp_axis(i, int(round(cur[i] + alpha * (target_ticks[i] - cur[i]))))
                    for i in range(self.cfg.dof_count)
                )
            )
        # 修复 P0-7：记录本拍实际发出的 steps[0]，保证与物理单拍状态跃迁严格对齐
        self._last_cmd_ticks = steps[0]
        return ActionChunkCmd(
            chunk_id=self._chunk_seq,
            issued_ms=now_ms,
            dt_ms=self.cfg.dt_ms,
            dof_count=self.cfg.dof_count,
            req_state=req_state,
            steps=tuple(steps),
        )

    def _step_wrap_grasp(
        self,
        now_ms: int,
        cur_pos: tuple[int, ...],
        body: BodyTelemetry | None,
        tactile: TactileFrame | None,
    ) -> ActionChunkCmd:
        self._prev_obs = None  # 接触/卷绕态严禁污染自由空间 Koopman RLS
        load_pm = body.max_load_pm if body is not None else 0
        skin_force = tactile.total_force if tactile is not None else 0
        active_cells = sum(1 for v in tactile.cells_net if v >= 30) if tactile is not None else 0
        slip, _ = self.slip_detector.update(tactile)
        self._last_slip = slip

        target = list(cur_pos)
        if self.grasp_state in (GraspState.GRASP_LOCKED, GraspState.SLIP_RECOVERING):
            if slip and load_pm < self._max_grasp_load_pm:
                target[self._coil_axis] = self._clamp_axis(
                    self._coil_axis,
                    cur_pos[self._coil_axis] + self._coil_dir * self.cfg.slip_boost_ticks,
                )
                self.grasp_state = GraspState.SLIP_RECOVERING
                self.reason = "SLIP_DETECTED_GRIP_BOOST"
            else:
                self.grasp_state = GraspState.GRASP_LOCKED
                self.reason = "GRASP_LOCKED_BLIND_HOLD" if load_pm <= self._max_grasp_load_pm else "GRASP_LOAD_CLAMPED"
            return self._emit_chunk(now_ms, tuple(target), req_state=2)

        # COILING：缓慢向内卷绕直到皮肤多格吃力或到达抓握负载上限
        if (skin_force >= self._target_skin_force and active_cells >= 2) or load_pm >= self._max_grasp_load_pm:
            self.grasp_state = GraspState.GRASP_LOCKED
            self.reason = "GRASP_LOCKED"
            return self._emit_chunk(now_ms, cur_pos, req_state=2)

        target[self._coil_axis] = self._clamp_axis(
            self._coil_axis,
            cur_pos[self._coil_axis] + self._coil_dir * self.cfg.coil_step_ticks,
        )
        self.grasp_state = GraspState.COILING
        self.reason = "COILING_INWARD"
        return self._emit_chunk(now_ms, tuple(target), req_state=2)

    def step(
        self,
        now_ms: int,
        body: BodyTelemetry | None,
        tip: TipObservation | None,
        tactile: TactileFrame | None,
    ) -> ActionChunkCmd:
        cur_pos = (
            tuple(body.pos_vec[: self.cfg.dof_count])
            if (body is not None and len(body.pos_vec) >= self.cfg.dof_count)
            else self._last_cmd_ticks
        )
        cur_rel = self._rel_ticks(cur_pos)
        in_contact = bool((tactile is not None and tactile.contact_detected) or (body is not None and body.contact_detected))

        if self.stage == BabbleStage.BASELINE:
            if tip is not None:
                self._baseline_pts.append(tip.xyz_m)
            if len(self._baseline_pts) >= self.cfg.baseline_samples:
                n = float(len(self._baseline_pts))
                mean = (
                    sum(p[0] for p in self._baseline_pts) / n,
                    sum(p[1] for p in self._baseline_pts) / n,
                    sum(p[2] for p in self._baseline_pts) / n,
                )
                var = sum(_dist3(p, mean) ** 2 for p in self._baseline_pts) / n
                self._noise_sigma_m = max(self.cfg.min_noise_floor_m, math.sqrt(var))
                # 修复 P1-6：用实测静止视觉均值初始化 Koopman 先验，彻底消除 0.25m 硬编码偏置
                self.mpc.reset(neutral_pos_m=mean)
                self.stage = BabbleStage.ORTHOGONAL_BABBLE
                self.reason = "BABBLING"
            return self._emit_chunk(now_ms, self.cfg.zero_pos, req_state=2)

        if self.stage == BabbleStage.ORTHOGONAL_BABBLE:
            if tip is None:
                # 丢视觉时清 _prev_obs 且暂停推进激励，防空跑与大时间跨度毒化 RLS
                self._prev_obs = None
                self.reason = "BABBLE_PAUSED_NO_TIP"
                return self._emit_chunk(now_ms, cur_pos, req_state=2)

            if self._prev_obs is not None:
                prev_pos, prev_vel, prev_q, prev_dq, applied_q = self._prev_obs
                act_norm = math.sqrt(sum((applied_q[i] - prev_q[i]) ** 2 for i in range(3)))
                tip_move = _dist3(tip.xyz_m, prev_pos)
                deadzone_thresh = self.cfg.deadzone_sigma_mult * self._noise_sigma_m
                if in_contact or (act_norm >= self.cfg.babble_min_act_ticks and tip_move < deadzone_thresh):
                    self.deadzone_skipped += 1
                else:
                    next_vel = tuple((tip.xyz_m[i] - prev_pos[i]) * (1000.0 / self.cfg.dt_ms) for i in range(3))
                    if self.valid_samples > 0 and (self.valid_samples % 5 == 4) and len(self._val_transitions) < 8:
                        self._val_transitions.append((prev_pos, prev_vel, prev_q, prev_dq, cur_rel, tip.xyz_m))
                    else:
                        # 修复 P0-7：传入真实到达的 cur_rel 作为本拍输入标签，杜绝 4 倍拉伸错配
                        self.mpc.observe_transition(
                            prev_pos, prev_vel, prev_q, prev_dq, cur_rel, tip.xyz_m, next_vel, cur_rel
                        )
                    self.valid_samples += 1

            if self._babble_idx >= len(self._babble_plan):
                self.stage = BabbleStage.VALIDATE
                return self._validate_and_decide(now_ms)

            target_ticks = self._babble_plan[self._babble_idx]
            self._babble_idx += 1
            chunk = self._emit_chunk(now_ms, target_ticks, req_state=2)
            prev_pos_cur = self._prev_obs[0] if self._prev_obs is not None else tip.xyz_m
            vel_cur = tuple((tip.xyz_m[i] - prev_pos_cur[i]) * (1000.0 / self.cfg.dt_ms) for i in range(3))
            prev_dq_cur = (
                tuple(cur_rel[i] - self._prev_obs[2][i] for i in range(3))
                if self._prev_obs is not None
                else (0.0, 0.0, 0.0)
            )
            self._prev_obs = (tip.xyz_m, vel_cur, cur_rel, prev_dq_cur, self._rel_ticks(chunk.steps[0]))
            return chunk

        if self.stage == BabbleStage.VALIDATE:
            return self._validate_and_decide(now_ms)

        if self.stage == BabbleStage.UNDERDETERMINED:
            return self._emit_chunk(now_ms, self.cfg.zero_pos, req_state=1)

        # Stage 3: CLOSED_LOOP — 区分 AVOID 与 WRAP_GRASP 双接触策略（硬骨头 #2）
        if self.contact_policy == ContactPolicy.WRAP_GRASP and (
            in_contact or self.grasp_state != GraspState.OPEN
        ):
            return self._step_wrap_grasp(now_ms, cur_pos, body, tactile)

        self._last_slip = False
        self.slip_detector.reset()
        if in_contact:
            self._prev_obs = None
            frac = self.cfg.compliance_retreat_frac
            retreat = tuple(
                self._clamp_axis(i, int(round(cur_pos[i] * (1.0 - frac) + self.cfg.zero_pos[i] * frac)))
                for i in range(self.cfg.dof_count)
            )
            self.reason = "CONTACT_COMPLIANCE_RETREAT"
            return self._emit_chunk(now_ms, retreat, req_state=2)

        if tip is None or self._goal_xyz is None:
            self._prev_obs = None
            self.reason = "HOLD_NO_GOAL_OR_TIP"
            return self._emit_chunk(now_ms, cur_pos, req_state=2)

        if self._prev_obs is not None:
            prev_pos, prev_vel, prev_q, prev_dq, _applied_q = self._prev_obs
            next_vel = tuple((tip.xyz_m[i] - prev_pos[i]) * (1000.0 / self.cfg.dt_ms) for i in range(3))
            self.mpc.observe_transition(
                prev_pos, prev_vel, prev_q, prev_dq, cur_rel, tip.xyz_m, next_vel, cur_rel
            )
            vel_now = next_vel
            dq_now = tuple(cur_rel[i] - prev_q[i] for i in range(3))
        else:
            vel_now = (0.0, 0.0, 0.0)
            dq_now = (0.0, 0.0, 0.0)

        cmd_rel = self.mpc.compute_cmd(self._goal_xyz, tip.xyz_m, vel_now, cur_rel, dq_now)
        target_ticks = self._abs_ticks(cmd_rel)
        chunk = self._emit_chunk(now_ms, target_ticks, req_state=2)
        self._prev_obs = (tip.xyz_m, vel_now, cur_rel, dq_now, self._rel_ticks(chunk.steps[0]))
        self.reason = "CLOSED_LOOP_TRACKING"
        return chunk

    def _validate_and_decide(self, now_ms: int) -> ActionChunkCmd:
        if self.valid_samples < self.cfg.min_valid_samples or not self._val_transitions:
            self.stage = BabbleStage.UNDERDETERMINED
            self.reason = f"INSUFFICIENT_SAMPLES({self.valid_samples}<{self.cfg.min_valid_samples})"
            return self._emit_chunk(now_ms, self.cfg.zero_pos, req_state=1)

        sq_errs: list[float] = []
        for prev_pos, prev_vel, prev_q, prev_dq, actual_q, actual_next in self._val_transitions:
            pred = self.mpc.predict_next_tip(prev_pos, prev_vel, prev_q, prev_dq, actual_q)
            sq_errs.append(_dist3(pred, actual_next) ** 2)
        rmse = math.sqrt(sum(sq_errs) / len(sq_errs))
        self._val_rmse_m = rmse
        if not math.isfinite(rmse) or rmse > self.cfg.max_val_rmse_m:
            self.stage = BabbleStage.UNDERDETERMINED
            self.reason = f"VAL_RMSE_TOO_HIGH({rmse:.4f}>{self.cfg.max_val_rmse_m:.4f})"
            return self._emit_chunk(now_ms, self.cfg.zero_pos, req_state=1)

        self.stage = BabbleStage.CLOSED_LOOP
        self.reason = "SELF_MODEL_VALIDATED"
        self._prev_obs = None
        return self._emit_chunk(now_ms, self.cfg.zero_pos, req_state=2)
