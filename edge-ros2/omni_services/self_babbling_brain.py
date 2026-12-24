"""零手量四阶段自探索控制器（道成肉身：BASELINE -> ORTHOGONAL_BABBLE -> VALIDATE -> CLOSED_LOOP）。

核心物理防崩护栏（拒绝瞎猜与开环乱甩）：
  1. 直接复用 experiments/m3_tentacle_koopman/koopman_mpc.py 的 RecursiveKoopmanMPC，
     以相对 zero_pos 的安全 tick 空间作为无量纲输入，无需手量绕线轮半径或触手长度；
  2. 绳索松弛死区过滤：电机动了但尖端位移 < 2σ 视觉噪底的样本标记 deadzone_skipped，严禁污染 RLS；
  3. 留出集预测 RMSE 门禁：样本不足或预测精度不达标时诚实停在 UNDERDETERMINED，绝不盲目进闭环；
  4. 触觉/负载残差柔顺退让：碰到硬物时平滑回退而非继续硬顶。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

from experiments.m3_tentacle_koopman.koopman_mpc import RecursiveKoopmanMPC

from .contracts import (
    ActionChunkCmd,
    BabbleDiagnostics,
    BabbleStage,
    BodyTelemetry,
    TactileFrame,
    TipObservation,
)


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
    babble_min_act_ticks: float = 20.0
    deadzone_sigma_mult: float = 2.0
    min_noise_floor_m: float = 0.002
    min_valid_samples: int = 9
    max_val_rmse_m: float = 0.025
    compliance_retreat_frac: float = 0.45
    dt_ms: int = 100
    horizon: int = 4


class SelfBabblingBrain:
    """进程内 SOA 自探索 + 在线递归 Koopman-MPC 控制器（零第三方依赖）。"""

    def __init__(self, cfg: BabbleConfig | None = None) -> None:
        self.cfg = cfg if cfg is not None else BabbleConfig()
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
            max_pull_mm=self.scale_ticks,
            max_step_mm=max(30.0, self.scale_ticks * 0.25),
            ws_max_radius_m=1.50,
            ws_min_z_m=0.20,
        )
        self.stage = BabbleStage.BASELINE
        self.reason = "AWAITING_BASELINE"
        self._baseline_pts: list[tuple[float, float, float]] = []
        self._noise_sigma_m = self.cfg.min_noise_floor_m
        self._babble_plan = self._build_orthogonal_plan()
        self._babble_idx = 0
        self._val_rmse_m: float | None = None

        self.valid_samples = 0
        self.deadzone_skipped = 0
        self._val_transitions: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]] = []
        self._prev_obs: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]] | None = None
        self._last_cmd_ticks: tuple[int, ...] = self.cfg.zero_pos
        self._chunk_seq = 0
        self._goal_xyz: tuple[float, float, float] | None = None

    def _build_orthogonal_plan(self) -> list[tuple[int, ...]]:
        """生成低幅正交激励序列：逐轴正/负/归零 + 小幅双轴联动，避免单次拉满崩线。"""
        amp = self.cfg.babble_amp_ticks
        zero = list(self.cfg.zero_pos)
        plan: list[tuple[int, ...]] = []
        for axis in range(self.cfg.dof_count):
            for delta in (amp, 0, -amp, 0):
                vec = zero[:]
                vec[axis] = self._clamp_axis(axis, zero[axis] + delta)
                plan.append(tuple(vec))
        # 对角耦合激励（提升高维辨识矩阵条件数）
        if self.cfg.dof_count >= 2:
            for s0, s1 in ((amp // 2, amp // 2), (0, 0), (-amp // 2, amp // 2), (0, 0)):
                vec = zero[:]
                vec[0] = self._clamp_axis(0, zero[0] + s0)
                vec[1] = self._clamp_axis(1, zero[1] + s1)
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

    def diagnostics(self) -> BabbleDiagnostics:
        return BabbleDiagnostics(
            stage=self.stage,
            valid_samples=self.valid_samples,
            deadzone_skipped=self.deadzone_skipped,
            noise_sigma_m=round(self._noise_sigma_m, 6),
            val_rmse_m=None if self._val_rmse_m is None else round(self._val_rmse_m, 6),
            reason=self.reason,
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
        self._last_cmd_ticks = steps[0]
        return ActionChunkCmd(
            chunk_id=self._chunk_seq,
            issued_ms=now_ms,
            dt_ms=self.cfg.dt_ms,
            dof_count=self.cfg.dof_count,
            req_state=req_state,
            steps=tuple(steps),
        )

    def step(
        self,
        now_ms: int,
        body: BodyTelemetry | None,
        tip: TipObservation | None,
        tactile: TactileFrame | None,
    ) -> ActionChunkCmd:
        cur_pos = body.pos_vec if (body is not None and len(body.pos_vec) >= self.cfg.dof_count) else self._last_cmd_ticks
        cur_rel = self._rel_ticks(cur_pos)
        in_contact = bool((tactile is not None and tactile.contact_detected) or (body is not None and body.contact_detected))

        if self.stage == BabbleStage.BASELINE:
            if tip is not None:
                self._baseline_pts.append(tip.xyz_m)
            if len(self._baseline_pts) >= self.cfg.baseline_samples:
                n = float(len(self._baseline_pts))
                mean = tuple(sum(p[i] for p in self._baseline_pts) / n for i in range(3))
                var = sum(_dist3(p, mean) ** 2 for p in self._baseline_pts) / n
                self._noise_sigma_m = max(self.cfg.min_noise_floor_m, math.sqrt(var))
                self.stage = BabbleStage.ORTHOGONAL_BABBLE
                self.reason = "BABBLING"
            return self._emit_chunk(now_ms, self.cfg.zero_pos, req_state=2)

        if self.stage == BabbleStage.ORTHOGONAL_BABBLE:
            if self._prev_obs is not None and tip is not None:
                prev_pos, prev_vel, prev_q, prev_dq, cmd_q = self._prev_obs
                act_norm = math.sqrt(sum((cmd_q[i] - prev_q[i]) ** 2 for i in range(3)))
                tip_move = _dist3(tip.xyz_m, prev_pos)
                deadzone_thresh = self.cfg.deadzone_sigma_mult * self._noise_sigma_m

                if in_contact:
                    self.deadzone_skipped += 1
                elif act_norm >= self.cfg.babble_min_act_ticks and tip_move < deadzone_thresh:
                    # 绳索松弛/机械死区：舵机转了但尖端没动，丢弃以防毒化 Koopman 控制矩阵 B
                    self.deadzone_skipped += 1
                else:
                    next_vel = tuple((tip.xyz_m[i] - prev_pos[i]) * (1000.0 / self.cfg.dt_ms) for i in range(3))
                    if self.valid_samples > 0 and (self.valid_samples % 4 == 3) and len(self._val_transitions) < 6:
                        self._val_transitions.append((prev_pos, prev_vel, prev_q, prev_dq, cmd_q, tip.xyz_m))
                    else:
                        self.mpc.observe_transition(prev_pos, prev_vel, prev_q, prev_dq, cmd_q, tip.xyz_m, next_vel, cur_rel)
                    self.valid_samples += 1

            if self._babble_idx >= len(self._babble_plan):
                self.stage = BabbleStage.VALIDATE
                return self._validate_and_decide(now_ms)

            target_ticks = self._babble_plan[self._babble_idx]
            self._babble_idx += 1
            if tip is not None:
                prev_pos_cur = self._prev_obs[0] if self._prev_obs is not None else tip.xyz_m
                vel_cur = tuple((tip.xyz_m[i] - prev_pos_cur[i]) * (1000.0 / self.cfg.dt_ms) for i in range(3))
                prev_dq_cur = tuple(cur_rel[i] - self._prev_obs[2][i] for i in range(3)) if self._prev_obs is not None else (0.0, 0.0, 0.0)
                self._prev_obs = (tip.xyz_m, vel_cur, cur_rel, prev_dq_cur, self._rel_ticks(target_ticks))
            return self._emit_chunk(now_ms, target_ticks, req_state=2)

        if self.stage == BabbleStage.VALIDATE:
            return self._validate_and_decide(now_ms)

        if self.stage == BabbleStage.UNDERDETERMINED:
            return self._emit_chunk(now_ms, self.cfg.zero_pos, req_state=1)

        # Stage 3: CLOSED_LOOP
        if in_contact:
            # 触觉/负载柔顺退让：平滑向安全零位收力，严禁继续硬顶
            frac = self.cfg.compliance_retreat_frac
            retreat = tuple(
                self._clamp_axis(i, int(round(cur_pos[i] * (1.0 - frac) + self.cfg.zero_pos[i] * frac)))
                for i in range(self.cfg.dof_count)
            )
            self.reason = "CONTACT_COMPLIANCE_RETREAT"
            return self._emit_chunk(now_ms, retreat, req_state=2)

        if tip is None or self._goal_xyz is None:
            self.reason = "HOLD_NO_GOAL_OR_TIP"
            return self._emit_chunk(now_ms, cur_pos, req_state=2)

        # 闭环在线持续修正模型
        if self._prev_obs is not None:
            prev_pos, prev_vel, prev_q, prev_dq, cmd_q = self._prev_obs
            next_vel = tuple((tip.xyz_m[i] - prev_pos[i]) * (1000.0 / self.cfg.dt_ms) for i in range(3))
            self.mpc.observe_transition(prev_pos, prev_vel, prev_q, prev_dq, cmd_q, tip.xyz_m, next_vel, cur_rel)
            vel_now = next_vel
            dq_now = tuple(cur_rel[i] - prev_q[i] for i in range(3))
        else:
            vel_now = (0.0, 0.0, 0.0)
            dq_now = (0.0, 0.0, 0.0)

        cmd_rel = self.mpc.compute_cmd(self._goal_xyz, tip.xyz_m, vel_now, cur_rel, dq_now, contact_detected=False)
        target_ticks = self._abs_ticks(cmd_rel)
        self._prev_obs = (tip.xyz_m, vel_now, cur_rel, dq_now, self._rel_ticks(target_ticks))
        self.reason = "CLOSED_LOOP_TRACKING"
        return self._emit_chunk(now_ms, target_ticks, req_state=2)

    def _validate_and_decide(self, now_ms: int) -> ActionChunkCmd:
        if self.valid_samples < self.cfg.min_valid_samples or not self._val_transitions:
            self.stage = BabbleStage.UNDERDETERMINED
            self.reason = f"INSUFFICIENT_SAMPLES({self.valid_samples}<{self.cfg.min_valid_samples})"
            return self._emit_chunk(now_ms, self.cfg.zero_pos, req_state=1)

        sq_errs: list[float] = []
        for prev_pos, prev_vel, prev_q, prev_dq, cmd_q, actual_next in self._val_transitions:
            pred = self.mpc.predict_next_tip(prev_pos, prev_vel, prev_q, prev_dq, cmd_q)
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
