"""独立的纯标准库在线递归 Koopman-MPC 核心（迁入 edge-ros2/omni_services/，零跨目录依赖）。

修复 P1-6：支持 neutral_pos_m 动态初始化，消除硬编码 z_neutral=0.25m 对 GS130W 0.45~0.80m 场景的拉偏。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence

LIFT_DIM = 12
ACT_DIM = 3
PHI_DIM = LIFT_DIM + ACT_DIM


@dataclass(frozen=True)
class RolloutVerdict:
    feasible: bool
    min_z_m: float
    max_radius_m: float
    predicted_tip_seq: tuple[tuple[float, float, float], ...]
    reason: str


def _solve_linear(a_in: list[list[float]], b_in: list[float]) -> list[float]:
    n = len(b_in)
    a = [row[:] for row in a_in]
    b = b_in[:]
    for col in range(n):
        pivot = col
        max_abs = abs(a[col][col])
        for row in range(col + 1, n):
            cand = abs(a[row][col])
            if cand > max_abs:
                max_abs = cand
                pivot = row
        if max_abs < 1e-12:
            a[col][col] = 1e-12
            pivot = col
        if pivot != col:
            a[col], a[pivot] = a[pivot], a[col]
            b[col], b[pivot] = b[pivot], b[col]
        diag = a[col][col]
        for row in range(col + 1, n):
            factor = a[row][col] / diag
            if factor == 0.0:
                continue
            for j in range(col, n):
                a[row][j] -= factor * a[col][j]
            b[row] -= factor * b[col]
    x = [0.0] * n
    for row in range(n - 1, -1, -1):
        acc = b[row]
        for j in range(row + 1, n):
            acc -= a[row][j] * x[j]
        x[row] = acc / a[row][row]
    return x


def _mat_vec(mat: list[list[float]], vec: Sequence[float]) -> list[float]:
    return [sum(row[j] * vec[j] for j in range(len(vec))) for row in mat]


def lift_state(
    pos_m: tuple[float, float, float],
    vel_m_s: tuple[float, float, float],
    q_rel: tuple[float, float, float],
    dq_prev: tuple[float, float, float],
    scale_q: float = 250.0,
) -> list[float]:
    inv_q = 1.0 / max(1.0, scale_q)
    x, y, z = pos_m
    vx, vy, vz = vel_m_s
    return [
        1.0,
        x, y, z,
        vx, vy, vz,
        q_rel[0] * inv_q, q_rel[1] * inv_q, q_rel[2] * inv_q,
        x * x + y * y,
        (dq_prev[0] + dq_prev[1] + dq_prev[2]) * inv_q,
    ]


class RecursiveKoopmanMPC:
    """12 维升维在线遗忘正规方程 RLS Koopman 动力学 + H 步 MPC。"""

    def __init__(
        self,
        *,
        horizon: int = 4,
        forgetting_lambda: float = 0.95,
        ridge_reg: float = 0.04,
        scale_q: float = 250.0,
        max_step_q: float = 60.0,
        r_abs: float = 0.0008,
        r_du: float = 0.0015,
        neutral_pos_m: tuple[float, float, float] = (0.0, 0.0, 0.48),
    ) -> None:
        self.horizon = horizon
        self.forgetting_lambda = forgetting_lambda
        self.ridge_reg = ridge_reg
        self.scale_q = max(1.0, scale_q)
        self.max_step_q = max_step_q
        self.r_abs = r_abs
        self.r_du = r_du
        self.neutral_pos_m = neutral_pos_m
        self.reset(neutral_pos_m)

    def reset(self, neutral_pos_m: tuple[float, float, float] | None = None) -> None:
        if neutral_pos_m is not None:
            self.neutral_pos_m = neutral_pos_m
        self.theta_prior: list[list[float]] = [[0.0] * LIFT_DIM for _ in range(PHI_DIM)]
        for i in range(LIFT_DIM):
            self.theta_prior[i][i] = 0.55 if i in (1, 2, 3) else (1.0 if i == 0 else 0.35)
        self.theta_prior[0][1] = self.neutral_pos_m[0] * 0.45
        self.theta_prior[0][2] = self.neutral_pos_m[1] * 0.45
        self.theta_prior[0][3] = self.neutral_pos_m[2] * 0.45
        self.theta: list[list[float]] = [row[:] for row in self.theta_prior]
        self.gram: list[list[float]] = [[0.0] * PHI_DIM for _ in range(PHI_DIM)]
        self.cross: list[list[float]] = [[0.0] * LIFT_DIM for _ in range(PHI_DIM)]
        self.rls_updates = 0

    def _split_ab(self) -> tuple[list[list[float]], list[list[float]]]:
        a_mat = [[self.theta[c][r] for c in range(LIFT_DIM)] for r in range(LIFT_DIM)]
        b_mat = [[self.theta[LIFT_DIM + c][r] for c in range(ACT_DIM)] for r in range(LIFT_DIM)]
        return a_mat, b_mat

    def predict_next_tip(
        self,
        pos_m: tuple[float, float, float],
        vel_m_s: tuple[float, float, float],
        q_cur: tuple[float, float, float],
        dq_prev: tuple[float, float, float],
        cmd_q: tuple[float, float, float],
    ) -> tuple[float, float, float]:
        psi = lift_state(pos_m, vel_m_s, q_cur, dq_prev, self.scale_q)
        u = [max(-1.0, min(1.0, cmd_q[i] / self.scale_q)) for i in range(ACT_DIM)]
        phi = psi + u
        psi_next = [sum(self.theta[j][r] * phi[j] for j in range(PHI_DIM)) for r in range(LIFT_DIM)]
        return (psi_next[1], psi_next[2], psi_next[3])

    def observe_transition(
        self,
        prev_pos: tuple[float, float, float],
        prev_vel: tuple[float, float, float],
        prev_q: tuple[float, float, float],
        prev_dq: tuple[float, float, float],
        applied_q: tuple[float, float, float],
        next_pos: tuple[float, float, float],
        next_vel: tuple[float, float, float],
        next_q: tuple[float, float, float],
    ) -> None:
        if not (all(math.isfinite(v) for v in prev_pos) and all(math.isfinite(v) for v in next_pos)):
            return
        psi_k = lift_state(prev_pos, prev_vel, prev_q, prev_dq, self.scale_q)
        u_k = [max(-1.0, min(1.0, applied_q[i] / self.scale_q)) for i in range(ACT_DIM)]
        phi = psi_k + u_k
        dq_next = tuple(next_q[i] - prev_q[i] for i in range(3))
        psi_next = lift_state(next_pos, next_vel, next_q, dq_next, self.scale_q)

        lam = self.forgetting_lambda
        for i in range(PHI_DIM):
            fi = phi[i]
            row_g = self.gram[i]
            for j in range(PHI_DIM):
                row_g[j] = lam * row_g[j] + fi * phi[j]
            row_h = self.cross[i]
            for r in range(LIFT_DIM):
                row_h[r] = lam * row_h[r] + fi * psi_next[r]

        reg = self.ridge_reg
        a_reg = [row[:] for row in self.gram]
        for i in range(PHI_DIM):
            a_reg[i][i] += reg
        for r in range(LIFT_DIM):
            rhs = [self.cross[i][r] + reg * self.theta_prior[i][r] for i in range(PHI_DIM)]
            col_sol = _solve_linear(a_reg, rhs)
            for i in range(PHI_DIM):
                self.theta[i][r] = col_sol[i]
        self.rls_updates += 1

    def compute_cmd(
        self,
        target_xyz: tuple[float, float, float],
        pos_m: tuple[float, float, float],
        vel_m_s: tuple[float, float, float],
        q_cur: tuple[float, float, float],
        dq_prev: tuple[float, float, float],
    ) -> tuple[float, float, float]:
        h = self.horizon
        a_mat, b_mat = self._split_ab()
        psi0 = lift_state(pos_m, vel_m_s, q_cur, dq_prev, self.scale_q)

        a_powers: list[list[list[float]]] = [
            [[1.0 if i == j else 0.0 for j in range(LIFT_DIM)] for i in range(LIFT_DIM)]
        ]
        for _ in range(1, h):
            prev_p = a_powers[-1]
            a_powers.append(
                [
                    [sum(prev_p[i][m] * a_mat[m][j] for m in range(LIFT_DIM)) for j in range(LIFT_DIM)]
                    for i in range(LIFT_DIM)
                ]
            )

        out_dim = 3 * h
        ctrl_dim = ACT_DIM * h
        p_free = [0.0] * out_dim
        p_ref = [0.0] * out_dim
        psi_free = psi0[:]
        for k in range(h):
            psi_free = _mat_vec(a_mat, psi_free)
            psi_free[0] = 1.0
            p_free[3 * k] = psi_free[1]
            p_free[3 * k + 1] = psi_free[2]
            p_free[3 * k + 2] = psi_free[3]
            p_ref[3 * k] = target_xyz[0]
            p_ref[3 * k + 1] = target_xyz[1]
            p_ref[3 * k + 2] = target_xyz[2]

        s_u = [[0.0] * ctrl_dim for _ in range(out_dim)]
        for k in range(h):
            for j in range(k + 1):
                ap = a_powers[k - j]
                for out_r in range(3):
                    row_ap = ap[1 + out_r]
                    for act_c in range(ACT_DIM):
                        s_u[3 * k + out_r][ACT_DIM * j + act_c] = sum(
                            row_ap[m] * b_mat[m][act_c] for m in range(LIFT_DIM)
                        )

        q_w = (1.0, 1.0, 0.85)
        err = [p_ref[i] - p_free[i] for i in range(out_dim)]
        hess = [[0.0] * ctrl_dim for _ in range(ctrl_dim)]
        grad = [0.0] * ctrl_dim
        for i in range(ctrl_dim):
            for j in range(ctrl_dim):
                acc = 0.0
                for k in range(out_dim):
                    acc += s_u[k][i] * q_w[k % 3] * s_u[k][j]
                hess[i][j] = acc
            hess[i][i] += self.r_abs
            grad[i] = sum(s_u[k][i] * q_w[k % 3] * err[k] for k in range(out_dim))

        u_prev = [q_cur[c] / self.scale_q for c in range(ACT_DIM)]
        for k in range(h):
            for c in range(ACT_DIM):
                idx = ACT_DIM * k + c
                hess[idx][idx] += self.r_du
                if k == 0:
                    grad[idx] += self.r_du * u_prev[c]
                else:
                    prev_idx = idx - ACT_DIM
                    hess[idx][prev_idx] -= self.r_du
                    hess[prev_idx][idx] -= self.r_du
                    hess[prev_idx][prev_idx] += self.r_du

        u_opt = _solve_linear(hess, grad)
        out: list[float] = []
        for c in range(ACT_DIM):
            raw = max(-self.scale_q, min(self.scale_q, u_opt[c] * self.scale_q))
            delta = max(-self.max_step_q, min(self.max_step_q, raw - q_cur[c]))
            out.append(max(-self.scale_q, min(self.scale_q, q_cur[c] + delta)))
        return (out[0], out[1], out[2])

    def rollout_check(
        self,
        pos_m: tuple[float, float, float],
        vel_m_s: tuple[float, float, float],
        q_cur: tuple[float, float, float],
        dq_prev: tuple[float, float, float],
        target_xyz: tuple[float, float, float],
        *,
        steps: int = 4,
        min_z_m: float = 0.20,
        max_z_m: float = 1.20,
        max_radius_m: float = 0.35,
    ) -> RolloutVerdict:
        """执行前 Koopman 世界模型快速推演（严禁把越界/撞桌/盲区目标放行进 System 1）。"""
        if not all(math.isfinite(v) for v in target_xyz):
            return RolloutVerdict(False, 0.0, 0.0, (), "NON_FINITE_TARGET")
        target_rad = math.hypot(target_xyz[0], target_xyz[1])
        if target_xyz[2] < min_z_m:
            return RolloutVerdict(False, target_xyz[2], target_rad, (), "NEAR_BLIND_OR_TABLE_RISK")
        if target_xyz[2] > max_z_m:
            return RolloutVerdict(False, target_xyz[2], target_rad, (), "TARGET_TOO_FAR")
        if target_rad > max_radius_m:
            return RolloutVerdict(False, target_xyz[2], target_rad, (), "WORKSPACE_RADIUS_EXCEEDED")

        cur_p = pos_m
        cur_v = vel_m_s
        cur_q = q_cur
        cur_dq = dq_prev
        traj: list[tuple[float, float, float]] = []
        min_z = cur_p[2]
        max_r = math.hypot(cur_p[0], cur_p[1])

        for _ in range(max(1, steps)):
            cmd_q = self.compute_cmd(target_xyz, cur_p, cur_v, cur_q, cur_dq)
            nxt_p = self.predict_next_tip(cur_p, cur_v, cur_q, cur_dq, cmd_q)
            if not all(math.isfinite(v) for v in nxt_p):
                return RolloutVerdict(False, min_z, max_r, tuple(traj), "ROLLOUT_DIVERGED")
            traj.append(nxt_p)
            r = math.hypot(nxt_p[0], nxt_p[1])
            min_z = min(min_z, nxt_p[2])
            max_r = max(max_r, r)
            if nxt_p[2] < min_z_m:
                return RolloutVerdict(False, min_z, max_r, tuple(traj), "PREDICTED_MIN_Z_VIOLATION")
            if nxt_p[2] > max_z_m:
                return RolloutVerdict(False, min_z, max_r, tuple(traj), "PREDICTED_MAX_Z_VIOLATION")
            if r > max_radius_m:
                return RolloutVerdict(False, min_z, max_r, tuple(traj), "PREDICTED_RADIUS_VIOLATION")
            cur_v = tuple((nxt_p[i] - cur_p[i]) * 10.0 for i in range(3))
            cur_dq = tuple(cmd_q[i] - cur_q[i] for i in range(3))
            cur_p = nxt_p
            cur_q = cmd_q

        return RolloutVerdict(True, min_z, max_r, tuple(traj), "OK")
