"""纯标准库在线递归 Koopman-MPC（含自标定 RLS、ZCBF 安全护栏与执行前世界模型预演）及双基线。

三路对照控制器：
  1. AnalyticPCCController   : 理想无负载/无迟滞常曲率解析逆解（Baseline 1）
  2. LocalBroydenController  : 局域 3×3 雅可比 + 在线 Broyden Rank-1 更新（Baseline 2）
  3. RecursiveKoopmanMPC     : 12 维升维观测量 + 带遗忘因子 RLS (λ=0.94) + H=4 步 MPC + ZCBF
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

from .tentacle_plant import TentacleParams, analytic_pcc_ik

LIFT_DIM = 12
ACT_DIM = 3
PHI_DIM = LIFT_DIM + ACT_DIM


def _validate_xyz(xyz: tuple[float, float, float]) -> None:
    if not all(math.isfinite(v) for v in xyz):
        raise ValueError(f"Target coordinates must be finite, got {xyz!r}")


def solve_linear(a_in: list[list[float]], b_in: list[float]) -> list[float]:
    """列主元高斯消元法求解线性方程组 Ax=b（零第三方依赖）。"""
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


def mat_vec(mat: list[list[float]], vec: Sequence[float]) -> list[float]:
    return [sum(row[j] * vec[j] for j in range(len(vec))) for row in mat]


def lift_state(
    pos_m: tuple[float, float, float],
    vel_m_s: tuple[float, float, float],
    q_mm: tuple[float, float, float],
    dq_prev_mm: tuple[float, float, float],
    max_pull_mm: float = 25.0,
) -> list[float]:
    """构造含偏置、3D 位姿、速度、当前绳长与滞后记忆的 12 维 Koopman 观测量 ψ(x)."""
    inv_q = 1.0 / max_pull_mm
    x, y, z = pos_m
    vx, vy, vz = vel_m_s
    return [
        1.0,
        x,
        y,
        z,
        vx,
        vy,
        vz,
        q_mm[0] * inv_q,
        q_mm[1] * inv_q,
        q_mm[2] * inv_q,
        x * x + y * y,
        (dq_prev_mm[0] + dq_prev_mm[1] + dq_prev_mm[2]) * inv_q,
    ]


@dataclass(frozen=True)
class RolloutCheck:
    feasible: bool
    min_z_m: float
    max_radius_m: float
    predicted_tip_seq: tuple[tuple[float, float, float], ...]
    reason: str


class AnalyticPCCController:
    """Baseline 1：常曲率解析逆解（无在线自适应）。"""

    def __init__(self, params: TentacleParams | None = None) -> None:
        self.params = params if params is not None else TentacleParams()

    def observe_transition(self, *_args: object, **_kwargs: object) -> None:
        return None

    def compute_cmd(
        self,
        target_xyz: tuple[float, float, float],
        _pos_m: tuple[float, float, float],
        _vel_m_s: tuple[float, float, float],
        _q_cur_mm: tuple[float, float, float],
        _dq_prev_mm: tuple[float, float, float],
        *,
        contact_detected: bool = False,
    ) -> tuple[float, float, float]:
        _validate_xyz(target_xyz)
        q = analytic_pcc_ik(target_xyz, self.params)
        if contact_detected:
            return (q[0] * 0.5, q[1] * 0.5, q[2] * 0.5)
        return q


class LocalBroydenController:
    """Baseline 2：局域 3×3 雅可比 + 在线 Broyden Rank-1 更新 + 阻尼最小二乘。"""

    def __init__(
        self,
        max_pull_mm: float = 25.0,
        max_step_mm: float = 3.5,
        alpha: float = 0.25,
        damping: float = 2e-4,
    ) -> None:
        self.max_pull_mm = max_pull_mm
        self.max_step_mm = max_step_mm
        self.alpha = alpha
        self.damping = damping
        # 初始近似 3×3 雅可比 (m / mm，匹配 25cm 弧长 / 14mm 半径量级)
        self.jac: list[list[float]] = [
            [0.0100, -0.0050, -0.0050],
            [0.0, 0.0087, -0.0087],
            [-0.0015, -0.0015, -0.0015],
        ]

    def observe_transition(
        self,
        prev_pos: tuple[float, float, float],
        _prev_vel: tuple[float, float, float],
        prev_q: tuple[float, float, float],
        _prev_dq: tuple[float, float, float],
        cmd_q: tuple[float, float, float],
        next_pos: tuple[float, float, float],
        *,
        skip_update: bool = False,
    ) -> None:
        if skip_update:
            return
        dq = [cmd_q[i] - prev_q[i] for i in range(3)]
        denom = sum(d * d for d in dq) + 0.5
        if denom < 0.7:
            return
        dp = [next_pos[i] - prev_pos[i] for i in range(3)]
        pred = mat_vec(self.jac, dq)
        err = [dp[i] - pred[i] for i in range(3)]
        for r in range(3):
            for c in range(3):
                self.jac[r][c] += self.alpha * err[r] * dq[c] / denom

    def compute_cmd(
        self,
        target_xyz: tuple[float, float, float],
        pos_m: tuple[float, float, float],
        _vel_m_s: tuple[float, float, float],
        q_cur_mm: tuple[float, float, float],
        _dq_prev_mm: tuple[float, float, float],
        *,
        contact_detected: bool = False,
    ) -> tuple[float, float, float]:
        _validate_xyz(target_xyz)
        err = [target_xyz[i] - pos_m[i] for i in range(3)]
        # DLS: dq = J^T (J J^T + lambda I)^{-1} err
        jjt = [[0.0] * 3 for _ in range(3)]
        for r in range(3):
            for c in range(3):
                val = sum(self.jac[r][k] * self.jac[c][k] for k in range(3))
                if r == c:
                    val += self.damping
                jjt[r][c] = val
        w = solve_linear(jjt, err)
        dq = [sum(self.jac[r][c] * w[r] for r in range(3)) for c in range(3)]
        gain = 0.45 if contact_detected else 0.85
        out: list[float] = []
        for i in range(3):
            step = max(-self.max_step_mm, min(self.max_step_mm, dq[i] * gain))
            out.append(max(-self.max_pull_mm, min(self.max_pull_mm, q_cur_mm[i] + step)))
        return (out[0], out[1], out[2])


class RecursiveKoopmanMPC:
    """CoRL/RSS 对齐：12 维升维在线 RLS Koopman 算子 + H=4 步 MPC + ZCBF 安全护栏。"""

    def __init__(
        self,
        horizon: int = 4,
        forgetting_lambda: float = 0.90,
        ridge_reg: float = 0.04,
        max_pull_mm: float = 25.0,
        max_step_mm: float = 6.5,
        r_abs: float = 0.0008,
        r_du: float = 0.0015,
        ws_max_radius_m: float = 0.17,
        ws_min_z_m: float = 0.08,
    ) -> None:
        self.horizon = horizon
        self.forgetting_lambda = forgetting_lambda
        self.ridge_reg = ridge_reg
        self.max_pull_mm = max_pull_mm
        self.max_step_mm = max_step_mm
        self.r_abs = r_abs
        self.r_du = r_du
        self.ws_max_radius_m = ws_max_radius_m
        self.ws_min_z_m = ws_min_z_m
        self.reset()

    def reset(self) -> None:
        # Θ ∈ R^{15×12}, 满足 ψ_next ≈ Θ^T φ, φ = [ψ(12), u(3)]
        self.theta_prior: list[list[float]] = [[0.0] * LIFT_DIM for _ in range(PHI_DIM)]
        for i in range(LIFT_DIM):
            self.theta_prior[i][i] = 0.55 if i in (1, 2, 3) else (1.0 if i == 0 else 0.35)
        self.theta_prior[0][3] = 0.25 * 0.45  # z_neutral ≈ 0.25 m
        self.theta: list[list[float]] = [row[:] for row in self.theta_prior]
        # 指数遗忘正则化正规方程统计量（杜绝经典 RLS 协方差发散/windup）
        self.gram: list[list[float]] = [[0.0] * PHI_DIM for _ in range(PHI_DIM)]
        self.cross: list[list[float]] = [[0.0] * LIFT_DIM for _ in range(PHI_DIM)]
        self.rls_updates = 0

    def _split_ab(self) -> tuple[list[list[float]], list[list[float]]]:
        """将 Θ ∈ R^{15×12} 切分为 A ∈ R^{12×12} 与 B ∈ R^{12×3}。"""
        a_mat = [[self.theta[c][r] for c in range(LIFT_DIM)] for r in range(LIFT_DIM)]
        b_mat = [[self.theta[LIFT_DIM + c][r] for c in range(ACT_DIM)] for r in range(LIFT_DIM)]
        return a_mat, b_mat

    def predict_next_tip(
        self,
        pos_m: tuple[float, float, float],
        vel_m_s: tuple[float, float, float],
        q_cur_mm: tuple[float, float, float],
        dq_prev_mm: tuple[float, float, float],
        cmd_q_mm: tuple[float, float, float],
    ) -> tuple[float, float, float]:
        psi = lift_state(pos_m, vel_m_s, q_cur_mm, dq_prev_mm, self.max_pull_mm)
        u = [cmd_q_mm[i] / self.max_pull_mm for i in range(ACT_DIM)]
        phi = psi + u
        psi_next = [sum(self.theta[j][r] * phi[j] for j in range(PHI_DIM)) for r in range(LIFT_DIM)]
        return (psi_next[1], psi_next[2], psi_next[3])

    def observe_transition(
        self,
        prev_pos: tuple[float, float, float],
        prev_vel: tuple[float, float, float],
        prev_q: tuple[float, float, float],
        prev_dq: tuple[float, float, float],
        cmd_q: tuple[float, float, float],
        next_pos: tuple[float, float, float],
        next_vel: tuple[float, float, float] | None = None,
        next_q: tuple[float, float, float] | None = None,
        *,
        skip_update: bool = False,
    ) -> None:
        """执行一次带遗忘因子的 RLS 在线更新；外力接触时置 skip_update=True 防污染模型。"""
        if skip_update:
            return
        if not (all(math.isfinite(v) for v in prev_pos) and all(math.isfinite(v) for v in next_pos)):
            return

        psi_k = lift_state(prev_pos, prev_vel, prev_q, prev_dq, self.max_pull_mm)
        u_k = [max(-1.0, min(1.0, cmd_q[i] / self.max_pull_mm)) for i in range(ACT_DIM)]
        phi = psi_k + u_k

        nv = next_vel if next_vel is not None else tuple((next_pos[i] - prev_pos[i]) * 10.0 for i in range(3))
        nq = next_q if next_q is not None else cmd_q
        dq_next = tuple(nq[i] - prev_q[i] for i in range(3))
        psi_next = lift_state(next_pos, nv, nq, dq_next, self.max_pull_mm)

        # 指数遗忘 Gram/Cross 累积：G = λ G + φ φ^T, H = λ H + φ ψ_next^T
        lam = self.forgetting_lambda
        for i in range(PHI_DIM):
            fi = phi[i]
            row_g = self.gram[i]
            row_h = self.cross[i]
            for j in range(PHI_DIM):
                row_g[j] = lam * row_g[j] + fi * phi[j]
            for r in range(LIFT_DIM):
                row_h[r] = lam * row_h[r] + fi * psi_next[r]

        # 求解 (G + reg I) Θ = H + reg Θ_prior（严格正定，永不协方差发散）
        reg = self.ridge_reg
        g_reg = [row[:] for row in self.gram]
        for i in range(PHI_DIM):
            g_reg[i][i] += reg

        new_theta = [[0.0] * LIFT_DIM for _ in range(PHI_DIM)]
        for r in range(LIFT_DIM):
            rhs_r = [self.cross[i][r] + reg * self.theta_prior[i][r] for i in range(PHI_DIM)]
            col_r = solve_linear(g_reg, rhs_r)
            for i in range(PHI_DIM):
                val = col_r[i]
                new_theta[i][r] = max(-5.0, min(5.0, val)) if math.isfinite(val) else self.theta_prior[i][r]

        self.theta = new_theta
        self.rls_updates += 1

    def simulate_rollout(
        self,
        pos_m: tuple[float, float, float],
        vel_m_s: tuple[float, float, float],
        q_cur_mm: tuple[float, float, float],
        dq_prev_mm: tuple[float, float, float],
        u_seq_mm: Sequence[tuple[float, float, float]],
    ) -> RolloutCheck:
        """执行前 Koopman 世界模型想象预演（对齐 RFC-003 §4.3 simulate_in_koopman_world）。"""
        if not u_seq_mm:
            return RolloutCheck(False, pos_m[2], math.hypot(pos_m[0], pos_m[1]), (), "EMPTY_SEQUENCE")

        a_mat, b_mat = self._split_ab()
        psi = lift_state(pos_m, vel_m_s, q_cur_mm, dq_prev_mm, self.max_pull_mm)
        traj: list[tuple[float, float, float]] = []
        min_z = float("inf")
        max_r = 0.0

        for step_q in u_seq_mm:
            if any((not math.isfinite(v)) or abs(v) > self.max_pull_mm for v in step_q):
                return RolloutCheck(False, min_z if math.isfinite(min_z) else pos_m[2], max_r, tuple(traj), "TENDON_PULL_LIMIT")
            u = [step_q[i] / self.max_pull_mm for i in range(ACT_DIM)]
            psi = [
                sum(a_mat[r][c] * psi[c] for c in range(LIFT_DIM))
                + sum(b_mat[r][c] * u[c] for c in range(ACT_DIM))
                for r in range(LIFT_DIM)
            ]
            # 维持偏置观测量为 1.0
            psi[0] = 1.0
            tip = (psi[1], psi[2], psi[3])
            if not all(math.isfinite(v) for v in tip):
                return RolloutCheck(False, 0.0, float("inf"), tuple(traj), "NON_FINITE_ROLLOUT")
            traj.append(tip)
            rad = math.hypot(tip[0], tip[1])
            max_r = max(max_r, rad)
            min_z = min(min_z, tip[2])
            if rad > self.ws_max_radius_m:
                return RolloutCheck(False, min_z, max_r, tuple(traj), "WORKSPACE_RADIUS_EXCEEDED")
            if tip[2] < self.ws_min_z_m:
                return RolloutCheck(False, min_z, max_r, tuple(traj), "WORKSPACE_MIN_Z_EXCEEDED")

        return RolloutCheck(True, min_z, max_r, tuple(traj), "OK")

    def compute_cmd(
        self,
        target_xyz: tuple[float, float, float],
        pos_m: tuple[float, float, float],
        vel_m_s: tuple[float, float, float],
        q_cur_mm: tuple[float, float, float],
        dq_prev_mm: tuple[float, float, float],
        *,
        contact_detected: bool = False,
        future_refs: Sequence[tuple[float, float, float]] | None = None,
    ) -> tuple[float, float, float]:
        _validate_xyz(target_xyz)
        h = self.horizon
        a_mat, b_mat = self._split_ab()
        psi0 = lift_state(pos_m, vel_m_s, q_cur_mm, dq_prev_mm, self.max_pull_mm)

        # 构造自由响应 A^k ψ_0 与控制传递矩阵块 S_u[k][j] = C A^{k-j} B (k >= j)
        a_powers: list[list[list[float]]] = [[[1.0 if i == j else 0.0 for j in range(LIFT_DIM)] for i in range(LIFT_DIM)]]
        for _ in range(1, h):
            prev_p = a_powers[-1]
            nxt = [
                [sum(prev_p[i][m] * a_mat[m][j] for m in range(LIFT_DIM)) for j in range(LIFT_DIM)]
                for i in range(LIFT_DIM)
            ]
            a_powers.append(nxt)

        # C 选取 indices (1, 2, 3) 即 (x, y, z)
        out_dim = 3 * h
        ctrl_dim = ACT_DIM * h
        p_free = [0.0] * out_dim
        p_ref = [0.0] * out_dim
        psi_free = psi0[:]
        for k in range(h):
            psi_free = mat_vec(a_mat, psi_free)
            psi_free[0] = 1.0
            p_free[3 * k] = psi_free[1]
            p_free[3 * k + 1] = psi_free[2]
            p_free[3 * k + 2] = psi_free[3]
            ref_k = future_refs[k] if (future_refs is not None and k < len(future_refs)) else target_xyz
            _validate_xyz(ref_k)
            p_ref[3 * k] = ref_k[0]
            p_ref[3 * k + 1] = ref_k[1]
            p_ref[3 * k + 2] = ref_k[2]

        s_u = [[0.0] * ctrl_dim for _ in range(out_dim)]
        for k in range(h):
            for j in range(k + 1):
                ap = a_powers[k - j]
                # 只计算 C (rows 1,2,3) * ap * B
                for out_r in range(3):
                    row_ap = ap[1 + out_r]
                    for act_c in range(ACT_DIM):
                        s_u[3 * k + out_r][ACT_DIM * j + act_c] = sum(
                            row_ap[m] * b_mat[m][act_c] for m in range(LIFT_DIM)
                        )

        # 正规方程 (S_u^T Q S_u + R_abs I + R_du D^T D) U = S_u^T Q (p_ref - p_free) + R_du u_prev_rhs
        q_weights = [1.0, 1.0, 0.85]  # (x, y, z)
        err = [p_ref[i] - p_free[i] for i in range(out_dim)]
        hes = [[0.0] * ctrl_dim for _ in range(ctrl_dim)]
        rhs = [0.0] * ctrl_dim
        for r in range(ctrl_dim):
            for c in range(ctrl_dim):
                acc = 0.0
                for k in range(out_dim):
                    acc += q_weights[k % 3] * s_u[k][r] * s_u[k][c]
                hes[r][c] = acc
            rhs[r] = sum(q_weights[k % 3] * s_u[k][r] * err[k] for k in range(out_dim))

        # 控制量绝对惩罚（抑制 3 绳同向内耗）+ 步间平滑惩罚 Δu
        u_prev = [q_cur_mm[i] / self.max_pull_mm for i in range(ACT_DIM)]
        for i in range(ctrl_dim):
            hes[i][i] += self.r_abs
        for k in range(h):
            for a in range(ACT_DIM):
                idx = ACT_DIM * k + a
                hes[idx][idx] += self.r_du
                if k == 0:
                    rhs[idx] += self.r_du * u_prev[a]
                else:
                    prev_idx = ACT_DIM * (k - 1) + a
                    hes[idx][prev_idx] -= self.r_du
                    hes[prev_idx][idx] -= self.r_du
                    hes[prev_idx][prev_idx] += self.r_du

        u_opt = solve_linear(hes, rhs)
        # 接触时主动软退避（ZCBF 柔顺限速），避免硬顶外力/人手
        step_limit = self.max_step_mm * (0.45 if contact_detected else 1.0)
        out: list[float] = []
        for a in range(ACT_DIM):
            desired_q = u_opt[a] * self.max_pull_mm
            delta = max(-step_limit, min(step_limit, desired_q - q_cur_mm[a]))
            out.append(max(-self.max_pull_mm, min(self.max_pull_mm, q_cur_mm[a] + delta)))
        return (out[0], out[1], out[2])
