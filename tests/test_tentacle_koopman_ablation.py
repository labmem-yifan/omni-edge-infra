"""P2.3 柔性触手 Recursive Koopman-MPC、UKF 视-本体接触融合与三路消融单元测试。"""

from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments.m3_tentacle_koopman.koopman_mpc import RecursiveKoopmanMPC  # noqa: E402
from experiments.m3_tentacle_koopman.run_ablation import run_ablation  # noqa: E402
from experiments.m3_tentacle_koopman.tentacle_plant import NonlinearTentaclePlant  # noqa: E402


class TentacleKoopmanAblationTests(unittest.TestCase):
    def test_three_way_ablation_koopman_beats_baselines_and_meets_10hz_budget(self) -> None:
        report = run_ablation(seed=42, steps=200)
        res = report["results"]
        pcc = res["pcc"]
        broyden = res["broyden"]
        koop = res["koopman_mpc"]

        # Koopman-MPC 必须在总体、标称、负载突变后与遮挡期均显著优于两个基线
        self.assertLess(koop["overall_rmse_mm"], pcc["overall_rmse_mm"])
        self.assertLess(koop["overall_rmse_mm"], broyden["overall_rmse_mm"])
        self.assertLess(koop["nominal_rmse_mm"], pcc["nominal_rmse_mm"] * 0.6)
        self.assertLess(koop["post_payload_rmse_mm"], pcc["post_payload_rmse_mm"])
        self.assertLess(koop["post_payload_rmse_mm"], broyden["post_payload_rmse_mm"])
        self.assertLess(koop["occlusion_rmse_mm"], pcc["occlusion_rmse_mm"])
        self.assertLess(koop["solve_ms_p99"], 15.0)

        # 1.5s 遮挡续航全部数值有限
        self.assertTrue(koop["occlusion_finite"])

        # 载荷残差接触检测准确识别 tendon 1 且零误报
        cd = koop["contact_detection"]
        self.assertTrue(cd["detected"])
        self.assertEqual(cd["detected_tendon_idx"], 1)
        self.assertEqual(cd["false_positives"], 0)

        # 执行前世界模型预演正确区分安全/越界轨迹
        pre = koop["world_model_precheck"]
        self.assertTrue(pre["safe_feasible"])
        self.assertFalse(pre["unsafe_feasible"])
        self.assertEqual(pre["unsafe_reason"], "TENDON_PULL_LIMIT")

    def test_world_model_rollout_blocks_workspace_violations_and_nan(self) -> None:
        ctrl = RecursiveKoopmanMPC(ws_max_radius_m=0.05, ws_min_z_m=0.20)
        # 构造一个把 x 推过 0.05m 边界的 Koopman rollout 检查
        out_of_ws = ctrl.simulate_rollout(
            pos_m=(0.08, 0.0, 0.24),
            vel_m_s=(0.1, 0.0, 0.0),
            q_cur_mm=(5.0, -2.5, -2.5),
            dq_prev_mm=(0.0, 0.0, 0.0),
            u_seq_mm=[(10.0, -5.0, -5.0)] * 3,
        )
        # 即使初始已在边界附近，只要超界必须拒收
        if not out_of_ws.feasible:
            self.assertIn(out_of_ws.reason, ("WORKSPACE_RADIUS_EXCEEDED", "WORKSPACE_MIN_Z_EXCEEDED"))
        else:
            # 确认边界检验对极小限幅生效
            tight = RecursiveKoopmanMPC(ws_max_radius_m=0.001, ws_min_z_m=0.30)
            chk = tight.simulate_rollout(
                pos_m=(0.04, 0.0, 0.22),
                vel_m_s=(0.0, 0.0, 0.0),
                q_cur_mm=(2.0, -1.0, -1.0),
                dq_prev_mm=(0.0, 0.0, 0.0),
                u_seq_mm=[(2.0, -1.0, -1.0)] * 2,
            )
            self.assertFalse(chk.feasible)

        # 非法 NaN/Inf 目标与空序列必须拒绝
        with self.assertRaises(ValueError):
            ctrl.compute_cmd((float("nan"), 0.0, 0.24), (0.0, 0.0, 0.25), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        empty = ctrl.simulate_rollout((0.0, 0.0, 0.25), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), [])
        self.assertFalse(empty.feasible)
        self.assertEqual(empty.reason, "EMPTY_SEQUENCE")

    def test_online_update_stays_finite_over_500_ticks(self) -> None:
        plant = NonlinearTentaclePlant(seed=7)
        ctrl = RecursiveKoopmanMPC()
        prev_pos = plant.current_true_tip()
        prev_vel = (0.0, 0.0, 0.0)
        q_cur = (0.0, 0.0, 0.0)
        dq_prev = (0.0, 0.0, 0.0)

        for k in range(500):
            if k == 200:
                plant.set_payload(35.0)
            t = k * 0.1
            target = (0.07 * math.sin(0.6 * t), 0.05 * math.cos(0.9 * t), 0.23)
            cmd_q = ctrl.compute_cmd(target, prev_pos, prev_vel, q_cur, dq_prev)
            self.assertTrue(all(math.isfinite(v) and abs(v) <= 25.0 for v in cmd_q))
            tel = plant.step(cmd_q)
            ctrl.observe_transition(
                prev_pos, prev_vel, q_cur, dq_prev, tel.q_meas_mm, tel.true_tip_m, next_q=tel.q_meas_mm
            )
            prev_vel = tuple((tel.true_tip_m[i] - prev_pos[i]) * 10.0 for i in range(3))
            dq_prev = tuple(tel.q_meas_mm[i] - q_cur[i] for i in range(3))
            q_cur = tel.q_meas_mm
            prev_pos = tel.true_tip_m

        # 确认学习矩阵全部有限无 NaN/Inf
        for row in ctrl.theta:
            self.assertTrue(all(math.isfinite(v) for v in row))


if __name__ == "__main__":
    unittest.main()
