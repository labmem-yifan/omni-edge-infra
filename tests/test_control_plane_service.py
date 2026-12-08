"""针对 Domain C ControlPlaneService 的端到端隔离、安全护栏与黑匣子取证测试。"""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "infra-platform" / "backend"))

from control_service import ControlPlaneService  # noqa: E402


class ControlPlaneServiceTests(unittest.TestCase):
    def test_drive_obstacle_clamp_oom_strategy_x_and_blackbox_capture(self) -> None:
        """覆盖非法控制模式拒收、贴脸限前留退、感知 OOM 悬停不断 M 核、触发黑匣子回查详情。"""
        with tempfile.TemporaryDirectory() as tmp:
            svc = ControlPlaneService(dump_dir=Path(tmp), auto_start_sim=True, auto_start_loop=False)
            try:
                # 1. 非法模式与负障碍物距离必须被拒收
                self.assertFalse(svc.acquire_and_drive("CLOUD_DIRECT", 100, 0)["ok"])
                self.assertFalse(svc.set_obstacle_dist(-1.0)["ok"])

                # 2. 合法 SCRIPT 启动前进，并将障碍物拉近至 0.25m（只禁前进 vx->0，保留转向 wz=300）
                self.assertTrue(svc.acquire_and_drive("SCRIPT", 500, 300, now_ms=1000)["ok"])
                self.assertTrue(svc.set_obstacle_dist(0.25, now_ms=1005)["ok"])
                snap = svc.tick_once(now_ms=1010)
                self.assertEqual(snap["gateway_output"]["vx_cmd_mm_s"], 0)
                self.assertEqual(snap["gateway_output"]["wz_cmd_mrad_s"], 300)
                self.assertIn("OBSTACLE_STOP_FORWARD", snap["gateway_output"]["shield_reasons"])

                # 3. 模拟 AI-Perception OOM 并推进到 >500ms 超时窗口，但 SCRIPT 仍在活跃发指令：
                #    护栏必须因 PERCEPTION_STALE 将速度归零并降级 IDLE_LOCKED（策略 X）
                svc.simulate_perception_oom(True, now_ms=1020)
                self.assertTrue(svc.acquire_and_drive("SCRIPT", 500, 300, now_ms=1650)["ok"])
                snap_oom = svc.tick_once(now_ms=1700)
                self.assertEqual(snap_oom["gateway_output"]["req_state"], "IDLE_LOCKED")
                self.assertEqual(snap_oom["gateway_output"]["vx_cmd_mm_s"], 0)
                self.assertIn("PERCEPTION_STALE", snap_oom["gateway_output"]["shield_reasons"])

                # 4. 手动触发黑匣子（处于 OOM 触发后的 10s 窗口内，应被合并进同一事故包防风暴）并查回详情
                trig = svc.trigger_blackbox("TEST_INCIDENT", now_ms=1710)
                self.assertTrue(trig["ok"])
                inc_id = trig["incident_id"]
                assert inc_id is not None

                incidents = svc.list_incidents()
                self.assertTrue(any(item["incident_id"] == inc_id for item in incidents))
                detail = svc.get_incident_detail(inc_id)
                self.assertEqual(detail["meta"]["trigger_reason"], "AI_PERCEPTION_OOM_SIMULATED")
                self.assertTrue(any(e["reason"] == "TEST_INCIDENT" for e in detail["meta"]["extra_triggers"]))
                self.assertGreater(len(detail["frames"]), 0)
            finally:
                svc.close()


if __name__ == "__main__":
    unittest.main()
