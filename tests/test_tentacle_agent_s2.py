"""System 2 触手版 Agentic 编排器与对抗式自修复单元测试。"""

from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path
from typing import Any, Sequence

ROOT = Path(__file__).resolve().parent.parent
for _sub in (ROOT, ROOT / "edge-ros2", ROOT / "ops-agent"):
    if str(_sub) not in sys.path:
        sys.path.insert(0, str(_sub))

from experiments.m3_tentacle_sys1.run_tentacle_sys1 import TentacleSys1Runtime  # noqa: E402
from experiments.m3_tentacle_sys2.tentacle_agent_s2 import (  # noqa: E402
    InProcessSystem1Adapter,
    OpsAgentBlackboxReader,
    TentacleAgentLoop,
    TentacleToolExecutor,
    build_tentacle_gemini_payload,
)
from ops_agent.blackbox_recorder import BlackboxConfig, TriggeredBlackboxRecorder  # noqa: E402
from omni_services import BabbleStage, BodyTelemetry, InMemoryGatewayClient, TipObservation  # noqa: E402


class _ScriptedPlanner:
    def __init__(self, actions: Sequence[dict[str, Any] | Exception]) -> None:
        self._actions = list(actions)
        self._idx = 0

    def next_action(
        self,
        goal_text: str,
        history: Sequence[dict[str, Any]],
        last_obs: dict[str, Any],
    ) -> dict[str, Any]:
        del goal_text, history, last_obs
        item = self._actions[self._idx]
        self._idx += 1
        if isinstance(item, Exception):
            raise item
        return item


class _StubBlackbox:
    def __init__(self, incident: dict[str, Any]) -> None:
        self._incident = incident

    def latest_incident(self) -> dict[str, Any]:
        return self._incident


def _make_ready_runtime() -> TentacleSys1Runtime:
    zeros = (1800, 2048, 2200)
    lo = tuple(z - 250 for z in zeros)
    hi = tuple(z + 250 for z in zeros)

    def plant_tip(pos: tuple[int, ...]) -> tuple[float, float, float]:
        d0 = (pos[0] - zeros[0]) / 1000.0
        d1 = (pos[1] - zeros[1]) / 1000.0
        d2 = (pos[2] - zeros[2]) / 1000.0
        return (-0.28 * d0 + 0.14 * d1 + 0.08 * d2, -0.10 * d0 - 0.25 * d1 + 0.20 * d2, 0.50)

    gw = InMemoryGatewayClient()
    rt = TentacleSys1Runtime(gw)
    pos = zeros
    for step in range(45):
        t_ms = step * 100
        gw.push_telemetry(BodyTelemetry(t_ms, t_ms, 2, 3, 2, 0, 0, 120, 12000, 300, 320, 0x0017, pos))
        rt.step_once(t_ms, TipObservation(t_ms, 320.0, 176.0, plant_tip(pos), 1.0))
        pos = gw.sent_chunks[-1].steps[0]
        if rt.brain.stage == BabbleStage.CLOSED_LOOP:
            break
    assert rt.brain.stage == BabbleStage.CLOSED_LOOP, rt.brain.diagnostics().reason
    return rt


class TentacleAgentS2Tests(unittest.TestCase):
    def test_can_grasp_happy_path_with_precheck_gate(self) -> None:
        rt = _make_ready_runtime()
        adapter = InProcessSystem1Adapter(rt)
        exec_ = TentacleToolExecutor(adapter)
        planner = _ScriptedPlanner(
            [
                {"thought": "先观测状态", "tool_name": "observe_tentacle", "tool_args": {}},
                {"thought": "预演罐子侧面", "tool_name": "simulate_goal", "tool_args": {"xyz_m": [0.02, -0.01, 0.50]}},
                {"thought": "安全可行，靠近罐子", "tool_name": "set_tentacle_goal", "tool_args": {"xyz_m": [0.02, -0.01, 0.50], "policy": "AVOID"}},
                {"thought": "贴近完毕，切卷绕抓握", "tool_name": "wrap_grasp", "tool_args": {"target_skin_force": 280, "max_grasp_load_pm": 520}},
                {"thought": "任务完成", "tool_name": "done", "tool_args": {}, "done_summary": "已安全靠近并进入卷绕抓握"},
            ]
        )
        res = TentacleAgentLoop(exec_, planner).run("抓起桌上的空易拉罐")
        self.assertEqual(res.status, "DONE")
        self.assertEqual(res.steps_used, 5)
        self.assertEqual(rt.brain.contact_policy.value, "WRAP_GRASP")

    def test_precheck_blocks_out_of_workspace_and_table_collision(self) -> None:
        rt = _make_ready_runtime()
        exec_ = TentacleToolExecutor(InProcessSystem1Adapter(rt))
        # 越出工作半径 0.90m 与撞桌/盲区 0.05m 均必须被 PRECHECK_REJECTED 挡下
        out_r = exec_.execute("set_tentacle_goal", {"xyz_m": [0.90, 0.0, 0.50], "policy": "AVOID"})
        self.assertFalse(out_r["ok"])
        self.assertEqual(out_r["reason"], "PRECHECK_REJECTED")
        self.assertIsNone(rt.get_snapshot_dict()["goal_xyz_m"])

        out_z = exec_.execute("set_tentacle_goal", {"xyz_m": [0.0, 0.0, 0.05], "policy": "AVOID"})
        self.assertFalse(out_z["ok"])
        self.assertEqual(out_z["reason"], "PRECHECK_REJECTED")
        self.assertIsNone(rt.get_snapshot_dict()["goal_xyz_m"])

    def test_forbidden_raw_actuation_and_load_clamping(self) -> None:
        rt = _make_ready_runtime()
        exec_ = TentacleToolExecutor(InProcessSystem1Adapter(rt))
        bad_tool = exec_.execute("set_servo_ticks", {"ticks": [3000, 3000, 3000]})
        self.assertFalse(bad_tool["ok"])
        self.assertEqual(bad_tool["error"], "FORBIDDEN_TOOL_OR_RAW_ACTUATION")

        bad_arg = exec_.execute("wrap_grasp", {"cmd_vec": [4000, 0, 0]})
        self.assertFalse(bad_arg["ok"])
        self.assertEqual(bad_arg["error"], "FORBIDDEN_TOOL_OR_RAW_ACTUATION")

        clamped = exec_.execute("wrap_grasp", {"max_grasp_load_pm": 950})
        self.assertTrue(clamped["ok"])
        self.assertEqual(clamped["clamped_max_load_pm"], 600)

    def test_adversarial_recovery_overload_and_slip_replan(self) -> None:
        rt = _make_ready_runtime()
        bb = _StubBlackbox({"found": True, "meta": {"trigger": "TENDON_OVERLOAD"}, "frame_count": 20})
        exec_ = TentacleToolExecutor(InProcessSystem1Adapter(rt), blackbox=bb)
        planner = _ScriptedPlanner(
            [
                {"thought": "查看黑匣子根因", "tool_name": "inspect_blackbox", "tool_args": {}},
                {"thought": "先释放抓握", "tool_name": "release_grasp", "tool_args": {}, "recovery_hypothesis": "鱼线松弛或负载异常"},
                {"thought": "重跑自探索更新 Koopman", "tool_name": "run_self_babble", "tool_args": {}},
                {"thought": "已触发重标定", "tool_name": "done", "tool_args": {}, "done_summary": "已按黑匣子触发局部自标定恢复"},
            ]
        )
        res = TentacleAgentLoop(exec_, planner).run("从过载异常中恢复")
        self.assertEqual(res.status, "DONE")
        self.assertEqual(rt.brain.stage, BabbleStage.BASELINE)

    def test_circuit_breaker_relaxes_on_three_consecutive_errors(self) -> None:
        class _CountingAdapter(InProcessSystem1Adapter):
            def __init__(self, runtime: TentacleSys1Runtime) -> None:
                super().__init__(runtime)
                self.relax_calls = 0

            def relax(self) -> dict[str, Any]:
                self.relax_calls += 1
                return super().relax()

        rt = _make_ready_runtime()
        adapter = _CountingAdapter(rt)
        exec_ = TentacleToolExecutor(adapter)
        planner = _ScriptedPlanner([RuntimeError("boom1"), RuntimeError("boom2"), RuntimeError("boom3")])
        res = TentacleAgentLoop(exec_, planner, max_consecutive_errors=3).run("测试熔断")
        self.assertEqual(res.status, "CIRCUIT_BREAKER_RELAXED")
        self.assertEqual(adapter.relax_calls, 1)

    def test_gemini_payload_is_tentacle_native(self) -> None:
        payload = build_tentacle_gemini_payload("抓取空罐子", {"stage": "CLOSED_LOOP"}, [])
        dumped = json.dumps(payload, ensure_ascii=False)
        for legacy in ("orbit_left", "vx_mm_s", "wz_mrad_s", "approach"):
            self.assertNotIn(legacy, dumped)
        self.assertIn("wrap_grasp", dumped)
        self.assertIn("inspect_blackbox", dumped)

    def test_relax_latches_idle_without_clear_fault_and_real_blackbox_reader(self) -> None:
        import tempfile

        class _TrackingGateway(InMemoryGatewayClient):
            def __init__(self) -> None:
                super().__init__()
                self.clear_fault_calls = 0

            def send_clear_fault(self, seq_id: int = 1) -> None:
                del seq_id
                self.clear_fault_calls += 1

        gw = _TrackingGateway()
        rt = TentacleSys1Runtime(gw)
        rt.handle_relax()
        self.assertEqual(gw.clear_fault_calls, 0)
        rt.step_once(100, TipObservation(100, 320.0, 176.0, (0.0, 0.0, 0.50), 1.0))
        self.assertEqual(gw.sent_chunks[-1].req_state, 1)  # 锁存 IDLE_LOCKED，严禁偷偷发 ACTIVE(2)
        rt.handle_clear_fault()
        self.assertEqual(gw.clear_fault_calls, 1)

        # 真实 OpsAgentBlackboxReader 集成与 JSON 序列化检查
        with tempfile.TemporaryDirectory() as tmp:
            rec = TriggeredBlackboxRecorder(Path(tmp), BlackboxConfig(pre_trigger_ms=100, post_trigger_ms=10))
            rec.ingest(ts_ms=50, topic="can0/0x211", payload=b"\x01\x02\x03")
            rec.trigger("TENDON_OVERLOAD", now_ms=60, meta={"max_load_pm": 760})
            rec.flush_pending()
            rec.close()

            reader = OpsAgentBlackboxReader(tmp)
            inc = reader.latest_incident()
            self.assertTrue(inc["found"])
            self.assertGreaterEqual(inc["frame_count"], 1)
            encoded = json.dumps(inc, ensure_ascii=False)
            self.assertIn("TENDON_OVERLOAD", encoded)

        # executor.execute() 参数异常也必须计入熔断器并触发 relax()
        rt2 = _make_ready_runtime()
        adapter2 = InProcessSystem1Adapter(rt2)
        exec2 = TentacleToolExecutor(adapter2)
        planner_bad_args = _ScriptedPlanner(
            [
                {"thought": "缺 xyz_m", "tool_name": "simulate_goal", "tool_args": {}},
                {"thought": "缺 xyz_m", "tool_name": "simulate_goal", "tool_args": {}},
                {"thought": "缺 xyz_m", "tool_name": "simulate_goal", "tool_args": {}},
            ]
        )
        res = TentacleAgentLoop(exec2, planner_bad_args, max_consecutive_errors=3).run("测参数异常熔断")
        self.assertEqual(res.status, "CIRCUIT_BREAKER_RELAXED")
        self.assertTrue(rt2._relaxed)


if __name__ == "__main__":
    unittest.main()
