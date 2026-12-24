#!/usr/bin/env python3
"""System 2 触手版 Agentic 编排器（先 Koopman 推演再执行 + 50ms 黑匣子归因自修复 + 熔断自动卸力）。

设计红线：
  - 纯 Python 3.12 标准库，零轮式小车 vx/wz/orbit_left 旧残留；
  - 严禁模型直出舵机刻度（cmd_vec / servo_ticks / raw_ticks 一律拒收）；
  - set_tentacle_goal 强制先经 System 1 simulate_goal() 预演放行；
  - 连续 3 次异常/非法调用立刻触发熔断并调用 relax() 软卸力。
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from pathlib import Path
import sys
from typing import Any, Protocol, Sequence
import urllib.request

ROOT = Path(__file__).resolve().parent.parent.parent
for _sub in (ROOT / "edge-ros2", ROOT / "ops-agent"):
    if str(_sub) not in sys.path:
        sys.path.insert(0, str(_sub))

GEMINI_DEFAULT_MODEL = "gemini-4-hydrogen"

ALLOWED_TOOLS = frozenset(
    {
        "observe_tentacle",
        "simulate_goal",
        "set_tentacle_goal",
        "wrap_grasp",
        "release_grasp",
        "run_self_babble",
        "inspect_blackbox",
        "done",
    }
)

FORBIDDEN_ARG_KEYS = frozenset({"cmd_vec", "servo_ticks", "raw_ticks", "goal_pos", "pwm"})

SYSTEM_INSTRUCTION = (
    "You are System 2 (Embodied Reasoning Agent) for OmniEdge Tentacle v1, a 3-DOF tendon-driven soft continuum "
    "tentacle equipped with a GS130W stereo camera, BMI160 tip IMU, and 4x8 SEN0705 tactile skin.\n"
    "Rules:\n"
    "1. NEVER output raw motor commands, servo ticks, or PWM values.\n"
    "2. Always call observe_tentacle first, then simulate_goal before calling set_tentacle_goal.\n"
    "3. Use policy='AVOID' while moving in free space; switch to wrap_grasp only when ready to coil around a target.\n"
    "4. On overload, slip, or UNDERDETERMINED state, call inspect_blackbox to diagnose root cause, then trigger "
    "release_grasp, adjusted waypoint, or run_self_babble to recover.\n"
    "5. Reply strictly matching the JSON schema; describe reasoning concisely in Chinese."
)

TENTACLE_AGENT_JSON_SCHEMA: dict[str, Any] = {
    "type": "object",
    "properties": {
        "thought": {"type": "string", "description": "简短中文态势判断与下一步决策理由"},
        "tool_name": {"type": "string", "enum": sorted(ALLOWED_TOOLS)},
        "tool_args": {"type": "object", "description": "强类型工具参数对象"},
        "recovery_hypothesis": {"type": "string", "description": "仅在异常修复时填写根因假设"},
        "done_summary": {"type": "string", "description": "仅在 tool_name=done 时填写任务总结"},
    },
    "required": ["thought", "tool_name", "tool_args"],
}


def build_tentacle_gemini_payload(
    goal_text: str,
    observation: dict[str, Any],
    history: Sequence[dict[str, Any]],
    *,
    model: str = GEMINI_DEFAULT_MODEL,
    max_output_tokens: int = 2048,
) -> dict[str, Any]:
    """构造触手专用 Gemini Interactions API 结构化请求体（零轮式残留）。"""
    context = {
        "goal": goal_text,
        "latest_observation": observation,
        "recent_history": list(history[-6:]),
    }
    return {
        "model": model,
        "system_instruction": SYSTEM_INSTRUCTION,
        "input": [{"type": "text", "text": json.dumps(context, ensure_ascii=False)}],
        "response_mime_type": "application/json",
        "response_schema": TENTACLE_AGENT_JSON_SCHEMA,
        "generation_config": {"max_output_tokens": max_output_tokens, "temperature": 0.1},
    }


class System1ClientProto(Protocol):
    def observe(self) -> dict[str, Any]: ...
    def simulate_goal(self, xyz_m: list[float]) -> dict[str, Any]: ...
    def set_goal(self, xyz_m: list[float], policy: str = "AVOID") -> dict[str, Any]: ...
    def wrap_grasp(
        self,
        *,
        target_skin_force: int = 260,
        max_grasp_load_pm: int = 550,
        coil_axis: int = 0,
        coil_dir: int = 1,
    ) -> dict[str, Any]: ...
    def release_grasp(self) -> dict[str, Any]: ...
    def run_self_babble(self) -> dict[str, Any]: ...
    def relax(self) -> dict[str, Any]: ...


class BlackboxReaderProto(Protocol):
    def latest_incident(self) -> dict[str, Any]: ...


class HttpSystem1Client:
    """直连 RDK X5 System 1 (:8092) 的零代理 HTTP 客户端。"""

    def __init__(self, base_url: str = "http://127.0.0.1:8092", timeout_s: float = 2.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout_s = timeout_s
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def _req(self, method: str, path: str, payload: dict[str, Any] | None = None) -> dict[str, Any]:
        data = None if payload is None else json.dumps(payload).encode("utf-8")
        headers = {"Content-Type": "application/json"} if data is not None else {}
        req = urllib.request.Request(f"{self.base_url}{path}", data=data, headers=headers, method=method)
        with self._opener.open(req, timeout=self.timeout_s) as resp:
            return dict(json.loads(resp.read().decode("utf-8")))

    def observe(self) -> dict[str, Any]:
        return self._req("GET", "/snapshot")

    def simulate_goal(self, xyz_m: list[float]) -> dict[str, Any]:
        return self._req("POST", "/simulate", {"xyz_m": xyz_m})

    def set_goal(self, xyz_m: list[float], policy: str = "AVOID") -> dict[str, Any]:
        return self._req("POST", "/goal", {"xyz_m": xyz_m, "policy": policy})

    def wrap_grasp(
        self,
        *,
        target_skin_force: int = 260,
        max_grasp_load_pm: int = 550,
        coil_axis: int = 0,
        coil_dir: int = 1,
    ) -> dict[str, Any]:
        return self._req(
            "POST",
            "/grasp",
            {
                "target_skin_force": target_skin_force,
                "max_grasp_load_pm": max_grasp_load_pm,
                "coil_axis": coil_axis,
                "coil_dir": coil_dir,
            },
        )

    def release_grasp(self) -> dict[str, Any]:
        return self._req("POST", "/release", {})

    def run_self_babble(self) -> dict[str, Any]:
        return self._req("POST", "/babble", {})

    def relax(self) -> dict[str, Any]:
        return self._req("POST", "/relax", {})


class InProcessSystem1Adapter:
    """进程内直连 TentacleSys1Runtime（单元测试与离线对抗回放用，零网络开销）。"""

    def __init__(self, runtime: Any) -> None:
        self.runtime = runtime

    def observe(self) -> dict[str, Any]:
        return dict(self.runtime.get_snapshot_dict())

    def simulate_goal(self, xyz_m: list[float]) -> dict[str, Any]:
        return dict(self.runtime.handle_simulate(xyz_m))

    def set_goal(self, xyz_m: list[float], policy: str = "AVOID") -> dict[str, Any]:
        return dict(self.runtime.handle_goal(xyz_m, policy=policy))

    def wrap_grasp(
        self,
        *,
        target_skin_force: int = 260,
        max_grasp_load_pm: int = 550,
        coil_axis: int = 0,
        coil_dir: int = 1,
    ) -> dict[str, Any]:
        return dict(
            self.runtime.handle_grasp(
                target_skin_force=target_skin_force,
                max_grasp_load_pm=max_grasp_load_pm,
                coil_axis=coil_axis,
                coil_dir=coil_dir,
            )
        )

    def release_grasp(self) -> dict[str, Any]:
        return dict(self.runtime.handle_release())

    def run_self_babble(self) -> dict[str, Any]:
        return dict(self.runtime.handle_babble())

    def relax(self) -> dict[str, Any]:
        return dict(self.runtime.handle_relax())


class OpsAgentBlackboxReader:
    """只读读取 ops-agent 触发式黑匣子目录内最新事故摘要。"""

    def __init__(self, blackbox_dir: Path | str) -> None:
        self.blackbox_dir = Path(blackbox_dir)

    def latest_incident(self) -> dict[str, Any]:
        if not self.blackbox_dir.is_dir():
            return {"found": False, "reason": "BLACKBOX_DIR_MISSING"}
        suffix = ".omni_bb.jsonl"
        files = sorted(self.blackbox_dir.glob(f"*{suffix}"), key=lambda p: p.stat().st_mtime, reverse=True)
        if not files:
            return {"found": False, "reason": "NO_INCIDENTS"}
        from ops_agent.blackbox_recorder import load_incident  # noqa: PLC0415

        incident_id = files[0].name[: -len(suffix)]
        meta, frames = load_incident(self.blackbox_dir, incident_id)
        tail = [
            {"ts_ms": f.ts_ms, "topic": f.topic, "payload_hex": f.payload.hex()}
            for f in frames[-5:]
        ]
        return {
            "found": True,
            "incident_id": incident_id,
            "file": files[0].name,
            "meta": meta,
            "frame_count": len(frames),
            "tail_frames": tail,
        }


class TentacleToolExecutor:
    """强制执行白名单、禁直控电机、执行前推演闸门与抓握力上限裁剪。"""

    def __init__(self, system1: System1ClientProto, blackbox: BlackboxReaderProto | None = None) -> None:
        self.system1 = system1
        self.blackbox = blackbox

    def execute(self, tool_name: str, tool_args: dict[str, Any] | None = None) -> dict[str, Any]:
        args = dict(tool_args or {})
        if tool_name not in ALLOWED_TOOLS or (set(args.keys()) & FORBIDDEN_ARG_KEYS):
            return {"ok": False, "error": "FORBIDDEN_TOOL_OR_RAW_ACTUATION", "tool": tool_name}

        if tool_name == "observe_tentacle":
            return {"ok": True, "observation": self.system1.observe()}

        if tool_name == "simulate_goal":
            xyz = [float(v) for v in args["xyz_m"]]
            return {"ok": True, "rollout": self.system1.simulate_goal(xyz)}

        if tool_name == "set_tentacle_goal":
            xyz = [float(v) for v in args["xyz_m"]]
            policy = str(args.get("policy", "AVOID"))
            # 硬闸门：绝不允许绕过 Koopman 执行前推演直接下发目标
            rollout = self.system1.simulate_goal(xyz)
            if not rollout.get("feasible", False):
                return {"ok": False, "reason": "PRECHECK_REJECTED", "rollout": rollout}
            res = self.system1.set_goal(xyz, policy=policy)
            return {"ok": True, "rollout": rollout, "result": res}

        if tool_name == "wrap_grasp":
            # 严格钳制在 M 核 700‰ 硬断力线以下
            clamped_load = min(600, max(150, int(args.get("max_grasp_load_pm", 550))))
            target_force = max(50, int(args.get("target_skin_force", 260)))
            res = self.system1.wrap_grasp(
                target_skin_force=target_force,
                max_grasp_load_pm=clamped_load,
                coil_axis=int(args.get("coil_axis", 0)),
                coil_dir=int(args.get("coil_dir", 1)),
            )
            return {"ok": True, "clamped_max_load_pm": clamped_load, "result": res}

        if tool_name == "release_grasp":
            return {"ok": True, "result": self.system1.release_grasp()}

        if tool_name == "run_self_babble":
            return {"ok": True, "result": self.system1.run_self_babble()}

        if tool_name == "inspect_blackbox":
            if self.blackbox is None:
                return {"ok": True, "incident": {"found": False, "reason": "BLACKBOX_NOT_CONFIGURED"}}
            return {"ok": True, "incident": self.blackbox.latest_incident()}

        return {"ok": True, "done": True}


class PlannerProto(Protocol):
    def next_action(
        self,
        goal_text: str,
        history: Sequence[dict[str, Any]],
        last_obs: dict[str, Any],
    ) -> dict[str, Any]: ...


@dataclass(frozen=True)
class AgentRunResult:
    status: str  # DONE / MAX_STEPS / CIRCUIT_BREAKER_RELAXED
    steps_used: int
    summary: str
    ledger: tuple[dict[str, Any], ...]


class TentacleAgentLoop:
    """带连续异常熔断（自动 soft relax）的 System 2 闭环调度器。"""

    def __init__(
        self,
        executor: TentacleToolExecutor,
        planner: PlannerProto,
        *,
        max_steps: int = 12,
        max_consecutive_errors: int = 3,
    ) -> None:
        self.executor = executor
        self.planner = planner
        self.max_steps = max(1, max_steps)
        self.max_consecutive_errors = max(1, max_consecutive_errors)

    def run(self, goal_text: str) -> AgentRunResult:
        history: list[dict[str, Any]] = []
        last_obs: dict[str, Any] = {}
        consecutive_errors = 0

        for step_idx in range(1, self.max_steps + 1):
            try:
                decision = self.planner.next_action(goal_text, history, last_obs)
                tool_name = str(decision["tool_name"])
                tool_args = dict(decision.get("tool_args", {}))
                outcome = self.executor.execute(tool_name, tool_args)
            except Exception as exc:
                consecutive_errors += 1
                history.append({"step": step_idx, "error": f"STEP_ERROR: {exc}"})
                if consecutive_errors >= self.max_consecutive_errors:
                    self.executor.system1.relax()
                    return AgentRunResult("CIRCUIT_BREAKER_RELAXED", step_idx, str(exc), tuple(history))
                continue

            entry: dict[str, Any] = {
                "step": step_idx,
                "thought": str(decision.get("thought", "")),
                "tool_name": tool_name,
                "tool_args": tool_args,
                "outcome": outcome,
            }
            if decision.get("recovery_hypothesis"):
                entry["recovery_hypothesis"] = str(decision["recovery_hypothesis"])
            history.append(entry)

            if outcome.get("ok"):
                consecutive_errors = 0
                if tool_name == "observe_tentacle":
                    last_obs = dict(outcome["observation"])
                if tool_name == "done":
                    return AgentRunResult(
                        "DONE",
                        step_idx,
                        str(decision.get("done_summary", "OK")),
                        tuple(history),
                    )
            else:
                consecutive_errors += 1
                if consecutive_errors >= self.max_consecutive_errors:
                    self.executor.system1.relax()
                    return AgentRunResult(
                        "CIRCUIT_BREAKER_RELAXED",
                        step_idx,
                        f"Too many errors ({outcome.get('error') or outcome.get('reason')})",
                        tuple(history),
                    )

        return AgentRunResult("MAX_STEPS", self.max_steps, "Reached max_steps", tuple(history))


def export_ledger_jsonl(result: AgentRunResult, out_path: Path) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as fh:
        fh.write(json.dumps({"status": result.status, "summary": result.summary}, ensure_ascii=False) + "\n")
        for entry in result.ledger:
            fh.write(json.dumps(entry, ensure_ascii=False) + "\n")


__all__ = [
    "ALLOWED_TOOLS",
    "AgentRunResult",
    "BlackboxReaderProto",
    "HttpSystem1Client",
    "InProcessSystem1Adapter",
    "OpsAgentBlackboxReader",
    "System1ClientProto",
    "TENTACLE_AGENT_JSON_SCHEMA",
    "TentacleAgentLoop",
    "TentacleToolExecutor",
    "build_tentacle_gemini_payload",
    "export_ledger_jsonl",
]
