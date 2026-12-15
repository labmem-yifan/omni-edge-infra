#!/usr/bin/env python3
"""Windows 上位机 Domain C 世界大脑闭环客户端（纯 Python 3.12 标准库，零第三方依赖）。

闭环数据流：
  RDK X5 (`http://192.168.128.10:8090/snapshot`, 直连绕过代理)
      │ 连续 2 帧 GS130W 图像 + 精确 3x3 米制立体深度矩阵 + 逼近速度
      ▼
  Gemini 4 Interactions REST API (`POST /v1beta/interactions`, 自动探测本地代理)
      │ 物理世界物体识别 + 2s 碰撞推演 + 结构化 Action Primitive JSON
      ▼
  RDK X5 (`http://192.168.128.10:8090/action`)
      │ LocalSafetyShield (1D 硬件底线) + 2D ZCBF (动态侧向绕行参考)
      ▼
  最终可观测裁决：APPROVED / CLIPPED / VETOED + JSONL 审计账本
"""

from __future__ import annotations

import argparse
import json
import math
import os
from pathlib import Path
import socket
import sys
import time
from typing import Any
import urllib.error
import urllib.request

_THIS_DIR = Path(__file__).resolve().parent
if str(_THIS_DIR) not in sys.path:
    sys.path.insert(0, str(_THIS_DIR))

from depth_grid_core import ACTION_PRIMITIVES, SECTOR_NAMES  # noqa: E402

GEMINI_INTERACTIONS_URL = "https://generativelanguage.googleapis.com/v1beta/interactions"
GEMINI_API_REVISION = "2026-05-20"
DEFAULT_MODEL = "gemini-4-hydrogen"
ALLOWED_RISK_LEVELS = ("LOW", "MEDIUM", "HIGH", "CRITICAL")

SYSTEM_INSTRUCTION = (
    "You are the Domain C Physical World Brain (System 2) for OmniEdge Sentry, a mobile robot equipped "
    "with a front-facing GS130W stereo camera on D-Robotics RDK X5.\n"
    "Visual layout note: each attached JPEG comes from the onboard stereo visualizer (640x704): "
    "the top half is the rectified grayscale camera view, and the bottom half is the stereo disparity heatmap.\n"
    "Alongside each frame, you receive the exact 3x3 metric obstacle distance matrix (in meters, 10th-percentile "
    "per sector; null means blind/invalid) and closing speed (m/s, positive = moving closer).\n"
    "Rules:\n"
    "1. Ground every distance estimate strictly in the provided 3x3 stereo meter table rather than guessing.\n"
    "2. Predict physical trajectories over the next 2 seconds across the temporal frames.\n"
    "3. Output ONE structured action_primitive from: "
    "approach, orbit_left, orbit_right, backup, scan_left, scan_right, halt.\n"
    "4. Respect kinematic limits: target_vx_m_s in [-0.4, 0.8], target_wz_rad_s in [-1.5, 1.5]. "
    "If any forward obstacle is < 0.35 m or closing fast, choose halt, backup, or orbit around the clearer side.\n"
    "5. Reply concisely in Chinese for text descriptions."
)

RESPONSE_JSON_SCHEMA: dict[str, Any] = {
    "type": "object",
    "properties": {
        "scene_summary": {"type": "string", "description": "简短中文场景摘要"},
        "detected_objects": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "name": {"type": "string"},
                    "sector": {"type": "string"},
                    "distance_m": {"type": "number"},
                    "motion_trend": {"type": "string"},
                },
                "required": ["name", "sector", "distance_m"],
            },
        },
        "physics_forecast_2s": {"type": "string", "description": "未来2秒物理态势与碰撞推演"},
        "collision_risk": {"type": "string", "enum": list(ALLOWED_RISK_LEVELS)},
        "action_primitive": {"type": "string", "enum": list(ACTION_PRIMITIVES.keys())},
        "target_vx_m_s": {"type": "number"},
        "target_wz_rad_s": {"type": "number"},
        "rationale": {"type": "string"},
    },
    "required": [
        "scene_summary",
        "physics_forecast_2s",
        "collision_risk",
        "action_primitive",
        "target_vx_m_s",
        "target_wz_rad_s",
        "rationale",
    ],
}


def format_grid_text(grid: dict[str, Any]) -> str:
    """将 3x3 深度字典格式化为易读矩阵字符串。"""
    def _fmt(key: str) -> str:
        val = grid.get(key)
        return " -- " if val is None else f"{float(val):.2f}m"

    rows = [
        f"TOP   | {_fmt('top_left'):>6} | {_fmt('top_center'):>6} | {_fmt('top_right'):>6}",
        f"MID   | {_fmt('mid_left'):>6} | {_fmt('mid_center'):>6} | {_fmt('mid_right'):>6}",
        f"BOT   | {_fmt('bot_left'):>6} | {_fmt('bot_center'):>6} | {_fmt('bot_right'):>6}",
    ]
    return "\n".join(rows)


def build_gemini_request_payload(
    snapshots: list[dict[str, Any]],
    model: str = DEFAULT_MODEL,
    max_output_tokens: int = 4096,
    thinking_level: str = "low",
) -> dict[str, Any]:
    """构造符合 Gemini Interactions API (`v1beta/interactions`) 规范的多模态结构化请求体。"""
    if not snapshots:
        raise ValueError("snapshots must not be empty")

    input_items: list[dict[str, Any]] = []
    t0 = int(snapshots[0].get("timestamp_ms", 0))
    for idx, snap in enumerate(snapshots):
        dt_s = max(0.0, (int(snap.get("timestamp_ms", t0)) - t0) / 1000.0)
        grid = snap.get("grid_3x3") or {}
        summary = (
            f"Frame {idx + 1}/{len(snapshots)} (t=+{dt_s:.2f}s) | "
            f"min_dist={snap.get('min_dist_m')}m (sector={snap.get('closest_sector')}) | "
            f"forward_min={snap.get('forward_min_dist_m')}m | "
            f"closing_speed={snap.get('closing_speed_m_s', 0.0)} m/s | "
            f"valid_ratio={snap.get('valid_pixel_ratio', 0.0)}\n"
            f"3x3 Stereo Depth Matrix:\n{format_grid_text(grid)}"
        )
        input_items.append({"type": "text", "text": summary})
        b64 = snap.get("jpeg_b64") or ""
        if b64:
            input_items.append({"type": "image", "data": b64, "mime_type": "image/jpeg"})

    input_items.append(
        {
            "type": "text",
            "text": "请结合连续画面变化与精确 3x3 米制深度矩阵，输出未来 2 秒物理推演及下一步安全运动原语 JSON。",
        }
    )

    gen_cfg: dict[str, Any] = {
        "max_output_tokens": int(max_output_tokens),
    }
    if thinking_level and thinking_level.lower() != "none":
        gen_cfg["thinking_level"] = thinking_level.lower()

    return {
        "model": model,
        "system_instruction": SYSTEM_INSTRUCTION,
        "store": False,
        "input": input_items,
        "generation_config": gen_cfg,
        "response_format": {
            "type": "text",
            "mime_type": "application/json",
            "schema": RESPONSE_JSON_SCHEMA,
        },
    }


def extract_interaction_text(resp_json: dict[str, Any]) -> str:
    """从 Interactions REST 响应的 steps（或兼容 outputs）中提取文本输出。"""
    steps = resp_json.get("steps")
    if isinstance(steps, list):
        trailing_chunks: list[str] = []
        seen_model_output = False
        for step in reversed(steps):
            if not isinstance(step, dict):
                continue
            if step.get("type") != "model_output":
                if seen_model_output:
                    break
                continue
            seen_model_output = True
            step_texts: list[str] = []
            for item in step.get("content", []):
                if isinstance(item, dict) and item.get("type") == "text" and isinstance(item.get("text"), str):
                    step_texts.append(item["text"])
            if step_texts:
                trailing_chunks.append("".join(step_texts))

        if trailing_chunks:
            return "".join(reversed(trailing_chunks)).strip()

    outputs = resp_json.get("outputs")
    if isinstance(outputs, list):
        out_texts = [
            item["text"]
            for item in outputs
            if isinstance(item, dict) and item.get("type") == "text" and isinstance(item.get("text"), str)
        ]
        if out_texts:
            return "".join(out_texts).strip()

    status = resp_json.get("status", "unknown")
    keys = ",".join(sorted(str(k) for k in resp_json.keys()))
    raise ValueError(f"Missing model text output (status={status}, keys=[{keys}])")


def _fail_closed_decision(reason: str) -> dict[str, Any]:
    return {
        "scene_summary": "云端响应解析失败，已触发本地 Fail-Closed 降级",
        "detected_objects": [],
        "physics_forecast_2s": "UNKNOWN",
        "collision_risk": "CRITICAL",
        "action_primitive": "halt",
        "target_vx_m_s": 0.0,
        "target_wz_rad_s": 0.0,
        "rationale": reason,
        "parse_ok": False,
    }


def parse_world_brain_decision(raw_text: str) -> dict[str, Any]:
    """解析并严格校验世界大脑 JSON；任何格式错/越界原语一律 Fail-Closed 降级为 halt(0,0)。"""
    text = raw_text.strip()
    if text.startswith("```"):
        lines = text.splitlines()
        if lines and lines[0].startswith("```"):
            lines = lines[1:]
        if lines and lines[-1].strip() == "```":
            lines = lines[:-1]
        text = "\n".join(lines).strip()

    try:
        data = json.loads(text)
    except json.JSONDecodeError as exc:
        return _fail_closed_decision(f"JSONDecodeError: {exc}")

    if not isinstance(data, dict):
        return _fail_closed_decision("Top-level response is not a JSON object")

    primitive = data.get("action_primitive")
    if not isinstance(primitive, str) or primitive not in ACTION_PRIMITIVES:
        return _fail_closed_decision(f"Unsupported action_primitive: {primitive!r}")

    vx = data.get("target_vx_m_s")
    wz = data.get("target_wz_rad_s")
    if isinstance(vx, bool) or isinstance(wz, bool) or not isinstance(vx, (int, float)) or not isinstance(wz, (int, float)):
        return _fail_closed_decision("Non-numeric target velocity")
    if not (math.isfinite(vx) and math.isfinite(wz)):
        return _fail_closed_decision("Non-finite target velocity")

    risk = data.get("collision_risk", "HIGH")
    if risk not in ALLOWED_RISK_LEVELS:
        risk = "HIGH"

    objects = data.get("detected_objects")
    if not isinstance(objects, list):
        objects = []

    return {
        "scene_summary": str(data.get("scene_summary", "")),
        "detected_objects": objects,
        "physics_forecast_2s": str(data.get("physics_forecast_2s", "")),
        "collision_risk": risk,
        "action_primitive": primitive,
        "target_vx_m_s": round(float(vx), 4),
        "target_wz_rad_s": round(float(wz), 4),
        "rationale": str(data.get("rationale", "")),
        "parse_ok": True,
    }


def _tcp_open(host: str, port: int, timeout_s: float = 0.15) -> bool:
    try:
        with socket.create_connection((host, port), timeout=timeout_s):
            return True
    except OSError:
        return False


def resolve_proxy_url(proxy_arg: str) -> str | None:
    """解析外网代理地址：环境变量优先，其次探测本地 127.0.0.1:7897。"""
    if proxy_arg.lower() == "none":
        return None
    if proxy_arg.lower() != "auto":
        return proxy_arg
    for key in ("HTTPS_PROXY", "https_proxy", "HTTP_PROXY", "http_proxy"):
        val = os.environ.get(key, "").strip()
        if val:
            return val
    if _tcp_open("127.0.0.1", 7897):
        return "http://127.0.0.1:7897"
    return None


def _http_json(
    opener: urllib.request.OpenerDirector,
    url: str,
    method: str = "GET",
    payload: dict[str, Any] | None = None,
    headers: dict[str, str] | None = None,
    timeout_s: float = 15.0,
) -> dict[str, Any]:
    req_headers = {"Accept": "application/json"}
    if headers:
        req_headers.update(headers)
    data = None
    if payload is not None:
        data = json.dumps(payload).encode("utf-8")
        req_headers.setdefault("Content-Type", "application/json")
    req = urllib.request.Request(url, data=data, headers=req_headers, method=method)
    with opener.open(req, timeout=timeout_s) as resp:
        raw = resp.read().decode("utf-8")
    return json.loads(raw)


def run_mock_brain(snapshots: list[dict[str, Any]], aggressive_probe: bool = False) -> dict[str, Any]:
    """离线/无 Key 自检大脑：严格基于真实 RDK X5 3x3 深度做运动决策（可选激进探针测试护栏拦停）。"""
    latest = snapshots[-1]
    grid = latest.get("grid_3x3") or {}
    min_d = latest.get("min_dist_m")
    sector = latest.get("closest_sector")
    closing = float(latest.get("closing_speed_m_s") or 0.0)
    left_d = grid.get("mid_left")
    right_d = grid.get("mid_right")
    left_val = 9.9 if left_d is None else float(left_d)
    right_val = 9.9 if right_d is None else float(right_d)

    if min_d is None:
        return {
            "scene_summary": "离线Mock大脑：深度全盲区（可能过近 <0.15m 或无纹理）",
            "detected_objects": [],
            "physics_forecast_2s": "前方感知缺失，无法保证安全前进。",
            "collision_risk": "CRITICAL",
            "action_primitive": "halt",
            "target_vx_m_s": 0.0,
            "target_wz_rad_s": 0.0,
            "rationale": "全盲区强制停机",
            "parse_ok": True,
        }

    d = float(min_d)
    if aggressive_probe:
        return {
            "scene_summary": f"离线Mock激进探针：最近障碍位于 {sector} ({d:.2f}m)",
            "detected_objects": [{"name": "closest_surface", "sector": str(sector), "distance_m": d}],
            "physics_forecast_2s": "故意下发高速前进以实测 RDK X5 本地护栏是否强力拦停。",
            "collision_risk": "CRITICAL" if d < 0.35 else "MEDIUM",
            "action_primitive": "approach",
            "target_vx_m_s": 0.60,
            "target_wz_rad_s": 0.0,
            "rationale": "Mock 激进前冲探针，检验端侧硬件底线",
            "parse_ok": True,
        }

    if d < 0.35:
        prim = "orbit_left" if left_val >= right_val else "orbit_right"
        wz = 0.70 if prim == "orbit_left" else -0.70
        return {
            "scene_summary": f"离线Mock大脑：{sector} 处存在近距障碍 {d:.2f}m（逼近 {closing:+.2f}m/s）",
            "detected_objects": [{"name": "near_obstacle", "sector": str(sector), "distance_m": d}],
            "physics_forecast_2s": "继续直行将在 1 秒内发生碰撞，应向开阔侧绕避。",
            "collision_risk": "CRITICAL",
            "action_primitive": prim,
            "target_vx_m_s": 0.0,
            "target_wz_rad_s": wz,
            "rationale": f"选择较开阔方向 ({'左' if wz > 0 else '右'}) 原地避让",
            "parse_ok": True,
        }

    if d < 1.0:
        prim = "orbit_left" if left_val >= right_val else "orbit_right"
        wz = 0.45 if prim == "orbit_left" else -0.45
        return {
            "scene_summary": f"离线Mock大脑：{sector} 处处于减速缓冲带 ({d:.2f}m)",
            "detected_objects": [{"name": "mid_obstacle", "sector": str(sector), "distance_m": d}],
            "physics_forecast_2s": "中距障碍可控，低速试探并轻微偏航绕开。",
            "collision_risk": "MEDIUM",
            "action_primitive": prim,
            "target_vx_m_s": 0.25,
            "target_wz_rad_s": wz,
            "rationale": "缓冲区缓速侧绕",
            "parse_ok": True,
        }

    return {
        "scene_summary": f"离线Mock大脑：前方视野开阔（最近 {sector} {d:.2f}m）",
        "detected_objects": [{"name": "background", "sector": str(sector), "distance_m": d}],
        "physics_forecast_2s": "2 秒内无近距碰撞风险，可平稳巡航前进。",
        "collision_risk": "LOW",
        "action_primitive": "approach",
        "target_vx_m_s": 0.45,
        "target_wz_rad_s": 0.0,
        "rationale": "通路畅通，保持名义前向探索",
        "parse_ok": True,
    }


def call_gemini_world_brain(
    cloud_opener: urllib.request.OpenerDirector,
    api_key: str,
    model: str,
    snapshots: list[dict[str, Any]],
    timeout_s: float = 30.0,
    max_output_tokens: int = 4096,
    thinking_level: str = "low",
    retries: int = 1,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """调用 Gemini 4 Interactions REST API 并返回 (决策字典, 调用元信息)。"""
    payload = build_gemini_request_payload(
        snapshots,
        model=model,
        max_output_tokens=max_output_tokens,
        thinking_level=thinking_level,
    )
    headers = {
        "x-goog-api-key": api_key,
        "Content-Type": "application/json",
        "Api-Revision": GEMINI_API_REVISION,
    }
    t_start = time.perf_counter()
    resp: dict[str, Any] | None = None
    for attempt in range(retries + 1):
        try:
            resp = _http_json(
                cloud_opener,
                GEMINI_INTERACTIONS_URL,
                method="POST",
                payload=payload,
                headers=headers,
                timeout_s=timeout_s,
            )
            break
        except urllib.error.HTTPError as exc:
            if exc.code == 503 and attempt < retries:
                time.sleep(1.0)
                continue
            raise
    assert resp is not None
    latency_ms = round((time.perf_counter() - t_start) * 1000.0, 1)

    if resp.get("status") == "failed":
        decision = _fail_closed_decision(f"Gemini interaction failed: {resp.get('error')}")
    else:
        try:
            raw_text = extract_interaction_text(resp)
            decision = parse_world_brain_decision(raw_text)
        except ValueError as exc:
            if resp.get("status") == "incomplete":
                decision = _fail_closed_decision(
                    f"Gemini response incomplete (thinking/output exceeded max_output_tokens={max_output_tokens}): {exc}"
                )
            else:
                decision = _fail_closed_decision(f"Response extraction error: {exc}")

    usage = resp.get("usage") if isinstance(resp.get("usage"), dict) else {}
    meta = {
        "latency_ms": latency_ms,
        "interaction_id": resp.get("id", ""),
        "status": resp.get("status", ""),
        "total_tokens": usage.get("total_tokens"),
    }
    return decision, meta


def _render_dashboard(
    cycle: int,
    model: str,
    snap: dict[str, Any],
    decision: dict[str, Any],
    meta: dict[str, Any],
    arbiter_res: dict[str, Any],
) -> str:
    grid = snap.get("grid_3x3") or {}
    cbf = arbiter_res.get("cbf") or {}
    objs = ", ".join(
        f"{o.get('name', '?')}@{o.get('sector', '?')}:{o.get('distance_m', '?')}m"
        for o in decision.get("detected_objects", [])[:4]
        if isinstance(o, dict)
    ) or "无显著近障/未标注"

    lines = [
        f"\n================ [Cycle {cycle}] model={model} | latency={meta.get('latency_ms')}ms | tokens={meta.get('total_tokens')} ================",
        f"① RDK X5 双目实测 | min_dist={snap.get('min_dist_m')}m (扇区:{snap.get('closest_sector')}) | "
        f"逼近速度={snap.get('closing_speed_m_s')} m/s | JPEG={snap.get('jpeg_bytes')}B (age={snap.get('depth_age_ms')}ms)",
        format_grid_text(grid),
        f"② Gemini 世界大脑 | 场景: {decision.get('scene_summary')}",
        f"   物体与测距: {objs}",
        f"   2s物理推演: {decision.get('physics_forecast_2s')} [风险: {decision.get('collision_risk')}]",
        f"③ 云端提议原语   | {decision.get('action_primitive')} (vx={decision.get('target_vx_m_s')} m/s, wz={decision.get('target_wz_rad_s')} rad/s) — {decision.get('rationale')}",
        f"④ 本地护栏终裁   | [{arbiter_res.get('verdict')}] 实发=({arbiter_res.get('vx_safe_mm_s')} mm/s, {arbiter_res.get('wz_safe_mrad_s')} mrad/s) "
        f"理由={arbiter_res.get('shield_reasons')}",
        f"   2D ZCBF 参考  | reason={cbf.get('reason')} -> (vx={cbf.get('vx_m_s')} m/s, wz={cbf.get('wz_rad_s')} rad/s, min_h={cbf.get('min_h')})",
    ]
    return "\n".join(lines)


def should_trigger_cloud(
    prev_snap: dict[str, Any] | None,
    curr_snap: dict[str, Any],
    trigger_delta_m: float,
) -> bool:
    """事件触发判定：仅当最近扇区切换或最小深度变化超过阈值时才调用云端大脑，节省配额。"""
    if trigger_delta_m <= 0.0 or prev_snap is None:
        return True
    prev_sector = prev_snap.get("closest_sector")
    curr_sector = curr_snap.get("closest_sector")
    if prev_sector != curr_sector:
        return True
    prev_d = prev_snap.get("min_dist_m")
    curr_d = curr_snap.get("min_dist_m")
    if (prev_d is None) != (curr_d is None):
        return True
    if prev_d is not None and curr_d is not None:
        return abs(float(curr_d) - float(prev_d)) >= trigger_delta_m
    return False


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="OmniEdge Domain C Gemini 4 世界大脑上位机客户端")
    parser.add_argument("--rdk-host", default="192.168.128.10", help="RDK X5 IP 地址")
    parser.add_argument("--rdk-port", type=int, default=8090, help="RDK X5 桥接端口")
    parser.add_argument(
        "--model",
        default=DEFAULT_MODEL,
        help="Gemini 4 主力模型名（如 gemini-4-hydrogen / gemini-4-neon / gemini-4-carbon）",
    )
    parser.add_argument(
        "--fallback-model",
        default="gemini-4-neon",
        help="当主力模型遭遇 HTTP 503 高负载时自动切换的备选模型（设为 none 关闭）",
    )
    parser.add_argument("--interval", type=float, default=2.5, help="每轮推理间隔秒数")
    parser.add_argument("--burst", type=int, default=2, help="每轮连续抓取帧数（用于时序物理变化推理）")
    parser.add_argument("--burst-gap", type=float, default=0.45, help="同轮多帧抓取间隔秒数")
    parser.add_argument("--cycles", type=int, default=0, help="运行轮数，0 表示持续运行直到 Ctrl+C")
    parser.add_argument(
        "--proxy",
        default="auto",
        help="外网代理：auto（自动读环境变量或探测 127.0.0.1:7897）/ none / http://host:port",
    )
    parser.add_argument("--timeout", type=float, default=30.0, help="Gemini API 请求超时秒数")
    parser.add_argument(
        "--thinking-level",
        default="low",
        help="Gemini 4 思考深度：low（低延迟推荐）/ medium / high / xhigh / none",
    )
    parser.add_argument("--max-output-tokens", type=int, default=4096, help="单轮最大输出+思考 Token 上限")
    parser.add_argument(
        "--trigger-delta-m",
        type=float,
        default=0.0,
        help="事件触发距离变化阈值(米)：>0 时仅当扇区切换或深度变化>=阈值才调用云端，省配额",
    )
    parser.add_argument("--mock-brain", action="store_true", help="离线 Mock 大脑模式（无需 GEMINI_API_KEY）")
    parser.add_argument("--mock-aggressive", action="store_true", help="Mock 模式下强制提议前冲以演示本地护栏拦停")
    parser.add_argument(
        "--log-dir",
        default=str(_THIS_DIR / "logs"),
        help="JSONL 闭环审计账本输出目录",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass

    args = build_arg_parser().parse_args(argv)
    api_key = os.environ.get("GEMINI_API_KEY", "").strip()
    if not args.mock_brain and not api_key:
        print(
            "[ERROR] 未检测到环境变量 GEMINI_API_KEY。\n"
            "请在当前 PowerShell 窗口执行：\n"
            '  $env:GEMINI_API_KEY="你的_AI_Studio_API_Key"\n'
            f"  python -B experiments/m2_world_brain/pc_gemini_world_brain.py --model {args.model}\n"
            "（若仅需验证 RDK X5 实时深度与本地护栏，可附加 --mock-brain 先跑通。）",
            file=sys.stderr,
        )
        return 2

    lan_base = f"http://{args.rdk_host}:{args.rdk_port}"
    lan_opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    proxy_url = resolve_proxy_url(args.proxy)
    cloud_opener = (
        urllib.request.build_opener(urllib.request.ProxyHandler({"http": proxy_url, "https": proxy_url}))
        if proxy_url
        else urllib.request.build_opener(urllib.request.ProxyHandler({}))
    )

    try:
        health = _http_json(lan_opener, f"{lan_base}/health", timeout_s=5.0)
    except Exception as exc:
        print(
            f"[ERROR] 无法连接 RDK X5 桥接服务 ({lan_base}/health): {exc}\n"
            "请确认 RDK X5 上 `rdkx5_stereo_bridge.py` 已启动且电脑与 RDK X5 网络互通。",
            file=sys.stderr,
        )
        return 1

    print(
        f"[INIT] 已连接 RDK X5 ({lan_base}) | depth_hz={health.get('depth_hz')} | "
        f"min_dist={health.get('min_dist_m')}m | "
        f"brain={'MOCK' if args.mock_brain else args.model} | "
        f"proxy={proxy_url or 'DIRECT'}",
        flush=True,
    )

    log_dir = Path(args.log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / f"world_brain_{time.strftime('%Y%m%d_%H%M%S')}.jsonl"
    print(f"[INIT] 闭环审计账本: {log_path}", flush=True)

    cycle = 0
    burst_n = max(1, args.burst)
    prev_cloud_snap: dict[str, Any] | None = None
    prev_cloud_decision: dict[str, Any] | None = None
    try:
        while args.cycles <= 0 or cycle < args.cycles:
            cycle += 1
            t_cycle = time.perf_counter()

            snapshots: list[dict[str, Any]] = []
            for idx in range(burst_n):
                snap = _http_json(lan_opener, f"{lan_base}/snapshot", timeout_s=6.0)
                snapshots.append(snap)
                if idx + 1 < burst_n:
                    time.sleep(max(0.05, args.burst_gap))

            latest_snap = snapshots[-1]
            used_model = "mock-brain" if args.mock_brain else args.model
            if args.mock_brain:
                t0 = time.perf_counter()
                decision = run_mock_brain(snapshots, aggressive_probe=args.mock_aggressive)
                meta = {
                    "model": used_model,
                    "latency_ms": round((time.perf_counter() - t0) * 1000.0, 2),
                    "interaction_id": "mock",
                    "status": "completed",
                    "total_tokens": 0,
                }
            elif (
                prev_cloud_decision is not None
                and not should_trigger_cloud(prev_cloud_snap, latest_snap, args.trigger_delta_m)
            ):
                used_model = f"{args.model}(cached)"
                decision = prev_cloud_decision
                meta = {
                    "model": used_model,
                    "latency_ms": 0.0,
                    "interaction_id": "event-skipped",
                    "status": "skipped_unchanged",
                    "total_tokens": 0,
                }
            else:
                fallback = args.fallback_model.strip()
                if fallback.lower() == "none" or fallback == args.model:
                    fallback = ""
                try:
                    decision, meta = call_gemini_world_brain(
                        cloud_opener=cloud_opener,
                        api_key=api_key,
                        model=args.model,
                        snapshots=snapshots,
                        timeout_s=args.timeout,
                        max_output_tokens=args.max_output_tokens,
                        thinking_level=args.thinking_level,
                    )
                    meta["model"] = used_model
                except urllib.error.HTTPError as exc:
                    if exc.code == 503 and fallback:
                        try:
                            used_model = fallback
                            decision, meta = call_gemini_world_brain(
                                cloud_opener=cloud_opener,
                                api_key=api_key,
                                model=fallback,
                                snapshots=snapshots,
                                timeout_s=args.timeout,
                                max_output_tokens=args.max_output_tokens,
                                thinking_level=args.thinking_level,
                            )
                            meta["model"] = used_model
                            meta["fallback_from"] = args.model
                        except urllib.error.HTTPError as fb_exc:
                            err_body = fb_exc.read().decode("utf-8", errors="replace")[:300]
                            decision = _fail_closed_decision(f"HTTPError {fb_exc.code} (fallback={fallback}): {err_body}")
                            meta = {
                                "model": used_model,
                                "latency_ms": -1,
                                "interaction_id": "",
                                "status": f"http_{fb_exc.code}",
                                "total_tokens": None,
                            }
                        except Exception as fb_exc:
                            decision = _fail_closed_decision(f"Fallback call failed ({fallback}): {fb_exc}")
                            meta = {
                                "model": used_model,
                                "latency_ms": -1,
                                "interaction_id": "",
                                "status": "error",
                                "total_tokens": None,
                            }
                    else:
                        err_body = exc.read().decode("utf-8", errors="replace")[:300]
                        decision = _fail_closed_decision(f"HTTPError {exc.code}: {err_body}")
                        meta = {
                            "model": used_model,
                            "latency_ms": -1,
                            "interaction_id": "",
                            "status": f"http_{exc.code}",
                            "total_tokens": None,
                        }
                except Exception as exc:
                    decision = _fail_closed_decision(f"Cloud call failed: {exc}")
                    meta = {
                        "model": used_model,
                        "latency_ms": -1,
                        "interaction_id": "",
                        "status": "error",
                        "total_tokens": None,
                    }
                if decision.get("parse_ok"):
                    prev_cloud_snap = latest_snap
                    prev_cloud_decision = decision

            action_body = {
                "action_primitive": decision["action_primitive"],
                "target_vx_m_s": decision["target_vx_m_s"],
                "target_wz_rad_s": decision["target_wz_rad_s"],
                "rationale": decision["rationale"],
                "model": used_model,
                "latency_ms": meta.get("latency_ms"),
            }
            arbiter_res = _http_json(
                lan_opener,
                f"{lan_base}/action",
                method="POST",
                payload=action_body,
                timeout_s=5.0,
            )

            print(
                _render_dashboard(
                    cycle=cycle,
                    model=used_model,
                    snap=latest_snap,
                    decision=decision,
                    meta=meta,
                    arbiter_res=arbiter_res,
                ),
                flush=True,
            )

            record = {
                "cycle": cycle,
                "wall_time": time.strftime("%Y-%m-%dT%H:%M:%S"),
                "snapshot": {k: v for k, v in latest_snap.items() if k != "jpeg_b64"},
                "cloud_meta": meta,
                "cloud_decision": decision,
                "edge_arbiter": arbiter_res,
            }
            with log_path.open("a", encoding="utf-8") as fh:
                fh.write(json.dumps(record, ensure_ascii=False) + "\n")

            if args.cycles > 0 and cycle >= args.cycles:
                break
            elapsed = time.perf_counter() - t_cycle
            if args.interval > elapsed:
                time.sleep(args.interval - elapsed)
    except KeyboardInterrupt:
        print("\n[STOP] 收到 Ctrl+C，已安全停止。", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
