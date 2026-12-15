#!/usr/bin/env python3
"""纯标准库数据飞轮桥接器：将 ops-agent 黑匣子事故转储转换为 LeRobot 训练轨迹。

输入：ops-agent 落盘的 `<incident_id>.meta.json` 与 `<incident_id>.omni_bb.jsonl`；
解码：调用 `edge-ros2/omni_gateway/proto.py` 解包 `0x101 (CMD_MOTION_HB)` 与 `0x201 (TLM_CHASSIS_FAST)`；
输出：标准化 `[-1, 1]` 范围的 LeRobot 兼容轨迹文件 `episodes.jsonl` + `dataset_info.json`。
"""

from __future__ import annotations

import json
import re
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent.parent
if str(ROOT / "edge-ros2") not in sys.path:
    sys.path.insert(0, str(ROOT / "edge-ros2"))

from omni_gateway.proto import CmdMotionHb, TlmChassisFast  # noqa: E402

INCIDENT_ID_RE = re.compile(r"^[A-Za-z0-9_.-]+$")


@dataclass(frozen=True)
class BridgeStats:
    """单次黑匣子转 LeRobot 数据集的对齐统计与异常计数。"""

    incident_id: str
    total_frames: int
    exported_steps: int
    rejected_corrupted: int
    rejected_non_monotonic: int
    output_dir: str


def _clamp_norm(val: float, max_abs: float) -> float:
    if max_abs <= 0:
        raise ValueError("max_abs must be > 0")
    scaled = val / max_abs
    return max(-1.0, min(1.0, round(scaled, 6)))


def _safe_load_incident_files(dump_dir: Path, incident_id: str) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    """严格校验 incident_id 并防御路径穿越后读取 .meta.json 与 .omni_bb.jsonl。"""
    if not incident_id or not INCIDENT_ID_RE.match(incident_id) or ".." in incident_id:
        raise ValueError(f"Invalid incident_id (path traversal blocked): {incident_id!r}")

    base = dump_dir.resolve()
    meta_path = (base / f"{incident_id}.meta.json").resolve()
    data_path = (base / f"{incident_id}.omni_bb.jsonl").resolve()
    if not meta_path.is_relative_to(base) or not data_path.is_relative_to(base):
        raise ValueError(f"Incident path escapes dump_dir: {incident_id!r}")
    if not meta_path.is_file() or not data_path.is_file():
        raise FileNotFoundError(f"Missing incident files for {incident_id!r} in {base}")

    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    records: list[dict[str, Any]] = []
    for line in data_path.read_text(encoding="utf-8").splitlines():
        text = line.strip()
        if not text:
            continue
        records.append(json.loads(text))
    return meta, records


def convert_incident_to_lerobot(
    dump_dir: Path,
    incident_id: str,
    out_dir: Path,
    max_vx_mm_s: float = 800.0,
    max_wz_mrad_s: float = 1500.0,
) -> BridgeStats:
    """将一条黑匣子日志按控制指令与底盘遥测对齐，输出 LeRobot 风格数据集。"""
    meta, records = _safe_load_incident_files(dump_dir, incident_id)

    last_ts = -1
    latest_tlm: TlmChassisFast | None = None
    rejected_corrupted = 0
    rejected_non_monotonic = 0
    aligned_rows: list[dict[str, Any]] = []

    for rec in records:
        ts_ms = rec.get("ts_ms")
        topic = rec.get("topic")
        payload_hex = rec.get("payload_hex")
        if isinstance(ts_ms, bool) or not isinstance(ts_ms, int) or ts_ms < 0:
            rejected_corrupted += 1
            continue
        if ts_ms < last_ts:
            rejected_non_monotonic += 1
            continue
        last_ts = ts_ms

        if not isinstance(topic, str) or not isinstance(payload_hex, str):
            rejected_corrupted += 1
            continue
        try:
            raw = bytes.fromhex(payload_hex)
        except ValueError:
            rejected_corrupted += 1
            continue

        if topic == "/can/tlm_chassis_fast":
            try:
                latest_tlm = TlmChassisFast.unpack(raw)
            except ValueError:
                rejected_corrupted += 1
                continue
        elif topic == "/can/cmd_motion_hb":
            try:
                cmd = CmdMotionHb.unpack(raw)
            except ValueError:
                rejected_corrupted += 1
                continue

            vx_act = latest_tlm.vx_act_mm_s if latest_tlm is not None else 0
            wz_act = latest_tlm.wz_act_mrad_s if latest_tlm is not None else 0
            fsm_state = latest_tlm.fsm_state if latest_tlm is not None else int(cmd.req_state)
            aligned_rows.append(
                {
                    "episode_index": 0,
                    "frame_index": len(aligned_rows),
                    "timestamp_ms": ts_ms,
                    "observation.state": [
                        _clamp_norm(float(vx_act), max_vx_mm_s),
                        _clamp_norm(float(wz_act), max_wz_mrad_s),
                        round(float(fsm_state) / 6.0, 6),
                    ],
                    "action": [
                        _clamp_norm(float(cmd.vx_mm_s), max_vx_mm_s),
                        _clamp_norm(float(cmd.wz_mrad_s), max_wz_mrad_s),
                    ],
                    "next.reward": 0.0 if (latest_tlm and latest_tlm.fault_bits != 0) else 1.0,
                    "exec_mode": int(cmd.exec_mode),
                }
            )

    out_dir.mkdir(parents=True, exist_ok=True)
    episodes_path = out_dir / "episodes.jsonl"
    info_path = out_dir / "dataset_info.json"

    episodes_path.write_text(
        "\n".join(json.dumps(row, ensure_ascii=False) for row in aligned_rows) + ("\n" if aligned_rows else ""),
        encoding="utf-8",
    )
    dataset_info = {
        "format": "lerobot_compatible_v3_telemetry",
        "source_incident_id": incident_id,
        "source_reason": meta.get("reason", "UNKNOWN"),
        "features": {
            "observation.state": {"dtype": "float32", "shape": [3], "names": ["vx_act_norm", "wz_act_norm", "fsm_norm"]},
            "action": {"dtype": "float32", "shape": [2], "names": ["vx_cmd_norm", "wz_cmd_norm"]},
        },
        "normalization_bounds": {"max_vx_mm_s": max_vx_mm_s, "max_wz_mrad_s": max_wz_mrad_s},
        "total_exported_steps": len(aligned_rows),
    }
    info_path.write_text(json.dumps(dataset_info, indent=2, ensure_ascii=False), encoding="utf-8")

    return BridgeStats(
        incident_id=incident_id,
        total_frames=len(records),
        exported_steps=len(aligned_rows),
        rejected_corrupted=rejected_corrupted,
        rejected_non_monotonic=rejected_non_monotonic,
        output_dir=str(out_dir),
    )


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Convert ops-agent blackbox incident to LeRobot JSONL dataset")
    parser.add_argument("--dump-dir", type=Path, required=True)
    parser.add_argument("--incident-id", required=True)
    parser.add_argument("--out-dir", type=Path, required=True)
    args = parser.parse_args()
    stats = convert_incident_to_lerobot(args.dump_dir, args.incident_id, args.out_dir)
    print(json.dumps(asdict(stats), indent=2, ensure_ascii=False))
