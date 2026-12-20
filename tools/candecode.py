#!/usr/bin/env python3
"""人类可读 CAN-FD 实时嗅探与离线十六进制解码工具（纯标准库，复用 omni_gateway.proto）。

典型用法：
  1. 离线解码单帧（配合 candump 日志复制排查）：
     python tools/candecode.py --hex "101#0100102700009001000002020000XXXX"
  2. Linux/RDK X5 实时抓包翻译（替代人眼算小端十六进制）：
     python3 tools/candecode.py --iface can0
"""

from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
from dataclasses import asdict
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "edge-ros2") not in sys.path:
    sys.path.insert(0, str(ROOT / "edge-ros2"))

from omni_gateway.proto import (  # noqa: E402
    CmdActuatorVec,
    CmdMotionHb,
    CtrlSpace,
    EmbodimentType,
    EventFlag,
    ExecMode,
    FsmState,
    MgmtMsgType,
    SafetyVeto,
    SysMgmtReq,
    SysMgmtRsp,
    TlmActuatorFast,
    TlmChassisFast,
    TlmPowerHealth,
    TlmSensorSync,
)

# 帧 ID -> 自动生成的契约 dataclass 类型映射表（统一查表分发，消除冗余分支）
_FRAME_CODECS: dict[int, type] = {
    CmdMotionHb.CAN_ID: CmdMotionHb,
    TlmChassisFast.CAN_ID: TlmChassisFast,
    TlmPowerHealth.CAN_ID: TlmPowerHealth,
    SysMgmtReq.CAN_ID: SysMgmtReq,
    SysMgmtRsp.CAN_ID: SysMgmtRsp,
    CmdActuatorVec.CAN_ID: CmdActuatorVec,
    TlmActuatorFast.CAN_ID: TlmActuatorFast,
    TlmSensorSync.CAN_ID: TlmSensorSync,
}


def _enum_label(enum_cls: Any, value: int) -> str:
    try:
        return enum_cls(value).name
    except ValueError:
        return f"UNKNOWN({value})"


def _veto_flags(mask: int) -> list[str]:
    return [bit.name for bit in SafetyVeto if mask & int(bit)]


def _event_flags(mask: int) -> list[str]:
    return [bit.name for bit in EventFlag if mask & int(bit)]


def decode_canfd_frame(can_id: int, payload: bytes) -> dict[str, Any]:
    """根据 CAN ID 将原始二进制载荷解析为带枚举/位图语义的可读字典；异常帧不崩溃且标明错误。"""
    codec = _FRAME_CODECS.get(can_id)
    if codec is None:
        return {
            "can_id": f"0x{can_id:03X}",
            "frame_name": "UNKNOWN",
            "ok": False,
            "error": "UNREGISTERED_CAN_ID",
            "raw_hex": payload.hex(),
        }

    try:
        pkt = codec.unpack(payload)
    except ValueError as exc:
        return {
            "can_id": f"0x{can_id:03X}",
            "frame_name": codec.__name__,
            "ok": False,
            "error": str(exc),
            "raw_hex": payload.hex(),
        }

    fields = asdict(pkt)
    if isinstance(pkt, CmdMotionHb):
        fields["req_state_name"] = _enum_label(FsmState, pkt.req_state)
        fields["exec_mode_name"] = _enum_label(ExecMode, pkt.exec_mode)
    elif isinstance(pkt, TlmChassisFast):
        fields["fsm_state_name"] = _enum_label(FsmState, pkt.fsm_state)
        fields["fault_names"] = _veto_flags(pkt.fault_bits)
    elif isinstance(pkt, TlmPowerHealth):
        fields["pwr_state_name"] = _enum_label(FsmState, pkt.pwr_state)
    elif isinstance(pkt, (SysMgmtReq, SysMgmtRsp)):
        fields["msg_type_name"] = _enum_label(MgmtMsgType, pkt.msg_type)
        fields["payload_hex"] = pkt.payload.hex()
        fields.pop("payload", None)
    elif isinstance(pkt, CmdActuatorVec):
        fields["embodiment_name"] = _enum_label(EmbodimentType, pkt.embodiment_id)
        fields["ctrl_space_name"] = _enum_label(CtrlSpace, pkt.ctrl_space)
        fields["req_state_name"] = _enum_label(FsmState, pkt.req_state)
        fields["exec_mode_name"] = _enum_label(ExecMode, pkt.exec_mode)
    elif isinstance(pkt, TlmActuatorFast):
        fields["embodiment_name"] = _enum_label(EmbodimentType, pkt.embodiment_id)
        fields["fsm_state_name"] = _enum_label(FsmState, pkt.fsm_state)
        fields["event_names"] = _event_flags(pkt.event_flags)
        fields["fault_names"] = _veto_flags(pkt.fault_bits)

    return {
        "can_id": f"0x{can_id:03X}",
        "frame_name": codec.__name__,
        "ok": True,
        "fields": fields,
    }


def parse_candump_expr(expr: str) -> tuple[int, bytes]:
    """解析类似 '101#AABBCC...' 的离线帧表达式。"""
    if "#" not in expr:
        raise ValueError("Expected '<hex_can_id>#<hex_payload>'")
    cid_str, data_str = expr.strip().split("#", 1)
    can_id = int(cid_str, 16)
    payload = bytes.fromhex(data_str.replace(" ", ""))
    return can_id, payload


def sniff_socketcan(iface: str, limit: int = 0) -> None:
    """在 Linux/RDK X5 上阻塞监听 SocketCAN CAN-FD 网卡并实时打印解码结果。"""
    if not hasattr(socket, "AF_CAN"):
        raise RuntimeError("SocketCAN AF_CAN is only supported on Linux.")
    can_raw_fd_frames = 5
    fmt = "<IBB2x64s"
    frame_size = struct.calcsize(fmt)

    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.setsockopt(socket.SOL_CAN_RAW, can_raw_fd_frames, 1)
    sock.bind((iface,))

    count = 0
    try:
        while limit <= 0 or count < limit:
            raw = sock.recv(frame_size)
            can_id, length, _flags, data = struct.unpack(fmt, raw)
            decoded = decode_canfd_frame(can_id & 0x1FFFFFFF, data[:length])
            print(json.dumps(decoded, ensure_ascii=False))
            count += 1
    finally:
        sock.close()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Human-readable CAN-FD decoder for omni-edge-infra")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--hex", help="Decode one offline frame formatted as '<hex_id>#<hex_payload>'")
    group.add_argument("--iface", help="Sniff live Linux SocketCAN interface (e.g. vcan0 or can0)")
    parser.add_argument("--limit", type=int, default=0, help="Stop after N frames when using --iface")
    args = parser.parse_args(argv)

    if args.hex:
        can_id, payload = parse_candump_expr(args.hex)
        result = decode_canfd_frame(can_id, payload)
        print(json.dumps(result, indent=2, ensure_ascii=False))
        return 0 if result["ok"] else 1

    sniff_socketcan(args.iface, limit=args.limit)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
