"""针对 tools/candecode.py 的全帧类型解码与异常容错单元测试。"""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "edge-ros2"))

import candecode  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    CmdMotionHb,
    ExecMode,
    FsmState,
    MgmtMsgType,
    SafetyVeto,
    SysMgmtReq,
    SysMgmtRsp,
    TlmChassisFast,
    TlmPowerHealth,
)


class CanDecodeTests(unittest.TestCase):
    def test_decodes_all_five_contract_frames_with_human_labels(self) -> None:
        """全部 5 类契约帧（含 CAN-FD 补齐尾零字节）必须能正确解析枚举与故障位图。"""
        frames = [
            CmdMotionHb(seq_id=7, vx_mm_s=350, wz_mrad_s=-80, req_state=int(FsmState.ACTIVE), exec_mode=int(ExecMode.VLA)),
            TlmChassisFast(
                seq_id=9,
                echo_cmd_seq=7,
                fsm_state=int(FsmState.SAFE_STOP),
                fault_bits=int(SafetyVeto.HEARTBEAT_TIMEOUT | SafetyVeto.OVERCURRENT),
            ),
            TlmPowerHealth(bus_mv=12100, curr_ma=850, power_mw=10285, pwr_state=int(FsmState.ACTIVE)),
            SysMgmtReq(msg_type=int(MgmtMsgType.CAPABILITY_QUERY), seq_id=1),
            SysMgmtRsp(msg_type=int(MgmtMsgType.CLEAR_FAULT), status=0, seq_id=1),
        ]
        for pkt in frames:
            padded = pkt.pack().ljust(64, b"\x00")
            res = candecode.decode_canfd_frame(pkt.CAN_ID, padded)
            self.assertTrue(res["ok"], f"Failed to decode {pkt.__class__.__name__}: {res}")

        tlm_res = candecode.decode_canfd_frame(frames[1].CAN_ID, frames[1].pack())
        self.assertEqual(tlm_res["fields"]["fsm_state_name"], "SAFE_STOP")
        self.assertEqual(tlm_res["fields"]["fault_names"], ["HEARTBEAT_TIMEOUT", "OVERCURRENT"])

    def test_negative_cases_crc_tamper_short_unknown_and_bad_hex(self) -> None:
        """CRC 篡改帧、截断短帧、未注册 CAN ID 与非法 --hex 表达式均须安全返回失败而不崩溃。"""
        raw = bytearray(CmdMotionHb(seq_id=1).pack())
        raw[2] ^= 0xFF
        bad_crc = candecode.decode_canfd_frame(CmdMotionHb.CAN_ID, bytes(raw))
        self.assertFalse(bad_crc["ok"])
        self.assertIn("CRC mismatch", bad_crc["error"])

        short_res = candecode.decode_canfd_frame(CmdMotionHb.CAN_ID, b"\x01\x02")
        self.assertFalse(short_res["ok"])

        unk_res = candecode.decode_canfd_frame(0x7FF, b"\xAA\xBB")
        self.assertFalse(unk_res["ok"])
        self.assertEqual(unk_res["error"], "UNREGISTERED_CAN_ID")

        with self.assertRaises(ValueError):
            candecode.parse_candump_expr("invalid_without_hash")


if __name__ == "__main__":
    unittest.main()
