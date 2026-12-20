"""P1.1 v0.2.0 通用协议契约、四端生成、版本区间握手与双帧时间同步单元及负面边界测试。"""

from __future__ import annotations

import copy
import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for _p in (str(ROOT / "tools"), str(ROOT / "edge-ros2")):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import candecode  # noqa: E402
import gen_protocol  # noqa: E402
from omni_gateway.frame_sync import (  # noqa: E402
    BodyManifestRsp,
    DualFrameSynchronizer,
    ManifestHandshakeGate,
    ManifestHandshakeReq,
)
from omni_gateway.proto import (  # noqa: E402
    CAN_MTU_BYTES,
    PROTO_MAJOR,
    PROTO_MIN_COMPAT_MINOR,
    PROTO_MINOR,
    PROTO_WIRE_HASH,
    CmdActuatorVec,
    CtrlSpace,
    EmbodimentType,
    EventFlag,
    ExecMode,
    FsmState,
    SafetyVeto,
    TlmActuatorFast,
    TlmSensorSync,
    is_version_compatible,
)


class ProtocolV02Tests(unittest.TestCase):
    def test_four_way_codegen_sync_and_dbc_markers(self) -> None:
        """四端生成产物（C11/Python/C++20/DBC）逐字同步且 DBC 关键信号与值表完整。"""
        self.assertEqual(gen_protocol.main(["--check"]), 0)

        for cls in (CmdActuatorVec, TlmActuatorFast, TlmSensorSync):
            self.assertLessEqual(cls.FRAME_SIZE, CAN_MTU_BYTES)
        self.assertEqual(CmdActuatorVec.FRAME_SIZE, 48)
        self.assertEqual(TlmActuatorFast.FRAME_SIZE, 50)
        self.assertEqual(TlmSensorSync.FRAME_SIZE, 44)

        dbc_text = gen_protocol.DBC_OUT_PATH.read_text(encoding="utf-8")
        self.assertIn('VERSION "0.2.0"', dbc_text)
        self.assertIn("BO_ 273 CMD_ACTUATOR_VEC: 48 A_CORE", dbc_text)
        self.assertIn("BO_ 529 TLM_ACTUATOR_FAST: 50 M_CORE", dbc_text)
        self.assertIn("BO_ 530 TLM_SENSOR_SYNC: 44 M_CORE", dbc_text)
        self.assertIn("SG_ cmd_vec_15 :", dbc_text)
        self.assertIn("SG_ tactile_mv_7 :", dbc_text)
        self.assertIn("VAL_ 273 embodiment_id", dbc_text)

        # --emit-dbc 独立导出路径验证
        with tempfile.TemporaryDirectory() as tmp:
            out_dbc = Path(tmp) / "custom.dbc"
            self.assertEqual(gen_protocol.main(["--emit-dbc", str(out_dbc)]), 0)
            self.assertEqual(out_dbc.read_text(encoding="utf-8"), dbc_text)

    def test_wire_hash_ignores_comments_but_catches_layout_change(self) -> None:
        """仅改 desc/description 不改变 wire_hash；改字段类型或增删字段必须改变 wire_hash。"""
        contract = json.loads(gen_protocol.CONTRACT_PATH.read_text(encoding="utf-8"))
        base_hash = gen_protocol.compute_wire_hash(contract)

        doc_only = copy.deepcopy(contract)
        doc_only["frames"][0]["description"] = "Updated comment only"
        doc_only["frames"][0]["fields"][0]["desc"] = "Updated field comment"
        self.assertEqual(gen_protocol.compute_wire_hash(doc_only), base_hash)

        layout_changed = copy.deepcopy(contract)
        layout_changed["frames"][-1]["fields"][2]["type"] = "int16[8]"
        self.assertNotEqual(gen_protocol.compute_wire_hash(layout_changed), base_hash)

    def test_v02_frames_roundtrip_array_length_and_crc_tamper(self) -> None:
        """N=16 控制/遥测帧与 0x212 传感器帧往返无损；非法数组长度与 CRC 篡改必拒绝。"""
        cmd_vec = tuple(range(-8, 8))
        cmd = CmdActuatorVec(
            seq_id=77,
            a_ts_ms=999123,
            embodiment_id=int(EmbodimentType.TENDON_TENTACLE_4DOF),
            ctrl_space=int(CtrlSpace.POSITION_TICKS),
            dof_count=4,
            req_state=int(FsmState.ACTIVE),
            exec_mode=int(ExecMode.VLA),
            flags=1,
            cmd_vec=cmd_vec,
            chunk_id=12,
        )
        raw_cmd = cmd.pack()
        self.assertEqual(len(raw_cmd), 48)
        dec_cmd = CmdActuatorVec.unpack(raw_cmd)
        self.assertEqual(dec_cmd.cmd_vec, cmd_vec)
        self.assertEqual(dec_cmd.chunk_id, 12)

        # 非法数组长度 (15 或 17) 必须在 pack() 时抛 ValueError
        for bad_len in (15, 17):
            bad_cmd = CmdActuatorVec(cmd_vec=(0,) * bad_len)
            with self.assertRaises(ValueError):
                bad_cmd.pack()

        # 篡改任意字节 -> CRC 必拒绝
        corrupted = bytearray(raw_cmd)
        corrupted[20] ^= 0x01
        with self.assertRaises(ValueError):
            CmdActuatorVec.unpack(bytes(corrupted))

        sen = TlmSensorSync(
            seq_id=77,
            m_ts_ms=5000,
            tactile_mv=(100, 200, 300, 400, 0, 0, 0, 0),
            imu_accel_mg=(10, -20, 980),
            imu_gyro_mdps=(-5, 3, 12),
            bus_mv=12050,
            total_curr_ma=420,
            max_temp_dc=365,
            sensor_mask=0x001F,
        )
        dec_sen = TlmSensorSync.unpack(sen.pack())
        self.assertEqual(dec_sen.tactile_mv[:4], (100, 200, 300, 400))
        self.assertEqual(dec_sen.imu_accel_mg, (10, -20, 980))

    def test_version_range_negotiation_and_handshake_hard_lock(self) -> None:
        """覆盖主版本不匹配、次版本越界、同版本哈希错配、跨次版本兼容及未握手硬锁。"""
        # 1. 同版本同哈希 -> 通过
        self.assertTrue(is_version_compatible(PROTO_MAJOR, PROTO_MINOR, PROTO_MIN_COMPAT_MINOR, PROTO_WIRE_HASH))
        # 2. 跨次版本双向区间兼容 (0.2 [min=1] <-> 0.1 [min=1]) -> 允许（不同次版本不比 wire_hash）
        self.assertTrue(is_version_compatible(PROTO_MAJOR, 1, 1, 0xDEADBEEF))
        # 3. 主版本不匹配 -> 拒绝
        self.assertFalse(is_version_compatible(PROTO_MAJOR + 1, PROTO_MINOR, PROTO_MIN_COMPAT_MINOR, PROTO_WIRE_HASH))
        # 4. 对端次版本低于本端 min_compat_minor -> 拒绝
        self.assertFalse(is_version_compatible(PROTO_MAJOR, 0, 0, PROTO_WIRE_HASH))
        # 5. 对端要求更高最小兼容次版本 -> 拒绝
        self.assertFalse(is_version_compatible(PROTO_MAJOR, 3, 3, PROTO_WIRE_HASH))
        # 6. 同 major.minor 但 wire_hash 不一致 -> 必须拒绝
        self.assertFalse(is_version_compatible(PROTO_MAJOR, PROTO_MINOR, PROTO_MIN_COMPAT_MINOR, PROTO_WIRE_HASH ^ 1))

        m_gate = ManifestHandshakeGate(
            local_embodiment_id=int(EmbodimentType.TENDON_TENTACLE_4DOF),
            local_dof_count=4,
            local_ctrl_space=int(CtrlSpace.POSITION_TICKS),
        )
        # 未完成握手前禁止进入 ACTIVE
        self.assertFalse(m_gate.can_enter_active(4))

        # 坏哈希请求 -> M 核锁死并置 VERSION_MISMATCH
        bad_req = ManifestHandshakeReq(wire_hash=PROTO_WIRE_HASH ^ 0xFF, expected_dof_count=4)
        bad_rsp = m_gate.evaluate_request(bad_req)
        self.assertEqual(bad_rsp.accepted, 0)
        self.assertTrue(bad_rsp.reject_veto_bits & int(SafetyVeto.VERSION_MISMATCH))
        self.assertFalse(m_gate.can_enter_active(4))

        # 自由度不匹配 (A 核以为 6 轴，M 核是 4 绳触手) -> 置 DOF_MISMATCH
        dof_req = ManifestHandshakeReq(expected_dof_count=6)
        dof_rsp = m_gate.evaluate_request(dof_req)
        self.assertEqual(dof_rsp.accepted, 0)
        self.assertTrue(dof_rsp.reject_veto_bits & int(SafetyVeto.DOF_MISMATCH))
        self.assertFalse(m_gate.can_enter_active(6))

        # 合法握手（通过 0x301/0x302 线缆往返）-> 解锁，且仍拦截越界 dof_count 指令
        ok_req = ManifestHandshakeReq(expected_dof_count=0)  # 0 表示通配发现
        req_frame = ok_req.to_mgmt_frame(seq_id=1)
        req_decoded = ManifestHandshakeReq.from_payload(type(req_frame).unpack(req_frame.pack()).payload)
        ok_rsp = m_gate.evaluate_request(req_decoded)
        self.assertEqual(ok_rsp.accepted, 1)
        self.assertTrue(m_gate.can_enter_active(4))
        self.assertFalse(m_gate.can_enter_active(6))

        a_gate = ManifestHandshakeGate(0, 0, 0)
        rsp_frame = ok_rsp.to_mgmt_frame(seq_id=1)
        rsp_decoded = BodyManifestRsp.from_payload(type(rsp_frame).unpack(rsp_frame.pack()).payload)
        self.assertTrue(a_gate.apply_response(rsp_decoded))
        self.assertTrue(a_gate.can_enter_active(4))

        # 伪造 accepted=1 但哈希错误的响应，A 核必须独立拒绝
        spoofed = BodyManifestRsp(
            proto_major=PROTO_MAJOR,
            proto_minor=PROTO_MINOR,
            min_compat_minor=PROTO_MIN_COMPAT_MINOR,
            embodiment_id=int(EmbodimentType.TENDON_TENTACLE_4DOF),
            wire_hash=PROTO_WIRE_HASH ^ 0x1234,
            dof_count=4,
            accepted=1,
            reject_veto_bits=0,
        )
        self.assertFalse(a_gate.apply_response(spoofed))
        self.assertTrue(a_gate.veto_bits & int(SafetyVeto.VERSION_MISMATCH))

    def test_dual_frame_synchronizer_ordering_skew_and_eviction(self) -> None:
        """验证 0x211/0x212 同拍配对、乱序、到达超差拒绝、未配对淘汰与非法时间戳。"""
        sync = DualFrameSynchronizer(max_skew_ms=10, max_pending=2)

        act1 = TlmActuatorFast(seq_id=1, m_ts_ms=100, embodiment_id=3, dof_count=4, fsm_state=2)
        sen1 = TlmSensorSync(seq_id=1, m_ts_ms=101, bus_mv=12000)

        # 正常顺序：0x211 先到，0x212 晚 3ms 到 -> 配对成功
        self.assertIsNone(sync.ingest_actuator(act1, rx_a_ms=1000))
        snap1 = sync.ingest_sensor(sen1, rx_a_ms=1003)
        self.assertIsNotNone(snap1)
        assert snap1 is not None
        self.assertEqual(snap1.seq_id, 1)
        self.assertEqual(snap1.arrival_skew_ms, 3)

        # 乱序：0x212 先到，0x211 晚 5ms 到 -> 配对成功并计入 out_of_order_count
        act2 = TlmActuatorFast(seq_id=2, m_ts_ms=110, embodiment_id=3, dof_count=4, fsm_state=2)
        sen2 = TlmSensorSync(seq_id=2, m_ts_ms=110, bus_mv=11980)
        self.assertIsNone(sync.ingest_sensor(sen2, rx_a_ms=1010))
        snap2 = sync.ingest_actuator(act2, rx_a_ms=1015)
        self.assertIsNotNone(snap2)
        self.assertEqual(sync.out_of_order_count, 1)

        # 到达时间差超限 (>10ms) -> 必须拒收并计入 skew_rejected
        act3 = TlmActuatorFast(seq_id=3, m_ts_ms=120)
        sen3 = TlmSensorSync(seq_id=3, m_ts_ms=120)
        sync.ingest_actuator(act3, rx_a_ms=1020)
        self.assertIsNone(sync.ingest_sensor(sen3, rx_a_ms=1035))
        self.assertEqual(sync.skew_rejected, 1)

        # max_pending=2 溢出淘汰最旧未配对帧
        sync.ingest_actuator(TlmActuatorFast(seq_id=10, m_ts_ms=200), rx_a_ms=1100)
        sync.ingest_actuator(TlmActuatorFast(seq_id=11, m_ts_ms=210), rx_a_ms=1102)
        sync.ingest_actuator(TlmActuatorFast(seq_id=12, m_ts_ms=220), rx_a_ms=1104)
        self.assertGreaterEqual(sync.dropped_unpaired, 1)
        self.assertLessEqual(sync.stats()["pending_actuator"], 2)

        # 非法负时间戳 -> 抛 ValueError
        with self.assertRaises(ValueError):
            sync.ingest_actuator(act1, rx_a_ms=-1)

    def test_candecode_supports_v02_frames(self) -> None:
        """candecode 必须正确翻译 0x111 / 0x211 / 0x212 枚举、事件位与故障位。"""
        cmd = CmdActuatorVec(
            seq_id=9,
            embodiment_id=int(EmbodimentType.TENDON_TENTACLE_4DOF),
            ctrl_space=int(CtrlSpace.POSITION_TICKS),
            dof_count=4,
            req_state=int(FsmState.ACTIVE),
            exec_mode=int(ExecMode.SCRIPT),
        )
        d_cmd = candecode.decode_canfd_frame(CmdActuatorVec.CAN_ID, cmd.pack())
        self.assertTrue(d_cmd["ok"])
        self.assertEqual(d_cmd["fields"]["embodiment_name"], "TENDON_TENTACLE_4DOF")
        self.assertEqual(d_cmd["fields"]["ctrl_space_name"], "POSITION_TICKS")

        tlm = TlmActuatorFast(
            seq_id=9,
            embodiment_id=int(EmbodimentType.TENDON_TENTACLE_4DOF),
            dof_count=4,
            fsm_state=int(FsmState.SAFE_STOP),
            event_flags=int(EventFlag.CONTACT_DETECTED),
            fault_bits=int(SafetyVeto.TENDON_OVERLOAD),
        )
        d_tlm = candecode.decode_canfd_frame(TlmActuatorFast.CAN_ID, tlm.pack())
        self.assertTrue(d_tlm["ok"])
        self.assertIn("CONTACT_DETECTED", d_tlm["fields"]["event_names"])
        self.assertIn("TENDON_OVERLOAD", d_tlm["fields"]["fault_names"])

        sen = TlmSensorSync(seq_id=9, bus_mv=12000)
        d_sen = candecode.decode_canfd_frame(TlmSensorSync.CAN_ID, sen.pack())
        self.assertTrue(d_sen["ok"])
        self.assertEqual(d_sen["fields"]["bus_mv"], 12000)


if __name__ == "__main__":
    unittest.main()
