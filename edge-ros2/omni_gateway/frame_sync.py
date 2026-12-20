"""v0.2.0 语义化版本区间握手门禁与双帧时间同步器（0x211 + 0x212）。

设计边界：
  - 纯 Python 3.12 标准库，零第三方依赖，无磁盘 I/O（可安全部署于 RT-Gateway 内部）；
  - ManifestHandshakeGate 强制执行“未完成版本区间 + wire_hash 协商禁止进入 ACTIVE”硬锁；
  - DualFrameSynchronizer 基于同拍 seq_id 锚点配对 0x211（执行器）与 0x212（触觉/IMU），
    并用 max_skew_ms 与 max_pending 双重约束防失步错配与内存无界增长。
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

from omni_gateway.proto import (
    PROTO_MAJOR,
    PROTO_MIN_COMPAT_MINOR,
    PROTO_MINOR,
    PROTO_WIRE_HASH,
    MgmtMsgType,
    SafetyVeto,
    SysMgmtReq,
    SysMgmtRsp,
    TlmActuatorFast,
    TlmSensorSync,
    is_version_compatible,
)

_PAYLOAD_LEN = 48
_REQ_FMT = "<BBBBIB"
_REQ_SIZE = struct.calcsize(_REQ_FMT)
_RSP_FMT = "<BBBBIBBhhHhBH"
_RSP_SIZE = struct.calcsize(_RSP_FMT)


@dataclass(frozen=True)
class ManifestHandshakeReq:
    """A 核通过 0x301 主动发起的协议版本区间与期望本体握手请求。"""

    proto_major: int = PROTO_MAJOR
    proto_minor: int = PROTO_MINOR
    min_compat_minor: int = PROTO_MIN_COMPAT_MINOR
    expected_embodiment_id: int = 0
    wire_hash: int = PROTO_WIRE_HASH
    expected_dof_count: int = 0

    def to_payload(self) -> bytes:
        raw = struct.pack(
            _REQ_FMT,
            self.proto_major,
            self.proto_minor,
            self.min_compat_minor,
            self.expected_embodiment_id,
            self.wire_hash & 0xFFFFFFFF,
            self.expected_dof_count,
        )
        return raw + b"\x00" * (_PAYLOAD_LEN - len(raw))

    def to_mgmt_frame(self, seq_id: int) -> SysMgmtReq:
        return SysMgmtReq(
            msg_type=int(MgmtMsgType.MANIFEST_HANDSHAKE_REQ),
            payload_len=_REQ_SIZE,
            seq_id=seq_id,
            arg_u32=self.wire_hash & 0xFFFFFFFF,
            payload=self.to_payload(),
        )

    @classmethod
    def from_payload(cls, payload: bytes) -> ManifestHandshakeReq:
        if len(payload) < _REQ_SIZE:
            raise ValueError(f"Handshake req payload too short: {len(payload)} < {_REQ_SIZE}")
        return cls(*struct.unpack(_REQ_FMT, payload[:_REQ_SIZE]))


@dataclass(frozen=True)
class BodyManifestRsp:
    """M 核通过 0x302 返回的本体清单（BodyManifest）与握手裁决。"""

    proto_major: int = PROTO_MAJOR
    proto_minor: int = PROTO_MINOR
    min_compat_minor: int = PROTO_MIN_COMPAT_MINOR
    embodiment_id: int = 0
    wire_hash: int = PROTO_WIRE_HASH
    dof_count: int = 0
    ctrl_space: int = 0
    cmd_min: int = 0
    cmd_max: int = 4095
    max_load_pm: int = 850
    max_temp_dc: int = 650
    accepted: int = 0
    reject_veto_bits: int = 0

    def to_payload(self) -> bytes:
        raw = struct.pack(
            _RSP_FMT,
            self.proto_major,
            self.proto_minor,
            self.min_compat_minor,
            self.embodiment_id,
            self.wire_hash & 0xFFFFFFFF,
            self.dof_count,
            self.ctrl_space,
            self.cmd_min,
            self.cmd_max,
            self.max_load_pm,
            self.max_temp_dc,
            1 if self.accepted else 0,
            self.reject_veto_bits & 0xFFFF,
        )
        return raw + b"\x00" * (_PAYLOAD_LEN - len(raw))

    def to_mgmt_frame(self, seq_id: int) -> SysMgmtRsp:
        return SysMgmtRsp(
            msg_type=int(MgmtMsgType.MANIFEST_HANDSHAKE_RSP),
            status=0 if self.accepted else 1,
            seq_id=seq_id,
            arg_u32=self.wire_hash & 0xFFFFFFFF,
            payload=self.to_payload(),
        )

    @classmethod
    def from_payload(cls, payload: bytes) -> BodyManifestRsp:
        if len(payload) < _RSP_SIZE:
            raise ValueError(f"Handshake rsp payload too short: {len(payload)} < {_RSP_SIZE}")
        return cls(*struct.unpack(_RSP_FMT, payload[:_RSP_SIZE]))


class ManifestHandshakeGate:
    """双端版本区间协商与自由度防呆硬锁。

    未通过协商或存在 VERSION_MISMATCH / DOF_MISMATCH 时，can_enter_active() 恒返回 False，
    禁止跳过 0x301/0x302 直接进入 ACTIVE 驱动执行器。
    """

    def __init__(
        self,
        local_embodiment_id: int,
        local_dof_count: int,
        local_ctrl_space: int,
        *,
        cmd_min: int = 0,
        cmd_max: int = 4095,
        max_load_pm: int = 850,
        max_temp_dc: int = 650,
    ) -> None:
        if not (0 <= local_dof_count <= 16):
            raise ValueError(f"dof_count must be in [0, 16], got {local_dof_count}")
        self.local_embodiment_id = local_embodiment_id
        self.local_dof_count = local_dof_count
        self.local_ctrl_space = local_ctrl_space
        self.cmd_min = cmd_min
        self.cmd_max = cmd_max
        self.max_load_pm = max_load_pm
        self.max_temp_dc = max_temp_dc

        self.handshake_ok: bool = False
        self.veto_bits: int = 0
        self.peer_manifest: BodyManifestRsp | None = None

    def evaluate_request(self, req: ManifestHandshakeReq) -> BodyManifestRsp:
        """M 核侧校验 A 核 0x301 握手请求并生成 0x302 BodyManifest 响应。"""
        veto = 0
        if not is_version_compatible(
            req.proto_major, req.proto_minor, req.min_compat_minor, req.wire_hash
        ):
            veto |= int(SafetyVeto.VERSION_MISMATCH)

        # expected_dof_count=0 / expected_embodiment_id=0 表示 A 核处于通配发现模式，仅按本端清单对齐
        if req.expected_dof_count not in (0, self.local_dof_count):
            veto |= int(SafetyVeto.DOF_MISMATCH)
        if req.expected_embodiment_id not in (0, self.local_embodiment_id):
            veto |= int(SafetyVeto.DOF_MISMATCH)

        accepted = veto == 0
        self.handshake_ok = accepted
        self.veto_bits = veto
        return BodyManifestRsp(
            proto_major=PROTO_MAJOR,
            proto_minor=PROTO_MINOR,
            min_compat_minor=PROTO_MIN_COMPAT_MINOR,
            embodiment_id=self.local_embodiment_id,
            wire_hash=PROTO_WIRE_HASH,
            dof_count=self.local_dof_count,
            ctrl_space=self.local_ctrl_space,
            cmd_min=self.cmd_min,
            cmd_max=self.cmd_max,
            max_load_pm=self.max_load_pm,
            max_temp_dc=self.max_temp_dc,
            accepted=1 if accepted else 0,
            reject_veto_bits=veto,
        )

    def apply_response(self, rsp: BodyManifestRsp) -> bool:
        """A 核侧校验 M 核 0x302 响应；即使 M 核置 accepted=1，A 核仍独立核验版本区间。"""
        veto = rsp.reject_veto_bits
        if not is_version_compatible(
            rsp.proto_major, rsp.proto_minor, rsp.min_compat_minor, rsp.wire_hash
        ):
            veto |= int(SafetyVeto.VERSION_MISMATCH)
        if not (0 < rsp.dof_count <= 16):
            veto |= int(SafetyVeto.DOF_MISMATCH)

        ok = bool(rsp.accepted) and (veto == 0)
        self.handshake_ok = ok
        self.veto_bits = veto
        self.peer_manifest = rsp if ok else None
        return ok

    def reset(self) -> None:
        self.handshake_ok = False
        self.veto_bits = 0
        self.peer_manifest = None

    def can_enter_active(self, cmd_dof_count: int) -> bool:
        """进入 ACTIVE 唯一准入闸门：必须握手成功且指令自由度与本端/清单严格一致。"""
        if not self.handshake_ok or self.veto_bits != 0:
            return False
        expected_dof = self.peer_manifest.dof_count if self.peer_manifest is not None else self.local_dof_count
        return cmd_dof_count == expected_dof


@dataclass(frozen=True)
class SyncedTelemetrySnapshot:
    """按共享 seq_id 精确对齐后的双帧遥测快照（0x211 执行器 + 0x212 触觉/IMU）。"""

    seq_id: int
    m_ts_ms: int
    actuator: TlmActuatorFast
    sensor: TlmSensorSync
    arrival_skew_ms: int


class DualFrameSynchronizer:
    """基于同拍 seq_id 锚点配对 0x211 与 0x212，严格校验到达时间差与缓冲上限。"""

    def __init__(self, max_skew_ms: int = 15, max_pending: int = 32) -> None:
        if max_skew_ms < 0:
            raise ValueError("max_skew_ms must be >= 0")
        if max_pending <= 0:
            raise ValueError("max_pending must be > 0")
        self.max_skew_ms = max_skew_ms
        self.max_pending = max_pending

        self._pending_act: dict[int, tuple[TlmActuatorFast, int]] = {}
        self._pending_sen: dict[int, tuple[TlmSensorSync, int]] = {}

        self.synced_count: int = 0
        self.skew_rejected: int = 0
        self.dropped_unpaired: int = 0
        self.out_of_order_count: int = 0

    def _evict_stale(self, bucket: dict[int, tuple[object, int]], now_ms: int) -> None:
        stale_cutoff = now_ms - (self.max_skew_ms * 4 if self.max_skew_ms > 0 else 4)
        stale_keys = [k for k, (_, ts) in bucket.items() if ts < stale_cutoff]
        for k in stale_keys:
            del bucket[k]
            self.dropped_unpaired += 1

        while len(bucket) > self.max_pending:
            oldest_key = min(bucket, key=lambda k: bucket[k][1])
            del bucket[oldest_key]
            self.dropped_unpaired += 1

    def ingest_actuator(self, frame: TlmActuatorFast, rx_a_ms: int) -> SyncedTelemetrySnapshot | None:
        if isinstance(rx_a_ms, bool) or rx_a_ms < 0:
            raise ValueError("rx_a_ms must be a non-negative integer")
        self._evict_stale(self._pending_act, rx_a_ms)
        self._evict_stale(self._pending_sen, rx_a_ms)

        seq = frame.seq_id
        partner = self._pending_sen.pop(seq, None)
        if partner is not None:
            sen_frame, sen_rx_ms = partner
            self.out_of_order_count += 1
            skew = abs(rx_a_ms - sen_rx_ms)
            if skew > self.max_skew_ms:
                self.skew_rejected += 1
                return None
            self.synced_count += 1
            return SyncedTelemetrySnapshot(
                seq_id=seq,
                m_ts_ms=frame.m_ts_ms,
                actuator=frame,
                sensor=sen_frame,
                arrival_skew_ms=skew,
            )

        self._pending_act[seq] = (frame, rx_a_ms)
        self._evict_stale(self._pending_act, rx_a_ms)
        return None

    def ingest_sensor(self, frame: TlmSensorSync, rx_a_ms: int) -> SyncedTelemetrySnapshot | None:
        if isinstance(rx_a_ms, bool) or rx_a_ms < 0:
            raise ValueError("rx_a_ms must be a non-negative integer")
        self._evict_stale(self._pending_act, rx_a_ms)
        self._evict_stale(self._pending_sen, rx_a_ms)

        seq = frame.seq_id
        partner = self._pending_act.pop(seq, None)
        if partner is not None:
            act_frame, act_rx_ms = partner
            skew = abs(rx_a_ms - act_rx_ms)
            if skew > self.max_skew_ms:
                self.skew_rejected += 1
                return None
            self.synced_count += 1
            return SyncedTelemetrySnapshot(
                seq_id=seq,
                m_ts_ms=act_frame.m_ts_ms,
                actuator=act_frame,
                sensor=frame,
                arrival_skew_ms=skew,
            )

        self._pending_sen[seq] = (frame, rx_a_ms)
        self._evict_stale(self._pending_sen, rx_a_ms)
        return None

    def stats(self) -> dict[str, int]:
        return {
            "synced_count": self.synced_count,
            "skew_rejected": self.skew_rejected,
            "dropped_unpaired": self.dropped_unpaired,
            "out_of_order_count": self.out_of_order_count,
            "pending_actuator": len(self._pending_act),
            "pending_sensor": len(self._pending_sen),
        }
