"""RT-Gateway 固定尺寸二进制 UDP 客户端（逐字节对齐 gateway_ipc_wire.hpp）。"""

from __future__ import annotations

import socket
import struct
from typing import Sequence

from omni_gateway.proto import crc16_ccitt

from .contracts import ActionChunkCmd, BodyTelemetry

CHUNK_MAGIC = 0x4F4D434B  # "OMCK"
TLM_MAGIC = 0x4F4D544C    # "OMTL"
MGMT_MAGIC = 0x4F4D4D47   # "OMMG"
WIRE_VERSION = 1
MAX_UDP_DOF = 6
MAX_UDP_HORIZON = 16

MGMT_CLEAR_FAULT = 1
MGMT_REHANDSHAKE = 2

_CHUNK_FMT = "<IBBBBHHI96hH"
_CHUNK_SIZE = struct.calcsize(_CHUNK_FMT)
assert _CHUNK_SIZE == 210

_TLM_FMT = "<IBBBBBBHIHHHHhH6h3h3hH"
_TLM_SIZE = struct.calcsize(_TLM_FMT)
assert _TLM_SIZE == 54

_MGMT_FMT = "<IBBHHH"
_MGMT_SIZE = struct.calcsize(_MGMT_FMT)
assert _MGMT_SIZE == 12


def pack_udp_mgmt(cmd_type: int, seq_id: int = 1, arg_u16: int = 0) -> bytes:
    body = struct.pack(
        _MGMT_FMT[:-1],
        MGMT_MAGIC,
        WIRE_VERSION,
        cmd_type & 0xFF,
        seq_id & 0xFFFF,
        arg_u16 & 0xFFFF,
    )
    return body + struct.pack("<H", crc16_ccitt(body))


def pack_udp_chunk(chunk: ActionChunkCmd) -> bytes:
    if not (1 <= chunk.dof_count <= MAX_UDP_DOF):
        raise ValueError(f"dof_count must be in 1..{MAX_UDP_DOF}, got {chunk.dof_count}")
    horizon = len(chunk.steps)
    if not (1 <= horizon <= MAX_UDP_HORIZON):
        raise ValueError(f"horizon must be in 1..{MAX_UDP_HORIZON}, got {horizon}")

    flat_steps = [0] * (MAX_UDP_HORIZON * MAX_UDP_DOF)
    for t, step in enumerate(chunk.steps):
        if len(step) < chunk.dof_count:
            raise ValueError(f"step[{t}] length {len(step)} < dof_count {chunk.dof_count}")
        base = t * MAX_UDP_DOF
        for d in range(chunk.dof_count):
            flat_steps[base + d] = max(-32768, min(32767, int(step[d])))

    body = struct.pack(
        _CHUNK_FMT[:-1],
        CHUNK_MAGIC,
        WIRE_VERSION,
        chunk.dof_count,
        horizon,
        chunk.req_state & 0xFF,
        chunk.chunk_id & 0xFFFF,
        chunk.dt_ms & 0xFFFF,
        chunk.issued_ms & 0xFFFFFFFF,
        *flat_steps,
    )
    crc = crc16_ccitt(body)
    return body + struct.pack("<H", crc)


def unpack_udp_chunk(data: bytes) -> ActionChunkCmd:
    if len(data) != _CHUNK_SIZE:
        raise ValueError(f"Expected {_CHUNK_SIZE} bytes for UdpChunkPacket, got {len(data)}")
    expected_crc = crc16_ccitt(data[:-2])
    fields = struct.unpack(_CHUNK_FMT, data)
    if fields[-1] != expected_crc:
        raise ValueError("UdpChunkPacket CRC16 mismatch")
    magic, version, dof_count, horizon, req_state, chunk_id, dt_ms, issued_ms = fields[:8]
    if magic != CHUNK_MAGIC or version != WIRE_VERSION:
        raise ValueError("UdpChunkPacket magic/version mismatch")
    if not (1 <= dof_count <= MAX_UDP_DOF) or not (1 <= horizon <= MAX_UDP_HORIZON):
        raise ValueError("UdpChunkPacket dof_count/horizon out of bounds")
    flat = fields[8:-1]
    steps = tuple(
        tuple(int(flat[t * MAX_UDP_DOF + d]) for d in range(dof_count))
        for t in range(horizon)
    )
    return ActionChunkCmd(
        chunk_id=chunk_id,
        issued_ms=issued_ms,
        dt_ms=dt_ms,
        dof_count=dof_count,
        req_state=req_state,
        steps=steps,
    )


def pack_udp_telemetry(tlm: BodyTelemetry) -> bytes:
    pos6 = list(tlm.pos_vec[:MAX_UDP_DOF]) + [0] * max(0, MAX_UDP_DOF - len(tlm.pos_vec))
    body = struct.pack(
        _TLM_FMT[:-1],
        TLM_MAGIC,
        WIRE_VERSION,
        tlm.embodiment_id & 0xFF,
        tlm.dof_count & 0xFF,
        tlm.fsm_state & 0xFF,
        tlm.event_flags & 0xFF,
        0,
        tlm.seq_id & 0xFFFF,
        tlm.m_ts_ms & 0xFFFFFFFF,
        tlm.fault_bits & 0xFFFF,
        tlm.max_load_pm & 0xFFFF,
        tlm.bus_mv & 0xFFFF,
        tlm.total_curr_ma & 0xFFFF,
        max(-32768, min(32767, int(tlm.max_temp_dc))),
        tlm.sensor_mask & 0xFFFF,
        *pos6,
        *tlm.imu_accel_mg,
        *tlm.imu_gyro_ddeg_s,
    )
    return body + struct.pack("<H", crc16_ccitt(body))


def unpack_udp_telemetry(data: bytes) -> BodyTelemetry:
    if len(data) != _TLM_SIZE:
        raise ValueError(f"Expected {_TLM_SIZE} bytes for UdpTelemetryPacket, got {len(data)}")
    expected_crc = crc16_ccitt(data[:-2])
    fields = struct.unpack(_TLM_FMT, data)
    if fields[-1] != expected_crc:
        raise ValueError("UdpTelemetryPacket CRC16 mismatch")
    magic, version, emb_id, dof_count, fsm_state, event_flags, _res = fields[:7]
    if magic != TLM_MAGIC or version != WIRE_VERSION:
        raise ValueError("UdpTelemetryPacket magic/version mismatch")
    seq_id, m_ts_ms, fault_bits, max_load_pm, bus_mv, total_curr_ma, max_temp_dc, sensor_mask = fields[7:15]
    pos_all = fields[15:21]
    accel = fields[21:24]
    gyro = fields[24:27]
    keep = max(0, min(MAX_UDP_DOF, dof_count))
    return BodyTelemetry(
        seq_id=seq_id,
        m_ts_ms=m_ts_ms,
        embodiment_id=emb_id,
        dof_count=dof_count,
        fsm_state=fsm_state,
        event_flags=event_flags,
        fault_bits=fault_bits,
        max_load_pm=max_load_pm,
        bus_mv=bus_mv,
        total_curr_ma=total_curr_ma,
        max_temp_dc=max_temp_dc,
        sensor_mask=sensor_mask,
        pos_vec=tuple(int(v) for v in pos_all[:keep]),
        imu_accel_mg=(int(accel[0]), int(accel[1]), int(accel[2])),
        imu_gyro_ddeg_s=(int(gyro[0]), int(gyro[1]), int(gyro[2])),
    )


class UdpGatewayClient:
    """面向 RDK X5 本地环回的非阻塞二进制 UDP 客户端。"""

    def __init__(self, host: str = "127.0.0.1", tx_port: int = 19091, rx_port: int = 19092) -> None:
        self._dst = (host, tx_port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((host, rx_port))
        self._sock.setblocking(False)

    def send_chunk(self, chunk: ActionChunkCmd) -> None:
        self._sock.sendto(pack_udp_chunk(chunk), self._dst)

    def send_clear_fault(self, seq_id: int = 1) -> None:
        self._sock.sendto(pack_udp_mgmt(MGMT_CLEAR_FAULT, seq_id=seq_id), self._dst)

    def send_rehandshake(self, seq_id: int = 1) -> None:
        self._sock.sendto(pack_udp_mgmt(MGMT_REHANDSHAKE, seq_id=seq_id), self._dst)

    def poll_telemetry(self) -> BodyTelemetry | None:
        latest: BodyTelemetry | None = None
        while True:
            try:
                raw, _ = self._sock.recvfrom(256)
            except BlockingIOError:
                break
            try:
                latest = unpack_udp_telemetry(raw)
            except ValueError:
                continue
        return latest

    def close(self) -> None:
        self._sock.close()


class InMemoryGatewayClient:
    """单元测试与离线仿真用零开销网关桩。"""

    def __init__(self, initial_tlm: BodyTelemetry | None = None) -> None:
        self.sent_chunks: list[ActionChunkCmd] = []
        self._tlm: BodyTelemetry | None = initial_tlm

    def send_chunk(self, chunk: ActionChunkCmd) -> None:
        self.sent_chunks.append(chunk)

    def send_clear_fault(self, seq_id: int = 1) -> None:
        del seq_id

    def send_rehandshake(self, seq_id: int = 1) -> None:
        del seq_id

    def push_telemetry(self, tlm: BodyTelemetry) -> None:
        self._tlm = tlm

    def poll_telemetry(self) -> BodyTelemetry | None:
        return self._tlm


def encode_chunk_hex(chunk: ActionChunkCmd) -> str:
    return pack_udp_chunk(chunk).hex()


def decode_telemetry_hex(hex_str: str) -> BodyTelemetry:
    return unpack_udp_telemetry(bytes.fromhex(hex_str))
