"""DFRobot SEN0705（4×8=32 点柔性电子皮肤）Modbus-RTU 采集与自动去皮处理器。

事实边界说明（严禁瞎猜）：
  - [已核实] UART 默认 115200 8N1、默认从机地址 1、32 点 × 12-bit ADC（64 字节）、Modbus-RTU CRC16；
  - [待到货实测] 原厂功能码（0x03 或 0x04）与起始寄存器地址未在无源码情况下写死，
    均开放为 Sen0705Config 参数，并提供 probe_modbus_register() 到货一键探测。
"""

from __future__ import annotations

from dataclasses import dataclass
import struct
from typing import Protocol, Sequence

from .contracts import TactileFrame

SEN0705_ROWS = 4
SEN0705_COLS = 8
SEN0705_POINTS = SEN0705_ROWS * SEN0705_COLS
SEN0705_DATA_BYTES = SEN0705_POINTS * 2


def modbus_crc16(data: bytes) -> int:
    """标准 Modbus-RTU CRC-16（多项式 0xA001，初值 0xFFFF，低字节先发）。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def encode_modbus_read_req(slave_id: int, func_code: int, start_reg: int, reg_count: int) -> bytes:
    if func_code not in (0x03, 0x04):
        raise ValueError(f"Unsupported Modbus read function code: 0x{func_code:02X}")
    body = struct.pack(">BBHH", slave_id & 0xFF, func_code & 0xFF, start_reg & 0xFFFF, reg_count & 0xFFFF)
    crc = modbus_crc16(body)
    return body + struct.pack("<H", crc)


def decode_modbus_read_rsp(raw: bytes, expected_slave: int, expected_fc: int, expected_regs: int) -> tuple[int, ...]:
    expected_bytes = expected_regs * 2
    if len(raw) < 5:
        raise ValueError("Modbus response too short")
    slave, fc = raw[0], raw[1]
    if slave != (expected_slave & 0xFF):
        raise ValueError(f"Slave mismatch: expected {expected_slave}, got {slave}")
    if fc == (expected_fc | 0x80):
        exc_code = raw[2]
        raise ValueError(f"Modbus exception response 0x{fc:02X} code=0x{exc_code:02X}")
    if fc != (expected_fc & 0xFF):
        raise ValueError(f"Function code mismatch: expected 0x{expected_fc:02X}, got 0x{fc:02X}")
    byte_count = raw[2]
    total_expected = 3 + byte_count + 2
    if byte_count != expected_bytes or len(raw) != total_expected:
        raise ValueError(f"Byte count mismatch: byte_count={byte_count}, len={len(raw)}")
    calc_crc = modbus_crc16(raw[:-2])
    rx_crc = struct.unpack_from("<H", raw, len(raw) - 2)[0]
    if rx_crc != calc_crc:
        raise ValueError("Modbus CRC16 mismatch")
    vals = struct.unpack(f">{expected_regs}H", raw[3:-2])
    return tuple(min(4095, int(v)) for v in vals)


class ModbusBusProto(Protocol):
    def transact(self, req: bytes, expected_len: int) -> bytes: ...


@dataclass(frozen=True)
class Sen0705Config:
    slave_id: int = 1
    func_code: int = 0x04      # 待到货 probe_modbus_register() 实测确认（0x03 或 0x04）
    start_reg: int = 0x0000    # 待到货 probe_modbus_register() 实测确认
    tare_frames: int = 8
    contact_total_threshold: int = 250
    contact_peak_threshold: int = 100


def probe_modbus_register(
    bus: ModbusBusProto,
    slave_id: int = 1,
    candidates: Sequence[tuple[int, int]] = ((0x04, 0x0000), (0x03, 0x0000), (0x04, 0x0006), (0x03, 0x0006)),
) -> tuple[int, int] | None:
    """到货一键探测真实功能码与起始寄存器地址（严禁猜地址直接硬跑）。"""
    expected_len = 3 + SEN0705_DATA_BYTES + 2
    for fc, reg in candidates:
        req = encode_modbus_read_req(slave_id, fc, reg, SEN0705_POINTS)
        try:
            raw = bus.transact(req, expected_len)
            _ = decode_modbus_read_rsp(raw, slave_id, fc, SEN0705_POINTS)
            return (fc, reg)
        except Exception:
            continue
    return None


class Sen0705Processor:
    """负责轮询、自动去皮扣底噪、计算合力与接触质心；硬件异常返回 None 优雅降级。"""

    def __init__(self, bus: ModbusBusProto | None, cfg: Sen0705Config | None = None) -> None:
        self._bus = bus
        self.cfg = cfg if cfg is not None else Sen0705Config()
        self._tare_buf: list[tuple[int, ...]] = []
        self._baseline: list[float] | None = None
        self.error_count = 0

    def reset_tare(self) -> None:
        self._tare_buf.clear()
        self._baseline = None

    def process_raw_cells(self, raw_cells: Sequence[int], now_ms: int) -> TactileFrame:
        if len(raw_cells) != SEN0705_POINTS:
            raise ValueError(f"Expected {SEN0705_POINTS} cells, got {len(raw_cells)}")
        cells = tuple(max(0, min(4095, int(v))) for v in raw_cells)

        # 开机自动去皮：扣掉柔性皮肤贴在弯曲黑触手上的初始残余底噪
        if self._baseline is None:
            self._tare_buf.append(cells)
            if len(self._tare_buf) >= max(1, self.cfg.tare_frames):
                n = float(len(self._tare_buf))
                self._baseline = [
                    sum(frame[i] for frame in self._tare_buf) / n for i in range(SEN0705_POINTS)
                ]
            else:
                zeros = (0,) * SEN0705_POINTS
                return TactileFrame(now_ms, cells, zeros, 0, 0, None, False)

        net = tuple(max(0, int(round(cells[i] - self._baseline[i]))) for i in range(SEN0705_POINTS))
        total = sum(net)
        max_cell = max(net)
        centroid: tuple[float, float] | None = None
        if total > 0:
            sum_r = 0.0
            sum_c = 0.0
            for idx, val in enumerate(net):
                if val > 0:
                    r, c = divmod(idx, SEN0705_COLS)
                    sum_r += r * val
                    sum_c += c * val
            centroid = (round(sum_r / total, 3), round(sum_c / total, 3))

        contact = (total >= self.cfg.contact_total_threshold) or (max_cell >= self.cfg.contact_peak_threshold)
        return TactileFrame(now_ms, cells, net, total, max_cell, centroid, contact)

    def poll_frame(self, now_ms: int) -> TactileFrame | None:
        if self._bus is None:
            return None
        req = encode_modbus_read_req(self.cfg.slave_id, self.cfg.func_code, self.cfg.start_reg, SEN0705_POINTS)
        expected_len = 3 + SEN0705_DATA_BYTES + 2
        try:
            raw = self._bus.transact(req, expected_len)
            cells = decode_modbus_read_rsp(raw, self.cfg.slave_id, self.cfg.func_code, SEN0705_POINTS)
            return self.process_raw_cells(cells, now_ms)
        except Exception:
            self.error_count += 1
            return None


class MockModbusTactileBus:
    """单元测试专用 Modbus-RTU 仿真总线（支持坏 CRC / 截断 / 异常码 / 掉线）。"""

    def __init__(
        self,
        *,
        slave_id: int = 1,
        valid_fc: int = 0x03,
        valid_reg: int = 0x0006,
        corrupt_crc: bool = False,
        truncate: bool = False,
        exception_code: int | None = None,
        disconnected: bool = False,
    ) -> None:
        self.slave_id = slave_id
        self.valid_fc = valid_fc
        self.valid_reg = valid_reg
        self.corrupt_crc = corrupt_crc
        self.truncate = truncate
        self.exception_code = exception_code
        self.disconnected = disconnected
        self.cells: list[int] = [0] * SEN0705_POINTS

    def transact(self, req: bytes, expected_len: int) -> bytes:
        del expected_len
        if self.disconnected:
            return b""
        if len(req) != 8:
            return b""
        slave, fc, reg, count = struct.unpack(">BBHH", req[:6])
        if slave != self.slave_id or count != SEN0705_POINTS:
            return b""
        if self.exception_code is not None:
            body = bytes([slave, fc | 0x80, self.exception_code])
            return body + struct.pack("<H", modbus_crc16(body))
        if fc != self.valid_fc or reg != self.valid_reg:
            body = bytes([slave, fc | 0x80, 0x02])  # Illegal Data Address
            return body + struct.pack("<H", modbus_crc16(body))
        data = struct.pack(f">{SEN0705_POINTS}H", *[max(0, min(4095, c)) for c in self.cells])
        body = bytes([slave, fc, len(data)]) + data
        crc = modbus_crc16(body)
        if self.corrupt_crc:
            crc ^= 0xFFFF
        pkt = body + struct.pack("<H", crc)
        return pkt[:12] if self.truncate else pkt
