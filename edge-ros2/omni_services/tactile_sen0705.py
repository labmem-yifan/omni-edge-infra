"""DFRobot SEN0705（4×8=32 点柔性电子皮肤）Modbus-RTU 采集、滑窗抗噪解码、Linux 串口与滑脱检测。

事实边界说明：
  - [已核实] UART 默认 115200 8N1、默认从机地址 1、32 点 × 12-bit ADC（64 字节）、Modbus-RTU CRC16；
  - [待到货实测] 功能码（0x03 或 0x04）与起始寄存器地址保留可配置，提供 --probe 一键探测。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import os
import struct
import time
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
    return body + struct.pack("<H", modbus_crc16(body))


def decode_modbus_read_rsp(raw: bytes, expected_slave: int, expected_fc: int, expected_regs: int) -> tuple[int, ...]:
    """滑窗定位有效 Modbus 帧（容忍前后 1~N 字节串口噪声；遇异常码立即抛出）。"""
    expected_bytes = expected_regs * 2
    normal_total = 3 + expected_bytes + 2
    slave_b = expected_slave & 0xFF
    fc_b = expected_fc & 0xFF
    exc_b = fc_b | 0x80
    n = len(raw)
    if n < 5:
        raise ValueError("Modbus response too short")

    for start in range(0, n - 4):
        if raw[start] != slave_b:
            continue
        fc = raw[start + 1]
        if fc == exc_b and start + 5 <= n:
            calc = modbus_crc16(raw[start : start + 3])
            rx = struct.unpack_from("<H", raw, start + 3)[0]
            if rx == calc:
                raise ValueError(f"Modbus exception response 0x{fc:02X} code=0x{raw[start + 2]:02X}")
        if fc == fc_b and start + normal_total <= n and raw[start + 2] == expected_bytes:
            frame = raw[start : start + normal_total]
            calc = modbus_crc16(frame[:-2])
            rx = struct.unpack_from("<H", frame, len(frame) - 2)[0]
            if rx == calc:
                vals = struct.unpack(f">{expected_regs}H", frame[3:-2])
                return tuple(min(4095, int(v)) for v in vals)

    raise ValueError("No valid Modbus read response frame found")


class ModbusBusProto(Protocol):
    def transact(self, req: bytes, expected_len: int) -> bytes: ...


class PosixSerialModbusBus:
    """Linux / RDK X5 原生 termios Modbus-RTU 串口总线（115200 8N1，纯标准库）。"""

    def __init__(self, port: str, baudrate: int = 115200, timeout_s: float = 0.06) -> None:
        import select
        import termios

        self._select = select
        self._termios = termios
        self._timeout_s = timeout_s
        self._fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self._fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        baud_const = getattr(termios, f"B{baudrate}", None)
        if baud_const is None:
            os.close(self._fd)
            raise ValueError(f"Unsupported POSIX baudrate: {baudrate}")
        attrs[4] = baud_const
        attrs[5] = baud_const
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self._fd, termios.TCSANOW, attrs)
        termios.tcflush(self._fd, termios.TCIOFLUSH)

    def transact(self, req: bytes, expected_len: int) -> bytes:
        self._termios.tcflush(self._fd, self._termios.TCIFLUSH)
        os.write(self._fd, req)
        self._termios.tcdrain(self._fd)
        deadline = time.monotonic() + self._timeout_s
        buf = bytearray()
        cap = expected_len + 16
        while len(buf) < cap:
            remain = deadline - time.monotonic()
            if remain <= 0:
                break
            readable, _, _ = self._select.select([self._fd], [], [], remain)
            if not readable:
                break
            try:
                chunk = os.read(self._fd, cap - len(buf))
            except BlockingIOError:
                continue
            if not chunk:
                break
            buf.extend(chunk)
            if len(buf) >= expected_len:
                break
        return bytes(buf)

    def close(self) -> None:
        if self._fd >= 0:
            os.close(self._fd)
            self._fd = -1


@dataclass(frozen=True)
class Sen0705Config:
    slave_id: int = 1
    func_code: int = 0x04      # 待到货 --probe 实测确认（0x03 或 0x04）
    start_reg: int = 0x0000    # 待到货 --probe 实测确认
    tare_frames: int = 8
    contact_total_threshold: int = 250
    contact_peak_threshold: int = 100


def probe_modbus_register(
    bus: ModbusBusProto,
    slave_id: int = 1,
    candidates: Sequence[tuple[int, int]] = (
        (0x04, 0x0000), (0x03, 0x0000),
        (0x04, 0x0006), (0x03, 0x0006),
        (0x04, 0x0008), (0x03, 0x0008),
        (0x04, 0x0010), (0x03, 0x0010),
    ),
) -> tuple[int, int] | None:
    """到货一键探测真实功能码与起始寄存器地址。"""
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


class SlipDetector:
    """硬骨头 #2：基于 4×8 皮肤质心轴向漂移 + 总压力骤降的微滑脱检测器（<50ms 响应）。"""

    def __init__(
        self,
        *,
        drift_thresh_cells: float = 0.35,
        force_drop_ratio: float = 0.75,
        min_active_force: int = 150,
    ) -> None:
        self.drift_thresh_cells = drift_thresh_cells
        self.force_drop_ratio = force_drop_ratio
        self.min_active_force = min_active_force
        self._prev: TactileFrame | None = None

    def reset(self) -> None:
        self._prev = None

    def update(self, frame: TactileFrame | None) -> tuple[bool, float]:
        if frame is None:
            self._prev = None
            return (False, 0.0)
        prev = self._prev
        self._prev = frame
        if prev is None or prev.total_force < self.min_active_force:
            return (False, 0.0)

        score = 0.0
        if frame.total_force <= int(prev.total_force * self.force_drop_ratio):
            drop_frac = 1.0 - (frame.total_force / float(max(1, prev.total_force)))
            score = max(score, drop_frac)
        if prev.centroid_rc is not None and frame.centroid_rc is not None:
            dr = abs(frame.centroid_rc[0] - prev.centroid_rc[0])
            dc = abs(frame.centroid_rc[1] - prev.centroid_rc[1])
            shift = max(dr, dc)
            if shift >= self.drift_thresh_cells:
                score = max(score, shift)
        return (score > 0.0, round(score, 3))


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

        if self._baseline is None:
            self._tare_buf.append(cells)
            if len(self._tare_buf) >= max(1, self.cfg.tare_frames):
                n = float(len(self._tare_buf))
                self._baseline = [
                    sum(frame[i] for frame in self._tare_buf) / n for i in range(SEN0705_POINTS)
                ]
            else:
                return TactileFrame(now_ms, cells, (0,) * SEN0705_POINTS, 0, 0, None, False)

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
    """单元测试专用 Modbus-RTU 仿真总线（支持坏 CRC / 截断 / 噪声前缀 / 异常码 / 掉线）。"""

    def __init__(
        self,
        *,
        slave_id: int = 1,
        valid_fc: int = 0x03,
        valid_reg: int = 0x0006,
        corrupt_crc: bool = False,
        truncate: bool = False,
        leading_noise: bytes = b"",
        trailing_noise: bytes = b"",
        exception_code: int | None = None,
        disconnected: bool = False,
    ) -> None:
        self.slave_id = slave_id
        self.valid_fc = valid_fc
        self.valid_reg = valid_reg
        self.corrupt_crc = corrupt_crc
        self.truncate = truncate
        self.leading_noise = leading_noise
        self.trailing_noise = trailing_noise
        self.exception_code = exception_code
        self.disconnected = disconnected
        self.cells: list[int] = [0] * SEN0705_POINTS

    def transact(self, req: bytes, expected_len: int) -> bytes:
        del expected_len
        if self.disconnected or len(req) != 8:
            return b""
        slave, fc, reg, count = struct.unpack(">BBHH", req[:6])
        if slave != self.slave_id or count != SEN0705_POINTS:
            return b""
        if self.exception_code is not None:
            body = bytes([slave, fc | 0x80, self.exception_code])
            return body + struct.pack("<H", modbus_crc16(body))
        if fc != self.valid_fc or reg != self.valid_reg:
            body = bytes([slave, fc | 0x80, 0x02])
            return body + struct.pack("<H", modbus_crc16(body))
        data = struct.pack(f">{SEN0705_POINTS}H", *[max(0, min(4095, c)) for c in self.cells])
        body = bytes([slave, fc, len(data)]) + data
        crc = modbus_crc16(body)
        if self.corrupt_crc:
            crc ^= 0xFFFF
        pkt = self.leading_noise + body + struct.pack("<H", crc) + self.trailing_noise
        return pkt[:12] if self.truncate else pkt


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="DFRobot SEN0705 Modbus-RTU 探测与测试工具")
    parser.add_argument("--port", required=True, help="串口路径，如 /dev/ttyUSB0")
    parser.add_argument("--slave-id", type=int, default=1)
    parser.add_argument("--probe", action="store_true", help="自动探测功能码与起始寄存器")
    parser.add_argument("--fc", type=int, default=0x04)
    parser.add_argument("--reg", type=int, default=0x0000)
    args = parser.parse_args(argv)

    bus = PosixSerialModbusBus(args.port)
    try:
        if args.probe:
            found = probe_modbus_register(bus, slave_id=args.slave_id)
            if found is None:
                print("未探测到 SEN0705（检查 CH340 3.3V、TX↔RX 交叉、共地 GND 与波特率 115200）")
                return 1
            print(f"OK: SEN0705 responded at func_code=0x{found[0]:02X}, start_reg=0x{found[1]:04X}")
            return 0
        proc = Sen0705Processor(bus, Sen0705Config(slave_id=args.slave_id, func_code=args.fc, start_reg=args.reg))
        for i in range(10):
            frame = proc.poll_frame(i * 50)
            print(frame)
            time.sleep(0.05)
        return 0
    finally:
        bus.close()


if __name__ == "__main__":
    raise SystemExit(main())
