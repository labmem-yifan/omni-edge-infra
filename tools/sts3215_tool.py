#!/usr/bin/env python3
"""飞特 STS3215 / ST3215 拆箱体检与防呆配 ID 工具（纯 Python 3.12 标准库，零第三方依赖）。

支持 Windows COM 口（ctypes Win32 API，无需 pyserial）与 Linux /dev/ttyUSB* / ttyACM*（termios）。
"""

from __future__ import annotations

import abc
import argparse
import ctypes
from dataclasses import dataclass
import os
import struct
import sys
import time
from typing import Sequence

HEADER_BYTE = 0xFF
BROADCAST_ID = 0xFE
DEFAULT_BAUD = 1_000_000

INSTR_PING = 0x01
INSTR_READ = 0x02
INSTR_WRITE = 0x03
INSTR_SYNC_READ = 0x82
INSTR_SYNC_WRITE = 0x83

REG_ID = 5
REG_TORQUE_ENABLE = 40
REG_GOAL_POS = 42
REG_LOCK = 55
REG_PRESENT_POS = 56
TLM_START_ADDR = REG_PRESENT_POS
TLM_LEN = 15

POS_MAX_TICKS = 4095
POS_CENTER_TICKS = 2048
SEAM_MARGIN_TICKS = 64
MAX_NUDGE_DELTA = 200
MAX_SAFE_SPEED_TPS = 1500


def sts_checksum(body: bytes | bytearray) -> int:
    return (~sum(body)) & 0xFF


def _build_frame(servo_id: int, instr: int, params: bytes = b"") -> bytes:
    body = bytes([servo_id & 0xFF, (len(params) + 2) & 0xFF, instr & 0xFF]) + params
    return bytes([HEADER_BYTE, HEADER_BYTE]) + body + bytes([sts_checksum(body)])


def _check_unicast_id(servo_id: int) -> None:
    if not (0 <= servo_id <= 253):
        raise ValueError(f"Servo ID must be in 0..253, got {servo_id}")


def encode_ping(servo_id: int) -> bytes:
    _check_unicast_id(servo_id)
    return _build_frame(servo_id, INSTR_PING)


def encode_write_u8(servo_id: int, reg: int, value: int) -> bytes:
    if servo_id != BROADCAST_ID:
        _check_unicast_id(servo_id)
    return _build_frame(servo_id, INSTR_WRITE, bytes([reg & 0xFF, value & 0xFF]))


def encode_read(servo_id: int, start_reg: int, read_len: int) -> bytes:
    _check_unicast_id(servo_id)
    if not (1 <= read_len <= 250):
        raise ValueError(f"read_len must be in 1..250, got {read_len}")
    return _build_frame(servo_id, INSTR_READ, bytes([start_reg & 0xFF, read_len & 0xFF]))


def encode_sync_write_pos(
    ids: Sequence[int],
    positions: Sequence[int],
    speeds: Sequence[int] | None = None,
) -> bytes:
    if not ids or len(ids) != len(positions):
        raise ValueError("ids and positions must be non-empty and same length")
    if speeds is not None and len(speeds) != len(ids):
        raise ValueError("speeds length must match ids length")
    params = bytearray([REG_GOAL_POS, 6])
    for idx, servo_id in enumerate(ids):
        _check_unicast_id(servo_id)
        pos = max(0, min(POS_MAX_TICKS, int(positions[idx])))
        spd = max(0, min(0xFFFF, int(speeds[idx]) if speeds is not None else 0))
        params.append(servo_id)
        params.extend(struct.pack("<HHH", pos, 0, spd))
    return _build_frame(BROADCAST_ID, INSTR_SYNC_WRITE, bytes(params))


def parse_status_frame(
    buf: bytes,
    expected_id: int,
    *,
    expected_param_len: int | None = None,
) -> tuple[int, bytes, int] | None:
    """在字节流中定位并校验状态帧，返回 (err_byte, params, consumed_bytes)。"""
    n = len(buf)
    start = 0
    while start + 6 <= n:
        if buf[start] != HEADER_BYTE or buf[start + 1] != HEADER_BYTE:
            start += 1
            continue
        if buf[start + 2] != expected_id:
            start += 1
            continue
        frame_len = buf[start + 3]
        total = 4 + frame_len
        if frame_len < 2 or start + total > n:
            start += 1
            continue
        cksum = sts_checksum(buf[start + 2 : start + total - 1])
        if buf[start + total - 1] != cksum:
            start += 1
            continue
        err = buf[start + 4]
        params = buf[start + 5 : start + total - 1]
        if expected_param_len is not None and len(params) != expected_param_len:
            start += total
            continue
        return err, params, start + total
    return None


@dataclass(frozen=True)
class ServoTelemetry:
    servo_id: int
    pos_ticks: int
    load_pm: int
    load_dir: int
    bus_mv: int
    temp_dc: int
    curr_ma: int


def decode_telemetry(servo_id: int, params: bytes) -> ServoTelemetry:
    if len(params) != TLM_LEN:
        raise ValueError(f"Expected {TLM_LEN} telemetry bytes, got {len(params)}")
    pos_raw = struct.unpack_from("<H", params, 0)[0]
    load_raw = struct.unpack_from("<H", params, 4)[0]
    volt_raw = params[6]
    temp_raw = params[7]
    curr_raw = struct.unpack_from("<H", params, 13)[0]
    return ServoTelemetry(
        servo_id=servo_id,
        pos_ticks=pos_raw & 0x0FFF,
        load_pm=min(1000, load_raw & 0x03FF),
        load_dir=(load_raw >> 10) & 0x01,
        bus_mv=volt_raw * 100,
        temp_dc=temp_raw * 10,
        curr_ma=(curr_raw * 13) // 2,
    )


class SerialTransport(abc.ABC):
    @abc.abstractmethod
    def tx_only(self, payload: bytes) -> None: ...

    @abc.abstractmethod
    def tx_rx(self, payload: bytes, expected_max: int, timeout_s: float) -> bytes: ...

    @abc.abstractmethod
    def close(self) -> None: ...


class PosixSerialTransport(SerialTransport):
    """Linux / RDK X5 原生 termios 串口实现（1Mbps 8N1，无第三方依赖）。"""

    def __init__(self, port: str, baudrate: int = DEFAULT_BAUD) -> None:
        import select
        import termios

        self._select = select
        self._termios = termios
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

    def tx_only(self, payload: bytes) -> None:
        self._termios.tcflush(self._fd, self._termios.TCIFLUSH)
        os.write(self._fd, payload)
        self._termios.tcdrain(self._fd)

    def tx_rx(self, payload: bytes, expected_max: int, timeout_s: float) -> bytes:
        self.tx_only(payload)
        deadline = time.monotonic() + timeout_s
        buf = bytearray()
        while len(buf) < expected_max:
            remain = deadline - time.monotonic()
            if remain <= 0:
                break
            readable, _, _ = self._select.select([self._fd], [], [], remain)
            if not readable:
                break
            try:
                chunk = os.read(self._fd, expected_max - len(buf))
            except BlockingIOError:
                continue
            if not chunk:
                break
            buf.extend(chunk)
        return bytes(buf)

    def close(self) -> None:
        if self._fd >= 0:
            os.close(self._fd)
            self._fd = -1


class Win32SerialTransport(SerialTransport):
    """Windows 原生 Win32 COM 口实现（ctypes.windll.kernel32，1Mbps 8N1）。"""

    _GENERIC_READ = 0x80000000
    _GENERIC_WRITE = 0x40000000
    _OPEN_EXISTING = 3
    _PURGE_TXABORT = 0x0001
    _PURGE_RXABORT = 0x0002
    _PURGE_TXCLEAR = 0x0004
    _PURGE_RXCLEAR = 0x0008

    class _DCB(ctypes.Structure):
        _fields_ = [
            ("DCBlength", ctypes.c_uint32),
            ("BaudRate", ctypes.c_uint32),
            ("fBits", ctypes.c_uint32),
            ("wReserved", ctypes.c_uint16),
            ("XonLim", ctypes.c_uint16),
            ("XoffLim", ctypes.c_uint16),
            ("ByteSize", ctypes.c_uint8),
            ("Parity", ctypes.c_uint8),
            ("StopBits", ctypes.c_uint8),
            ("XonChar", ctypes.c_char),
            ("XoffChar", ctypes.c_char),
            ("ErrorChar", ctypes.c_char),
            ("EofChar", ctypes.c_char),
            ("EvtChar", ctypes.c_char),
            ("wReserved1", ctypes.c_uint16),
        ]

    class _COMMTIMEOUTS(ctypes.Structure):
        _fields_ = [
            ("ReadIntervalTimeout", ctypes.c_uint32),
            ("ReadTotalTimeoutMultiplier", ctypes.c_uint32),
            ("ReadTotalTimeoutConstant", ctypes.c_uint32),
            ("WriteTotalTimeoutMultiplier", ctypes.c_uint32),
            ("WriteTotalTimeoutConstant", ctypes.c_uint32),
        ]

    def __init__(self, port: str, baudrate: int = DEFAULT_BAUD) -> None:
        from ctypes import wintypes

        dev_path = port if port.startswith("\\\\.\\") else f"\\\\.\\{port}"
        self._k32 = ctypes.windll.kernel32
        self._configure_win32_sigs(wintypes)
        self._handle = self._k32.CreateFileW(
            dev_path,
            self._GENERIC_READ | self._GENERIC_WRITE,
            0,
            None,
            self._OPEN_EXISTING,
            0,
            None,
        )
        invalid = ctypes.c_void_p(-1).value
        if self._handle in (None, 0, invalid):
            raise OSError(f"Failed to open serial port {dev_path} (err={ctypes.GetLastError()})")

        dcb = self._DCB()
        dcb.DCBlength = ctypes.sizeof(dcb)
        if not self._k32.GetCommState(self._handle, ctypes.byref(dcb)):
            self.close()
            raise OSError("GetCommState failed")
        dcb.BaudRate = baudrate
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        dcb.fBits = 0x0001  # fBinary = 1
        if not self._k32.SetCommState(self._handle, ctypes.byref(dcb)):
            self.close()
            raise OSError(f"SetCommState({baudrate}) failed")

        self._set_timeout_ms(20)
        self._purge_rx()

    def _configure_win32_sigs(self, wintypes: object) -> None:
        """显式声明 64 位 Win32 API 签名，避免 CreateFileW HANDLE 被默认 c_int 截断。"""
        k32 = self._k32
        handle_t = ctypes.c_void_p
        k32.CreateFileW.argtypes = [
            wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
            ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, handle_t,
        ]
        k32.CreateFileW.restype = handle_t
        k32.GetCommState.argtypes = [handle_t, ctypes.POINTER(self._DCB)]
        k32.GetCommState.restype = wintypes.BOOL
        k32.SetCommState.argtypes = [handle_t, ctypes.POINTER(self._DCB)]
        k32.SetCommState.restype = wintypes.BOOL
        k32.SetCommTimeouts.argtypes = [handle_t, ctypes.POINTER(self._COMMTIMEOUTS)]
        k32.SetCommTimeouts.restype = wintypes.BOOL
        k32.PurgeComm.argtypes = [handle_t, wintypes.DWORD]
        k32.PurgeComm.restype = wintypes.BOOL
        k32.WriteFile.argtypes = [
            handle_t, ctypes.c_void_p, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
        ]
        k32.WriteFile.restype = wintypes.BOOL
        k32.ReadFile.argtypes = [
            handle_t, ctypes.c_void_p, wintypes.DWORD,
            ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
        ]
        k32.ReadFile.restype = wintypes.BOOL
        k32.CloseHandle.argtypes = [handle_t]
        k32.CloseHandle.restype = wintypes.BOOL

    def _set_timeout_ms(self, timeout_ms: int) -> None:
        timeouts = self._COMMTIMEOUTS(5, 0, max(1, timeout_ms), 0, 50)
        self._k32.SetCommTimeouts(self._handle, ctypes.byref(timeouts))

    def _purge_rx(self) -> None:
        self._k32.PurgeComm(self._handle, self._PURGE_RXCLEAR | self._PURGE_RXABORT)

    def tx_only(self, payload: bytes) -> None:
        # 严禁在 tx_only 中清 TX 缓冲，否则 0ms 连发 TORQUE_ENABLE -> SYNC_WRITE 会掐断前帧
        written = ctypes.c_uint32(0)
        ok = self._k32.WriteFile(self._handle, payload, len(payload), ctypes.byref(written), None)
        if not ok or written.value != len(payload):
            raise OSError("Serial WriteFile failed")

    def tx_rx(self, payload: bytes, expected_max: int, timeout_s: float) -> bytes:
        deadline = time.monotonic() + max(0.005, timeout_s)
        self._purge_rx()
        self.tx_only(payload)
        out = bytearray()
        while len(out) < expected_max:
            remain_ms = int((deadline - time.monotonic()) * 1000.0)
            if remain_ms <= 0:
                break
            self._set_timeout_ms(remain_ms)
            need = expected_max - len(out)
            buf = ctypes.create_string_buffer(need)
            read_n = ctypes.c_uint32(0)
            ok = self._k32.ReadFile(self._handle, buf, need, ctypes.byref(read_n), None)
            if not ok:
                break
            if read_n.value > 0:
                out.extend(buf.raw[: read_n.value])
            else:
                break
        return bytes(out)

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._k32.CloseHandle(self._handle)
            self._handle = None


@dataclass
class _MockServo:
    pos: int = POS_CENTER_TICKS
    load_pm: int = 80
    volt_raw: int = 120
    temp_c: int = 30
    curr_raw: int = 18
    torque_en: int = 0
    eprom_locked: int = 1


class InMemoryMockBus(SerialTransport):
    """单元测试专用内存仿真半双工总线（支持回显、坏校验、超时与 EPROM 锁校验）。"""

    def __init__(
        self,
        initial_ids: Sequence[int] = (1,),
        *,
        echo_tx: bool = True,
        corrupt_checksum: bool = False,
        drop_response: bool = False,
    ) -> None:
        self.servos: dict[int, _MockServo] = {sid: _MockServo() for sid in initial_ids}
        self.echo_tx = echo_tx
        self.corrupt_checksum = corrupt_checksum
        self.drop_response = drop_response
        self.tx_log: list[bytes] = []
        self.eprom_unlock_events = 0
        self.id_change_blocked = 0
        self.relax_broadcasts = 0

    def _encode_status(self, servo_id: int, err: int = 0, params: bytes = b"") -> bytes:
        body = bytes([servo_id & 0xFF, (len(params) + 2) & 0xFF, err & 0xFF]) + params
        cksum = sts_checksum(body)
        if self.corrupt_checksum:
            cksum ^= 0xFF
        return bytes([HEADER_BYTE, HEADER_BYTE]) + body + bytes([cksum])

    def _encode_tlm(self, servo: _MockServo) -> bytes:
        out = bytearray(TLM_LEN)
        struct.pack_into("<H", out, 0, servo.pos & 0x0FFF)
        struct.pack_into("<H", out, 4, servo.load_pm & 0x03FF)
        out[6] = servo.volt_raw & 0xFF
        out[7] = servo.temp_c & 0xFF
        struct.pack_into("<H", out, 13, servo.curr_raw & 0xFFFF)
        return bytes(out)

    def _process(self, payload: bytes) -> bytes:
        self.tx_log.append(payload)
        if len(payload) < 6 or payload[0] != HEADER_BYTE or payload[1] != HEADER_BYTE:
            return b""
        target_id = payload[2]
        instr = payload[4]
        params = payload[5:-1]

        if instr == INSTR_SYNC_WRITE and target_id == BROADCAST_ID and len(params) >= 2:
            if params[0] == REG_GOAL_POS and params[1] == 6:
                cursor = 2
                while cursor + 7 <= len(params):
                    sid = params[cursor]
                    goal = struct.unpack_from("<H", params, cursor + 1)[0]
                    if sid in self.servos:
                        self.servos[sid].pos = max(0, min(POS_MAX_TICKS, goal))
                    cursor += 7
            return b""

        if instr == INSTR_WRITE and len(params) == 2:
            reg, val = params[0], params[1]
            targets = list(self.servos.keys()) if target_id == BROADCAST_ID else ([target_id] if target_id in self.servos else [])
            if target_id == BROADCAST_ID and reg == REG_TORQUE_ENABLE and val == 0:
                self.relax_broadcasts += 1
            for sid in list(targets):
                servo = self.servos[sid]
                if reg == REG_TORQUE_ENABLE:
                    servo.torque_en = val
                elif reg == REG_LOCK:
                    servo.eprom_locked = val
                    if val == 0:
                        self.eprom_unlock_events += 1
                elif reg == REG_ID:
                    if servo.eprom_locked != 0:
                        self.id_change_blocked += 1
                    elif 1 <= val <= 253 and val not in self.servos:
                        del self.servos[sid]
                        self.servos[val] = servo
            return b"" if target_id == BROADCAST_ID else (self._encode_status(target_id) if targets else b"")

        if self.drop_response:
            return b""

        if instr == INSTR_PING and target_id in self.servos:
            return self._encode_status(target_id)

        if instr == INSTR_READ and len(params) == 2 and target_id in self.servos:
            start_reg, read_len = params[0], params[1]
            if start_reg == TLM_START_ADDR and read_len == TLM_LEN:
                return self._encode_status(target_id, 0, self._encode_tlm(self.servos[target_id]))

        return b""

    def tx_only(self, payload: bytes) -> None:
        self._process(payload)

    def tx_rx(self, payload: bytes, expected_max: int, timeout_s: float) -> bytes:
        del timeout_s
        rsp = self._process(payload)
        raw = (payload if self.echo_tx else b"") + rsp
        return raw[:expected_max]

    def close(self) -> None:
        return None


def open_serial_transport(port: str, baudrate: int = DEFAULT_BAUD) -> SerialTransport:
    if os.name == "nt":
        return Win32SerialTransport(port, baudrate=baudrate)
    return PosixSerialTransport(port, baudrate=baudrate)


def _strip_echo(tx: bytes, rx: bytes) -> bytes:
    if rx.startswith(tx):
        return rx[len(tx) :]
    return rx


def ping_servo(bus: SerialTransport, servo_id: int, timeout_s: float = 0.02) -> bool:
    tx = encode_ping(servo_id)
    rx = _strip_echo(tx, bus.tx_rx(tx, 32, timeout_s))
    parsed = parse_status_frame(rx, servo_id, expected_param_len=0)
    return parsed is not None and parsed[0] == 0


def read_telemetry(bus: SerialTransport, servo_id: int, timeout_s: float = 0.03) -> ServoTelemetry:
    tx = encode_read(servo_id, TLM_START_ADDR, TLM_LEN)
    rx = _strip_echo(tx, bus.tx_rx(tx, 64, timeout_s))
    parsed = parse_status_frame(rx, servo_id, expected_param_len=TLM_LEN)
    if parsed is None:
        raise TimeoutError(f"Servo ID={servo_id} did not return valid telemetry frame")
    err, params, _ = parsed
    if err != 0:
        raise RuntimeError(f"Servo ID={servo_id} reported hardware error byte=0x{err:02X}")
    return decode_telemetry(servo_id, params)


def scan_servos(bus: SerialTransport, max_id: int = 20) -> list[int]:
    return [sid for sid in range(1, max_id + 1) if ping_servo(bus, sid)]


def safe_set_id(bus: SerialTransport, from_id: int, to_id: int, max_id: int = 20) -> None:
    if not (1 <= to_id <= 253):
        raise ValueError(f"Target ID must be in 1..253, got {to_id}")
    if from_id == to_id:
        raise ValueError("from_id and to_id must be different")
    found = scan_servos(bus, max_id=max_id)
    if len(found) != 1 or found[0] != from_id:
        raise RuntimeError(
            f"Safety abort: expected strictly 1 servo (ID={from_id}) connected, found {found}"
        )

    bus.tx_only(encode_write_u8(from_id, REG_LOCK, 0))
    time.sleep(0.01)
    bus.tx_only(encode_write_u8(from_id, REG_ID, to_id))
    time.sleep(0.02)
    bus.tx_only(encode_write_u8(to_id, REG_LOCK, 1))
    time.sleep(0.01)
    if not ping_servo(bus, to_id):
        raise RuntimeError(f"ID change verification failed: servo did not reply at ID={to_id}")


def relax_all(bus: SerialTransport) -> None:
    pkt = encode_write_u8(BROADCAST_ID, REG_TORQUE_ENABLE, 0)
    bus.tx_only(pkt)
    time.sleep(0.005)
    bus.tx_only(pkt)


def _validate_safe_speed(speed: int) -> None:
    """飞特 ST3215 协议中 Goal Speed=0 代表取消限速全功率猛甩，工具层必须严禁 0 与超速值。"""
    if not (1 <= speed <= MAX_SAFE_SPEED_TPS):
        raise ValueError(f"Safety abort: speed must be in 1..{MAX_SAFE_SPEED_TPS} (0 means UNLIMITED!), got {speed}")


def center_servos(bus: SerialTransport, ids: Sequence[int], speed: int = 400) -> list[ServoTelemetry]:
    if not ids:
        raise ValueError("ids must not be empty")
    _validate_safe_speed(speed)
    for sid in ids:
        _ = read_telemetry(bus, sid)
    # 逐颗使能，严禁对 BROADCAST_ID 上力以免误激活未指定舵机
    for sid in ids:
        bus.tx_only(encode_write_u8(sid, REG_TORQUE_ENABLE, 1))
    bus.tx_only(encode_sync_write_pos(ids, [POS_CENTER_TICKS] * len(ids), [speed] * len(ids)))
    return [read_telemetry(bus, sid) for sid in ids]


def safe_nudge(bus: SerialTransport, servo_id: int, delta: int, speed: int = 400) -> ServoTelemetry:
    _validate_safe_speed(speed)
    if abs(delta) > MAX_NUDGE_DELTA:
        raise ValueError(f"Safety abort: |delta|={abs(delta)} exceeds max {MAX_NUDGE_DELTA} ticks")
    cur = read_telemetry(bus, servo_id)
    target = cur.pos_ticks + delta
    if target < SEAM_MARGIN_TICKS or target > POS_MAX_TICKS - SEAM_MARGIN_TICKS:
        raise ValueError(
            f"Safety abort: target {target} enters 0/4095 seam zone "
            f"[{SEAM_MARGIN_TICKS}..{POS_MAX_TICKS - SEAM_MARGIN_TICKS}]"
        )
    bus.tx_only(encode_write_u8(servo_id, REG_TORQUE_ENABLE, 1))
    bus.tx_only(encode_sync_write_pos([servo_id], [target], [speed]))
    return read_telemetry(bus, servo_id)


def _parse_id_list(raw: str) -> list[int]:
    ids = [int(part.strip()) for part in raw.split(",") if part.strip()]
    if not ids:
        raise ValueError("ID list must not be empty")
    for sid in ids:
        _check_unicast_id(sid)
    return ids


def _print_tlm_table(rows: Sequence[ServoTelemetry]) -> None:
    print("ID |  Pos | Load% | Curr(mA) | Volt(V) | Temp(C)")
    print("---+------+-------+----------+---------+--------")
    for t in rows:
        print(
            f"{t.servo_id:2d} | {t.pos_ticks:4d} | {t.load_pm / 10.0:5.1f} | "
            f"{t.curr_ma:8d} | {t.bus_mv / 1000.0:7.1f} | {t.temp_dc / 10.0:6.1f}"
        )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="STS3215 / ST3215 拆箱体检与防呆配 ID 工具（零第三方依赖）")
    parser.add_argument("--port", required=True, help="串口设备（Windows 如 COM3，Linux 如 /dev/ttyACM0）")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="波特率（默认 1000000）")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_scan = sub.add_parser("scan", help="扫描在线舵机并读出当前状态")
    p_scan.add_argument("--max-id", type=int, default=20)

    p_set = sub.add_parser("set-id", help="安全改 ID（强制校验总线上仅连接 1 颗舵机）")
    p_set.add_argument("--from-id", type=int, required=True)
    p_set.add_argument("--to-id", type=int, required=True)
    p_set.add_argument("--max-id", type=int, default=20)

    p_center = sub.add_parser("center", help="将指定舵机轻柔居中到 2048（绑鱼线前执行）")
    p_center.add_argument("--ids", default="1,2,3")
    p_center.add_argument("--speed", type=int, default=400)

    p_status = sub.add_parser("status", help="查看指定舵机位置/负载/电流/电压/温度")
    p_status.add_argument("--ids", default="1,2,3")

    p_nudge = sub.add_parser("nudge", help="小步点动单颗舵机（限制 |delta|<=200 且远离接缝）")
    p_nudge.add_argument("--id", type=int, required=True)
    p_nudge.add_argument("--delta", type=int, required=True)
    p_nudge.add_argument("--speed", type=int, default=400)

    sub.add_parser("relax", help="广播两次 Torque Enable = 0，一键软卸力")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    bus = open_serial_transport(args.port, baudrate=args.baud)
    try:
        if args.cmd == "scan":
            found = scan_servos(bus, max_id=args.max_id)
            if not found:
                print("未扫到任何舵机（请检查 12V 电源、转接板跳线 B 及串口号）")
                return 1
            rows = [read_telemetry(bus, sid) for sid in found]
            _print_tlm_table(rows)
            return 0
        if args.cmd == "set-id":
            safe_set_id(bus, args.from_id, args.to_id, max_id=args.max_id)
            print(f"OK: 已将唯一在线舵机从 ID={args.from_id} 改为 ID={args.to_id} 并上锁确认")
            return 0
        if args.cmd == "center":
            rows = center_servos(bus, _parse_id_list(args.ids), speed=args.speed)
            _print_tlm_table(rows)
            return 0
        if args.cmd == "status":
            rows = [read_telemetry(bus, sid) for sid in _parse_id_list(args.ids)]
            _print_tlm_table(rows)
            return 0
        if args.cmd == "nudge":
            row = safe_nudge(bus, args.id, args.delta, speed=args.speed)
            _print_tlm_table([row])
            return 0
        if args.cmd == "relax":
            relax_all(bus)
            print("OK: 已连续广播两次 Torque Enable = 0（全部舵机软卸力）")
            return 0
        return 2
    finally:
        bus.close()


if __name__ == "__main__":
    sys.exit(main())
