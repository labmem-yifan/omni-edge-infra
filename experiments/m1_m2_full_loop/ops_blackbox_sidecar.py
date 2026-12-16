#!/usr/bin/env python3
"""Ops-Agent 旁路黑匣子监听进程（Domain B / Container 3）。

职责边界：
  1. 独立部署于低优 Container 3（Core 0-1），通过 AF_CAN 只读旁路监听 0x101 / 0x201 帧；
  2. 将帧流持续喂入 TriggeredBlackboxRecorder（内存环形缓冲保存前 30s）；
  3. 一旦检测到 M 核遥测进入 SAFE_STOP 或 fault_bits != 0，立即冻结前 30s 并开启后 10s 续录，
     到期（或退出刷盘）通过 .tmp -> os.replace 原子写入 blackbox_dumps/；
  4. 支持 --mock-fault 离线冒烟模式，在无真机硬件环境下验证触发与原子落盘链路。
"""

from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any

_THIS_DIR = Path(__file__).resolve().parent
_ROOT = _THIS_DIR.parents[1]
for _extra_path in (str(_ROOT / "edge-ros2"), str(_ROOT / "ops-agent"), str(_THIS_DIR)):
    if _extra_path not in sys.path:
        sys.path.insert(0, _extra_path)

from canfd_vision_bridge import CanTransport, SocketCanTransport, monotonic_ms  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    CmdMotionHb,
    FsmState,
    SafetyVeto,
    SysMgmtReq,
    SysMgmtRsp,
    TlmChassisFast,
)
from ops_agent.blackbox_recorder import BlackboxConfig, TriggeredBlackboxRecorder  # noqa: E402

_MONITORED_CAN_IDS = {
    CmdMotionHb.CAN_ID,
    TlmChassisFast.CAN_ID,
    SysMgmtReq.CAN_ID,
    SysMgmtRsp.CAN_ID,
}


def _format_fault_reason(tlm: TlmChassisFast) -> str:
    """将 M 核 fsm_state 与 fault_bits 格式化为人类可读的故障触发原因。"""
    parts: list[str] = []
    if tlm.fsm_state == int(FsmState.SAFE_STOP):
        parts.append("SAFE_STOP")
    for veto in SafetyVeto:
        if tlm.fault_bits & int(veto):
            parts.append(veto.name)
    known_mask = 0
    for veto in SafetyVeto:
        known_mask |= int(veto)
    unknown = tlm.fault_bits & ~known_mask
    if unknown:
        parts.append(f"UNKNOWN_0x{unknown:x}")
    if not parts:
        parts.append(f"FSM_{tlm.fsm_state}")
    return "|".join(parts)


class OpsBlackboxSidecar:
    """独立黑匣子旁路记录器：监听 CAN 帧并在 SAFE_STOP/故障时触发原子落盘。"""

    def __init__(self, dump_dir: Path, config: BlackboxConfig | None = None) -> None:
        self.dump_dir = Path(dump_dir)
        self.cfg = config if config is not None else BlackboxConfig()
        self.recorder = TriggeredBlackboxRecorder(self.dump_dir, config=self.cfg)

        self.frames_ingested: int = 0
        self.tlm_frames: int = 0
        self.cmd_frames: int = 0
        self.crc_errors: int = 0
        self.trigger_count: int = 0
        self.last_incident_id: str | None = None

        self._in_fault: bool = False
        self._last_fault_bits: int = 0
        self._active_deadline_ms: int | None = None

    def process_frame(self, can_id: int, payload: bytes, now_ms: int) -> str | None:
        """处理单帧 CAN 报文；若触发新故障录波则返回 incident_id。"""
        if can_id not in _MONITORED_CAN_IDS:
            return None

        topic = f"can/0x{can_id:03x}"
        if not self.recorder.ingest(now_ms, topic, payload):
            return None

        self.frames_ingested += 1
        if can_id == CmdMotionHb.CAN_ID:
            self.cmd_frames += 1
            return None
        if can_id != TlmChassisFast.CAN_ID:
            return None

        self.tlm_frames += 1
        try:
            tlm = TlmChassisFast.unpack(payload)
        except ValueError:
            self.crc_errors += 1
            return None

        is_fault = (tlm.fsm_state == int(FsmState.SAFE_STOP)) or (tlm.fault_bits != 0)
        if not is_fault:
            self._in_fault = False
            self._last_fault_bits = 0
            return None

        # 上升沿或新增故障位才重新 trigger，避免持续处于 SAFE_STOP 时在 10s 后无限重复建单
        new_fault_bits = tlm.fault_bits & ~self._last_fault_bits
        if self._in_fault and new_fault_bits == 0:
            return None

        self._in_fault = True
        self._last_fault_bits = tlm.fault_bits
        reason = _format_fault_reason(tlm)
        inc_id = self.recorder.trigger(
            reason=reason,
            now_ms=now_ms,
            meta={
                "fsm_state": tlm.fsm_state,
                "fault_bits": tlm.fault_bits,
                "echo_cmd_seq": tlm.echo_cmd_seq,
                "vx_act_mm_s": tlm.vx_act_mm_s,
                "wz_act_mrad_s": tlm.wz_act_mrad_s,
            },
        )
        if inc_id is not None:
            self.trigger_count += 1
            self.last_incident_id = inc_id
            if self._active_deadline_ms is None:
                self._active_deadline_ms = now_ms + self.cfg.post_trigger_ms
        return inc_id

    def flush_if_window_elapsed(self, now_ms: int) -> bool:
        """若 10s 续录窗口已到期且总线静默，主动封口刷盘，防止等待下一帧才落盘。"""
        if self._active_deadline_ms is not None and now_ms > self._active_deadline_ms:
            self.recorder.flush_pending()
            self._active_deadline_ms = None
            return True
        return False

    def flush_and_close(self) -> None:
        """封口当前活跃事故并等待后台写盘线程安全退出。"""
        self.recorder.close()
        self._active_deadline_ms = None

    def run_socketcan(
        self,
        transport: CanTransport,
        duration_s: float = 0.0,
        stop_event: threading.Event | None = None,
    ) -> dict[str, Any]:
        """持续从 SocketCAN 读取 0x101/0x201 帧并维护黑匣子落盘。"""
        start_t = time.perf_counter()
        try:
            while True:
                if stop_event is not None and stop_event.is_set():
                    break
                if duration_s > 0.0 and (time.perf_counter() - start_t) >= duration_s:
                    break

                pkt = transport.recv(timeout_s=0.05)
                now_ms = monotonic_ms()
                if pkt is not None:
                    self.process_frame(pkt[0], pkt[1], now_ms)
                else:
                    self.flush_if_window_elapsed(now_ms)
        finally:
            self.flush_and_close()

        return self.summary()

    def summary(self) -> dict[str, Any]:
        return {
            "dump_dir": str(self.dump_dir),
            "frames_ingested": self.frames_ingested,
            "cmd_frames": self.cmd_frames,
            "tlm_frames": self.tlm_frames,
            "crc_errors": self.crc_errors,
            "trigger_count": self.trigger_count,
            "last_incident_id": self.last_incident_id,
            "recorder_stats": self.recorder.stats(),
            "incidents": self.recorder.list_incidents(),
        }


def run_mock_fault_smoke(
    dump_dir: Path,
    pre_trigger_ms: int = 30_000,
    post_trigger_ms: int = 10_000,
) -> dict[str, Any]:
    """离线冒烟模式：注入正常心跳/遥测序列后模拟 SAFE_STOP，验证 30s+10s 原子落盘。"""
    cfg = BlackboxConfig(pre_trigger_ms=pre_trigger_ms, post_trigger_ms=post_trigger_ms)
    sidecar = OpsBlackboxSidecar(dump_dir=dump_dir, config=cfg)

    try:
        base_ms = 100_000
        # 1. 写入 10 组正常 0x101 + 0x201 闭环帧作为故障前序上下文
        for i in range(1, 11):
            ts_ms = base_ms + i * 10
            cmd = CmdMotionHb(
                seq_id=i,
                a_ts_ms=ts_ms,
                vx_mm_s=300,
                wz_mrad_s=0,
                req_state=int(FsmState.ACTIVE),
                exec_mode=2,
            )
            tlm = TlmChassisFast(
                seq_id=i,
                m_ts_ms=ts_ms + 1,
                echo_cmd_seq=i,
                vx_act_mm_s=295,
                wz_act_mrad_s=0,
                fsm_state=int(FsmState.ACTIVE),
                fault_bits=0,
            )
            sidecar.process_frame(CmdMotionHb.CAN_ID, cmd.pack(), ts_ms)
            sidecar.process_frame(TlmChassisFast.CAN_ID, tlm.pack(), ts_ms + 1)

        # 2. 注入 M 核看门狗超时切入 SAFE_STOP 帧
        fault_ts = base_ms + 300
        fault_tlm = TlmChassisFast(
            seq_id=11,
            m_ts_ms=fault_ts,
            echo_cmd_seq=10,
            vx_act_mm_s=0,
            wz_act_mrad_s=0,
            fsm_state=int(FsmState.SAFE_STOP),
            fault_bits=int(SafetyVeto.HEARTBEAT_TIMEOUT),
        )
        sidecar.process_frame(TlmChassisFast.CAN_ID, fault_tlm.pack(), fault_ts)

        # 3. 写入故障后若干续录帧并封口刷盘
        for j in range(1, 4):
            post_ts = fault_ts + j * 10
            post_tlm = TlmChassisFast(
                seq_id=11 + j,
                m_ts_ms=post_ts,
                echo_cmd_seq=10,
                vx_act_mm_s=0,
                wz_act_mrad_s=0,
                fsm_state=int(FsmState.SAFE_STOP),
                fault_bits=int(SafetyVeto.HEARTBEAT_TIMEOUT),
            )
            sidecar.process_frame(TlmChassisFast.CAN_ID, post_tlm.pack(), post_ts)
    finally:
        sidecar.flush_and_close()

    return sidecar.summary()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="omni-edge-infra Ops-Agent 旁路黑匣子进程")
    parser.add_argument("--iface", default="can0")
    parser.add_argument("--dump-dir", default="blackbox_dumps")
    parser.add_argument("--pre-trigger-ms", type=int, default=30_000)
    parser.add_argument("--post-trigger-ms", type=int, default=10_000)
    parser.add_argument("--duration-s", type=float, default=0.0, help="<=0 表示持续监听直到 Ctrl+C/SIGTERM")
    parser.add_argument("--mock-fault", action="store_true", help="离线注入 SAFE_STOP 验证原子落盘")
    args = parser.parse_args(argv)

    dump_dir = Path(args.dump_dir)
    if args.mock_fault:
        summary = run_mock_fault_smoke(
            dump_dir=dump_dir,
            pre_trigger_ms=args.pre_trigger_ms,
            post_trigger_ms=args.post_trigger_ms,
        )
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 0 if summary["trigger_count"] >= 1 and summary["recorder_stats"]["completed_dumps"] >= 1 else 1

    stop_event = threading.Event()

    def _on_signal(_signum: int, _frame: Any) -> None:
        stop_event.set()

    signal.signal(signal.SIGINT, _on_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _on_signal)

    cfg = BlackboxConfig(pre_trigger_ms=args.pre_trigger_ms, post_trigger_ms=args.post_trigger_ms)
    sidecar = OpsBlackboxSidecar(dump_dir=dump_dir, config=cfg)
    transport = SocketCanTransport(args.iface)
    try:
        summary = sidecar.run_socketcan(transport, duration_s=args.duration_s, stop_event=stop_event)
    finally:
        transport.close()

    print(json.dumps(summary, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
