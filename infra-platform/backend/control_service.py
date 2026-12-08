"""ControlPlaneService —— Domain C 纯标准库运维控制业务层。

职责边界：
  - 本文件坚持纯 Python 标准库实现，供单元测试零依赖直测，也可被上层 FastAPI 薄适配层调用；
  - 内部编排 RTGatewayCore（A-core 仲裁/护栏）、MockMCoreSimulator（可选仿真 M 核）与
    TriggeredBlackboxRecorder（位于 ops-agent 的 30s 触发式黑匣子），维持系统域隔离。
"""

from __future__ import annotations

import queue
import sys
import threading
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent.parent
for path_entry in (ROOT / "edge-ros2", ROOT / "ops-agent", ROOT / "harness"):
    if str(path_entry) not in sys.path:
        sys.path.insert(0, str(path_entry))

from bench_ipc import MockMCoreSimulator  # noqa: E402
from omni_gateway import ArbiterError, RTGatewayCore  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    Capability,
    CmdMotionHb,
    ExecMode,
    FsmState,
    SafetyVeto,
    SysMgmtReq,
    TlmChassisFast,
)
from ops_agent import BlackboxConfig, TriggeredBlackboxRecorder, load_incident  # noqa: E402


class ControlPlaneService:
    """将 RTGatewayCore、M-core 仿真与黑匣子统一暴露为确定性 JSON-safe 控制接口。"""

    def __init__(
        self,
        dump_dir: Path | None = None,
        auto_start_sim: bool = True,
        auto_start_loop: bool = False,
    ) -> None:
        self._dump_dir = Path(dump_dir) if dump_dir is not None else (ROOT / "blackbox_dumps")
        self.gateway = RTGatewayCore()
        self.blackbox = TriggeredBlackboxRecorder(
            self._dump_dir,
            BlackboxConfig(pre_trigger_ms=30_000, post_trigger_ms=10_000, max_memory_bytes=16 * 1024 * 1024),
        )
        self.sim: MockMCoreSimulator | None = MockMCoreSimulator() if auto_start_sim else None

        self._lock = threading.Lock()
        self._perception_oom = False
        self._obstacle_dist_m = 2.5
        self._last_tlm: TlmChassisFast | None = None
        self._last_output_dict: dict[str, Any] = {}
        self._last_fault_bits = 0
        self._active_lease_owner: ExecMode | None = None
        self._active_lease_id: int = 0
        self._mgmt_seq = 0
        self._closed = False

        now_ms = self._now_ms()
        self.gateway.on_capability_report(
            int(Capability.CHASSIS_DIFF | Capability.IMU_6DOF | Capability.POWER_INA260),
            now_ms=now_ms,
        )
        self.gateway.registry.update_service_health("ai_perception", healthy=True, now_ms=now_ms, ttl_ms=1000)
        self.gateway.shield.update_observation(self._obstacle_dist_m, now_ms=now_ms)

        if self.sim is not None:
            self.sim.start()

        self._stop_loop = threading.Event()
        self._loop_thread: threading.Thread | None = None
        if auto_start_loop:
            self.start_background_loop()

    @staticmethod
    def _now_ms() -> int:
        return int(time.perf_counter() * 1000)

    def start_background_loop(self) -> None:
        """启动 100Hz 后台步进循环（FastAPI 服务模式使用）。"""
        with self._lock:
            if self._loop_thread is not None or self._closed:
                return
            self._stop_loop.clear()
            self._loop_thread = threading.Thread(target=self._run_loop, daemon=True)
            self._loop_thread.start()

    def _run_loop(self) -> None:
        next_tick = time.perf_counter()
        while not self._stop_loop.is_set():
            next_tick += 0.01
            self.tick_once()
            sleep_s = next_tick - time.perf_counter()
            if sleep_s > 0:
                time.sleep(sleep_s)

    def tick_once(self, now_ms: int | None = None) -> dict[str, Any]:
        """执行单次 100Hz 网关步进、向模拟 M 核收发帧并同步喂入黑匣子。"""
        ts = self._now_ms() if now_ms is None else now_ms

        with self._lock:
            oom = self._perception_oom
            dist = self._obstacle_dist_m

        if not oom:
            self.gateway.registry.update_service_health("ai_perception", healthy=True, now_ms=ts, ttl_ms=1000)
            self.gateway.shield.update_observation(dist, now_ms=ts)

        out = self.gateway.step(now_ms=ts)
        packed_cmd = out.cmd_frame.pack()
        self.blackbox.ingest(ts, "/can/cmd_motion_hb", packed_cmd)

        if self.sim is not None:
            self.sim.send(CmdMotionHb.CAN_ID, packed_cmd)
            while True:
                pkt = self.sim.recv(timeout_s=0.0)
                if pkt is None:
                    break
                cid, raw = pkt
                if cid == TlmChassisFast.CAN_ID:
                    tlm = TlmChassisFast.unpack(raw)
                    self.gateway.on_mcore_telemetry(tlm, now_ms=ts)
                    self.blackbox.ingest(ts, "/can/tlm_chassis_fast", raw)
                    with self._lock:
                        # fault_bits 从 0 跳变为非 0 时自动触发 30s 黑匣子冻结取证
                        if self._last_fault_bits == 0 and tlm.fault_bits != 0:
                            self.blackbox.trigger(
                                f"MCORE_FAULT:0x{tlm.fault_bits:04x}",
                                now_ms=ts,
                                meta={"fsm_state": tlm.fsm_state},
                            )
                        self._last_fault_bits = tlm.fault_bits
                        self._last_tlm = tlm

        out_dict = {
            "seq_id": out.cmd_frame.seq_id,
            "req_state": FsmState(out.cmd_frame.req_state).name,
            "exec_mode": ExecMode(out.cmd_frame.exec_mode).name,
            "vx_cmd_mm_s": out.cmd_frame.vx_mm_s,
            "wz_cmd_mrad_s": out.cmd_frame.wz_mrad_s,
            "mcore_fault_active": out.mcore_fault_active,
            "shield_reasons": list(out.shield_reasons),
            "lease_id": out.lease_id,
            "cmd_stale": out.cmd_stale,
        }
        with self._lock:
            self._last_output_dict = out_dict
        return self.get_snapshot(now_ms=ts)

    def set_obstacle_dist(self, dist_m: float, now_ms: int | None = None) -> dict[str, Any]:
        """调整虚拟障碍物距离（触发护栏减速或贴脸禁前进）。"""
        ts = self._now_ms() if now_ms is None else now_ms
        if not self.gateway.shield.update_observation(dist_m, now_ms=ts):
            return {"ok": False, "error": "INVALID_DISTANCE"}
        with self._lock:
            self._obstacle_dist_m = float(dist_m)
        return {"ok": True, "obstacle_dist_m": self._obstacle_dist_m}

    def simulate_perception_oom(self, enabled: bool, now_ms: int | None = None) -> dict[str, Any]:
        """一键模拟 AI-Perception 容器 OOM 断流或恢复自愈。"""
        ts = self._now_ms() if now_ms is None else now_ms
        with self._lock:
            self._perception_oom = bool(enabled)
            dist = self._obstacle_dist_m
        self.gateway.registry.update_service_health("ai_perception", healthy=not enabled, now_ms=ts, ttl_ms=1000)
        if not enabled:
            self.gateway.shield.update_observation(dist, now_ms=ts)
        else:
            self.blackbox.trigger("AI_PERCEPTION_OOM_SIMULATED", now_ms=ts, meta={"sim": True})
        return {"ok": True, "perception_oom": bool(enabled)}

    def acquire_and_drive(
        self,
        mode: str,
        vx_mm_s: float,
        wz_mrad_s: float,
        now_ms: int | None = None,
    ) -> dict[str, Any]:
        """代表 MANUAL / SCRIPT / VLA 申请租约并提交目标速度。"""
        ts = self._now_ms() if now_ms is None else now_ms
        mode_map = {
            "MANUAL": ExecMode.MANUAL,
            "SCRIPT": ExecMode.SCRIPT,
            "VLA": ExecMode.VLA,
        }
        exec_mode = mode_map.get(mode.upper())
        if exec_mode is None:
            return {"ok": False, "error": "INVALID_MODE"}

        res = self.gateway.arbiter.acquire_lease(exec_mode, now_ms=ts, ttl_ms=1000)
        if res.code != ArbiterError.OK or res.lease is None:
            return {"ok": False, "error": res.code.name, "reason": res.reason}

        err = self.gateway.arbiter.submit_command(
            exec_mode,
            res.lease.lease_id,
            vx_mm_s,
            wz_mrad_s,
            now_ms=ts,
            auto_renew_ttl_ms=1000,
        )
        if err != ArbiterError.OK:
            return {"ok": False, "error": err.name}

        with self._lock:
            self._active_lease_owner = exec_mode
            self._active_lease_id = res.lease.lease_id
        return {"ok": True, "mode": exec_mode.name, "lease_id": res.lease.lease_id}

    def release_control(self, now_ms: int | None = None) -> dict[str, Any]:
        """释放当前活跃控制租约，系统立即退回 IDLE_LOCKED。"""
        ts = self._now_ms() if now_ms is None else now_ms
        with self._lock:
            owner = self._active_lease_owner
            lease_id = self._active_lease_id
            self._active_lease_owner = None
            self._active_lease_id = 0
        if owner is None:
            return {"ok": True, "reason": "ALREADY_IDLE"}
        res = self.gateway.arbiter.release_lease(owner, lease_id, now_ms=ts)
        return {"ok": res.code == ArbiterError.OK, "reason": res.reason}

    def clear_fault(self, now_ms: int | None = None) -> dict[str, Any]:
        """显式向 M 核发送 0x301 CLEAR_FAULT 请求退出 SAFE_STOP。"""
        with self._lock:
            self._mgmt_seq = (self._mgmt_seq + 1) & 0xFFFF
            seq = self._mgmt_seq
        req: SysMgmtReq = self.gateway.build_clear_fault_req(seq)
        if self.sim is not None:
            self.sim.send(SysMgmtReq.CAN_ID, req.pack())
        return {"ok": True, "seq_id": seq}

    def trigger_blackbox(self, reason: str = "MANUAL_WEB_CAPTURE", now_ms: int | None = None) -> dict[str, Any]:
        """手动或告警触发黑匣子冻结并立即落盘一份可读事故包。"""
        ts = self._now_ms() if now_ms is None else now_ms
        inc_id = self.blackbox.trigger(reason, now_ms=ts, meta={"source": "web_console"})
        self.blackbox.flush_pending()
        return {"ok": inc_id is not None, "incident_id": inc_id}

    def list_incidents(self) -> list[dict[str, Any]]:
        return self.blackbox.list_incidents()

    def get_incident_detail(self, incident_id: str) -> dict[str, Any]:
        meta, frames = load_incident(self._dump_dir, incident_id)
        return {
            "meta": meta,
            "frames": [
                {"ts_ms": f.ts_ms, "topic": f.topic, "size": len(f.payload), "payload_hex": f.payload.hex()}
                for f in frames[:200]
            ],
        }

    def get_snapshot(self, now_ms: int | None = None) -> dict[str, Any]:
        """聚合全系统状态快照供前端与 WebSocket 推送。"""
        ts = self._now_ms() if now_ms is None else now_ms
        lease = self.gateway.arbiter.get_current_lease(now_ms=ts)
        manifest = self.gateway.registry.get_capability_manifest(now_ms=ts)

        with self._lock:
            tlm = self._last_tlm
            out_dict = dict(self._last_output_dict)
            oom = self._perception_oom
            dist = self._obstacle_dist_m

        tlm_dict = None
        if tlm is not None:
            vetos = [b.name for b in SafetyVeto if tlm.fault_bits & int(b)]
            tlm_dict = {
                "seq_id": tlm.seq_id,
                "echo_cmd_seq": tlm.echo_cmd_seq,
                "vx_act_mm_s": tlm.vx_act_mm_s,
                "wz_act_mrad_s": tlm.wz_act_mrad_s,
                "fsm_state": FsmState(tlm.fsm_state).name,
                "fault_bits": tlm.fault_bits,
                "fault_names": vetos,
            }

        return {
            "ts_ms": ts,
            "perception_oom": oom,
            "obstacle_dist_m": dist,
            "lease": (
                {"owner": lease.owner.name, "lease_id": lease.lease_id, "expires_at_ms": lease.expires_at_ms}
                if lease
                else None
            ),
            "gateway_output": out_dict,
            "mcore_telemetry": tlm_dict,
            "manifest": manifest,
            "blackbox": self.blackbox.stats(),
        }

    def close(self) -> None:
        """优雅释放后台步进线程、黑匣子落盘线程与 M 核模拟器。"""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            loop_th = self._loop_thread
            self._loop_thread = None

        self._stop_loop.set()
        if loop_th is not None:
            loop_th.join(timeout=2.0)
        self.blackbox.close()
        if self.sim is not None:
            self.sim.close()
