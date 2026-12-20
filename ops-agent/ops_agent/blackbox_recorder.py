"""Ops-Agent 30s 触发式黑匣子引擎（Domain B / Container 3）。

架构边界：
  - 隔离于低优先级 Ops-Agent 容器，禁止 RT-Gateway 导入，避免突发写盘阻塞 100Hz 实时心跳；
  - 内存常驻受 max_memory_bytes（默认 64MB）硬上限约束，只淘汰最旧帧绝不 OOM；
  - 故障触发瞬间立即异步落盘 pre_checkpoint（缩小掉电丢失窗口），窗口到期再升级为 complete；
  - 原子落盘采用 .tmp -> flush + fsync -> os.replace -> 目录 fsync，失败时清理残留 .tmp；
  - 写盘线程隔离异常，序列化或磁盘错误只计入 failed_dumps，不杀死工作线程或死锁 flush/close。
"""

from __future__ import annotations

import json
import os
import threading
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any


@dataclass(frozen=True)
class BlackboxFrame:
    """黑匣子单条时间序列记录（支持任意 CAN 帧字节或 JSON 事件）。"""

    ts_ms: int
    topic: str
    payload: bytes

    def approx_bytes(self) -> int:
        return len(self.topic) + len(self.payload) + 32


@dataclass(frozen=True)
class BlackboxConfig:
    """黑匣子缓冲窗口、内存硬上限与掉电持久化配置。"""

    pre_trigger_ms: int = 30_000
    post_trigger_ms: int = 10_000
    max_memory_bytes: int = 64 * 1024 * 1024
    max_pending_dumps: int = 4
    fsync: bool = True
    checkpoint_pre_on_trigger: bool = True

    def __post_init__(self) -> None:
        if self.pre_trigger_ms <= 0 or self.post_trigger_ms < 0:
            raise ValueError("pre_trigger_ms must be > 0 and post_trigger_ms >= 0")
        if self.max_memory_bytes <= 0 or self.max_pending_dumps <= 0:
            raise ValueError("max_memory_bytes and max_pending_dumps must be > 0")


class RollingRingBuffer:
    """带时间窗口与字节上限双重约束的 O(1) 内存环形缓冲。"""

    def __init__(self, pre_trigger_ms: int, max_memory_bytes: int) -> None:
        self._pre_trigger_ms = pre_trigger_ms
        self._max_memory_bytes = max_memory_bytes
        self._frames: deque[BlackboxFrame] = deque()
        self._current_bytes: int = 0
        self.evicted_by_age_count: int = 0
        self.evicted_by_mem_count: int = 0
        self.rejected_oversize_count: int = 0

    @property
    def current_bytes(self) -> int:
        return self._current_bytes

    def __len__(self) -> int:
        return len(self._frames)

    def push(self, frame: BlackboxFrame) -> bool:
        """压入单帧；单帧超限直接拒绝以保护进程不发生单次 OOM。"""
        size = frame.approx_bytes()
        if size > self._max_memory_bytes:
            self.rejected_oversize_count += 1
            return False

        # 先按时间窗口清理超过 pre_trigger_ms 的陈旧帧
        cutoff_ts = frame.ts_ms - self._pre_trigger_ms
        while self._frames and self._frames[0].ts_ms < cutoff_ts:
            old = self._frames.popleft()
            self._current_bytes -= old.approx_bytes()
            self.evicted_by_age_count += 1

        self._frames.append(frame)
        self._current_bytes += size

        # 再按字节硬上限驱逐最旧帧，保证任何突发流量下内存绝对有界
        while self._frames and self._current_bytes > self._max_memory_bytes:
            old = self._frames.popleft()
            self._current_bytes -= old.approx_bytes()
            self.evicted_by_mem_count += 1

        return True

    def snapshot(self) -> list[BlackboxFrame]:
        return list(self._frames)


@dataclass
class _ActiveIncident:
    incident_id: str
    trigger_reason: str
    trigger_ts_ms: int
    end_ts_ms: int
    pre_frames: list[BlackboxFrame]
    meta: dict[str, Any]
    post_frames: list[BlackboxFrame] = field(default_factory=list)
    extra_triggers: list[dict[str, Any]] = field(default_factory=list)
    post_bytes: int = 0


@dataclass(frozen=True)
class _DumpJob:
    """提交给后台写盘线程的不可变快照，避免与 ingest/trigger 并发读写同一列表。"""

    incident_id: str
    trigger_reason: str
    trigger_ts_ms: int
    end_ts_ms: int
    pre_frames: tuple[BlackboxFrame, ...]
    post_frames: tuple[BlackboxFrame, ...]
    extra_triggers: tuple[dict[str, Any], ...]
    meta: dict[str, Any]
    is_final: bool


def _snapshot_job(inc: _ActiveIncident, *, is_final: bool) -> _DumpJob:
    """前置条件：调用方已持有 self._lock。"""
    return _DumpJob(
        incident_id=inc.incident_id,
        trigger_reason=inc.trigger_reason,
        trigger_ts_ms=inc.trigger_ts_ms,
        end_ts_ms=inc.end_ts_ms,
        pre_frames=tuple(inc.pre_frames),
        post_frames=tuple(inc.post_frames) if is_final else (),
        extra_triggers=tuple(dict(item) for item in inc.extra_triggers),
        meta=dict(inc.meta),
        is_final=is_final,
    )


def _fsync_dir(dir_path: Path) -> None:
    """在支持 O_DIRECTORY 的 POSIX 平台上持久化目录项，防止 rename 在断电后回退。"""
    if not hasattr(os, "O_DIRECTORY"):
        return
    flags = os.O_RDONLY | os.O_DIRECTORY
    try:
        fd = os.open(dir_path, flags)
    except OSError:
        return
    try:
        os.fsync(fd)
    except OSError:
        # 少数文件系统（如 tmpfs/部分挂载）会拒绝目录 fsync，不应中断事故落盘。
        pass
    finally:
        os.close(fd)


def _write_atomic_text(target: Path, content: str, *, fsync: bool = True) -> None:
    """原子写入文本文件：先落 .tmp 并可选 fsync，再 os.replace，异常时清理残留 .tmp。"""
    tmp_path = target.with_name(f".{target.name}.tmp")
    try:
        with tmp_path.open("w", encoding="utf-8", newline="\n") as fp:
            fp.write(content)
            fp.flush()
            if fsync:
                os.fsync(fp.fileno())
        os.replace(tmp_path, target)
        if fsync:
            _fsync_dir(target.parent)
    except BaseException:
        try:
            tmp_path.unlink(missing_ok=True)
        except OSError:
            pass
        raise


def load_incident(dump_dir: Path, incident_id: str) -> tuple[dict[str, Any], list[BlackboxFrame]]:
    """从落盘目录读取完整事故元数据与前/后帧序列，供 RCA Agent 或回放工具消费。"""
    meta_path = dump_dir / f"{incident_id}.meta.json"
    data_path = dump_dir / f"{incident_id}.omni_bb.jsonl"

    meta = json.loads(meta_path.read_text(encoding="utf-8"))
    frames: list[BlackboxFrame] = []
    for line in data_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        frames.append(
            BlackboxFrame(
                ts_ms=int(row["ts_ms"]),
                topic=str(row["topic"]),
                payload=bytes.fromhex(row["payload_hex"]),
            )
        )
    return meta, frames


class TriggeredBlackboxRecorder:
    """故障触发式黑匣子：内存常驻前 30s + 故障后 10s 续录 + 后台有界异步落盘。"""

    def __init__(self, dump_dir: Path, config: BlackboxConfig | None = None) -> None:
        self._dump_dir = Path(dump_dir)
        self._dump_dir.mkdir(parents=True, exist_ok=True)
        self._cfg = config if config is not None else BlackboxConfig()

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._ring = RollingRingBuffer(self._cfg.pre_trigger_ms, self._cfg.max_memory_bytes)
        self._active: _ActiveIncident | None = None
        self._incident_seq = 0
        self._closed = False
        self._writing = False

        self.dropped_dumps: int = 0
        self.completed_dumps: int = 0
        self.checkpoint_dumps: int = 0
        self.dropped_checkpoints: int = 0
        self.failed_dumps: int = 0
        self._pending_jobs: deque[_DumpJob] = deque()
        self._worker = threading.Thread(target=self._writer_loop, daemon=True)
        self._worker.start()

    def _enqueue_job_locked(self, job: _DumpJob) -> None:
        """前置条件：调用方已持有 self._lock。队列满时优先淘汰 checkpoint，绝不阻塞或丢弃优先 final。"""
        if job.is_final and self._pending_jobs:
            # 同一事故的最终提交可直接覆盖尚未开始写入的 pre_checkpoint，顺便释放槽位。
            self._pending_jobs = deque(
                j for j in self._pending_jobs if j.is_final or j.incident_id != job.incident_id
            )

        if len(self._pending_jobs) >= self._cfg.max_pending_dumps:
            if not job.is_final:
                self.dropped_checkpoints += 1
                return
            evicted = False
            rebuilt: deque[_DumpJob] = deque()
            for existing in self._pending_jobs:
                if not evicted and not existing.is_final:
                    evicted = True
                    self.dropped_checkpoints += 1
                    continue
                rebuilt.append(existing)
            if not evicted:
                self.dropped_dumps += 1
                return
            self._pending_jobs = rebuilt

        self._pending_jobs.append(job)
        self._cond.notify_all()

    def ingest(self, ts_ms: int, topic: str, payload: bytes) -> bool:
        """高频写入单帧；若正处于故障续录窗口内则同步记录，窗口到期自动提交异步落盘。"""
        if isinstance(ts_ms, bool) or ts_ms < 0 or not topic:
            return False

        frame = BlackboxFrame(ts_ms=ts_ms, topic=topic, payload=payload)
        with self._lock:
            if self._closed:
                return False
            accepted = self._ring.push(frame)
            if not accepted:
                return False

            if self._active is not None:
                if ts_ms <= self._active.end_ts_ms:
                    # 续录窗口同样受 max_memory_bytes 约束，防止高吞吐图像洪峰把 post_frames 撑爆
                    if self._active.post_bytes + frame.approx_bytes() <= self._cfg.max_memory_bytes:
                        self._active.post_frames.append(frame)
                        self._active.post_bytes += frame.approx_bytes()
                else:
                    finished = self._active
                    self._active = None
                    self._enqueue_job_locked(_snapshot_job(finished, is_final=True))
            return True

    def trigger(
        self,
        reason: str,
        now_ms: int,
        meta: dict[str, Any] | None = None,
    ) -> str | None:
        """触发故障录波：冻结前 30s 并开启后 10s 续录；同一窗口内重复触发自动合并防风暴。"""
        if not reason or isinstance(now_ms, bool) or now_ms < 0:
            return None

        with self._lock:
            if self._closed:
                return None

            if self._active is not None:
                if now_ms <= self._active.end_ts_ms:
                    self._active.extra_triggers.append({"ts_ms": now_ms, "reason": reason})
                    return self._active.incident_id
                finished = self._active
                self._active = None
                self._enqueue_job_locked(_snapshot_job(finished, is_final=True))

            self._incident_seq += 1
            inc_id = f"inc_{now_ms}_{self._incident_seq:04d}"
            self._active = _ActiveIncident(
                incident_id=inc_id,
                trigger_reason=reason,
                trigger_ts_ms=now_ms,
                end_ts_ms=now_ms + self._cfg.post_trigger_ms,
                pre_frames=self._ring.snapshot(),
                meta=dict(meta) if meta else {},
            )
            if self._cfg.checkpoint_pre_on_trigger:
                self._enqueue_job_locked(_snapshot_job(self._active, is_final=False))
            return inc_id

    def flush_pending(self) -> None:
        """强制封口当前活跃事故并等待待写盘任务落地；后台线程若异常退出则不再无限等待。"""
        with self._cond:
            if self._active is not None:
                finished = self._active
                self._active = None
                self._enqueue_job_locked(_snapshot_job(finished, is_final=True))
            while (self._pending_jobs or self._writing) and self._worker.is_alive():
                self._cond.wait(timeout=0.05)

    def stats(self) -> dict[str, Any]:
        """读取黑匣子内存占用、淘汰与持久化统计快照。"""
        with self._lock:
            return {
                "ring_frames": len(self._ring),
                "ring_bytes": self._ring.current_bytes,
                "evicted_by_age": self._ring.evicted_by_age_count,
                "evicted_by_mem": self._ring.evicted_by_mem_count,
                "rejected_oversize": self._ring.rejected_oversize_count,
                "dropped_dumps": self.dropped_dumps,
                "completed_dumps": self.completed_dumps,
                "checkpoint_dumps": self.checkpoint_dumps,
                "dropped_checkpoints": self.dropped_checkpoints,
                "failed_dumps": self.failed_dumps,
                "active_incident_id": self._active.incident_id if self._active else None,
            }

    def list_incidents(self) -> list[dict[str, Any]]:
        """按事故时间倒序列出已落盘的事故摘要。"""
        summaries: list[dict[str, Any]] = []
        for meta_file in sorted(self._dump_dir.glob("*.meta.json"), reverse=True):
            try:
                summaries.append(json.loads(meta_file.read_text(encoding="utf-8")))
            except (OSError, json.JSONDecodeError):
                continue
        return summaries

    def _write_incident_files(self, job: _DumpJob) -> None:
        all_frames = job.pre_frames + job.post_frames
        jsonl_lines = [
            json.dumps(
                {
                    "ts_ms": fr.ts_ms,
                    "topic": fr.topic,
                    "payload_hex": fr.payload.hex(),
                    "size": len(fr.payload),
                },
                separators=(",", ":"),
            )
            for fr in all_frames
        ]
        # 先落数据文件再落 meta 索引，保证索引可见时对应数据已持久化。
        _write_atomic_text(
            self._dump_dir / f"{job.incident_id}.omni_bb.jsonl",
            "\n".join(jsonl_lines) + ("\n" if jsonl_lines else ""),
            fsync=self._cfg.fsync,
        )

        meta_doc = {
            "incident_id": job.incident_id,
            "status": "complete" if job.is_final else "pre_checkpoint",
            "trigger_reason": job.trigger_reason,
            "trigger_ts_ms": job.trigger_ts_ms,
            "end_ts_ms": job.end_ts_ms,
            "pre_count": len(job.pre_frames),
            "post_count": len(job.post_frames),
            "total_frames": len(all_frames),
            "extra_triggers": list(job.extra_triggers),
            "meta": job.meta,
        }
        _write_atomic_text(
            self._dump_dir / f"{job.incident_id}.meta.json",
            json.dumps(meta_doc, indent=2, ensure_ascii=False) + "\n",
            fsync=self._cfg.fsync,
        )
        with self._lock:
            if job.is_final:
                self.completed_dumps += 1
            else:
                self.checkpoint_dumps += 1

    def _writer_loop(self) -> None:
        while True:
            with self._cond:
                while not self._pending_jobs and not self._closed:
                    self._cond.wait()
                if not self._pending_jobs and self._closed:
                    return
                job = self._pending_jobs.popleft()
                self._writing = True

            try:
                self._write_incident_files(job)
            except Exception:  # noqa: BLE001
                with self._lock:
                    self.failed_dumps += 1
            finally:
                with self._cond:
                    self._writing = False
                    self._cond.notify_all()

    def close(self) -> None:
        """优雅停机：置关闭标志 -> 封口活跃事故 -> 唤醒写盘线程并在锁外 join。"""
        with self._cond:
            if self._closed:
                return
            self._closed = True
            if self._active is not None:
                finished = self._active
                self._active = None
                self._enqueue_job_locked(_snapshot_job(finished, is_final=True))
            self._cond.notify_all()
        self._worker.join(timeout=5.0)
