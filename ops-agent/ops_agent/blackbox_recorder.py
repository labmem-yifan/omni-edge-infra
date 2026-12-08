"""Ops-Agent 30s 触发式黑匣子引擎（Domain B / Container 3）。

架构铁律（AGENTS.md #2）：
  - 本模块专门隔离于低优先级的 Ops-Agent 容器，严禁被 RT-Gateway 导入，
    防止视觉 OOM 或故障触发瞬间几十 MB 落盘反噬 100Hz 实时心跳；
  - 常态写入受 max_memory_bytes（默认 64MB）硬上限保护，只淘汰最旧帧绝不 OOM；
  - 故障触发冻结前 30s + 续录后 10s，并合并短时间风暴重入；
  - 落盘先写 .tmp 再通过 os.replace 原子重命名，避免断电产生半残索引。
"""

from __future__ import annotations

import json
import os
import queue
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
    """黑匣子缓冲窗口与内存硬上限配置。"""

    pre_trigger_ms: int = 30_000
    post_trigger_ms: int = 10_000
    max_memory_bytes: int = 64 * 1024 * 1024
    max_pending_dumps: int = 4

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


def _write_atomic_text(target: Path, content: str) -> None:
    """原子写入文本文件：先落 .tmp 并 flush，再通过 os.replace 替换正式文件。"""
    tmp_path = target.with_name(f".{target.name}.tmp")
    with tmp_path.open("w", encoding="utf-8", newline="\n") as fp:
        fp.write(content)
        fp.flush()
    os.replace(tmp_path, target)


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
        self._ring = RollingRingBuffer(self._cfg.pre_trigger_ms, self._cfg.max_memory_bytes)
        self._active: _ActiveIncident | None = None
        self._incident_seq = 0
        self._closed = False

        self.dropped_dumps: int = 0
        self.completed_dumps: int = 0
        self._dump_queue: queue.Queue[_ActiveIncident | None] = queue.Queue(
            maxsize=self._cfg.max_pending_dumps
        )
        self._worker = threading.Thread(target=self._writer_loop, daemon=True)
        self._worker.start()

    def _enqueue_dump_locked(self, incident: _ActiveIncident) -> None:
        """前置条件：调用方已持有 self._lock。队列满时背压丢弃，绝不无限堆积 OOM。"""
        try:
            self._dump_queue.put_nowait(incident)
        except queue.Full:
            self.dropped_dumps += 1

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
                    self._enqueue_dump_locked(finished)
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
                self._enqueue_dump_locked(finished)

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
            return inc_id

    def flush_pending(self) -> None:
        """强制封口当前活跃事故并阻塞等待全部待写盘任务落地。"""
        with self._lock:
            if self._active is not None:
                finished = self._active
                self._active = None
                self._enqueue_dump_locked(finished)
        self._dump_queue.join()

    def stats(self) -> dict[str, Any]:
        """读取黑匣子内存占用与淘汰统计快照。"""
        with self._lock:
            return {
                "ring_frames": len(self._ring),
                "ring_bytes": self._ring.current_bytes,
                "evicted_by_age": self._ring.evicted_by_age_count,
                "evicted_by_mem": self._ring.evicted_by_mem_count,
                "rejected_oversize": self._ring.rejected_oversize_count,
                "dropped_dumps": self.dropped_dumps,
                "completed_dumps": self.completed_dumps,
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

    def _write_incident_files(self, inc: _ActiveIncident) -> None:
        all_frames = inc.pre_frames + inc.post_frames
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
        _write_atomic_text(
            self._dump_dir / f"{inc.incident_id}.omni_bb.jsonl",
            "\n".join(jsonl_lines) + ("\n" if jsonl_lines else ""),
        )

        meta_doc = {
            "incident_id": inc.incident_id,
            "trigger_reason": inc.trigger_reason,
            "trigger_ts_ms": inc.trigger_ts_ms,
            "end_ts_ms": inc.end_ts_ms,
            "pre_count": len(inc.pre_frames),
            "post_count": len(inc.post_frames),
            "total_frames": len(all_frames),
            "extra_triggers": inc.extra_triggers,
            "meta": inc.meta,
        }
        _write_atomic_text(
            self._dump_dir / f"{inc.incident_id}.meta.json",
            json.dumps(meta_doc, indent=2, ensure_ascii=False) + "\n",
        )
        with self._lock:
            self.completed_dumps += 1

    def _writer_loop(self) -> None:
        while True:
            item = self._dump_queue.get()
            try:
                if item is None:
                    return
                self._write_incident_files(item)
            finally:
                self._dump_queue.task_done()

    def close(self) -> None:
        """优雅停机 3 拍：标记关闭 -> 封口并刷盘 -> 发送哨兵通知线程退出并 join。"""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            if self._active is not None:
                finished = self._active
                self._active = None
                self._enqueue_dump_locked(finished)
        self._dump_queue.put(None)
        self._worker.join(timeout=3.0)
