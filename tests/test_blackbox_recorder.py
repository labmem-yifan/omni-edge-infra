"""针对 ops-agent/blackbox_recorder.py 的内存有界、原子落盘、触发风暴合并与多线程并发测试。"""

from __future__ import annotations

import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ops-agent"))

from ops_agent import BlackboxConfig, BlackboxFrame, RollingRingBuffer, TriggeredBlackboxRecorder, load_incident  # noqa: E402


class BlackboxRecorderTests(unittest.TestCase):
    def test_ring_buffer_enforces_hard_memory_cap_and_rejects_oversize(self) -> None:
        """突发海量写入不得突破 max_memory_bytes 上限，且必须安全拒绝超限单帧。"""
        ring = RollingRingBuffer(pre_trigger_ms=30_000, max_memory_bytes=512)

        # 单帧直接超过 512B -> 拒绝且计数
        self.assertFalse(ring.push(BlackboxFrame(ts_ms=100, topic="/cam", payload=b"x" * 600)))
        self.assertEqual(ring.rejected_oversize_count, 1)
        self.assertEqual(ring.current_bytes, 0)

        # 连续写入 20 帧每帧 ~138B -> 严格保持 <= 512B 并只保留最新几帧
        for i in range(20):
            self.assertTrue(ring.push(BlackboxFrame(ts_ms=1000 + i * 10, topic="/can", payload=b"A" * 100)))
            self.assertLessEqual(ring.current_bytes, 512)

        self.assertGreater(ring.evicted_by_mem_count, 0)
        snap = ring.snapshot()
        # 确认被保留的是最新帧而非最旧帧
        self.assertEqual(snap[-1].ts_ms, 1190)

    def test_trigger_freezes_pre_and_records_post_then_loads_cleanly(self) -> None:
        """故障触发应冻结前窗口 + 续录后窗口 + 原子落盘且无残留 .tmp 文件。"""
        with tempfile.TemporaryDirectory() as tmp:
            dump_dir = Path(tmp)
            rec = TriggeredBlackboxRecorder(
                dump_dir,
                BlackboxConfig(pre_trigger_ms=500, post_trigger_ms=200, max_memory_bytes=64 * 1024),
            )
            try:
                # 故障前输入：t=100ms (应被年龄淘汰) 与 t=800,900,1000ms (应在 pre 窗口)
                rec.ingest(100, "/tlm", b"too_old")
                rec.ingest(800, "/tlm", b"pre_1")
                rec.ingest(900, "/tlm", b"pre_2")
                rec.ingest(1000, "/tlm", b"pre_3")

                inc_id = rec.trigger("SAFE_STOP:HEARTBEAT_TIMEOUT", now_ms=1000, meta={"git_sha": "abc"})
                self.assertIsNotNone(inc_id)
                assert inc_id is not None

                # 故障后 100ms, 180ms (在 post 窗口 1000..1200 内)
                rec.ingest(1100, "/tlm", b"post_1")
                rec.ingest(1180, "/tlm", b"post_2")
                # 越过 1200ms -> 自动封口触发后台写盘
                rec.ingest(1250, "/tlm", b"after_window")

                rec.flush_pending()
                meta, frames = load_incident(dump_dir, inc_id)

                self.assertEqual(meta["trigger_reason"], "SAFE_STOP:HEARTBEAT_TIMEOUT")
                self.assertEqual(meta["pre_count"], 3)
                self.assertEqual(meta["post_count"], 2)
                self.assertEqual([fr.payload for fr in frames], [b"pre_1", b"pre_2", b"pre_3", b"post_1", b"post_2"])
                self.assertEqual(list(dump_dir.glob(".*.tmp")), [])
            finally:
                rec.close()

    def test_trigger_storm_coalescing_prevents_duplicate_dumps(self) -> None:
        """故障风暴期间连续触发多次只合并为 1 份事故文件并记录 extra_triggers。"""
        with tempfile.TemporaryDirectory() as tmp:
            dump_dir = Path(tmp)
            rec = TriggeredBlackboxRecorder(
                dump_dir,
                BlackboxConfig(pre_trigger_ms=1000, post_trigger_ms=500, max_memory_bytes=64 * 1024),
            )
            try:
                rec.ingest(1000, "/tlm", b"pre")
                id1 = rec.trigger("SAFE_STOP", now_ms=1000)
                id2 = rec.trigger("OVERCURRENT", now_ms=1050)
                id3 = rec.trigger("UNDERVOLTAGE", now_ms=1100)
                self.assertEqual(id1, id2)
                self.assertEqual(id1, id3)

                rec.flush_pending()
                assert id1 is not None
                meta, _ = load_incident(dump_dir, id1)
                self.assertEqual(len(meta["extra_triggers"]), 2)
                self.assertEqual(len(rec.list_incidents()), 1)
            finally:
                rec.close()

    def test_concurrent_ingest_trigger_and_graceful_close(self) -> None:
        """多线程高并发写帧与触发故障，优雅 close() 后无死锁无未捕获异常。"""
        with tempfile.TemporaryDirectory() as tmp:
            rec = TriggeredBlackboxRecorder(
                Path(tmp),
                BlackboxConfig(pre_trigger_ms=2000, post_trigger_ms=100, max_memory_bytes=128 * 1024, max_pending_dumps=2),
            )
            errors: list[BaseException] = []
            stop = threading.Event()

            def producer() -> None:
                ts = 100
                try:
                    while not stop.is_set():
                        ts += 10
                        rec.ingest(ts, "/can", b"payload123456")
                        if ts % 150 == 0:
                            rec.trigger("STRESS_EVENT", now_ms=ts)
                        time.sleep(0.001)
                except BaseException as exc:  # noqa: BLE001
                    errors.append(exc)

            threads = [threading.Thread(target=producer) for _ in range(3)]
            for th in threads:
                th.start()
            time.sleep(0.15)
            stop.set()
            for th in threads:
                th.join(timeout=2.0)
                self.assertFalse(th.is_alive())
            rec.close()
            self.assertEqual(errors, [])

    def test_pre_checkpoint_persists_before_post_window_and_upgrades_to_complete(self) -> None:
        """触发后不等 post_trigger_ms 到期，pre_frames 必须先落地为 pre_checkpoint 并最终升级为 complete。"""
        with tempfile.TemporaryDirectory() as tmp:
            dump_dir = Path(tmp)
            rec = TriggeredBlackboxRecorder(
                dump_dir,
                BlackboxConfig(pre_trigger_ms=5_000, post_trigger_ms=10_000, max_memory_bytes=64 * 1024),
            )
            try:
                rec.ingest(1000, "/tlm", b"pre_1")
                rec.ingest(1010, "/tlm", b"pre_2")
                inc_id = rec.trigger("SAFE_STOP", now_ms=1020)
                self.assertIsNotNone(inc_id)
                assert inc_id is not None

                deadline = time.monotonic() + 2.0
                while rec.stats()["checkpoint_dumps"] < 1 and time.monotonic() < deadline:
                    time.sleep(0.01)
                self.assertEqual(rec.stats()["checkpoint_dumps"], 1)
                self.assertEqual(rec.stats()["completed_dumps"], 0)

                cp_meta, cp_frames = load_incident(dump_dir, inc_id)
                self.assertEqual(cp_meta["status"], "pre_checkpoint")
                self.assertEqual(cp_meta["pre_count"], 2)
                self.assertEqual(cp_meta["post_count"], 0)
                self.assertEqual([fr.payload for fr in cp_frames], [b"pre_1", b"pre_2"])

                rec.ingest(1100, "/tlm", b"post_1")
                rec.flush_pending()

                final_meta, final_frames = load_incident(dump_dir, inc_id)
                self.assertEqual(final_meta["status"], "complete")
                self.assertEqual(final_meta["pre_count"], 2)
                self.assertEqual(final_meta["post_count"], 1)
                self.assertEqual([fr.payload for fr in final_frames], [b"pre_1", b"pre_2", b"post_1"])
                self.assertEqual(rec.stats()["completed_dumps"], 1)
                self.assertEqual(list(dump_dir.glob(".*.tmp")), [])
            finally:
                rec.close()

    def test_final_dump_supersedes_queued_checkpoint_under_tight_queue(self) -> None:
        """max_pending_dumps=1 时，final 必须淘汰/覆盖排队中的 checkpoint，不得被误丢弃。"""
        with tempfile.TemporaryDirectory() as tmp:
            dump_dir = Path(tmp)
            rec = TriggeredBlackboxRecorder(
                dump_dir,
                BlackboxConfig(pre_trigger_ms=5_000, post_trigger_ms=10_000, max_pending_dumps=1),
            )
            try:
                rec.ingest(1000, "/tlm", b"pre_1")
                inc_id = rec.trigger("SAFE_STOP", now_ms=1010)
                self.assertIsNotNone(inc_id)
                assert inc_id is not None
                rec.ingest(1020, "/tlm", b"post_1")
                rec.flush_pending()

                stats = rec.stats()
                self.assertEqual(stats["dropped_dumps"], 0)
                self.assertEqual(stats["completed_dumps"], 1)
                meta, frames = load_incident(dump_dir, inc_id)
                self.assertEqual(meta["status"], "complete")
                self.assertEqual([fr.payload for fr in frames], [b"pre_1", b"post_1"])
            finally:
                rec.close()

    def test_atomic_write_calls_fsync_and_cleans_tmp_on_error(self) -> None:
        """fsync=True 应调用 os.fsync，fsync=False 应跳过；os.replace 失败不得遗留 .tmp 或杀掉写盘线程。"""
        with tempfile.TemporaryDirectory() as tmp:
            dump_dir = Path(tmp)
            with mock.patch("ops_agent.blackbox_recorder.os.fsync") as mock_fsync:
                rec = TriggeredBlackboxRecorder(
                    dump_dir,
                    BlackboxConfig(
                        pre_trigger_ms=1_000,
                        post_trigger_ms=100,
                        fsync=True,
                        checkpoint_pre_on_trigger=False,
                    ),
                )
                try:
                    rec.ingest(100, "/tlm", b"a")
                    rec.trigger("FSYNC_ON", now_ms=110)
                    rec.flush_pending()
                finally:
                    rec.close()
                self.assertGreaterEqual(mock_fsync.call_count, 2)

            with mock.patch("ops_agent.blackbox_recorder.os.fsync") as mock_fsync_off:
                rec_off = TriggeredBlackboxRecorder(
                    dump_dir,
                    BlackboxConfig(
                        pre_trigger_ms=1_000,
                        post_trigger_ms=100,
                        fsync=False,
                        checkpoint_pre_on_trigger=False,
                    ),
                )
                try:
                    rec_off.ingest(200, "/tlm", b"b")
                    rec_off.trigger("FSYNC_OFF", now_ms=210)
                    rec_off.flush_pending()
                finally:
                    rec_off.close()
                self.assertEqual(mock_fsync_off.call_count, 0)

            with mock.patch("ops_agent.blackbox_recorder.os.replace", side_effect=OSError("disk full")):
                rec_err = TriggeredBlackboxRecorder(
                    dump_dir,
                    BlackboxConfig(
                        pre_trigger_ms=1_000,
                        post_trigger_ms=100,
                        checkpoint_pre_on_trigger=False,
                    ),
                )
                try:
                    rec_err.ingest(300, "/tlm", b"c")
                    rec_err.trigger("DISK_ERR", now_ms=310)
                    rec_err.flush_pending()
                    self.assertEqual(rec_err.stats()["failed_dumps"], 1)
                    self.assertTrue(rec_err._worker.is_alive())
                    self.assertEqual(list(dump_dir.glob(".*.tmp")), [])
                finally:
                    rec_err.close()

    def test_worker_survives_unserializable_meta_and_never_deadlocks(self) -> None:
        """不可序列化 meta 只计入 failed_dumps，写盘线程不崩溃，后续事故仍可正常落盘。"""
        with tempfile.TemporaryDirectory() as tmp:
            dump_dir = Path(tmp)
            rec = TriggeredBlackboxRecorder(
                dump_dir,
                BlackboxConfig(pre_trigger_ms=1_000, post_trigger_ms=50, max_pending_dumps=1),
            )
            try:
                rec.ingest(100, "/tlm", b"bad_pre")
                rec.trigger("BAD_META", now_ms=110, meta={"bad": object()})
                rec.flush_pending()
                self.assertGreaterEqual(rec.stats()["failed_dumps"], 1)
                self.assertTrue(rec._worker.is_alive())

                rec.ingest(200, "/tlm", b"ok_pre")
                ok_id = rec.trigger("GOOD_META", now_ms=210, meta={"ok": True})
                assert ok_id is not None
                rec.flush_pending()
                meta, frames = load_incident(dump_dir, ok_id)
                self.assertEqual(meta["status"], "complete")
                self.assertEqual(meta["meta"], {"ok": True})
                self.assertEqual([fr.payload for fr in frames], [b"bad_pre", b"ok_pre"])
            finally:
                rec.close()
            self.assertFalse(rec._worker.is_alive())

    def test_checkpoint_can_be_disabled_via_config(self) -> None:
        """checkpoint_pre_on_trigger=False 时，触发后在窗口结束或 flush 前不得提前落盘。"""
        with tempfile.TemporaryDirectory() as tmp:
            dump_dir = Path(tmp)
            rec = TriggeredBlackboxRecorder(
                dump_dir,
                BlackboxConfig(
                    pre_trigger_ms=5_000,
                    post_trigger_ms=10_000,
                    checkpoint_pre_on_trigger=False,
                ),
            )
            try:
                rec.ingest(1000, "/tlm", b"pre_1")
                inc_id = rec.trigger("NO_CP", now_ms=1010)
                assert inc_id is not None
                time.sleep(0.05)
                self.assertEqual(rec.stats()["checkpoint_dumps"], 0)
                self.assertEqual(list(dump_dir.glob("*.meta.json")), [])

                rec.flush_pending()
                meta, _ = load_incident(dump_dir, inc_id)
                self.assertEqual(meta["status"], "complete")
            finally:
                rec.close()


if __name__ == "__main__":
    unittest.main()
