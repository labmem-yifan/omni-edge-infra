"""M1.2 MCUboot 双槽分区/回滚状态机与 Cortex-M7 D-Cache/MPU 联合正负向单元测试。"""

from __future__ import annotations

import ast
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
M1_2_MCUBOOT_DIR = ROOT / "experiments" / "m1_2_mcuboot"
M1_2_DCACHE_DIR = ROOT / "experiments" / "m1_2_dcache_mpu"
BOARD_OVERLAY_PATH = ROOT / "firmware-zephyr" / "boards" / "nucleo_h723zg.overlay"

for _sub in (M1_2_MCUBOOT_DIR, M1_2_DCACHE_DIR):
    if str(_sub) not in sys.path:
        sys.path.insert(0, str(_sub))

import dcache_sim_verifier as dcache  # noqa: E402
import mcuboot_rollback_verifier as mcuboot  # noqa: E402


class MCUbootAndDCachePositiveTests(unittest.TestCase):
    def test_real_nucleo_overlay_and_mcuboot_configs_pass(self) -> None:
        """真实 nucleo_h723zg.overlay 四分区满足 128KB 对齐、slot0==slot1 且 swap-move 上限为 252KB。"""
        report = mcuboot.verify_mcuboot_configs(M1_2_MCUBOOT_DIR, board_overlay_path=BOARD_OVERLAY_PATH)
        self.assertEqual(report["static_gate"], "PASS")

        part_rep = report["partition_verification"]
        self.assertTrue(part_rep["passed"])
        self.assertEqual(part_rep["sector_size_bytes"], 128 * 1024)
        self.assertEqual(part_rep["slot_size_bytes"], 384 * 1024)
        self.assertEqual(part_rep["swap_move_max_image_bytes"], 252 * 1024)
        self.assertEqual(part_rep["swap_move_max_image_kb"], 252)

        parts = part_rep["partitions"]
        self.assertEqual(parts["boot_partition"]["offset_hex"], "0x00000000")
        self.assertEqual(parts["boot_partition"]["size_kb"], 128)
        self.assertEqual(parts["slot0_partition"]["offset_hex"], "0x00020000")
        self.assertEqual(parts["slot0_partition"]["size_kb"], 384)
        self.assertEqual(parts["slot1_partition"]["offset_hex"], "0x00080000")
        self.assertEqual(parts["slot1_partition"]["size_kb"], 384)
        self.assertEqual(parts["storage_partition"]["offset_hex"], "0x000e0000")
        self.assertEqual(parts["storage_partition"]["size_kb"], 128)

        # 完整端到端场景校验
        scenarios = mcuboot.run_mcuboot_scenarios(board_overlay_path=BOARD_OVERLAY_PATH)
        self.assertTrue(scenarios["rollback_scenario"]["reverted_to_golden"])
        self.assertTrue(scenarios["confirm_scenario"]["survived_reboot"])
        self.assertTrue(scenarios["active_ota_rejected"])

    def test_dcache_sim_verifier_all_modes_and_static_gate_pass(self) -> None:
        """联动校验 M1.2 Cortex-M7 32B L1 D-Cache 模拟器与静态配置门禁。"""
        sim_rep = dcache.run_simulation("all")
        self.assertTrue(sim_rep["bug_repro"]["stale_read_reproduced"])
        self.assertTrue(sim_rep["bug_repro"]["dirty_eviction_reproduced"])
        self.assertTrue(sim_rep["sw_cache"]["passed"])
        self.assertEqual(sim_rep["sw_cache"]["data_errors"], 0)
        self.assertTrue(sim_rep["unaligned_neg"]["neighbor_corrupted"])
        self.assertTrue(sim_rep["mpu_nocache"]["passed"])
        self.assertTrue(sim_rep["dtcm_itcm"]["passed"])
        self.assertEqual(sim_rep["dtcm_itcm"]["jitter_cycles"], 0)

        dcache_static = dcache.verify_experiment_files(M1_2_DCACHE_DIR)
        self.assertEqual(dcache_static["static_gate"], "PASS")


class MCUbootNegativeAndStateMachineTests(unittest.TestCase):
    def test_negative_misaligned_64kb_partition_overlap_and_unequal_slots_rejected(self) -> None:
        """64KB 未按 128KB 对齐、分区重叠以及 slot0 != slot1 均必须被拒绝。"""
        # 1) 64KB (0x10000) 未对齐起始地址/大小
        misaligned_dts = """
        &flash0 {
            partitions {
                compatible = "fixed-partitions";
                boot_partition: partition@0 { label = "mcuboot"; reg = <0x00000000 0x00010000>; };
                slot0_partition: partition@10000 { label = "image-0"; reg = <0x00010000 0x00060000>; };
                slot1_partition: partition@70000 { label = "image-1"; reg = <0x00070000 0x00060000>; };
                storage_partition: partition@d0000 { label = "storage"; reg = <0x000d0000 0x00030000>; };
            };
        };
        """
        parts_misaligned = mcuboot.parse_flash0_partitions(misaligned_dts)
        with self.assertRaises(ValueError) as ctx_align:
            mcuboot.verify_flash_partitions(parts_misaligned)
        self.assertIn("128KB", str(ctx_align.exception))

        # 2) 分区重叠
        overlap_dts = """
        &flash0 {
            partitions {
                boot_partition: partition@0 { label = "mcuboot"; reg = <0x00000000 0x00020000>; };
                slot0_partition: partition@20000 { label = "image-0"; reg = <0x00020000 0x00060000>; };
                slot1_partition: partition@60000 { label = "image-1"; reg = <0x00060000 0x00060000>; };
                storage_partition: partition@e0000 { label = "storage"; reg = <0x000e0000 0x00020000>; };
            };
        };
        """
        with self.assertRaises(ValueError) as ctx_ov:
            mcuboot.verify_flash_partitions(mcuboot.parse_flash0_partitions(overlap_dts))
        self.assertIn("重叠", str(ctx_ov.exception))

        # 3) slot0 != slot1
        unequal_dts = """
        &flash0 {
            partitions {
                boot_partition: partition@0 { label = "mcuboot"; reg = <0x00000000 0x00020000>; };
                slot0_partition: partition@20000 { label = "image-0"; reg = <0x00020000 0x00060000>; };
                slot1_partition: partition@80000 { label = "image-1"; reg = <0x00080000 0x00040000>; };
                storage_partition: partition@e0000 { label = "storage"; reg = <0x000e0000 0x00020000>; };
            };
        };
        """
        with self.assertRaises(ValueError) as ctx_eq:
            mcuboot.verify_flash_partitions(mcuboot.parse_flash0_partitions(unequal_dts))
        self.assertIn("不相等", str(ctx_eq.exception))

    def test_negative_image_exceeding_252kb_rejected_under_swap_move(self) -> None:
        """384KB 槽位在 swap-move 下可用上限精确锁死 252KB，超出 1 字节即必须拒绝。"""
        sim = mcuboot.MCUbootDualSlotSimulator(slot_size=384 * 1024)
        self.assertEqual(sim.max_usable_image_bytes, 252 * 1024)

        # 超过 252KB 上限 1B 必须被拦截
        with self.assertRaises(ValueError) as ctx_over:
            sim.stage_ota_to_slot1("2.0.0-oversize", 252 * 1024 + 1)
        self.assertIn("252KB", str(ctx_over.exception))

        # 0 或负数体积同样拦截
        with self.assertRaises(ValueError):
            sim.stage_ota_to_slot1("2.0.0-empty", 0)

        # 恰好等于 252KB 边界应允许写入
        sim.stage_ota_to_slot1("2.0.0-exact", 252 * 1024)
        self.assertIsNotNone(sim.slot1)
        self.assertEqual(sim.slot1.size_bytes, 252 * 1024)  # type: ignore[union-attr]

    def test_negative_ota_flash_rejected_outside_idle_locked(self) -> None:
        """非 IDLE_LOCKED / MAINTENANCE 态（如 ACTIVE / SAFE_STOP / BOOT_PENDING）严禁 OTA 写 Flash。"""
        for forbidden_state in ("ACTIVE", "SAFE_STOP", "BOOT_PENDING"):
            sim = mcuboot.MCUbootDualSlotSimulator()
            sim.set_fsm_state(forbidden_state)
            with self.assertRaises(PermissionError) as ctx:
                sim.stage_ota_to_slot1("1.1.0", 128 * 1024)
            self.assertIn(forbidden_state, str(ctx.exception))
            self.assertIsNone(sim.slot1)

        # 未签名镜像同样必须拒绝
        sim_idle = mcuboot.MCUbootDualSlotSimulator()
        with self.assertRaises(ValueError):
            sim_idle.stage_ota_to_slot1("1.1.0-unsigned", 128 * 1024, signed=False)

    def test_unconfirmed_candidate_rolls_back_to_golden_on_watchdog_reset(self) -> None:
        """未确认候选镜像（BOOT_PENDING 且无有效 A 核确认）在看门狗复位后必须自动回滚至 Golden。"""
        sim = mcuboot.MCUbootDualSlotSimulator(golden_version="1.0.0-golden")
        sim.stage_ota_to_slot1("1.1.0-bad-canid", 160 * 1024, protocol_ok=False)

        # 第 1 次重启：swap-move 把候选镜像切入 slot0 试跑，Golden 退居 slot1 备份
        boot1 = sim.reboot(watchdog_reset=False)
        self.assertEqual(boot1["last_swap_type"], "TEST")
        self.assertEqual(boot1["boot_state"], "BOOT_PENDING")
        self.assertEqual(boot1["fsm_state"], "BOOT_PENDING")
        self.assertEqual(boot1["slot0_version"], "1.1.0-bad-canid")
        self.assertFalse(boot1["slot0_image_ok"])
        self.assertEqual(boot1["slot1_version"], "1.0.0-golden")

        # 协议失联导致无法调用转正
        self.assertFalse(sim.boot_write_img_confirmed(a_core_handshake_ok=False))

        # 第 2 次复位（看门狗触发）：MCUboot 检测到 image_ok==False，自动反向 REVERT 回 Golden
        boot2 = sim.reboot(watchdog_reset=True)
        self.assertEqual(boot2["last_swap_type"], "REVERT")
        self.assertEqual(boot2["boot_state"], "REVERTED_TO_GOLDEN")
        self.assertEqual(boot2["fsm_state"], "IDLE_LOCKED")
        self.assertEqual(boot2["slot0_version"], "1.0.0-golden")
        self.assertTrue(boot2["slot0_image_ok"])

        # 再重启仍稳定运行 Golden
        boot3 = sim.reboot(watchdog_reset=False)
        self.assertEqual(boot3["last_swap_type"], "NONE")
        self.assertEqual(boot3["slot0_version"], "1.0.0-golden")

    def test_confirmed_candidate_survives_reboot(self) -> None:
        """收到 A 核握手并执行 boot_write_img_confirmed() 转正后，后续重启持久保留新镜像。"""
        sim = mcuboot.MCUbootDualSlotSimulator(golden_version="1.0.0-golden")
        sim.stage_ota_to_slot1("1.2.0-verified", 200 * 1024, protocol_ok=True)

        boot1 = sim.reboot(watchdog_reset=False)
        self.assertEqual(boot1["slot0_version"], "1.2.0-verified")
        self.assertEqual(boot1["boot_state"], "BOOT_PENDING")

        self.assertTrue(sim.boot_write_img_confirmed(a_core_handshake_ok=True))
        self.assertEqual(sim.boot_state, "CONFIRMED")
        self.assertEqual(sim.fsm_state, "IDLE_LOCKED")
        self.assertTrue(sim.slot0.image_ok)  # type: ignore[union-attr]

        boot2 = sim.reboot(watchdog_reset=False)
        self.assertEqual(boot2["last_swap_type"], "NONE")
        self.assertEqual(boot2["boot_state"], "CONFIRMED")
        self.assertEqual(boot2["slot0_version"], "1.2.0-verified")
        self.assertTrue(boot2["slot0_image_ok"])


class StdlibOnlyGuardTests(unittest.TestCase):
    def test_mcuboot_files_use_only_stdlib_and_inrepo_modules(self) -> None:
        """确认新增 Python 文件严格遵守纯 Python 3.12 标准库零第三方依赖红线。"""
        targets = [
            M1_2_MCUBOOT_DIR / "__init__.py",
            M1_2_MCUBOOT_DIR / "mcuboot_rollback_verifier.py",
            ROOT / "tests" / "test_m1_2_mcuboot_and_dcache.py",
        ]
        allowed = sys.stdlib_module_names | {
            "dcache_sim_verifier",
            "mcuboot_rollback_verifier",
        }
        for py_file in targets:
            self.assertTrue(py_file.is_file())
            tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    for alias in node.names:
                        self.assertIn(alias.name.split(".")[0], allowed, f"{py_file}:{node.lineno}")
                elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                    self.assertIn(node.module.split(".")[0], allowed, f"{py_file}:{node.lineno}")


if __name__ == "__main__":
    unittest.main()
