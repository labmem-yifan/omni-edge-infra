#!/usr/bin/env python3
"""M1.2 STM32H723 MCUboot 双槽分区静态门禁与 swap-move 自动回滚状态机校验器。

纯 Python 3.12 标准库实现，用于：
  1. 解析 DeviceTree overlay 中 `&flash0` 分区表，强制校验：
     - STM32H7 物理擦除扇区 128KB (0x20000) 起始地址与容量对齐；
     - 四分区（boot_partition / slot0_partition / slot1_partition / storage_partition）无重叠且不越界；
     - slot0 与 slot1 大小严格相等；
  2. 计算并校验 MCUboot `swap-move` 模式下的可用应用镜像硬上限：
     - `slot_size - 128KB (搬移腾挪保留扇区) - 4KB (trailer)` = `252KB`（对应 384KB 槽位）；
  3. 仿真 MCUboot 双槽启动 / `boot_write_img_confirmed()` 确认 / 看门狗自动回滚状态机，
     并校验 `sysbuild.conf`、`mcuboot_slot0.overlay`、`mcuboot_app.conf` 静态配置完整性。
"""

from __future__ import annotations

import argparse
import copy
import json
import re
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

STM32H7_SECTOR_BYTES = 128 * 1024        # 0x20000: STM32H723 片上 Flash 最小擦除扇区
STM32H7_FLASH_SIZE_BYTES = 1024 * 1024   # 0x100000: STM32H723ZG 片上 Flash 总容量 1MB
DEFAULT_TRAILER_RESERVE_BYTES = 4 * 1024 # 4KB: MCUboot header/swap status/trailer 保留

REQUIRED_PARTITIONS = (
    "boot_partition",
    "slot0_partition",
    "slot1_partition",
    "storage_partition",
)
ALLOWED_OTA_FSM_STATES = frozenset({"IDLE_LOCKED", "MAINTENANCE"})
VALID_FSM_STATES = frozenset(
    {
        "BOOT_PENDING",
        "IDLE_LOCKED",
        "ACTIVE",
        "DEGRADED_LOW_PWR",
        "SAFE_STOP",
        "SHUTDOWN_WAIT",
        "LOW_POWER_SLEEP",
        "MAINTENANCE",
    }
)


@dataclass(frozen=True)
class FlashPartition:
    """DeviceTree `&flash0` 固定分区节点描述。"""

    node_name: str
    label: str
    offset: int
    size: int

    @property
    def end(self) -> int:
        return self.offset + self.size


@dataclass
class SlotImage:
    """单槽位内驻留的已签名固件镜像及其 MCUboot trailer 元数据。"""

    version: str
    size_bytes: int
    protocol_ok: bool = True
    signed: bool = True
    image_ok: bool = False
    copy_done: bool = False
    swap_pending: bool = False


def _strip_dts_comments(text: str) -> str:
    """移除 DTS 中的 `/* ... */` 与 `// ...` 注释（保留引号内字面量），避免注释数字干扰解析。"""
    pattern = re.compile(r'("(?:\\.|[^"\\])*")|(/\*.*?\*/)|(//[^\r\n]*)', re.DOTALL)
    return pattern.sub(lambda m: m.group(1) if m.group(1) is not None else " ", text)


def _extract_brace_block(text: str, header_pattern: str) -> str:
    """匹配节点头并按花括号配对提取完整块体。"""
    match = re.search(header_pattern, text)
    if not match:
        raise ValueError(f"未在设备树中找到目标节点: {header_pattern}")
    brace_start = match.end() - 1
    depth = 0
    for idx in range(brace_start, len(text)):
        ch = text[idx]
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
            if depth == 0:
                return text[brace_start + 1 : idx]
    raise ValueError(f"设备树节点花括号未闭合: {header_pattern}")


def parse_flash0_partitions(overlay_text: str) -> list[FlashPartition]:
    """解析 overlay 中 `&flash0 { partitions { ... }; };` 的固定分区列表。"""
    cleaned = _strip_dts_comments(overlay_text)
    flash0_body = _extract_brace_block(cleaned, r"&flash0\s*\{")
    parts_body = _extract_brace_block(flash0_body, r"\bpartitions\s*\{")

    part_re = re.compile(
        r"([A-Za-z_][A-Za-z0-9_]*)\s*:\s*partition@[0-9a-fA-F]+\s*\{([^}]*)\}\s*;",
        re.DOTALL,
    )
    partitions: list[FlashPartition] = []
    for match in part_re.finditer(parts_body):
        node_name = match.group(1)
        body = match.group(2)

        label_m = re.search(r'\blabel\s*=\s*"([^"]+)"\s*;', body)
        reg_m = re.search(r"\breg\s*=\s*<\s*(0x[0-9a-fA-F]+|\d+)\s+(0x[0-9a-fA-F]+|\d+)\s*>\s*;", body)
        if not label_m or not reg_m:
            raise ValueError(f"分区 {node_name} 缺少合法的 label 或 reg 属性")

        offset = int(reg_m.group(1), 0)
        size = int(reg_m.group(2), 0)
        partitions.append(
            FlashPartition(
                node_name=node_name,
                label=label_m.group(1),
                offset=offset,
                size=size,
            )
        )

    if not partitions:
        raise ValueError("&flash0/partitions 中未解析到任何固定分区")
    return partitions


def compute_swap_move_max_image_bytes(
    slot_size: int,
    sector_size: int = STM32H7_SECTOR_BYTES,
    trailer_reserve: int = DEFAULT_TRAILER_RESERVE_BYTES,
) -> int:
    """计算 MCUboot `swap-move` 模式下单个候选镜像的最大可用字节数。

    为什么必须扣减整整 1 个物理擦除扇区（128KB）：
      `swap-move` 不占用独立 `scratch` 分区，而是以 `slot0` 末尾 1 个完整擦除扇区作为
      扇区级倒腾暂存区；若镜像体积超过 `slot_size - sector_size - trailer_reserve`，
      升级搬移时将无安全腾挪扇区或破坏末尾 swap status/trailer 元数据。
    """
    if sector_size <= 0:
        raise ValueError(f"sector_size 必须 > 0，收到 {sector_size}")
    if slot_size <= 0 or slot_size % sector_size != 0:
        raise ValueError(f"slot_size ({slot_size}) 必须为扇区大小 ({sector_size}) 的正整数倍")
    if slot_size < 2 * sector_size:
        raise ValueError(f"swap-move 要求 slot_size 至少包含 2 个擦除扇区，当前仅 {slot_size} B")
    if trailer_reserve < 0:
        raise ValueError(f"trailer_reserve 不能为负数，收到 {trailer_reserve}")

    usable = slot_size - sector_size - trailer_reserve
    if usable <= 0:
        raise ValueError(f"扣除搬移保留区与 trailer 后可用镜像空间 <= 0 ({usable} B)")
    return usable


def validate_candidate_image_size(
    image_size: int,
    slot_size: int,
    sector_size: int = STM32H7_SECTOR_BYTES,
    trailer_reserve: int = DEFAULT_TRAILER_RESERVE_BYTES,
) -> int:
    """校验候选固件二进制大小是否满足 `swap-move` 硬上限（384KB 槽位下限死 252KB）。"""
    max_bytes = compute_swap_move_max_image_bytes(
        slot_size,
        sector_size=sector_size,
        trailer_reserve=trailer_reserve,
    )
    if image_size <= 0:
        raise ValueError(f"候选镜像大小必须 > 0，收到 {image_size}")
    if image_size > max_bytes:
        raise ValueError(
            f"候选镜像超限: {image_size} B > swap-move 可用上限 {max_bytes} B "
            f"({max_bytes // 1024}KB，slot={slot_size // 1024}KB 需预留 "
            f"{sector_size // 1024}KB 搬移扇区 + {trailer_reserve}B trailer)"
        )
    return max_bytes


def verify_flash_partitions(
    partitions: list[FlashPartition],
    *,
    sector_size: int = STM32H7_SECTOR_BYTES,
    total_flash_size: int = STM32H7_FLASH_SIZE_BYTES,
    trailer_reserve: int = DEFAULT_TRAILER_RESERVE_BYTES,
) -> dict[str, Any]:
    """校验 `&flash0` 四分区对齐、无重叠、slot0==slot1 等宽及 swap-move 容量预算。"""
    by_name: dict[str, FlashPartition] = {}
    for part in partitions:
        if part.node_name in by_name:
            raise ValueError(f"存在重复分区节点名: {part.node_name}")
        by_name[part.node_name] = part

    missing = [name for name in REQUIRED_PARTITIONS if name not in by_name]
    if missing:
        raise ValueError(f"缺少必需 Flash 分区: {missing}")

    for part in partitions:
        if part.size <= 0:
            raise ValueError(f"分区 {part.node_name} 大小必须 > 0，收到 {part.size}")
        if part.offset < 0 or part.end > total_flash_size:
            raise ValueError(
                f"分区 {part.node_name} 越界 [0x{part.offset:08x}, 0x{part.end:08x})，"
                f"超出片上 Flash 总容量 0x{total_flash_size:08x}"
            )
        if part.offset % sector_size != 0:
            raise ValueError(
                f"分区 {part.node_name} 起始地址 0x{part.offset:08x} 未按 "
                f"{sector_size // 1024}KB (0x{sector_size:x}) 扇区对齐"
            )
        if part.size % sector_size != 0:
            raise ValueError(
                f"分区 {part.node_name} 大小 0x{part.size:08x} ({part.size // 1024}KB) 未按 "
                f"{sector_size // 1024}KB (0x{sector_size:x}) 扇区对齐"
            )

    ordered = sorted(partitions, key=lambda p: (p.offset, p.end))
    for prev, curr in zip(ordered, ordered[1:]):
        if prev.end > curr.offset:
            raise ValueError(
                f"分区重叠: {prev.node_name} [0x{prev.offset:08x}, 0x{prev.end:08x}) "
                f"与 {curr.node_name} [0x{curr.offset:08x}, 0x{curr.end:08x})"
            )

    slot0 = by_name["slot0_partition"]
    slot1 = by_name["slot1_partition"]
    if slot0.size != slot1.size:
        raise ValueError(
            f"slot0 ({slot0.size} B) 与 slot1 ({slot1.size} B) 大小不相等，swap-move 无法安全换槽"
        )

    max_image_bytes = compute_swap_move_max_image_bytes(
        slot0.size,
        sector_size=sector_size,
        trailer_reserve=trailer_reserve,
    )

    return {
        "passed": True,
        "sector_size_bytes": sector_size,
        "total_flash_bytes": total_flash_size,
        "slot_size_bytes": slot0.size,
        "swap_move_max_image_bytes": max_image_bytes,
        "swap_move_max_image_kb": max_image_bytes // 1024,
        "partitions": {
            p.node_name: {
                "label": p.label,
                "offset_hex": f"0x{p.offset:08x}",
                "size_bytes": p.size,
                "size_kb": p.size // 1024,
            }
            for p in ordered
        },
    }


def verify_mcuboot_configs(
    exp_dir: Path,
    board_overlay_path: Path | None = None,
) -> dict[str, Any]:
    """静态校验 M1.2 MCUboot 叠加配置（sysbuild.conf / overlay / mcuboot_app.conf）与底板分区。"""
    repo_root = Path(__file__).resolve().parent.parent.parent
    overlay_path = board_overlay_path or (repo_root / "firmware-zephyr" / "boards" / "nucleo_h723zg.overlay")
    sysbuild_conf = exp_dir / "sysbuild.conf"
    slot0_overlay = exp_dir / "mcuboot_slot0.overlay"
    app_conf = exp_dir / "mcuboot_app.conf"

    for req in (overlay_path, sysbuild_conf, slot0_overlay, app_conf):
        if not req.is_file():
            raise FileNotFoundError(f"缺少 MCUboot 校验必需文件: {req}")

    sys_text = sysbuild_conf.read_text(encoding="utf-8")
    for token in (
        "SB_CONFIG_BOOTLOADER_MCUBOOT=y",
        "SB_CONFIG_MCUBOOT_MODE_SWAP_USING_MOVE=y",
        "SB_CONFIG_BOOT_SIGNATURE_KEY_FILE",
    ):
        if token not in sys_text:
            raise ValueError(f"{sysbuild_conf} 缺少必需配置或密钥说明: {token}")

    slot0_text = _strip_dts_comments(slot0_overlay.read_text(encoding="utf-8"))
    chosen_body = _extract_brace_block(slot0_text, r"\bchosen\s*\{")
    if not re.search(r"zephyr,code-partition\s*=\s*&slot0_partition\s*;", chosen_body):
        raise ValueError(f"{slot0_overlay} 未在 chosen 中将 zephyr,code-partition 指向 &slot0_partition")

    app_text = app_conf.read_text(encoding="utf-8")
    required_app_kconfig = (
        "CONFIG_BOOTLOADER_MCUBOOT=y",
        "CONFIG_IMG_MANAGER=y",
        "CONFIG_MCUBOOT_IMG_MANAGER=y",
        "CONFIG_FLASH=y",
        "CONFIG_FLASH_MAP=y",
        "CONFIG_STREAM_FLASH=y",
    )
    missing_app = [k for k in required_app_kconfig if k not in app_text]
    if missing_app:
        raise ValueError(f"{app_conf} 缺少必需 Kconfig: {missing_app}")

    partitions = parse_flash0_partitions(overlay_path.read_text(encoding="utf-8"))
    partition_report = verify_flash_partitions(partitions)

    return {
        "static_gate": "PASS",
        "board_overlay": str(overlay_path),
        "checked_files": [p.name for p in (sysbuild_conf, slot0_overlay, app_conf)],
        "partition_verification": partition_report,
    }


@dataclass
class MCUbootDualSlotSimulator:
    """MCUboot `swap-move` 双区引导、两阶段确认与看门狗回滚状态机模拟器。"""

    slot_size: int = 384 * 1024
    sector_size: int = STM32H7_SECTOR_BYTES
    trailer_reserve: int = DEFAULT_TRAILER_RESERVE_BYTES
    golden_version: str = "1.0.0-golden"
    golden_size_bytes: int = 96 * 1024

    slot0: SlotImage | None = field(init=False)
    slot1: SlotImage | None = field(init=False, default=None)
    fsm_state: str = field(init=False, default="IDLE_LOCKED")
    boot_state: str = field(init=False, default="CONFIRMED")
    boot_count: int = field(init=False, default=1)
    last_swap_type: str = field(init=False, default="NONE")
    history: list[dict[str, Any]] = field(init=False, default_factory=list)

    def __post_init__(self) -> None:
        validate_candidate_image_size(
            self.golden_size_bytes,
            self.slot_size,
            sector_size=self.sector_size,
            trailer_reserve=self.trailer_reserve,
        )
        self.slot0 = SlotImage(
            version=self.golden_version,
            size_bytes=self.golden_size_bytes,
            protocol_ok=True,
            signed=True,
            image_ok=True,
            copy_done=True,
            swap_pending=False,
        )
        self._record_event("INITIAL_BOOT", watchdog_reset=False)

    @property
    def max_usable_image_bytes(self) -> int:
        return compute_swap_move_max_image_bytes(
            self.slot_size,
            sector_size=self.sector_size,
            trailer_reserve=self.trailer_reserve,
        )

    def set_fsm_state(self, new_state: str) -> None:
        if new_state not in VALID_FSM_STATES:
            raise ValueError(f"非法 FSM 状态: {new_state!r}")
        self.fsm_state = new_state

    def stage_ota_to_slot1(
        self,
        version: str,
        size_bytes: int,
        *,
        protocol_ok: bool = True,
        signed: bool = True,
        request_upgrade: bool = True,
    ) -> None:
        """向 `slot1` 写入候选固件并标记 `BOOT_UPGRADE_TEST` 待换槽标志。

        安全铁律前置条件：OTA 写 Flash 仅允许在 `IDLE_LOCKED` 或 `MAINTENANCE` 态触发，
        运动态 (`ACTIVE`)、故障态 (`SAFE_STOP`) 或未确认态 (`BOOT_PENDING`) 一律拒绝。
        """
        if self.fsm_state not in ALLOWED_OTA_FSM_STATES:
            raise PermissionError(
                f"安全铁律拦截：当前状态 {self.fsm_state} 禁止 OTA 写 Flash（仅允许 {sorted(ALLOWED_OTA_FSM_STATES)}）"
            )
        if not signed:
            raise ValueError("拒绝写入未签名镜像：MCUboot 强制验签")
        validate_candidate_image_size(
            size_bytes,
            self.slot_size,
            sector_size=self.sector_size,
            trailer_reserve=self.trailer_reserve,
        )
        self.slot1 = SlotImage(
            version=version,
            size_bytes=size_bytes,
            protocol_ok=protocol_ok,
            signed=True,
            image_ok=False,
            copy_done=False,
            swap_pending=request_upgrade,
        )
        self._record_event("OTA_STAGED_SLOT1", watchdog_reset=False)

    def reboot(self, *, watchdog_reset: bool = False) -> dict[str, Any]:
        """模拟芯片复位后 MCUboot 引导程序执行路径（正常启动 / swap-move 试跑 / 未确认回滚）。"""
        if self.slot0 is None:
            raise RuntimeError("致命异常：slot0 不存在镜像")

        self.boot_count += 1

        # 路径 1：上一轮试跑镜像仍处于 BOOT_PENDING 且 image_ok==0，MCUboot 强制反向 revert 回 Golden
        if self.boot_state == "BOOT_PENDING" and not self.slot0.image_ok:
            if self.slot1 is None:
                raise RuntimeError("回滚失败：slot1 中不存在可恢复的 Golden 备份镜像")
            reverted_golden = copy.deepcopy(self.slot1)
            failed_candidate = copy.deepcopy(self.slot0)
            reverted_golden.image_ok = True
            reverted_golden.copy_done = True
            reverted_golden.swap_pending = False
            failed_candidate.swap_pending = False

            self.slot0 = reverted_golden
            self.slot1 = failed_candidate
            self.boot_state = "REVERTED_TO_GOLDEN"
            self.fsm_state = "IDLE_LOCKED"
            self.last_swap_type = "REVERT"
            return self._record_event("BOOT_REVERT_TO_GOLDEN", watchdog_reset=watchdog_reset)

        # 路径 2：slot1 存在待测升级镜像，执行 swap-move 换入 slot0 进入 BOOT_PENDING 试跑
        if self.slot1 is not None and self.slot1.swap_pending:
            if not self.slot1.signed:
                raise ValueError("MCUboot 验签失败：slot1 镜像未签名")
            validate_candidate_image_size(
                self.slot1.size_bytes,
                self.slot_size,
                sector_size=self.sector_size,
                trailer_reserve=self.trailer_reserve,
            )
            old_golden = copy.deepcopy(self.slot0)
            candidate = copy.deepcopy(self.slot1)
            old_golden.swap_pending = False
            candidate.swap_pending = False
            candidate.copy_done = True
            candidate.image_ok = False  # 必须等应用完成自检 + A 核握手后调用 boot_write_img_confirmed()

            self.slot0 = candidate
            self.slot1 = old_golden
            self.boot_state = "BOOT_PENDING"
            self.fsm_state = "BOOT_PENDING"
            self.last_swap_type = "TEST"
            return self._record_event("BOOT_TEST_SWAP_MOVE", watchdog_reset=watchdog_reset)

        # 路径 3：slot0 已确认，常规启动
        self.boot_state = "CONFIRMED"
        self.fsm_state = "IDLE_LOCKED"
        self.last_swap_type = "NONE"
        return self._record_event("BOOT_NORMAL_CONFIRMED", watchdog_reset=watchdog_reset)

    def boot_write_img_confirmed(self, *, a_core_handshake_ok: bool = True) -> bool:
        """模拟 Zephyr `boot_write_img_confirmed()`：仅当通信协议握手正常才写入 `image_ok=1` 转正。"""
        if self.slot0 is None:
            raise RuntimeError("slot0 为空，无法确认镜像")
        if not a_core_handshake_ok or not self.slot0.protocol_ok:
            # 保持 image_ok=False 与 BOOT_PENDING，等待看门狗/超时复位自动回滚
            self._record_event("CONFIRM_DENIED_PROTOCOL_FAIL", watchdog_reset=False)
            return False

        self.slot0.image_ok = True
        self.boot_state = "CONFIRMED"
        if self.fsm_state == "BOOT_PENDING":
            self.fsm_state = "IDLE_LOCKED"
        self._record_event("IMAGE_CONFIRMED", watchdog_reset=False)
        return True

    def _record_event(self, event: str, *, watchdog_reset: bool) -> dict[str, Any]:
        snap = {
            "event": event,
            "boot_count": self.boot_count,
            "watchdog_reset": watchdog_reset,
            "boot_state": self.boot_state,
            "fsm_state": self.fsm_state,
            "last_swap_type": self.last_swap_type,
            "slot0_version": self.slot0.version if self.slot0 else None,
            "slot0_image_ok": self.slot0.image_ok if self.slot0 else None,
            "slot1_version": self.slot1.version if self.slot1 else None,
            "slot1_swap_pending": self.slot1.swap_pending if self.slot1 else None,
        }
        self.history.append(snap)
        return snap


def run_mcuboot_scenarios(board_overlay_path: Path | None = None) -> dict[str, Any]:
    """执行完整 MCUboot 分区核验 + 3 组核心状态机仿真场景并返回结构化报告。"""
    exp_dir = Path(__file__).resolve().parent
    static_report = verify_mcuboot_configs(exp_dir, board_overlay_path=board_overlay_path)
    slot_size = static_report["partition_verification"]["slot_size_bytes"]
    max_usable = static_report["partition_verification"]["swap_move_max_image_bytes"]

    # 场景 1：坏固件（协议失联/未确认）-> 看门狗复位自动回滚到 Golden
    sim_rollback = MCUbootDualSlotSimulator(slot_size=slot_size)
    sim_rollback.stage_ota_to_slot1("1.1.0-bad-proto", 180 * 1024, protocol_ok=False)
    boot1 = sim_rollback.reboot(watchdog_reset=False)
    confirmed = sim_rollback.boot_write_img_confirmed(a_core_handshake_ok=False)
    boot2 = sim_rollback.reboot(watchdog_reset=True)

    # 场景 2：好固件 -> 调用 boot_write_img_confirmed() 转正 -> 重启持久保留新版
    sim_confirm = MCUbootDualSlotSimulator(slot_size=slot_size)
    sim_confirm.stage_ota_to_slot1("1.2.0-good", max_usable, protocol_ok=True)
    c_boot1 = sim_confirm.reboot(watchdog_reset=False)
    c_confirmed = sim_confirm.boot_write_img_confirmed(a_core_handshake_ok=True)
    c_boot2 = sim_confirm.reboot(watchdog_reset=False)

    # 场景 3：ACTIVE 运动态拒绝 OTA 写 Flash
    sim_active_reject = MCUbootDualSlotSimulator(slot_size=slot_size)
    sim_active_reject.set_fsm_state("ACTIVE")
    active_rejected = False
    try:
        sim_active_reject.stage_ota_to_slot1("1.3.0-blocked", 120 * 1024)
    except PermissionError:
        active_rejected = True

    return {
        "static_verification": static_report,
        "rollback_scenario": {
            "boot1_state": boot1["boot_state"],
            "boot1_slot0": boot1["slot0_version"],
            "confirmed": confirmed,
            "boot2_state": boot2["boot_state"],
            "boot2_slot0": boot2["slot0_version"],
            "reverted_to_golden": (
                boot2["last_swap_type"] == "REVERT"
                and boot2["slot0_version"] == sim_rollback.golden_version
                and bool(boot2["slot0_image_ok"])
            ),
        },
        "confirm_scenario": {
            "boot1_state": c_boot1["boot_state"],
            "confirmed": c_confirmed,
            "boot2_state": c_boot2["boot_state"],
            "boot2_slot0": c_boot2["slot0_version"],
            "survived_reboot": (
                c_confirmed
                and c_boot2["last_swap_type"] == "NONE"
                and c_boot2["slot0_version"] == "1.2.0-good"
                and bool(c_boot2["slot0_image_ok"])
            ),
        },
        "active_ota_rejected": active_rejected,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="M1.2 STM32H723 MCUboot 分区门禁与双槽回滚校验器")
    parser.add_argument("--overlay", type=Path, default=None, help="待检查的板级设备树 overlay 路径")
    parser.add_argument("--verify-static", action="store_true", help="静态校验本目录 sysbuild/overlay/conf 与底板分区")
    parser.add_argument("--sim", action="store_true", help="运行 MCUboot 双槽回滚/确认/状态门禁完整场景")
    parser.add_argument("--json", action="store_true", help="以 JSON 格式输出结果")
    args = parser.parse_args(argv)

    try:
        if args.sim or not args.verify_static:
            payload = run_mcuboot_scenarios(board_overlay_path=args.overlay)
        else:
            payload = verify_mcuboot_configs(Path(__file__).resolve().parent, board_overlay_path=args.overlay)
        print(json.dumps(payload, indent=2, ensure_ascii=False))
        return 0
    except (ValueError, FileNotFoundError, PermissionError, RuntimeError) as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
