"""M1.2 STM32H723 MCUboot 双区签名与防变砖自动回滚实验包。

本包严格与冻结的 `firmware-zephyr/` 目录解耦，通过 `--sysbuild` 与外部
`EXTRA_DTC_OVERLAY_FILE` / `EXTRA_CONF_FILE` 叠加层启用双槽安全升级验证，
并提供纯 Python 3.12 标准库实现的分区静态门禁与 `swap-move` 状态机校验器。
"""

from .mcuboot_rollback_verifier import (
    ALLOWED_OTA_FSM_STATES,
    DEFAULT_TRAILER_RESERVE_BYTES,
    STM32H7_FLASH_SIZE_BYTES,
    STM32H7_SECTOR_BYTES,
    FlashPartition,
    MCUbootDualSlotSimulator,
    SlotImage,
    compute_swap_move_max_image_bytes,
    parse_flash0_partitions,
    run_mcuboot_scenarios,
    validate_candidate_image_size,
    verify_flash_partitions,
    verify_mcuboot_configs,
)

__all__ = [
    "ALLOWED_OTA_FSM_STATES",
    "DEFAULT_TRAILER_RESERVE_BYTES",
    "STM32H7_FLASH_SIZE_BYTES",
    "STM32H7_SECTOR_BYTES",
    "FlashPartition",
    "MCUbootDualSlotSimulator",
    "SlotImage",
    "compute_swap_move_max_image_bytes",
    "parse_flash0_partitions",
    "run_mcuboot_scenarios",
    "validate_candidate_image_size",
    "verify_flash_partitions",
    "verify_mcuboot_configs",
]
