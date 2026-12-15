#!/usr/bin/env python3
"""M1.2 Cortex-M7 32B L1 D-Cache / MPU / DTCM 离线精确模拟器与静态配置门禁校验器。

纯 Python 3.12 标准库实现，用于：
  1. 在无硬件或烧录前精确复现 Cortex-M7 Write-Back D-Cache 四大物理行为：
     - Stale Read（陈旧缓存读）
     - Dirty Eviction（脏行逐出反踩 DMA 物理内存）
     - Unaligned Invalidate 误伤邻近变量（32B Cache Line 共享污染）
     - 32B 对齐软维护 / MPU Non-Cacheable / DTCM 零等待隔离效果与周期对比
  2. 静态校验 `experiments/m1_2_dcache_mpu/` 下 `prj.conf`、`overlay` 与 `.c` 实验源码完整性。
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

CACHE_LINE_BYTES = 32
AXI_SRAM_BASE = 0x24000000
AXI_SRAM_SIZE = 512 * 1024
NOCACHE_BASE = 0x24070000
NOCACHE_SIZE = 64 * 1024
DTCM_BASE = 0x20000000
DTCM_SIZE = 128 * 1024

VALID_MODES = ("all", "bug_repro", "sw_cache", "unaligned_neg", "mpu_nocache", "dtcm_itcm")


@dataclass
class CacheLine:
    valid: bool = False
    dirty: bool = False
    tag: int = 0
    last_used: int = 0
    data: bytearray = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        if self.data is None:
            self.data = bytearray(CACHE_LINE_BYTES)


class CortexM7CacheSimulator:
    """精确建模 32B Cache Line Write-Back + MPU Non-Cacheable + DTCM 总线拓扑。"""

    def __init__(self, cache_sets: int = 256, ways: int = 4) -> None:
        if cache_sets <= 0:
            raise ValueError(f"cache_sets 必须 > 0，收到 {cache_sets}")
        if ways <= 0:
            raise ValueError(f"ways 必须 > 0，收到 {ways}")
        if (cache_sets & (cache_sets - 1)) != 0:
            raise ValueError(f"cache_sets 必须为 2 的幂，收到 {cache_sets}")

        self.cache_sets = cache_sets
        self.ways = ways
        self.clock_tick = 0
        self.cpu_cycles = 0
        self.cache_hits = 0
        self.cache_misses = 0
        self.dirty_evictions = 0

        self.sets: list[list[CacheLine]] = [
            [CacheLine() for _ in range(ways)] for _ in range(cache_sets)
        ]
        self.axi_ram = bytearray(AXI_SRAM_SIZE)
        self.dtcm_ram = bytearray(DTCM_SIZE)

    def _region_of(self, addr: int, size: int = 4) -> str:
        if addr >= DTCM_BASE and addr + size <= DTCM_BASE + DTCM_SIZE:
            return "DTCM"
        if addr >= NOCACHE_BASE and addr + size <= NOCACHE_BASE + NOCACHE_SIZE:
            return "AXI_NOCACHE"
        if addr >= AXI_SRAM_BASE and addr + size <= AXI_SRAM_BASE + AXI_SRAM_SIZE:
            return "AXI_CACHED"
        raise ValueError(f"地址越界: 0x{addr:08x} (size={size})")

    def _ram_offset(self, addr: int) -> int:
        return addr - AXI_SRAM_BASE

    def _find_line(self, addr: int) -> tuple[int, int, int, CacheLine | None]:
        line_addr = addr & ~(CACHE_LINE_BYTES - 1)
        set_idx = (line_addr // CACHE_LINE_BYTES) % self.cache_sets
        tag = line_addr // (CACHE_LINE_BYTES * self.cache_sets)
        offset = addr - line_addr
        for line in self.sets[set_idx]:
            if line.valid and line.tag == tag:
                return line_addr, set_idx, offset, line
        return line_addr, set_idx, offset, None

    def _allocate_line(self, line_addr: int, set_idx: int) -> CacheLine:
        tag = line_addr // (CACHE_LINE_BYTES * self.cache_sets)
        way_list = self.sets[set_idx]
        victim = next((ln for ln in way_list if not ln.valid), None)
        if victim is None:
            # LRU 驱逐：若淘汰行是 Dirty，硬件必须把它刷回物理 AXI SRAM
            victim = min(way_list, key=lambda ln: ln.last_used)
            if victim.dirty:
                victim_line_addr = (victim.tag * self.cache_sets + set_idx) * CACHE_LINE_BYTES
                v_off = self._ram_offset(victim_line_addr)
                self.axi_ram[v_off : v_off + CACHE_LINE_BYTES] = victim.data
                self.dirty_evictions += 1
                self.cpu_cycles += 14

        ram_off = self._ram_offset(line_addr)
        victim.valid = True
        victim.dirty = False
        victim.tag = tag
        victim.data[:] = self.axi_ram[ram_off : ram_off + CACHE_LINE_BYTES]
        self.clock_tick += 1
        victim.last_used = self.clock_tick
        self.cpu_cycles += 14
        return victim

    def cpu_read_u32(self, addr: int) -> int:
        if addr % 4 != 0:
            raise ValueError(f"未对齐 32 位读: 0x{addr:08x}")
        region = self._region_of(addr, 4)
        if region == "DTCM":
            self.cpu_cycles += 1
            off = addr - DTCM_BASE
            return struct.unpack_from("<I", self.dtcm_ram, off)[0]
        if region == "AXI_NOCACHE":
            self.cpu_cycles += 18
            off = self._ram_offset(addr)
            return struct.unpack_from("<I", self.axi_ram, off)[0]

        line_addr, set_idx, offset, line = self._find_line(addr)
        if line is not None:
            self.cache_hits += 1
            self.clock_tick += 1
            line.last_used = self.clock_tick
            self.cpu_cycles += 1
        else:
            self.cache_misses += 1
            line = self._allocate_line(line_addr, set_idx)
        return struct.unpack_from("<I", line.data, offset)[0]

    def cpu_write_u32(self, addr: int, val: int) -> None:
        if addr % 4 != 0:
            raise ValueError(f"未对齐 32 位写: 0x{addr:08x}")
        val &= 0xFFFFFFFF
        region = self._region_of(addr, 4)
        if region == "DTCM":
            self.cpu_cycles += 1
            struct.pack_into("<I", self.dtcm_ram, addr - DTCM_BASE, val)
            return
        if region == "AXI_NOCACHE":
            self.cpu_cycles += 18
            struct.pack_into("<I", self.axi_ram, self._ram_offset(addr), val)
            return

        line_addr, set_idx, offset, line = self._find_line(addr)
        if line is not None:
            self.cache_hits += 1
            self.clock_tick += 1
            line.last_used = self.clock_tick
            self.cpu_cycles += 1
        else:
            self.cache_misses += 1
            line = self._allocate_line(line_addr, set_idx)
        struct.pack_into("<I", line.data, offset, val)
        line.dirty = True

    def dma_write_u32(self, addr: int, val: int) -> None:
        region = self._region_of(addr, 4)
        if region == "DTCM":
            raise PermissionError(f"硬件约束违反: 通用 DMA1/DMA2 无法直接访问 M7 DTCM (0x{addr:08x})")
        struct.pack_into("<I", self.axi_ram, self._ram_offset(addr), val & 0xFFFFFFFF)

    def dma_read_u32(self, addr: int) -> int:
        region = self._region_of(addr, 4)
        if region == "DTCM":
            raise PermissionError(f"硬件约束违反: 通用 DMA1/DMA2 无法直接访问 M7 DTCM (0x{addr:08x})")
        return struct.unpack_from("<I", self.axi_ram, self._ram_offset(addr))[0]

    def clean_range(self, addr: int, size: int) -> int:
        """等价 sys_cache_data_flush_range(): 把覆盖的 Dirty Cache Line 写回物理 RAM。"""
        if size <= 0:
            raise ValueError(f"clean_range size 必须 > 0，收到 {size}")
        start = addr & ~(CACHE_LINE_BYTES - 1)
        end = (addr + size + CACHE_LINE_BYTES - 1) & ~(CACHE_LINE_BYTES - 1)
        flushed = 0
        for line_addr in range(start, end, CACHE_LINE_BYTES):
            _, _, _, line = self._find_line(line_addr)
            if line is not None and line.valid and line.dirty:
                off = self._ram_offset(line_addr)
                self.axi_ram[off : off + CACHE_LINE_BYTES] = line.data
                line.dirty = False
                flushed += 1
            self.cpu_cycles += 8
        return flushed

    def invd_range(self, addr: int, size: int) -> int:
        """等价 sys_cache_data_invd_range(): 直接作废覆盖的整个 32B Cache Line（不写回 Dirty 数据）。"""
        if size <= 0:
            raise ValueError(f"invd_range size 必须 > 0，收到 {size}")
        start = addr & ~(CACHE_LINE_BYTES - 1)
        end = (addr + size + CACHE_LINE_BYTES - 1) & ~(CACHE_LINE_BYTES - 1)
        invalidated = 0
        for line_addr in range(start, end, CACHE_LINE_BYTES):
            _, _, _, line = self._find_line(line_addr)
            if line is not None and line.valid:
                line.valid = False
                line.dirty = False
                invalidated += 1
            self.cpu_cycles += 8
        return invalidated


def run_simulation(mode: str, cache_sets: int = 256, ways: int = 4) -> dict[str, Any]:
    if mode not in VALID_MODES:
        raise ValueError(f"无效模式 {mode!r}，必须为 {VALID_MODES} 之一")

    results: dict[str, Any] = {}

    if mode in ("all", "bug_repro"):
        sim = CortexM7CacheSimulator(cache_sets=cache_sets, ways=ways)
        buf = AXI_SRAM_BASE + 0x1000
        # 1) Stale Read 复现
        sim.cpu_write_u32(buf, 0xAAAAAAAA)
        sim.clean_range(buf, 32)
        _ = sim.cpu_read_u32(buf)  # 读入 L1 D-Cache
        sim.dma_write_u32(buf, 0xBBBBBBBB)  # DMA 绕过 Cache 写物理 RAM
        stale_val = sim.cpu_read_u32(buf)  # 未 invd 直接读，命中陈旧 Cache

        # 2) Dirty Eviction 复现：CPU 写同 Line +4 使整行变 Dirty；DMA 写 +8；满行冲突驱逐反踩 +8
        sim.cpu_write_u32(buf + 4, 0x55555555)
        sim.dma_write_u32(buf + 8, 0xCCCCCCCC)
        stride = cache_sets * CACHE_LINE_BYTES
        for w in range(1, ways + 2):
            sim.cpu_write_u32(buf + w * stride, w)
        sim.invd_range(buf, 32)
        after_evict = sim.cpu_read_u32(buf + 8)

        results["bug_repro"] = {
            "stale_read_observed": f"0x{stale_val:08x}",
            "stale_read_reproduced": stale_val == 0xAAAAAAAA,
            "dma_expected_word": "0xcccccccc",
            "after_dirty_eviction": f"0x{after_evict:08x}",
            "dirty_eviction_reproduced": after_evict != 0xCCCCCCCC,
            "dirty_evictions_count": sim.dirty_evictions,
        }

    if mode in ("all", "sw_cache"):
        sim = CortexM7CacheSimulator(cache_sets=cache_sets, ways=ways)
        tx_buf = AXI_SRAM_BASE + 0x2000
        rx_buf = AXI_SRAM_BASE + 0x2040
        cyc0 = sim.cpu_cycles
        sim.cpu_write_u32(tx_buf, 0x11223344)
        sim.clean_range(tx_buf, 32)
        dma_seen_tx = sim.dma_read_u32(tx_buf)

        sim.dma_write_u32(rx_buf, 0x778899AA)
        sim.invd_range(rx_buf, 32)
        cpu_seen_rx = sim.cpu_read_u32(rx_buf)
        results["sw_cache"] = {
            "dma_read_tx": f"0x{dma_seen_tx:08x}",
            "cpu_read_rx": f"0x{cpu_seen_rx:08x}",
            "data_errors": int(dma_seen_tx != 0x11223344 or cpu_seen_rx != 0x778899AA),
            "cycles": sim.cpu_cycles - cyc0,
            "passed": dma_seen_tx == 0x11223344 and cpu_seen_rx == 0x778899AA,
        }

    if mode in ("all", "unaligned_neg"):
        sim = CortexM7CacheSimulator(cache_sets=cache_sets, ways=ways)
        base = AXI_SRAM_BASE + 0x3000  # 32B 行内前 16B 为 DMA 缓冲，+16B 为邻近控制标志
        neighbor_addr = base + 16
        sim.cpu_write_u32(neighbor_addr, 0xCAFEBABE)
        sim.clean_range(base, 32)

        # CPU 更新邻近标志（Dirty 停留在 Cache），DMA 更新前 16B，随后对未对齐 16B 调 invd_range
        sim.cpu_write_u32(neighbor_addr, 0x12345678)
        sim.dma_write_u32(base, 0xDDDDDDDD)
        sim.invd_range(base, 16)
        neighbor_after = sim.cpu_read_u32(neighbor_addr)
        results["unaligned_neg"] = {
            "neighbor_expected": "0x12345678",
            "neighbor_after_unaligned_invd": f"0x{neighbor_after:08x}",
            "neighbor_corrupted": neighbor_after == 0xCAFEBABE,
        }

    if mode in ("all", "mpu_nocache"):
        sim = CortexM7CacheSimulator(cache_sets=cache_sets, ways=ways)
        nc_buf = NOCACHE_BASE + 0x100
        sim.dma_write_u32(nc_buf, 0xDEADBEEF)
        cyc0 = sim.cpu_cycles
        vals = [sim.cpu_read_u32(nc_buf + i * 4) for i in range(16)]
        results["mpu_nocache"] = {
            "cpu_read_word0": f"0x{vals[0]:08x}",
            "data_errors": int(vals[0] != 0xDEADBEEF),
            "16word_read_cycles": sim.cpu_cycles - cyc0,
            "cache_misses": sim.cache_misses,
            "mpu_regions_consumed": 1,
            "passed": vals[0] == 0xDEADBEEF and sim.cache_misses == 0,
        }

    if mode in ("all", "dtcm_itcm"):
        sim = CortexM7CacheSimulator(cache_sets=cache_sets, ways=ways)
        dtcm_state = DTCM_BASE + 0x100
        per_step_cycles: list[int] = []
        for step in range(100):
            c0 = sim.cpu_cycles
            prev = sim.cpu_read_u32(dtcm_state)
            sim.cpu_write_u32(dtcm_state, (prev + 1 + step) & 0xFFFFFFFF)
            per_step_cycles.append(sim.cpu_cycles - c0)

        dma_blocked = False
        try:
            sim.dma_write_u32(dtcm_state, 0xBAD00000)
        except PermissionError:
            dma_blocked = True

        results["dtcm_itcm"] = {
            "steps": len(per_step_cycles),
            "min_cycles": min(per_step_cycles),
            "max_cycles": max(per_step_cycles),
            "jitter_cycles": max(per_step_cycles) - min(per_step_cycles),
            "dtcm_dma_blocked": dma_blocked,
            "passed": (max(per_step_cycles) - min(per_step_cycles) == 0) and dma_blocked,
        }

    return results


def verify_experiment_files(exp_dir: Path) -> dict[str, Any]:
    """静态校验 M1.2 隔离实验目录内的 prj.conf / overlay / C 源码关键门禁。"""
    prj_conf = exp_dir / "prj.conf"
    overlay = exp_dir / "boards" / "nucleo_h723zg.overlay"
    c_main = exp_dir / "src" / "exp_dcache_dma_main.c"
    cmake = exp_dir / "CMakeLists.txt"

    for req in (cmake, prj_conf, overlay, c_main):
        if not req.is_file():
            raise FileNotFoundError(f"缺少实验必需文件: {req}")

    conf_text = prj_conf.read_text(encoding="utf-8")
    required_kconfigs = (
        "CONFIG_DCACHE=y",
        "CONFIG_MPU=y",
        "CONFIG_NOCACHE_MEMORY=y",
        "CONFIG_HW_STACK_PROTECTION=y",
        "CONFIG_LOG=y",
        "CONFIG_CACHE_MANAGEMENT=y",
    )
    missing_kconfig = [k for k in required_kconfigs if k not in conf_text]
    if missing_kconfig:
        raise ValueError(f"{prj_conf} 缺少必需 Kconfig: {missing_kconfig}")

    ovl_text = overlay.read_text(encoding="utf-8")
    if "/delete-node/ partitions;" not in ovl_text:
        raise ValueError(f"{overlay} 缺少 '/delete-node/ partitions;' 防残余分区冲突声明")
    if "ATTR_MPU_RAM_NOCACHE" not in ovl_text:
        raise ValueError(f"{overlay} 缺少 ATTR_MPU_RAM_NOCACHE MPU 无缓存区域配置")

    c_text = c_main.read_text(encoding="utf-8")
    required_c_tokens = (
        "EXP_MODE_BUG_REPRO",
        "EXP_MODE_SW_CACHE_MAINT",
        "EXP_MODE_MPU_NOCACHE",
        "EXP_MODE_DTCM_ITCM",
        "__aligned(CACHE_LINE_BYTES)",
        "sys_cache_data_flush_range",
        "sys_cache_data_invd_range",
        "__nocache",
        "M7_DWT_CYCCNT",
        "STM32H7_MDMA_CH0_BASE",
        "evict_scratch[16384]",
    )
    missing_c = [tok for tok in required_c_tokens if tok not in c_text]
    if missing_c:
        raise ValueError(f"{c_main} 缺少必需实验符号/API: {missing_c}")

    return {
        "static_gate": "PASS",
        "checked_files": [str(p.relative_to(exp_dir)) for p in (cmake, prj_conf, overlay, c_main)],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="M1.2 Cortex-M7 D-Cache/MPU 离线模拟器与静态门禁")
    parser.add_argument("--mode", default="all", choices=VALID_MODES, help="仿真验证模式")
    parser.add_argument("--cache-sets", type=int, default=256, help="L1 D-Cache 组数（2 的幂，>0；STM32H723 默认 256）")
    parser.add_argument("--ways", type=int, default=4, help="L1 D-Cache 路数（>0）")
    parser.add_argument("--verify-static", action="store_true", help="同步静态校验本实验目录配置文件")
    parser.add_argument("--json", action="store_true", help="输出结构化 JSON 报告")
    args = parser.parse_args(argv)

    try:
        sim_report = run_simulation(args.mode, cache_sets=args.cache_sets, ways=args.ways)
        payload: dict[str, Any] = {
            "simulator": "Cortex-M7 L1 D-Cache (32B line, Write-Back)",
            "cache_sets": args.cache_sets,
            "ways": args.ways,
            "simulation": sim_report,
        }
        if args.verify_static:
            payload["static_verification"] = verify_experiment_files(Path(__file__).resolve().parent)

        if args.json:
            print(json.dumps(payload, indent=2, ensure_ascii=False))
        else:
            print(json.dumps(payload, indent=2, ensure_ascii=False))
        return 0
    except (ValueError, FileNotFoundError, PermissionError) as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
