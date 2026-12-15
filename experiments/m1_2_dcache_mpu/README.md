# M1.2 STM32H723 `D-Cache / DMA / MPU / TCM` 对照实验包

> **隔离边界**：本实验工程完全独立于 `firmware-zephyr/` 主固件目录，单板裸跑直接链接到 `0x08000000`（`boards/nucleo_h723zg.overlay` 已使用 `/delete-node/ partitions;` 清除残余 Flash 分区），不干扰 P0/P1 CAN-FD 生产固件。

---

## 一、实验目的与 4 组对照模式

在 Cortex-M7 (`STM32H723 @ 550MHz`) 开启 32B 行宽 Write-Back L1 D-Cache (`CONFIG_DCACHE=y`) 后，围绕 **AXI SRAM (`0x24000000`) DMA 共享一致性** 与 **100Hz 控制环确定性**，同台对比 4 种工程方案及 1 个负面反例：

1. **Mode 0 (`BUG_REPRO`)**：复现 **Stale Read**（DMA 绕过 Cache 更新 RAM 后 CPU 仍读到旧 Cache 行）与 **Dirty Eviction**（CPU 修改同 32B 行后未 Clean，Cache 满行驱逐反踩刚收到的 DMA 数据）。
2. **Mode 1 (`SW_CACHE_MAINT` + 负面演示)**：`__aligned(32)` + `sys_cache_data_flush_range()`（TX 前）/`sys_cache_data_invd_range()`（RX 后）修复一致性；同步演示**未 32B 对齐直接调 Invalidate 时误伤同一 Cache Line 邻近变量**的经典 Bug。
3. **Mode 2 (`MPU_NOCACHE`)**：通过设备树 `ATTR_MPU_RAM_NOCACHE` 在 AXI SRAM 末端 (`0x24070000`, 64KB) 划出无缓存区，用 `__nocache` 变量天然免疫 DMA 不一致，实测 CPU 读访存周期代价。
4. **Mode 3 (`DTCM_ITCM`)**：将 100Hz 控制热路径置于 `ITCM / DTCM`（零等待周期且不走 D-Cache），结合 `DWT->CYCCNT`（`1.818 ns/cycle`）与 `led0` GPIO 翻转实测 100Hz 周期抖动。

---

## 二、离线仿真验证与上板编译步骤

### 1. 离线 32B Cache Line 精确仿真与静态门禁（无需开发板）

```bash
python -B experiments/m1_2_dcache_mpu/dcache_sim_verifier.py --mode all --verify-static --json
```

### 2. `NUCLEO-H723ZG` 实板编译、烧录与接线观察

- **硬件连接**：
  1. 仅插 `STLINK V3` Micro-USB 到 PC（识别虚拟串口 `COM3 @ 115200 8N1` 与 `NOD_H723ZG` 盘）；
  2. 逻辑分析仪 `CH0` 夹板载 `PB0`（`led0`），用于抓取 Mode 3 的 `100Hz` GPIO 翻转周期抖动。
- **编译与烧录**：

```bash
# 独立单板编译（不挂 --sysbuild MCUboot，直接链接到 0x08000000）
west build -b nucleo_h723zg experiments/m1_2_dcache_mpu -p
west flash
```

---

## 三、实测记录表（真机数据严禁预填）

| 对照模式 | 预期现象 / 离线仿真基线 | `DWT->CYCCNT` 实测周期 `[待实测填入]` | 数据错误 / 误伤次数 `[待实测填入]` | `100Hz` GPIO 最大抖动 `[待实测填入]` |
| :--- | :--- | :---: | :---: | :---: |
| **Mode 0 (`BUG_REPRO`)** | 复现 `stale_read=0xaaaaaaaa` 与 Dirty 逐出覆盖 | `[ ]` cycles | Stale:`[ ]` / Evict:`[ ]` | N/A |
| **Mode 1 (`SW_CACHE_MAINT`)** | 32B 对齐零错误；未对齐段误伤邻近变量回退 `0xcafebabe` | `[ ]` cycles (flush+invd) | 对齐:`[ ]` / 未对齐:`[ ]` | N/A |
| **Mode 2 (`MPU_NOCACHE`)** | 0 维护开销且 0 错误；16-word CPU 读显著慢于 D-Cache 命中 | `[ ]` cycles (16-word) | `[ ]` | N/A |
| **Mode 3 (`DTCM_ITCM`)** | 零等待确定性执行、消除 Cache Miss 尾延迟 | min/avg/max=`[ / / ]` | 0（不接通用 DMA） | `[ ]` μs |

---

## 四、Design Trade-offs（设计权衡）

1. **方案 1（32B 对齐软维护）vs 方案 2（MPU `ATTR_MPU_RAM_NOCACHE`）vs 全系统关 D-Cache**：
   - **备选方案**：直接 `CONFIG_DCACHE=n` 一刀切关闭 L1 D-Cache，或全部 DMA 缓冲区都划进 `MPU_NOCACHE`。
   - **为何当前组合选型（热路径 `DTCM/ITCM` + 小环 `MPU_NOCACHE` + 大缓冲 `__aligned(32)` 软维护）**：
     - 全关 D-Cache 会让 Flash/AXI SRAM 上代码与传感器滤波吞吐暴跌；
     - Cortex-M7 硬件 MPU 总共仅 **16 个 Region**，零碎小变量各占 1 个 Region 会迅速耗尽表项（且非缓存区高频 CPU 轮询比 D-Cache 命中慢 10x+）。
   - **付出代价**：工程师必须严格守住 32B Cache Line 对齐纪律（否则 `Invalidate` 误伤同 Line 变量），且 `DTCM/ITCM` 与 `AXI SRAM` 之间必须明确区分“CPU 私有控制态 vs 外设 DMA 可见态”。
   - **推翻条件**：若后续控制固件规模极小且完全不含高频矩阵/图像预处理，可评估仅保留 `ITCM/DTCM` + `MPU_NOCACHE` 彻底免除软件 Cache 维护心智负担；若需跑 100KB+ 高频大块 DMA（如 SPI 雷达点云），则必须切回 `__aligned(32)` + `sys_cache_data_invd_range` 保留 CPU Cache 读带宽。
