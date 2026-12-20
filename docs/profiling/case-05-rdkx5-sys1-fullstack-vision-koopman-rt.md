# 真机排障与 Profiling 案例 #5：RDK X5 System 1 全栈同框实测（双 BPU 视觉 + `MPPI/ZCBF` + `Koopman-MPC` + `C++20 RT` + `5Mbps CAN-FD`）

> **归属里程碑**：`P2.2 → P3` 全栈基线实证（见 [docs/profiling/case-04-rdkx5-python-vs-cpp20-rtc-bench.md](case-04-rdkx5-python-vs-cpp20-rtc-bench.md)）  
> **实测日期**：2026-12-20  
> **原始日志**：[2026-12-20-rdkx5-sys1-fullstack-live.txt](file:///d:/Projects/omni-edge-infra/experiments/m2_cpp_bench/logs/2026-12-20-rdkx5-sys1-fullstack-live.txt)  
> **复现脚本**：[run_rdkx5_sys1_fullstack_bench.sh](file:///d:/Projects/omni-edge-infra/experiments/m2_cpp_bench/run_rdkx5_sys1_fullstack_bench.sh)  
> **一句话结论**：在 **GS130W 双目 + `DStereoV2.4_int8` + 硬件 JPU 零拷贝 + `YOLOv12n` (`bpu0=61%~68%`, `48.1°C`) + `:8091 MPPI/ZCBF` (`10Hz`) + `Recursive Koopman-MPC` + 物理 `5Mbps CAN-FD`** 全栈同框运行时，**`Core 6 SCHED_FIFO 70 + mlockall` 上的 `C++20 RT-Gateway` 仍稳稳跑出 `500Hz` `compute p99=13.29 μs`、`jitter max=88.87 μs`、`hot_minor=0` 与 `can0` `1000/1000` 零错误零丢发**；同时暴露了真实 DDR/BPU 带宽干扰使 `C++ compute p99` 抬升 **`2.0×`**，以及纯 Python `Koopman-MPC` 在 Cortex-A55 上单步 **`10.4 ms`**（恰好顶到 `100Hz` 天花板）。

---

## 一、System 1 全栈各层“能跑得多快”总表（RDK X5 实测）

| 层级 | 模块（语言 / 硬件） | 实测频率 / 延迟 | 理论可达上限（当前实现） | 算力/资源开销 | 结论 |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **L1 立体视觉** | `DStereoV2.4_int8` + 硬件 JPU（`BPU`） | **`9.82 Hz`** (`428` 帧 / `43.6s`) | `~21.9 Hz`（见 `战例 #17`） | `valid_pixel_ratio=99.63%` | 主动锁 `10 fps` 留散热与 BPU 余量 |
| **L1 语义检测** | `YOLOv12n` 共享内存（`BPU`） | **`9.33 Hz`** (`407` 帧 / `43.6s`), `preprocess=3ms, infer=22ms` | `~40 Hz`（单模型裸算力） | 与双目合计 **`bpu0=61%~68%`** | 仍余 **`32%~39%`** BPU 裕度 |
| **L2 连续大脑** | `:8091 MPPI (K=32,H=10) + 2D ZCBF`（Python 3.10） | **`10.0 Hz`** (`solve_ms=33.51~40.26 ms`) | **`~25~30 Hz`**（单核纯 Python） | `1` 个 A55 核约 `34%~40%` | 稳跑 `10Hz`；上 `50~100Hz` 须迁 C++ |
| **L2 柔体自适应** | `Recursive Koopman-MPC + UKF`（Python 3.10, `Core 2-5`） | `p50=10.05 ms / p99=10.407 ms` | **`~96 Hz`**（A55 纯 Python） | 对比 Windows x86 慢 **`9.6×`** | 稳跑 `10~50Hz`；**顶到 `100Hz` 门限** |
| **L2 对照基准** | `Analytic PCC` / `Local Broyden`（Python 3.10） | `0.041 ms` / `0.740 ms` (`p99`) | `>1000 Hz` | 误差差于 Koopman | 仅作消融基线 |
| **L3 实时网关** | **`C++20 RT-Gateway + RTC`**（`Core 6, FIFO 70, mlock`） | **`500Hz`**: `compute p99=13.29 μs`, `jitter max=88.87 μs` | **`>10 kHz`**（纯计算维度） | **`hot_minor=0`**, `mem=4.9 MB` | **仅占 `500Hz` 周期的 `0.66%`** |
| **L3 物理总线** | **`1M / 5Mbps CAN-FD`**（`can0 ↔ STM32H723`） | **`100Hz` `tx_ok=1000/1000`**, `compute p99=87.29 μs` | 可扩展至 `500Hz~1kHz` | `ERROR-ACTIVE (tx 0 rx 0)` | 全程 **`0` 错误 `0` 新增丢包** |

- **整机内存与温控峰值**：基线 `1417 MB / 37.3°C` → 双 BPU + JPU + `:8091` + `Koopman` + `C++20` + `can0` 全开峰值 **`1688 / 7080 MB`、`48.1°C`（仅温升 `10.8°C`）**；脚本退出后精准回收至 **`bpu0=0%`、`44.1°C`、`1423 MB`**。

---

## 二、真机 DDR / BPU 带宽争抢量化对照（`case-04` 无视觉 vs `case-05` 双 BPU 实载）

| 指标（`Core 6, SCHED_FIFO 70, mlockall`） | `case-04` 无视觉 + `4 核 stress-ng` | `case-05` **真实双 BPU + JPU + `:8091`** | 变化量 |
| :--- | :---: | :---: | :---: |
| `500Hz` Loopback `compute_us p50 / p99 / max` | `3.54 / 6.62 / 12.12 μs` | **`3.92 / 13.29 / 26.08 μs`** | `p99` **`+2.0×`**（受真实 DDR/DMA 争抢） |
| `500Hz` Loopback `tick_jitter_us p99 / max` | `21.22 / 74.46 μs` | **`47.66 / 88.87 μs`** | `max` **`+14.4 μs`**（仍仅占周期 `4.4%`） |
| `100Hz can0` `compute_us p50 / p99 / max` | `23.21 / 94.38 / 98.00 μs` | **`54.50 / 87.29 / 190.29 μs`** | `max` **`+1.94×`**（仍仅占周期 `1.9%`） |
| `100Hz can0` `tick_jitter_us p99 / max` | `76.48 / 81.43 μs` | **`54.32 / 64.04 μs`** | 稳在 `< 65 μs` |
| `hot_minor / hot_major` | `0 / 0` | **`0 / 0`** | 零缺页保持 |
| `can0` 状态 / `TX` / 新增 `RX dropped` | `ERROR-WARNING → tx 0 rx 0` / `1000` / — | **`ERROR-ACTIVE (tx 0 rx 0)` / `1000` / `0`** | 全程稳态零报错 |

> **关键发现**：这就是 `case-04` 第六节强调的**「理论算不出、必须真机测」**——模拟 `stress-ng` 无法完全复刻 `BPU + JPU + ISP` 对共享 DDR 总线的真实 DMA 突发带宽争抢；在真实双 BPU 并发下，`C++20` 热路径 `p99` 和 `max` 精确翻倍（`6.62 → 13.29 μs`、`98.00 → 190.29 μs`），所幸绝对值依然极小、距超时还有 `100×` 以上安全裕度。

---

## 三、`Recursive Koopman-MPC` 精度与 A55 性能定性（套用 `Amdahl` 决策）

- **控制精度完全跨平台复现**（与 Windows x86 逐位一致）：
  - `Analytic PCC`: overall `31.98 mm` | nominal `24.97 mm` | post-payload `35.91 mm` | occlusion `27.32 mm`
  - `Local 3×3 Broyden`: overall `43.55 mm` | nominal `29.93 mm` | post-payload `50.64 mm` | occlusion `28.85 mm`
  - **`Recursive Koopman-MPC`**: overall **`18.89 mm`** | nominal **`9.57 mm`** | post-payload **`23.10 mm`** | occlusion **`18.66 mm`**（`contact=9/0/tendon 1`, `world_model_precheck`: `OK` / `TENDON_PULL_LIMIT`）
- **A55 下沉 C++20 的定量判断**：
  - 当前 `Recursive Koopman-MPC` 是纯 Python 标准库手写矩阵（Gram/Cross + Gauss-Jordan 求解），在 A55 上耗时 **`10.41 ms`**（x86 上 `1.37 ms`），**属于典型纯解释器计算热点**；
  - 按 `case-04` 三层性能税速算，一旦下沉到 `C++20` 静态定长矩阵（零堆分配），理论上可压降 **`50×~150×`**（预计 **`0.08 ~ 0.25 ms`**），可直接塞进 `500Hz` 甚至 `1kHz` 内环；
  - **但现在不必急着重写**：触手舵机闭环目标仅 `10~50Hz`（周期 `20~100 ms`），纯 Python 已经够跑；**触发重写红线** = 当 P3 真机要求 `Koopman-MPC ≥ 100Hz` 或 `MPPI ≥ 30Hz` 时，再按同一契约下沉为 C++20 静态矩阵核。

---

## 四、架构 Trade-off 与已知边界

| 备选策略 | 优点 | 代价 | 推翻条件 |
| :--- | :--- | :--- | :--- |
| **保持双目+YOLO 锁 `10 fps` + Python `MPPI/Koopman` + C++20 `RT-Gateway`**（当前） | `bpu0` 留 35% 余量、`48°C` 无需风扇狂转、快速迭代算法 | `MPPI` 限 `~25Hz`、`Koopman` 限 `~96Hz` | 真机要求高频力位混合内环（`≥100Hz`）或新增第 3 个重视觉模型 |
| **立刻把 `MPPI + Koopman-MPC` 全改 C++20** | 单拍压至 `< 1 ms`，轻松上 `200~500Hz` | 过早优化：触手物理件尚未到货，模型结构与正则权重还要大改 | 物理样机标定收敛、算法稳定后再下沉 |
| **上 `DOSOD` 开放词汇替换 `YOLOv12n`** | 支持任意文本检测目标 | `战例 #22` 已实测会吃满 `bpu0=100%`、挤压延迟余量 | 仅当外挂额外算力或走云端 VLM/ER 异步标注时考虑 |

**本轮客观边界备注**：
- `Stage 1` 初期 `ros2 topic hz` 探针打印为空（`WARNING: topic ... does not appear to be published yet`），原因在于 ROS 2 DDS 发现延迟与 `RTPS_TRANSPORT_SHM` 并发；实际 `:8091` 连续大脑端到端实收了 **`428` 帧深度与 `407` 帧 YOLO**（`plan_hz=10.0 Hz`），故以 `:8091` 实收计数为准。
- `YOLO_PERF_SAMPLE` 中 `recvedimg` 的 `time_ms_duration` 为负值是官方 `dnn_node_example` 把传感器单调时钟（`2203s`）和墙钟（`1797773816s`）相减的固有显示 bug，真实推理耗时以 **`preprocess=3.0 ms + infer=22.0 ms`** 为准。
- `STM32` 仍跑 `v0.1.0` 固件，`can0` 复验了 `1000/1000` 物理层 `5Mbps` ACK 零丢发；完整 `0x111 ↔ 0x211` 闭环 RTT 留待 P3 升级 M 核固件后补测。
