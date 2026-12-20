# 真机排障与 Profiling 案例 #4：RDK X5 (`aarch64`) `Python 3.10` vs `C++20` 热路径、零缺页与 `5Mbps CAN-FD` 实证

> **归属里程碑**：`P2.2`（`RFC-003` C++ 热路径迁移实证，见 [docs/roadmap.md](../roadmap.md) 与 [real-hardware-war-stories-and-pitfalls.md](../career/real-hardware-war-stories-and-pitfalls.md)）  
> **实测日期**：2026-12-20  
> **原始日志**：[2026-12-20-rdkx5-py-vs-cpp20-live.txt](file:///d:/Projects/omni-edge-infra/experiments/m2_cpp_bench/logs/2026-12-20-rdkx5-py-vs-cpp20-live.txt)  
> **复现脚本**：[run_rdkx5_p2_2_bench.sh](file:///d:/Projects/omni-edge-infra/experiments/m2_cpp_bench/run_rdkx5_p2_2_bench.sh) / [bench_py_vs_cpp.py](file:///d:/Projects/omni-edge-infra/harness/bench_py_vs_cpp.py) / [rt_gateway_bench.cpp](file:///d:/Projects/omni-edge-infra/edge-ros2/cpp_gateway/src/rt_gateway_bench.cpp)  
> **一句话结论**：在 8 核 Cortex-A55 (`Linux 6.1.83 SMP PREEMPT`) 4 核 `stress-ng` 压测 + `Core 6 SCHED_FIFO 70` 下，`500Hz`（周期 `2000 μs`）控制热路径 **`C++20`（`mlockall`）比 `Python 3.10` 算力延迟压降 `167.4×`（`p99: 1108.46 μs → 6.62 μs`）、`tick_jitter p99` 压降 `3.56×`（`75.48 → 21.22 μs`）、热循环缺页归零（`223 → 0`）**；但一旦脱离 `SCHED_FIFO + cpuset + mlockall` 同核混跑 CFS，哪怕 `C++20` 也会出现 **`7.56 ms`** 尾延迟尖峰。

---

## 一、真机硬件、工具链与变量控制

| 维度 | 实测基线 | 工程说明 |
| :--- | :--- | :--- |
| **硬件平台** | D-Robotics RDK X5 (8GB)，8× ARM Cortex-A55 (`300~1500 MHz`) | `STM32H723` (`STLINK-V3`, `can0` 物理直连) |
| **内核与调度** | `Linux 6.1.83 #1 SMP PREEMPT aarch64` (`sched_rt_runtime_us=950000`) | 厂商 BSP 无 `PREEMPT_RT` |
| **调频策略** | `scaling_governor = schedutil` | 空载时 CPU 在 `600~1200 MHz` 跳变；`stress-ng` 下拉满至 `1500 MHz` |
| **编译器 / 运行时** | `g++ 11.2.0 (-O2 -std=c++20 -Wall -Wextra -Werror)` / `Python 3.10.12` | 同一份 `protocol.json v0.2.0` (`CmdActuatorVec` 48B) 与等价 `RTC` 逻辑 |
| **跨语言线缆一致性** | `PY_HEX == CPP repacked_hex` (`WIRE_PARITY_PASS`) | `4d0040e20100030204020300b00408076009540b...0900c683` |
| **定时器与锁页** | C++20：`clock_nanosleep(TIMER_ABSTIME)` + `SCHED_FIFO 70` + `mlockall`；Python：`time.sleep()` + `chrt -f 70`（标准库无 `mlockall` 绑定） | 故意保留真实生态差异，如实评估工程成本 |
| **温度变化** | 基线 `DDR 36.9 / BPU 35.9 / CPU 36.0°C` → 压测后 `42.0 / 41.2 / 41.2°C` | 全程 `bpu0 ratio = 0%`，无热降频 |

---

## 二、核心对照实测数据（Loopback 热路径）

### 1. 纯计算延迟 `compute_us` 与缺页/内存对比

| 分组 | 运行时 & 调度 | `N` / 频率 | `p50` (μs) | `p95` (μs) | `p99` (μs) | `max` (μs) | 占周期比 (`p99`) | `hot_minor` | `max_rss` (KB) | `gc` |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **G1 空载 RT** | Python 3.10 (`Core 6, FIFO 70`) | `2000 @ 100Hz` | `863.25` | `2660.34` | `4274.63` | `4582.71` | `42.7%` | `38` | `14932` | `0` |
| **G1 空载 RT** | **C++20** (`Core 6, FIFO 70, mlock`) | `2000 @ 100Hz` | **`15.17`** | **`17.04`** | **`18.58`** | **`22.58`** | **`0.19%`** | **`0`** | **`4848`** | — |
| **G2 加压 RT** | Python 3.10 (`Core 6, FIFO 70`, 4 核加压) | `10000 @ 500Hz` | `980.46` | `1066.25` | `1108.46` | `1557.92` | **`55.4%`** | `223` | `15472` | `0` |
| **G2 加压 RT** | **C++20** (`Core 6, FIFO 70, mlock`, 4 核加压) | `10000 @ 500Hz` | **`3.54`** | **`5.00`** | **`6.62`** | **`12.12`** | **`0.33%`** | **`0`** | **`4988`** | — |
| **G3 同核 CFS** | Python 3.10 (`Core 2-5`, 与 `stress-ng` 混跑) | `5000 @ 500Hz` | `871.79` | `945.54` | `1031.63` | `21170.27` | `51.6%` | `120` | `15316` | `0` |
| **G3 同核 CFS** | C++20 (`Core 2-5`, 与 `stress-ng` 混跑) | `5000 @ 500Hz` | `4.42` | `6.54` | `7.83` | `124.38` | `0.39%` | `20` | `1648` | — |

- **提速倍数（`Python / C++20`）**：
  - `G1 (100Hz 空载 RT)`：`p50` 快 **`56.9×`**，`p99` 快 **`230.1×`**，`max` 快 **`203.0×`**。
  - `G2 (500Hz 加压 RT)`：`p50` 快 **`277.0×`**，`p99` 快 **`167.4×`**，`max` 快 **`128.5×`**。
- **反直觉实测洞察（为何 G2 比 G1 更快？）**：空载下 `schedutil` 将 `cpu6` 频率留在 `600~1200 MHz` 且存在深睡眠唤醒开销，C++ `p50=15.17 μs`、Python `p99=4274.63 μs`；`stress-ng` 触发全核锁频至 **`1500 MHz`** 后，C++ `p50` 反而骤降至 **`3.54 μs`**。面试时不要背“空载一定比满载快”，真实嵌入式 SoC 调频会直接反转空载/带载延迟。

### 2. 周期唤醒抖动 `tick_jitter_us`（区分 OS 调度隔离 vs 语言开销）

| 分组 | 运行时 & 调度 | `p50` (μs) | `p95` (μs) | `p99` (μs) | `max` (μs) | 结论 |
| :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| **G1 空载 RT** | Python 3.10 (`Core 6, FIFO 70`) | `22.75` | `72.53` | `102.47` | `105.95` | 100Hz 下够用 |
| **G1 空载 RT** | C++20 (`Core 6, FIFO 70, mlock`) | `42.87` | `66.08` | `68.69` | `102.84` | 空载受 `schedutil` 低频影响 |
| **G2 加压 RT** | Python 3.10 (`Core 6, FIFO 70`) | `39.68` | `55.77` | `75.48` | `114.48` | `compute_us` 已吃掉 55.4% 周期，余量危险 |
| **G2 加压 RT** | **C++20** (`Core 6, FIFO 70, mlock`) | **`11.17`** | **`15.66`** | **`21.22`** | **`74.46`** | **500Hz 下最坏抖动仅占周期 3.7%** |
| **G3 同核 CFS** | Python 3.10 (`Core 2-5`, 无 RT) | `75.32` | `90.19` | **`14388.84`** | **`28946.38`** | **丢 7.2~14.5 拍（彻底失控）** |
| **G3 同核 CFS** | C++20 (`Core 2-5`, 无 RT) | `68.42` | `79.11` | `106.18` | **`7561.34`** | **没有 RT 调度保护，C++ 同样会卡 7.56 ms** |

> **关键结论**：G3 证明 **“只用 C++ 不配 `SCHED_FIFO + cpuset + mlockall` 依然会爆尾延迟（`7.56 ms`）”**；G2 证明 **“只配 `SCHED_FIFO` 但热路径继续写 Python，500Hz 下单帧纯计算就吃掉 `55.4%~77.9%` CPU 预算，叠加真实传感器/QP/CAN 必超拍”**。两者是**正交乘数**，缺一不可。

---

## 三、`RTC` 边界平滑度真机消融（`500Hz`, `inject_delay=200ms`, `chunk_every=400ms`）

| 指标 | `RTC OFF`（Hard-Switch, `N=2000`） | `RTC ON`（`d=1, τ=60ms, N=10000`） | 降幅 |
| :--- | :---: | :---: | :---: |
| **`max_step_delta_ticks`** | `1700.00` | **`321.00`** | **`5.30×`** |
| **`max_accel_ticks_s2`** | `4.25 × 10^8` | **`8.025 × 10^7`** | **`5.30×`** |
| **`max_jerk_ticks_s3`** | `4.25 × 10^11` | **`7.888 × 10^10`** | **`5.39×`** |
| `compute_us p99` | `6.17 μs` | `6.62 μs` | 仅增 `+0.45 μs` |

> 注：本轮提前把 `chunk_every` 从硬编码 `40` 拍改为按频率换算 `0.4 * rate_hz`（`500Hz` 下 `200` 拍），避免在高频基准下重现 `战例 #25` 的 `RTC` 冻结窗饥饿。

---

## 四、物理 `1M / 5Mbps CAN-FD` 真线联调实证（`Group 4`）

- **配置**：`TCAN4550` 真实时钟 `clock 20000000`（`20 MHz`），`bitrate 1000000 sample-point 0.850` + `dbitrate 5000000 dsample-point 0.750` + `fd on` + `txqueuelen 1024`。
- **在线探针**：`candump -n 5 can0` 捕获到 `STM32H723` 连续 `100Hz` `0x201 [32]` 物理心跳帧（序列号 `D5 → D6 → D7 → D8 → D9`，时间戳间隔 `0x0A = 10 ms`）。
- **1000 帧 `0x111` 48B `5Mbps BRS` 实测结果**：
  - `tx_ok = 1000`, `tx_errors = 0`, `crc_errors = 0`；
  - `can0 TX`: `packets=1000, bytes=48000, errors=0, dropped=0`；
  - `can0 RX`: `packets=3450, bytes=126400, errors=0, dropped=211`（`dropped=211` 来自初始化及无接收过滤阶段；当前 M 核固件仍为 `v0.1.0`，物理层对 `0x111` 正常回 ACK、应用层尚未升级 `v0.2.0` 回发 `0x211`，故 `rx_count=0` 属预期）；
  - **`berr-counter`**：拉起瞬间因异步接入 `100Hz` 活动总线曾出现 `rx 123`（`ERROR-WARNING`, `error-warn=1` 累计历史计数），但在完成 1,000 帧 `5Mbps` 实发后已自动排空归零至 **`tx 0 rx 0`**，`bus-errors = 0`；
  - **`Core 6` 实测性能**：`compute_us p50=23.21 / p99=94.38 / max=98.00 μs`（含 SocketCAN `write()` 与非阻塞排空 `read()` 系统调用），`tick_jitter_us p50=14.70 / p99=76.48 / max=81.43 μs`，**`hot_minor=0, hot_major=0`**。

---

## 五、架构 Trade-off 与重写边界

| 备选方案 | 优点 | 真实代价 | 适用/推翻条件 |
| :--- | :--- | :--- | :--- |
| **A. 全 Python 栈** | 迭代极快、零编译、直接复用生态 | 500Hz 下单热路径就吃掉 **`55.4%`** 预算，`hot_minor=223`，无法做真正 `mlockall` 确定性 | 仅适合 ≤50Hz 原型验证；一旦上 200~500Hz 力控/柔体 `RTC` 立即推翻 |
| **B. 全 C++ 栈**（含大脑/调参/黑匣子） | 全程极致性能、无解释器开销 | 开发与实验消融效率暴跌，VLM/JSON/Agent 编排维护成本极高，过早优化冷路径 | 仅在量产锁版且边缘算力极度受限（无多余 A 核）时考虑 |
| **C. 混合分层（当前方案）**：`C++20` 承接实时热路径（`RTC` + 编解码 + 安全闸门），`Python` 承接控制面 / Agent / 消融 | 兼得 `p99=6.62 μs` 硬确定性与实验速度；由单一真理源 `protocol.json` 四端生成保证零漂移 | 需维护双语言构建与 ABI 门禁（如 MinGW `-mno-ms-bitfields`、C++17/20 兼容） | **若未来 `Koopman-MPC` 或 `QP` 求解迁入 ≥200Hz 内环，须继续下沉到 C++20 静态分配求解器** |

**什么时候必须推翻当前基准结论？**
1. 本轮 `Group 1–3` 为 `loopback` 热路径基准，尚未叠加真实 `hobot_stereonet + YOLOv12n` BPU 推理（`60%` 负载）与 `Ops-Agent` 突发落盘；P3 整机联调时需在真实并发负载下复测 `tick_jitter_us`。
2. `can0` 上 `M` 核尚未烧录 `v0.2.0` 协议固件，`tx_ok=1000` 只证明了物理层 ACK + SocketCAN 零丢发；闭环 RTT 需等 P3 `main.c` 升级 `v0.2.0` 后补测 `0x111 ↔ 0x211`。
3. `scaling_governor=schedutil` 引入了空载/带载延迟倒挂；若量产要求微秒级绝对一致，应将隔离核固定为 `performance` governor（代价是待机功耗略升）。

---

## 六、理论估算方法：为什么写代码前就能算出 `150~200×`？（`Amdahl` + 三层性能税 + `Roofline`）

> **目的**：判断一个模块“值不值得从 Python 重写为 C++”，不需要靠盲试。先用纸笔 1 分钟做数量级估算，再上真机抓长尾与硬件异常。

### Step 1：用 `Amdahl 定律` 做热点归属（先看改了有没有用）

任何一段程序的总耗时都由两部分构成：

$$T_{\text{total}} = T_{\text{py\_interp}} + T_{\text{c\_or\_io}}$$

- **胶水壳场景**（`T_c_or_io` 占 `95%+`，如调 `PyTorch` / `OpenCV` / 地瓜 BPU 推理 / HTTP 等云端 VLM）：Python 只负责发号施令，重写成 C++ 理论加速比上限仅 **`1.05× ~ 1.3×`**，属于典型过度优化。
- **纯 Python 细粒度计算场景**（`T_py_interp` 占绝对大头）：例如本轮 `bench_py_vs_cpp.py` 每拍做 `2` 次 `48B` `CRC16` 逐字节校验（`46 × 8 × 2 = 736` 次位运算内层循环）+ 新建 `dataclass` 对象 + 逐元素插值——重写成 C++ 理论上就注定快 **`50× ~ 300×`**。

### Step 2：三层性能税乘法模型（估算 `C++ / Python` 数量级）

| 性能税层级 | Python (CPython 3.10) | C++20 (`-O2`) | 估算倍率 | 对应本轮真机实证 |
| :--- | :--- | :--- | :---: | :--- |
| **1. 字节码解释与分发税** | 每条 `^=` 需取字节码 → `switch` 分发 → 类型检查 → 调 C 函数 → 压栈 | 直接编译为 `2~3` 条 ARM 寄存器指令（`< 1 ns/op`） | **`15× ~ 30×`** | `compute_us p50`: `980.46` vs `3.54 μs` |
| **2. 堆对象装箱与 Cache 失效税** | 每个整数占 `28B` 堆对象，数组是指针跳转，持续触发小对象分配与缺页 | `int16_t cmd_vec[16]` 为栈上连续 `32B`（单条 `64B` Cache Line） | **`3× ~ 5×`** | `hot_minor`: **`223` vs `0`** |
| **3. 静态编译器优化红利** | 动态类型阻断内联、循环展开与寄存器驻留 | 编译期锁死类型/偏移，放手做 inline / unroll / 常量折叠 | **`2× ~ 3×`** | `-O2` 零堆热路径 |

三项粗估相乘：

$$20 \times 3 \times 3 \approx 180\times$$

与 RDK X5 `500Hz p99` 真机实测的 **`167.4×`**（`1108.46 / 6.62 μs`）处于同一数量级。

### Step 3：`Roofline` 思维与「真机实测不可替代」的三件事

- **理论估算能解决的**：平均吞吐、瓶颈归属（Compute-bound vs Memory-bandwidth-bound，即 **`Roofline` 模型**），以及重写优先级排序。
- **理论纸上算不准、必须靠真机实测抓出来的**：
  1. **OS 调度抢占长尾**：`G3` 组 C++ 自身计算仅 `4.42 μs`，但在 `SCHED_OTHER` 下被抢占出 **`7561.34 μs`** 尖峰；
  2. **SoC 动态调频反转（`schedutil`）**：空载 `100Hz` C++ `p50=15.17 μs` 反而慢于满载 `1500 MHz` 下的 **`3.54 μs`**；
  3. **跨核 DDR / BPU / JPU 带宽竞争**：需在真实双 BPU 视觉并发负载下复测隔离核抖动（见 [case-05-rdkx5-sys1-fullstack-vision-koopman-rt.md](case-05-rdkx5-sys1-fullstack-vision-koopman-rt.md)）。
