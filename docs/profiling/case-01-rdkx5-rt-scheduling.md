# 真机排障与 Profiling 案例 #1：RDK X5 (`aarch64`) Linux 实时调度抖动、跨核锁竞争与 `cpuset` 隔离实证

> **归属里程碑**：`M1.1`（见 [docs/roadmap.md](../roadmap.md)）  
> **实测日期**：2026-12-08  
> **实测结论一句话**：在 8 核 Cortex-A55 (`Linux 6.1.83 SMP PREEMPT`) 满载 CPU/内存压力下，默认的 `SCHED_OTHER` 将 100Hz 定时唤醒最大尾延迟推高至 **`3098 μs`**；启用 `SCHED_FIFO 80 + mlockall + cpuset` 核隔离后，`cyclictest` 尾延迟压降 **64.5 倍（`3098 μs → 48 μs`）**，同时在实验现场还捕获并定位了一起**“仅绑控线程未约束收包线程引发的跨核 `mutex` 争抢”**（`max_ctrl_jitter_us` 从 `302 μs` 收敛回 `75 μs`）以及 1 个 **Linux SocketCAN 非阻塞 `BlockingIOError` 真机 Bug**。

---

## 一、真机硬件与内核环境底牌

在 Linux 做实时性与性能调优前必须先摸清内核编译选项与硬件约束，绝不凭桌面经验盲猜：

| 维度 | RDK X5 实测状态（原始采集） | 工程影响 |
| :--- | :--- | :--- |
| **硬件平台** | D-Robotics RDK X5 (8GB)，8× ARM Cortex-A55 (`300 ~ 1500 MHz`) | `vcan0` + 8 核真实并发争抢 |
| **系统与内核** | Ubuntu 22.04.5 LTS，`Linux 6.1.83 #1 SMP PREEMPT aarch64` | 具备内核抢占（`CONFIG_PREEMPT=y`），但**非硬实时 `PREEMPT_RT`** |
| **内核时钟节拍** | `CONFIG_HZ=100` (`CONFIG_NO_HZ_IDLE=y`) | 系统时钟 Tick 为 10ms，高分辨率定时器（hrtimer）负责微秒级唤醒 |
| **追踪设施真实约束** | `CONFIG_FTRACE` / `CONFIG_EVENT_TRACING` **被厂商出厂 BSP 裁剪**（无 `/sys/kernel/debug/tracing` 与 `tracefs`，`perf list sched` 为空） | 无法直接抓 `sched_wakeup -> sched_switch` ftrace 文本流；改用 **`perf version 6.1.83` (`perf stat`) + `cyclictest V2.20` + `/proc/<pid>/task/*/status`** 形成互斥与调度证据链 |
| **RT 调度保护阈值** | `/proc/sys/kernel/sched_rt_runtime_us = 950000` | Linux 默认每 1s 给 `SCHED_FIFO`/`SCHED_RR` 最多分配 950ms（留 50ms 给普通线程防死机） |
| **CPU 调频策略** | `scaling_governor = schedutil` | 频率会随负载动态在 300~1500MHz 间跳变，空载时唤醒反而可能略慢于满载升频态 |
| **CAN-FD 通信接口** | `vcan0`（`mtu 72`, SocketCAN 真实协议栈回环） | 业务线程隔着真 Linux SocketCAN 队列与 `sim_mcore_canfd` 闭环 |

---

## 二、测试手段与复现方法

### 1. 工具与负载模型
- **尺子 1（OS 内核定时器唤醒延迟）**：`cyclictest -i 10000 -l 500`（100Hz 周期，每次间隔 10,000 μs 采样 500 次，实测“闹钟到点 vs 实际被调度上核”的延迟分布 `Min / Avg / Max`）。
- **尺子 2（业务级 100Hz 闭环与看门狗）**：`sim_mcore_canfd`（原生 `aarch64 GCC -O2 -Wall -Wextra -Werror` 编译，双线程：100Hz `ctrl_100hz_thread` + 阻塞 `bus_rx_thread`，共享 `g_state_mtx`）+ `bench_ipc.py --transport socketcan --iface vcan0 --frames 300 --rate-hz 100`。
- **噪音发生器**：`stress-ng --cpu 8 --vm 2 --vm-bytes 256M`（全 8 核 100% 计算 + 2 路 256MB 内存频繁读写/缺页干扰，模拟后期视觉/BPU 容器重压）。
- **内核计数器采集**：`perf stat -e context-switches,cpu-migrations,page-faults` + 退场前采集 `/proc/<pid>/task/*/status`（区分主动让出 `voluntary_ctxt_switches` 与被迫抢占 `nonvoluntary_ctxt_switches`、核亲和 `Cpus_allowed_list`）。

### 2. 分组设计
- **Group 0（Idle 空载）**：无 `stress-ng`，默认 `SCHED_OTHER`，不绑核（200 帧）。
- **Group 1（Baseline 满载失控组）**：全 8 核 `stress-ng`，`SCHED_OTHER`，不绑核（300 帧）。
- **Group 2（`SCHED_FIFO + mlockall` 单维优化）**：全 8 核 `stress-ng` 仍在所有核上跑，`sim_mcore_canfd --sched-fifo 80 --cpu 7`（内部锁定物理内存 `mlockall(MCL_CURRENT | MCL_FUTURE)` 并绑 `ctrl` 线程到 Core 7），A 核端 `chrt -f 70 taskset -c 6 bench_ipc.py`。
- **Group 3a（半隔离对照：噪音限 Core 0–5，但未绑 `rx` 线程）**：`taskset -c 0-5 stress-ng --cpu 6 --vm 2 --vm-bytes 256M`，RT 侧同 Group 2（故意不加外层 `taskset -c 6-7`，暴露 `rx` 线程跨核抢锁）。
- **Group 3b（完整 `cpuset` 容器隔离模拟）**：噪音限 Core 0–5，`taskset -c 6-7 ./harness/sim_mcore_canfd --iface vcan0 --sched-fifo 80 --cpu 7` + `chrt -f 70 taskset -c 6 bench_ipc.py`，完整对齐 [docker-compose.rdkx5.yml](../../docker/docker-compose.rdkx5.yml) 的核隔离设计（Core 6–7 专供实时域）。

---

## 三、真实观测结果对比总表

> 以下全部数据均来自 `RDK X5` 实机命令行输出（2026-12-08）。

| 指标 | Group 0: 空载 `SCHED_OTHER` | Group 1: 满载 `SCHED_OTHER` (Baseline) | Group 2: 满载 `FIFO 80` + `mlockall` + `--cpu 7` | Group 3a: 噪音限 `0-5` + 仅绑 `ctrl` | Group 3b: 噪音限 `0-5` + 整进程绑 `6-7` (`FIFO 80`) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **`cyclictest` Min / Avg (μs)** | 58 / 96 | 59 / 75 | 20 / 35 | **10 / 19** | *(复用 G3a 同环境)* |
| **`cyclictest` Max 尾延迟 (μs)** | 343 | **3098 (3.1ms)** | **61** (↓50.8x) | **48** (↓64.5x) | *(复用 G3a 同环境)* |
| **`sim_mcore` `max_ctrl_jitter_us`** | 129 | **430** | **54** (↓8.0x) | **302** *(异常回升)* | **75** (相对 G3a ↓4.0x) |
| **`bench_ipc` RTT p50 / p99 (ms)** | 6.808 / 11.243 | 5.849 / 10.716 | 5.843 / 10.810 | 5.753 / 10.793 | **4.954 / 10.040** |
| **丢计数 / 总帧 (`drop_count`)** | 17 / 200 *(见第四节)* | 1 / 300 | **0 / 300** | **0 / 300** | 1 / 300 |
| **看门狗切 `SAFE_STOP` (ms)** | 205.99 | 206.93 | 205.01 | 201.94 | 210.10 |
| **`perf` `context-switches`** | — | 814 | 779 | 760 | 753 |
| **`perf` `cpu-migrations`** | — | 4 | 3 | **13** *(rx 游走)* | 7 |
| **`perf` `page-faults`** | — | 63 | 46 | 45 | 98 |
| **`ctrl` 线程被抢占 (`nonvoluntary`)** | 0 (`0-7`) | 1 (`0-7`) | **0** (`7`) | **0** (`7`) | **0** (`7`) |
| **`rx` 线程被抢占 (`nonvoluntary`)** | 1 (`0-7`) | 0 (`0-7`) | **5** (`0-7`) | **6** (`0-7`) | **3** (`6-7`) |
| **起止 SoC 温度 (°C)** | 38.7 | 42.6 → 46.5 | 43.1 → 47.2 | 42.3 → 45.6 | 44.7 (结束) |

---

## 四、根因排查与真机实证分析

### 1. 为什么 `SCHED_OTHER` 在满载下唤醒尾延迟飙升到 `3098 μs`？
- **原因**：Linux 默认调度类 CFS（Completely Fair Scheduler）追求“长窗口算力公平”而非硬周期截止期。在 8 核全部被 `stress-ng` 塞满、且 `CONFIG_HZ=100`（普通时间片调度粒度 10ms 级）时，当 100Hz 定时器的 hrtimer 到期唤醒线程，CFS 仍要排队等待就绪队列调度，还会发生跨核迁移（`cpu-migrations=4`）与频繁缺页（`page-faults=63`），最终把 10ms 节拍的唤醒尾延迟拉大到 **`3098 μs`**（占用 10ms 周期的 31%）。
- **为何空载反而是 `Avg: 96 μs`，而 Group 3a 能降到 `Avg: 19 μs`？**：板端开启了动态调频 `schedutil`。空载时 Cortex-A55 降频至最低 `300 MHz` 省电，执行内核唤醒路径变慢；开启 `SCHED_FIFO` 且高负载下核频率拉满至 `1500 MHz`，再加上 `mlockall` 锁定虚拟页，`Avg` 反而降到 **`19 μs`**。

### 2. 现场抓出的隐藏真凶：为什么 Group 3a `cyclictest` 降到 `48 μs`，`sim_mcore` 抖动却反弹到 `302 μs`？
这是本次实验最有价值的系统级排障实证：
- 在 Group 3a 中，我们把噪音 `stress-ng` 锁在 Core 0–5，用 `--sched-fifo 80 --cpu 7` 只绑定了 `ctrl` 线程（`Cpus_allowed_list: 7`, `nonvoluntary=0`）；
- 然而从 `/proc/$SIM_PID/task/*/status` 查出，**收包线程 `rx` 仍运行在 `SCHED_OTHER` 且 `Cpus_allowed_list: 0-7`**，因此它被内核调度器频繁迁往噪音核（`perf` `cpu-migrations` 飙升到 **`13` 次**，`rx` 线程 `nonvoluntary` 达 **`6` 次**）；
- 一旦 `rx` 线程在 Core 0–5 拿到共享状态互斥锁 `g_state_mtx` 后被 `stress-ng` 抢占挂起，Core 7 上优先级 80 的 `ctrl` 线程就会被**跨核锁竞争 / 短暂优先级反转**卡住，导致 `max_ctrl_jitter_us` 跳到 **`302 μs`**！
- **验证闭合（Group 3b）**：用 `taskset -c 6-7` 把整个 `sim_mcore_canfd` 进程（含 `rx` 线程）关进 Core 6–7 后，`rx` 线程不再踏入 Core 0–5 重灾区，`max_ctrl_jitter_us` 立即从 `302 μs` **收敛回 `75 μs`（4 倍压降）**，`RTT p50 / p99` 同步降到全场最低 **`4.954 / 10.040 ms`**。

### 3. 顺带捕获的两个真实平台/协议细节（纯软 Mock 未暴露）
1. **Linux SocketCAN 非阻塞 `BlockingIOError` Bug（已修复并加回归单测）**：
   - 在 [bench_ipc.py](../../harness/bench_ipc.py) 中，周期剩余时间归零时调用 `settimeout(0.0)` 会把套接字切为 `O_NONBLOCK` 非阻塞模式，Linux 内核无帧时抛 `BlockingIOError (EAGAIN / errno 11)` 而非 `TimeoutError`。Windows/Mock 永远不会走到该路径，一上 `vcan0` 首跑即炸，已改为捕获 `(TimeoutError, BlockingIOError)` 并补单测 `test_socketcan_recv_handles_nonblocking_eagain`。
2. **双异步 100Hz 时钟拍频覆盖（解释空载 `drop=17` vs `drop=0/1`）**：
   - 发生于发送端（Python 10ms 循环）与接收端（C `ctrl` 线程 10ms 循环）之间没有任何锁步同步、`sim_mcore_canfd` 只存单槽 `g_last_cmd_seq` 且 `bench_ipc.py` 要求当拍 `echo_cmd_seq == seq`。当两端节拍相位漂移到同一 10ms 边界内（尤其是空载 `300MHz` 下 Python `clock_sleep` 抖动较大），相邻帧在 C 端还没采样前被覆盖，形成 0~8% 拍频采样丢计数（并非 CAN 总线真实丢包）。

---

## 五、Trade-off 与系统边界（何时有效、何时必须上 M7）

| 选型决策 | 收益 | 必须付出的代价与风险 |
| :--- | :--- | :--- |
| **`cpuset` 核隔离（Core 6–7 专供 RT）** | 隔绝视觉/BPU 算力抢占与大部分核迁移，使 `RTT p99` 稳定在 ~10ms | **损失 25% 通用算力**（8 核直接割走 2 核不许视觉容器碰）；且本测试中 `rx` 线程仍与 `bench_ipc` 共用 Core 6，未设 `PTHREAD_PRIO_INHERIT` 时仍存在同锁竞争 |
| **`SCHED_FIFO` 实时优先级** | 100Hz 线程醒来即抢占普通任务，`cyclictest Max` 从 `3098 μs` 降至 `48 μs` | 若代码逻辑 bug 出现死循环，会**直接饿死同核普通任务与 SSH 终端**（依赖 `sched_rt_runtime_us=950000` 强制每 1s 留 5% 喘息窗口兜底） |
| **`mlockall(MCL_CURRENT \| MCL_FUTURE)`** | 锁定已用与未来虚拟内存到物理 RAM，消灭运行期缺页中断 | 若线程后续申请大缓冲区或发生内存泄漏，会**立即挤占可用物理内存**并加剧其他容器（如 BPU 视觉）OOM 风险；必须严禁运行期动态大内存分配 |
| **为何仍不能替代 STM32H723（Domain A）？** | Linux `SMP PREEMPT` + `cpuset` 已足够支撑 A 核 `RT-Gateway` 100Hz 心跳与仲裁 | 出厂 BSP `CONFIG_PREEMPT`（非 `PREEMPT_RT`）下仍存在不可抢占内核自旋锁、硬中断/软中断（如网卡/USB/eMMC 中断）抢占与 `schedutil` 调频变量，**不具备确定性硬实时微秒上界保证**——200ms 硬看门狗与 `Safety Veto` 最终裁决必须下沉至独立 MCU (`STM32H723 + Zephyr`) |
