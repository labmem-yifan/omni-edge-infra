# 2027 跳槽 40k~45k+ 定制简历包与大厂 OS/系统 Leader 30 问实战剧本

> **目标岗位**：具身智能/机器人软件系统层（Linux/C++/中间件）、大厂 OS/RTOS 研发、外企芯片系统岗（NVIDIA / Qualcomm / NXP / 地平线等）。  
> **真实性原则**：本文档所有量化指标均严格来自本仓实测与已跑通的实验数据；尚未开展真机实测的 M1.2/M2 数据统一标为 `[待 M1.2/M2 实测填入]`，**绝不编造虚假数据**。

---

## 第一部分：3 套岗位定制简历项目描述（中英双语 STAR）

### 方向 A：具身智能 / 机器人软件系统层（核心主推）

#### 中文版
**项目名称**：`OmniEdge Sentry` —— 端-边异构机器人软件定义底座与确定性运行时（`STM32H723` + `RDK X5`）  
**核心职责**：架构边界设计、跨核契约生成、Linux 实时调度隔离、安全仲裁与黑匣子底座研发  
- **跨核确定性底座**：主导设计 `A-core (RDK X5 8x A55) ↔ M-core (STM32H723 Cortex-M7 @ 550MHz)` 异构架构；基于 `protocol.json` 单一真理源驱动 C/Python 双端编解码代码生成（编译期 `_Static_assert` 约束 `<=64B` CAN-FD 帧与 `CRC-16`），彻底消除双端结构体漂移；下沉 `100Hz` 闭环、`200ms` 硬看门狗与 `Safety Veto` 至 `Zephyr RTOS + Zbus` 静态零动态分配总线。
- **Linux 实时性与跨核锁排障（真实闭环案例）**：在 `RDK X5 (Linux 6.1.83 SMP PREEMPT)` 满载 `stress-ng` 压测下，因厂商 BSP 裁剪 `ftrace`，结合 `cyclictest + perf stat + /proc/<pid>/task/*/status` 定位出 CFS 调度与跨核 `mutex` 争抢根因；通过 `cpuset` 独占隔离 `Core 6-7`、`SCHED_FIFO 80` 与 `mlockall` 将 `100Hz` 最大唤醒尾延迟从 **`3098 μs` 压降至 `48 μs`（64.5 倍）**，并将收包线程迁回隔离核消除 `g_state_mtx` 跨核反转（`max_ctrl_jitter_us` 从 **`302 μs → 75 μs`**）；同步修复 Linux `SocketCAN` 非阻塞 `BlockingIOError` 真机缺陷。
- **高可靠状态仲裁与舱壁隔离**：设计并落地 `MotionArbiter`（`TTL` 租约 + 单调递增 `fencing token` 防并发穿透）、`LocalSafetyShield`（不可变快照缩减临界区 + `NaN`/断流 Fail-Closed 锁零）及独立于 `RT-Gateway` 的 `Ops-Agent` 64MB 有界环形缓冲黑匣子（`.tmp` + `os.replace` 原子落盘），并完成 `RDK X5` 三容器 `cgroups` 隔离与端侧轻量世界模型剪枝调研（编码器参数量压缩 **72.1%**，`438K → 122K`）。  
- *(M1.2/M2 完成后补充)*：`[待 M1.2 实测填入: CAN-FD 1M/5Mbps 物理丢帧率、MCUboot 双槽自动回滚耗时]`；`[待 M2 实测填入: 10 TOPS BPU 满载击杀感知容器后 RT-Gateway 抖动上界与 TROS.B 零拷贝加速比]`。

#### English Version
**Project**: `OmniEdge Sentry` — Software-Defined Heterogeneous Robotics Infra (`STM32H723` + `RDK X5`)  
- **Cross-Core Deterministic Architecture**: Architected a split-domain robotics runtime pairing an `STM32H723` (`Zephyr RTOS`, `Zbus`, static zero-malloc `100Hz` loop + `200ms` hardware watchdog) with a `RDK X5` (`8x Cortex-A55`) over `1M/5Mbps` CAN-FD; enforced single-source-of-truth protocol codegen (`protocol.json` -> C `_Static_assert` packed headers & Python codecs).  
- **Linux Real-Time Profiling & Root-Cause Debugging**: Under 8-core `stress-ng` contention on `Linux 6.1.83 SMP PREEMPT` (with vendor-disabled `ftrace`), diagnosed wake-up tail latency and cross-core mutex inversion using `cyclictest`, `perf stat`, and `/proc` thread stats. Applied `cpuset` core pinning (`Core 6-7`), `SCHED_FIFO`, and `mlockall`, cutting max wake-up latency by **64.5x (`3098 μs → 48 μs`)** and resolving a `rx`-thread lock contention jitter spike (**`302 μs → 75 μs`**), alongside fixing a Linux `SocketCAN` non-blocking `EAGAIN/BlockingIOError` defect.  
- **Fault-Tolerant Control & Bulkhead Isolation**: Implemented lease + monotonic fencing-token arbitration (`MotionArbiter`), fail-closed `LocalSafetyShield` with immutable snapshots, and an isolated bounded ring-buffer blackbox (`Ops-Agent`, atomic `os.replace` dump). Completed edge world-model structured pruning studies (**72.1%** encoder parameter reduction, `438K → 122K`).

---

### 方向 B：大厂 OS / RTOS 内核与系统研发（突出调度、内存、同步、固件）

#### 中文版
**项目名称**：异构实时安全控制底座与确定性通信子系统（`Zephyr RTOS` / `Embedded Linux`）  
- **Zephyr RTOS 子系统与实板 Bring-up**：独立完成 `NUCLEO-H723ZG (Cortex-M7 @ 550MHz)` Zephyr BSP 设备树与时钟树配置（基于 8MHz `HSE` 计算 `PLL2_Q = 80MHz` 匹配 `FDCAN1` 1M/5Mbps 无误差采样点）；基于 `Zbus` 静态通道与抢占优先级（`Thread_Ctrl prio=2` > `Thread_Bus prio=3`）实现非阻塞 `K_NO_WAIT` 遥测与 `CLEAR_FAULT` 顺序恢复机制，实测 `ctrl_tid` 栈高水位 **`504 / 2048 B`（24%）**。  
- **嵌入式 Linux 调度与锁竞争根因定位**：系统对比 `SCHED_OTHER` vs `SCHED_FIFO` vs `cpuset` 隔离对 `100Hz` 周期抖动与 `hrtimer` 唤醒尾延迟的影响；定位出“单绑实时控制线程未约束共享互斥锁 `rx` 线程导致的核迁移（`cpu-migrations=13`）与跨核锁争抢”，将控制抖动收敛 **4 倍（`302 μs → 75 μs`）**，最大唤醒尾延迟压缩至 **`48 μs`**；产出标准化 `check_all.py` 全仓静态隔离门禁与负向边界测试集。  
- *(M1.2 完成后补充)*：`[待 M1.2 实测填入: Cortex-M7 L1 D-Cache + AXI SRAM DMA 一致性实验对比数据、ITCM/DTCM 抖动对比、MCUboot 128KB 对齐双槽回滚实证]`。

#### English Version
**Project**: Heterogeneous Real-Time Safety Runtime (`Zephyr RTOS` & `Embedded Linux`)  
- **Zephyr RTOS Bring-up & Real-Time Architecture**: Brought up `Zephyr` on `STM32H723 (550MHz)` via custom DeviceTree overlays (`PLL2_Q = 80MHz` for zero-drift `FDCAN1` 1M/5Mbps bit-timing); decoupled `100Hz` safety watchdog (`prio=2`) and `CAN-FD` bus decoder (`prio=3`) over static zero-allocation `Zbus` channels (`ctrl_tid` stack peak `504/2048 B`).  
- **Linux Scheduling & Lock Contention Analysis**: Characterized `CONFIG_PREEMPT` (`Linux 6.1.83 aarch64`) wake-up tail latency under full CPU/VM stress; isolated `rt-gateway` and `sim_mcore` threads via `cpuset`, `SCHED_FIFO`, and `mlockall`, reducing `cyclictest` max latency **`3098 μs → 48 μs`** and eliminating cross-core `g_state_mtx` preemption jitter (**`302 μs → 75 μs`**).

---

### 方向 C：外企芯片 / 汽车电子 / AI 系统岗（NVIDIA / Qualcomm / NXP）

#### 中文版
**项目名称**：`OmniEdge` 异构计算与端侧 AI 系统性能剖析底座（`ARM Cortex-M7/A55` + `GPU/BPU`）  
- **跨层硬件协同与车规思想迁移**：将车载 MCU 经验（CAN-FD、看门狗、E2E CRC-16 校验、`OTA` 防变砖双区设计）与 Linux 多核异构容器隔离（`Docker cgroups cpuset / shm_size / CAP_SYS_NICE`）融合，打造“物理层确定性 + 边缘 AI 高吞吐隔离”双域底座。  
- **端侧 AI 训练 Profiling 与算子/结构化压缩实证**：在云端 GPU (`L4`) 上对轻量视觉动力学模型开展 `PyTorch Profiler + Perfetto` 显微剖析，实证小模型开启 `BF16` 混合精度因 `fp32↔bf16` Launch 开销反降速（`80.81ms → 94.34ms`），引入 `torch.compile` 算子融合与 `Fused AdamW` 后加速至 **`57.59ms/step`（1.64x）**且峰值显存骤降 **74%（`4521.8MB → 1169.5MB`）**；通过跨架构特征蒸馏 + L1 通道物理剪枝将编码器压缩 **72.1%（`438K → 122K`）** 并导出静态 `ONNX (opset 13)` 对齐边缘 NPU 部署约束。  
- *(M2 完成后补充)*：`[待 M2 实测填入: OpenExplorer BPU 算子覆盖率/FPS、TROS.B 零拷贝 vs DDS 拷贝 CPU/内存开销]`。

#### English Version
**Project**: Heterogeneous Edge Compute & AI Systems Profiling Platform (`Cortex-M7/A55` + `GPU/BPU`)  
- **Cross-Layer Embedded & Edge Architecture**: Bridged automotive safety patterns (`CAN-FD`, CRC-16, watchdog, dual-slot OTA) with containerized edge Linux isolation (`cgroups cpuset`, bounded `/dev/shm`, `SCHED_FIFO` + `mlockall`), achieving deterministic `48 μs` max RT wake-up latency under full 8-core contention.  
- **GPU Training Profiling & Hardware-Aware Compression**: Profiled compact world-model training via `PyTorch Profiler / Perfetto`, diagnosing an eager-`BF16` slowdown (`80.81ms → 94.34ms`) caused by launch/cast overhead and resolving it via `torch.compile` kernel fusion (`57.59ms/step`, **74% peak VRAM reduction** from `4.52GB → 1.17GB`). Applied cross-architecture KD and structured L1 channel pruning (**72.1% encoder parameter reduction**) targeting static `ONNX` edge NPU compilation.

---

## 第二部分：大厂 OS / 系统 Leader 30 道三层连环追问剧本

> **使用方式**：每题均按 **「面试官首问 → 一层合格答法 → 二层压力追问与答法 → 三层底层绝杀 + 常见死穴」** 组织，覆盖本仓 8 大设计模式、Linux RT、Zephyr/M7、CAN-FD 车规与 GPU/端侧 AI 系统。

---

### 模块一：系统架构 8 大经典模式（对齐 `patterns-cheatsheet.md`）

#### Q1. Single Source of Truth + Codegen（跨核/跨语言协议一致性）
- **首问**：你们 A 核用 Python/C++、M 核用 C，怎么保证 CAN-FD 协议不漂移？
- **一层答法**：以 `docs/contracts/protocol.json` 为单一真理源，通过 `tools/gen_protocol.py` 自动生成 C 头文件 `omni_proto.h` 与 Python `proto.py`，禁止手改产物，并在 `check_all.py` 提交门禁里做逐字静态比对。
- **二层追问**：*如果有人绕过 `check_all.py` 手改了 C 头文件，或往 `protocol.json` 加字段超出了 64B 怎么办？*
  - **答法**：生成器在 C 端强制注入 `__attribute__((packed))` 与编译期 `_Static_assert(sizeof(...) <= 64)`，超长直接在 GCC 编译期报错；`check_all.py` 用 `render_c_header` 重新在内存渲染并字符串比对，手改一个空格就会被 CI 拦下。
- **三层绝杀 & 死穴**：
  - **绝杀**：*在 Cortex-M7 上对 `__attribute__((packed))` 结构体直接取非对齐成员指针访问会发生什么？* —— 若开启 `UNALIGN_TRP` 或某些多字节/双字指令（如 `LDRD`/`LDM`）访问非 4 字节对齐地址会直接触发 `UsageFault/HardFault`；所以我在 `main.c` 里先在栈上声明对齐的 `pkt` 变量，再用 `memcpy(&pkt, rx_frame.data, sizeof(pkt))` 搬运后再读取。
  - **死穴**：只答“约定好文档格式”或直接把未对齐的 `rx_frame.data` 强转为结构体指针解引用。

#### Q2. Lease + Fencing Token（跨容器运动控制互斥与防穿透）
- **首问**：`SCRIPT` 和 `VLA` 两个通道都要发控制速度，为什么不用一个普通的互斥锁 `Mutex`？
- **一层答法**：进程内锁无法跨越容器边界且没有自动超时回收；一旦持锁进程 OOM 被 `kill -9`，锁永远不释放会导致底盘死锁。我们用带 `TTL` 的租约 `Lease` + 单调递增 `lease_id`（Fencing Token）。
- **二层追问**：*只有 TTL 租约、不要递增 `lease_id` 行不行？举个真实会撞车的场景。*
  - **答法**：不行！假设 `SCRIPT` 持租约但发生 GC/调度卡顿，TTL 到期被 `VLA` 合法抢走；此时 `SCRIPT` 恢复过来发出一包迟到的老速度包——如果只校验 `owner == SCRIPT` 或不验单调令牌，或者在旧租约刚续期临界点发生交错，旧包会穿透覆盖当前控制权；有单调递增 `lease_id` 后，`Arbiter` 一眼识别 `token < current_lease_id`，直接拒收并返回 `ERR_INVALID_TOKEN`。
- **三层绝杀 & 死穴**：
  - **绝杀**：`MANUAL` 遥控抢占后松手为什么不能自动恢复原来的 `SCRIPT`？—— 这是显式状态收敛铁律：发生人工紧急接管说明现场可能已出现异常，自动续跑旧脚本极度危险，必须退回 `IDLE_LOCKED` 等显式清错与重授权。

#### Q3. Fail-Fast & Fail-Closed（快速失败与向安全侧收敛）
- **首问**：为什么机器人运动仲裁里不能像 Web 后端那样把冲突请求放进队列排队？
- **一层答法**：运动控制强依赖**时效性**。Web 排队 3 秒成功了只是响应慢；车控队列积压 2 秒后出队一条“全速前进”，车早已经开过路口或撞墙了，必须 **Fail-Fast**（冲突立即返回 `ERR_BUSY`）。
- **二层追问**：*那视觉容器卡死、`min_dist_m` 一直停在 1 秒前的“前方 3 米无障碍”怎么办？*
  - **答法**：这叫**陈旧观测致命问题**。`LocalSafetyShield` 为观测绑定严格单调时间戳和 `stale_timeout`，一旦超期或出现 `NaN` / 负值 / `Inf`，立刻触发 **Fail-Closed**：直接将输出速度锁死为零（`0, 0`）。
- **三层绝杀 & 死穴**：
  - **绝杀**：*在 Python/C 中用 `if dist < min_dist:` 判断 `NaN` 会出什么 bug？* —— IEEE 754 规定 `NaN < x` 和 `NaN >= x` 永远为 `False`！如果不先用 `math.isfinite(dist)` 做前置门卫，一条 `NaN` 障碍物距离会直接绕过所有限速分支全速撞墙！

#### Q4. Immutable Snapshot + Short Critical Section（不可变快照缩减临界区）
- **首问**：视觉线程更新障碍物距离，控制线程 `100Hz` 读取并裁剪速度，锁该怎么加？
- **一层答法**：不能抱着同一把锁做完整个几何限速计算，否则低优感知线程一旦在锁内被抢占，高优 `100Hz` 线程就被卡死（优先级反转）。我们用不可变快照（`@dataclass(frozen=True)`，类比 C 只读指针 + RCU 思想）：写方整体构造新快照原子替换引用，读方在锁内仅用 1 行拷走引用立刻释放锁，在锁外完成计算。
- **二层追问**：*既然 Python 只有一句话替换引用，完全不加锁利用 GIL 原子性行不行？*
  - **答法**：工程上绝不赌特定解释器的 GIL 隐式实现（且 C++/free-threaded Python 3.13t 没有 GIL 护体），`1 行拷引用` 的短锁在无竞争下极快，且能确保读取多字段组合（距离 + 时间戳）绝对处于同一因果快照内。
- **三层绝杀 & 死穴**：
  - **绝杀**：*在 C/C++ RTOS 里怎么进一步消除读写指针替换本身可能的阻塞？* —— 用 **双缓冲原子指针（Ping-Pong Buffer / SeqLock）**：读端无锁读序列号 + 读数据 + 再读序列号校验一致，彻底 Wait-Free。

#### Q5. Bounded Ring Buffer + Backpressure（有界环形缓冲与背压）
- **首问**：黑匣子缓存最近 30s 数据，为什么按 `30s` 时间窗口淘汰还不够，还要加 `64MB` 字节硬上限？
- **一层答法**：如果上游节点抽风高频刷屏（比如 10kHz 报错日志）或注入巨帧，30 秒内就能堆出几个 GB 直接打爆容器触发 Linux OOM Killer；叠加 `64MB` 字节硬上限 + 单帧体积上限拒收，能把内存占用从时间耦合彻底变成空间确定。
- **二层追问**：*如果连续触发故障，后台写盘队列积压怎么办？*
  - **答法**：实行 **Backpressure（有界写盘队列 + 主动丢弃计数）**，新转储请求队列满时直接丢弃并累加 `drop_dump_cnt` 告警，绝不允许无限积压拖死监控容器。
- **三层绝杀 & 死穴**：
  - **绝杀**：在嵌入式系统里，`O(1)` 环形队列弹出最旧元素时用动态 `list.pop(0)` 会发生什么？—— `O(N)` 内存搬移！Python 必须用 `collections.deque`，C 必须用定长数组 + 头尾游标取模。

#### Q6. Write-Temp + Atomic Rename（断电一致性落盘）
- **首问**：黑匣子生成 `meta.json` 和 `.mcap` 时如果突然拔电源，怎么保证不留下一半损坏的 JSON？
- **一层答法**：绝不直接 `open("meta.json", "w")`。先写入同挂载目录下的隐藏临时文件 `.meta.json.tmp` → `flush()` + `os.fsync()` → 调用 `os.replace(tmp, final)`（对应 POSIX `rename(2)`）。
- **二层追问**：*为什么必须要求 `.tmp` 和正式文件在**同一个目录/文件系统**下？跨分区（如 `/tmp` 到 `/data`）行不行？*
  - **答法**：绝对不行！`rename(2)` 只在同一文件系统内修改目录项 inode 指针时才是原子的；跨文件系统时 `rename` 会返回 `EXDEV`，而高级语言封装的 move 会退化成“复制+删除”，中途断电立刻产生半残文件。
- **三层绝杀 & 死穴**：
  - **绝杀**：*只对文件调用 `fsync(fd)` 就万无一失了吗？* —— 还不够！新创建的目录项本身在父目录的 inode/data block 里，断电后可能出现文件内容刷盘了但目录里找不到文件名；严格持久化还需对**父目录 `open(dir)` 调用 `fsync(dir_fd)`**。

#### Q7. Watchdog & Anti-False-Liveness（看门狗与防假活）
- **首问**：为什么不能专门开一个独立线程，每 10ms 只管往 M7 发心跳包？
- **一层答法**：那叫**假活（False Liveness）**！如果主仲裁线程或安全护栏早已死锁卡死，独立喂狗线程还在欢快地发包，M7 以为 A 核健康，车就会带着最后一条旧速度一直撞墙。
- **二层追问**：*把“仲裁 + 护栏 + 发包”合进同一个 `step()` 循环消灭了假活，但又带来了什么新风险？*
  - **答法**：`step()` 路径上任何一次阻塞（哪怕只是写 1ms 黑匣子日志触发内核脏页卡顿、或等一个阻塞式 CAN 发送）都会直接拉偏整个控制周期甚至误触发看门狗！这反过来倒逼我们必须把重 IO 和视觉全隔离出 `RT-Gateway`。
- **三层绝杀 & 死穴**：
  - **绝杀**：看门狗喂狗时间戳和 `CLEAR_FAULT` 恢复顺序必须注意什么？—— M7 `main.c` 里必须在 `CLEAR_FAULT` 时**先清零残留速度、设为 `IDLE_LOCKED`、刷新 `rx_uptime_ms`，最后才清 `veto_mask`**，否则高优先级 `ctrl_thread_fn` 恰好在中间抢占，会读到旧超时时间戳立刻二次误触发 `SAFE_STOP`！

#### Q8. Bulkhead Isolation（舱壁隔离）
- **首问**：怎么防止 10 TOPS BPU 跑大模型 OOM 或写黑匣子卡顿把实时控制搞崩？
- **一层答法**：物理分核 + 资源限额 + 静态代码红线。`RT-Gateway` 独占 Core 6-7 (`512m`) 禁绝黑匣子磁盘写盘；`AI-Perception` 关进 Core 2-5 (`3g`, `shm 512m`)；`Ops-Agent` 降为 Core 0-1 低权重 `cpu_shares=256` 独自写盘；并用 `check_all.py` AST 扫描静态拦截越界导入。
- **二层追问**：*如果视觉容器崩溃 OOM 了，黑匣子正好也在 `Ops-Agent` 写 20MB 盘，为什么不会把同在宿主机上的 `RT-Gateway` 卡住？*
  - **答法**：因为各自有独立的 `mem_limit` cgroup，OOM Killer 只在超额的 `ai-perception` cgroup 内杀进程，不殃及他人；而 `Ops-Agent` 写卡触发的 CPU 算力和脏页调度受限于 `Core 0-1` 与低 `cpu_shares`，不会抢占 `Core 6-7` 的 `SCHED_FIFO` 线程（注：极端情况下全局 VFS 锁或全局脏页比率 `dirty_ratio` 仍可能产生微弱干扰，因此需控制落盘节奏并实测验证）。

---

### 模块二：Linux 实时调度、内存与 Profiling（对齐 `case-01` 真机实证）

#### Q9. `CONFIG_PREEMPT` vs `PREEMPT_RT` 的真实差距在哪？
- **首问**：RDK X5 原生内核已经开了 `CONFIG_PREEMPT`，为什么还不能完全替代 STM32H723？
- **一层答法**：`CONFIG_PREEMPT`（抢占式内核）允许内核态大部分路径被高优先级任务抢占，但普通的 **`spinlock_t` 自旋锁依然关抢占**，且**硬件中断下半部（softirq/tasklet）与硬中断默认仍在高优内核上下文执行**，最坏延迟没有严格微秒级数学上界。
- **二层追问**：*`PREEMPT_RT` 是怎么把自旋锁变可抢占的？*
  - **答法**：`PREEMPT_RT` 把绝大多数 `spinlock_t` 底层替换成支持**优先级继承（PI）的 `rt_mutex`**（仅保留极少数底层原语为 `raw_spinlock_t`），并把绝大部分硬中断处理线程化（Threaded IRQ），使它们也能纳入实时优先级调度排序。
- **三层绝杀**：在 RDK X5 这种非 `PREEMPT_RT` 的板子上，我们的实测数据证明：即便 `cyclictest` 压到 `48 μs`，仍受 `schedutil` 动态调频、不可抢占自旋锁与外设中断干扰，所以必须把最终 `200ms` 断流急停裁判放在外部 MCU（Domain A）。

#### Q10. 你们真机做 `case-01` 时，为什么 `cyclictest` 只有 `48 μs`，`sim_mcore` 抖动却反弹到 `302 μs`？
- **首问**：讲一个你真机上遇到过最隐蔽的实时调度排障案例。
- **一层答法（黄金 STAR 故事）**：在 `RDK X5` 跑 Group 3a 对照时，明明把 `stress-ng` 关在 Core 0-5、把 `100Hz` 控制线程用 `SCHED_FIFO 80` 绑在 Core 7，`cyclictest` Max 降到了 `48 μs`，但业务线程 `max_ctrl_jitter_us` 却从 `54 μs` 突然反弹到 **`302 μs`**。
- **二层追问**：*出厂 BSP 裁剪了 `ftrace`，你怎么在没有火焰图的情况下抓到真凶的？*
  - **答法**：直接读取 `/proc/$PID/task/*/status` + `perf stat -e context-switches,cpu-migrations`。发现 `cpu-migrations` 跳升到 `13` 次，且子线程 `rx` 的 `Cpus_allowed_list` 是 `0-7`、调度策略仍是 `SCHED_OTHER`，被动抢占 `nonvoluntary_ctxt_switches` 达 6 次！
- **三层绝杀**：*`rx` 线程跑在 Core 0-5 为什么会拖累 Core 7 上的 `SCHED_FIFO 80` 线程？* —— 因为 `rx` 和 `ctrl` 共享了同一把 `pthread_mutex_t g_state_mtx`！当 `rx` 在噪音核拿到锁后被 `stress-ng` 抢占挂起，Core 7 上的高优 `ctrl` 线程在 `pthread_mutex_lock` 上死等，形成了典型的**跨核锁竞争与优先级反转**！整进程 `taskset -c 6-7` 后，抖动立刻从 `302 μs` 收敛回 `75 μs`。

#### Q11. `SCHED_FIFO` 死循环会把整台 Linux 锁死吗？
- **一层答法**：在单核或全核绑定的实时任务上死循环会饿死同核普通任务（包括 SSH），但 Linux 默认有安全兜底：`/proc/sys/kernel/sched_rt_runtime_us = 950000`（周期 `sched_rt_period_us = 1000000`），强行保证每 1 秒给非 RT 任务留出 50ms（5%）喘息窗口。
- **二层追问**：*如果我为了极致低延迟把 `sched_rt_runtime_us` 改成 `-1` 关闭限制，且真出了死循环 bug 怎么保命？*
  - **答法**：一旦关掉限制且单核/多核 `SCHED_FIFO` 死循环，SSH 和控制台全挂，只能依赖硬件 Watchdog 复位（或外部像我们一样的 M7 看门狗切断控制）；因此生产上切忌轻易设 `-1`，且只把极简确定性网关放进 `SCHED_FIFO`。

#### Q12. `mlockall(MCL_CURRENT | MCL_FUTURE)` 的原理与副作用？
- **一层答法**：把进程当前及未来所有虚拟地址页直接锁死在物理内存中，禁止内核将其换出到 Swap，并提前触发缺页把页表建好，消灭运行期 `page-fault` 引发的毫秒级毛刺（我们在 `case-01` 观测到 `page-faults` 从 63 降到 46）。
- **二层追问**：*Docker 容器默认配置下直接调 `mlockall()` 会报什么错？为什么？*
  - **答法**：极易报 `EPERM` 或 `ENOMEM`！因为普通容器不仅缺乏 `CAP_IPC_LOCK` 能力，而且默认的 `ulimits.memlock` 通常只有 `64 KB`（我们在红队审计中已发现 `docker-compose.rdkx5.yml` 漏配此项）。必须同时开 `cap_add: IPC_LOCK` 和 `ulimits.memlock: -1`，并严防实时进程动态分配大内存造成宿主物理 RAM 枯竭。

#### Q13. 空载下 `cyclictest Avg` 为什么反而比满载隔离组慢（`96 μs` vs `19 μs`）？
- **一层答法**：真实板端验证出来的经典反直觉现象：`RDK X5` 默认 CPUFreq 调频策略是 `schedutil`。空载时 A55 降频到 **`300 MHz`** 省电，内核走完唤醒路径指令耗时较长；满载开启 `FIFO + cpuset` 后 CPU 被推升至 **`1500 MHz`（5 倍主频）**，平均唤醒时间反而降到 `19 μs`！
- **二层追问**：*那实时生产环境怎么消除 `300 ↔ 1500 MHz` 升频抖动？*
  - **答法**：把实时隔离核（Core 6-7）的调频策略切为 `performance`（锁死最高频），代价是待机功耗与静态温度小幅上升（我们实测记录过温度随负载 `38.7°C → 47.2°C`）。

#### Q14. `SocketCAN` 非阻塞 `BlockingIOError` 坑是怎么回事？
- **一层答法**：在 Python `socket` 里，`settimeout(0.0)` 并不是“等 0 秒报 `TimeoutError`”，而是底层将文件描述符设为 `O_NONBLOCK`！当内核接收队列为空时，`recv()` 在 Linux 下返回 `-1` 并置 `errno = EAGAIN (11)`，Python 把它映射成 `BlockingIOError` 而非 `TimeoutError`。
- **二层追问**：*为什么在 Windows Mock 跑 30 遍没测出来，一上 `RDK X5 vcan0` 就炸？*
  - **答法**：纯软 Mock 队列接口只按自己约定的异常分支抛错，只有真实走过 Linux `PF_CAN` 内核套接字状态机才能暴露这种系统调用语义差异。这也证明了为什么 `vcan0` 真机沙盒测试不可替代。

#### Q15. `PTHREAD_PRIO_INHERIT` 和无锁队列怎么彻底解决 `g_state_mtx` 竞争？
- **一层答法**：除了绑核到同一核集群外，有两级彻底解法：① 初始化互斥锁属性时开启 `pthread_mutexattr_setprotocol(&attr, PTHREAD_PRIO_INHERIT)`，当高优 `ctrl` 等待低优 `rx` 持有的锁时，内核临时把 `rx` 优先级抬升到 80 防中间优先级抢占；② 最干净的根治是用 **SPSC（单生产者单消费者）无锁环形队列 / Double Buffer + 原子指针**，彻底消灭锁本身！

---

### 模块三：Zephyr RTOS、Cortex-M7 硬件底层与 MCUboot（对齐 `M1.2`）

#### Q16. Zephyr 的 `DeviceTree + Kconfig + SYS_INIT` 相比传统 STM32 HAL 优缺点在哪？
- **一层答法**：DeviceTree 描述硬件拓扑和引脚、Kconfig 控制功能开关、`SYS_INIT` 编译期排好驱动初始化链进 `main()` 前自动运行，让业务代码 `main.c` 脱离特定板卡。
- **二层追问**：*既然一切编译期静态展开零运行开销，为什么车厂还是有很多人吐槽 Zephyr 难调？*
  - **答法**：调试链路变深——错一个引脚或时钟往往不会在 C 源码报错，而是报错在生成的宏或 `device_is_ready()` 返回 false，排障必须直接查最终合成的 `build/zephyr/zephyr.dts` 与 `.config`。

#### Q17. Zephyr `Zbus` 底层怎么做到零 `malloc` 且支持多优先级并发？
- **一层答法**：`ZBUS_CHAN_DEFINE` 在编译期通过链接器段（Iterable Sections）把通道元数据、消息缓冲和观察者列表全部静态分配在 `.rodata` 和 `.bss` 中；读写默认通过内部信号量/自旋保护完成整块结构体的安全拷贝（支持超时参数防止死等）。
- **二层追问**：*如果高优 `Thread_Ctrl` 正在调 `zbus_chan_read(..., K_MSEC(2))`，刚好遇到低优线程在通道内拿锁，有优先级反转吗？*
  - **答法**：`Zbus` 内部通道互斥量默认使用 `k_sem`（二值信号量）做排他，注意 **`k_sem` 不带优先级继承**，而 `k_mutex` 才带 PI！因此必须确保 `Zbus` 通道只放几十字节小结构体且绝不在 `Zbus` 回调（Listener）里做耗时/阻塞操作（否则阻塞在发布者线程里）。

#### Q18. Cortex-M7 开启 L1 D-Cache 后，DMA 为什么会读到旧数据或踩坏新数据？
- **一层答法（必考硬件底层题）**：DMA 控制器直接绕过 CPU Core 的 L1 D-Cache 读写物理 SRAM。若某块区域启用了 Write-Back D-Cache：① DMA 把新数据写进 RAM，CPU 命中 Cache 里残留的旧副本，读到“陈旧数据”；② CPU 改过同区域的另一半并标记 Dirty，DMA 写完后刚好发生 Cache 行替换（Eviction），把 Dirty 行写回 RAM，直接覆盖掉刚收到的 DMA 数据！
- **二层追问**：*怎么解决？3 种方案的 Trade-off 是什么？*
  - **答法**：① **软件维护**：TX 前 `Clean`、RX 后 `Invalidate`，但缓冲区必须按 M7 的 **32 字节 Cache Line 严格对齐**，否则会把同 Line 上邻近变量一起作废；② **MPU Non-Cacheable**：用 1 个 MPU Region 将 DMA 区设为不缓存（牺牲该区 CPU 读写加速，消耗珍贵的 16 个 MPU 表项之一）；③ **放 DTCM**：核心控制数据放 `128KB DTCM` 直连内核无 Cache，外设 DMA 缓冲区放在 MPU Non-Cacheable 的 `AXI SRAM`。

#### Q19. Cortex-M7 的 `ITCM / DTCM` 到底强在哪？能把整个 1MB 代码全放进去吗？
- **一层答法**：ITCM/DTCM 是紧耦合内存，以 CPU 同频（550MHz）零等待周期访问、不走 Cache 且**永不发生 Cache Miss 尾延迟**，非常适合放 `100Hz` 控制环 ISR 与关键状态机。不能全放，因为 STM32H723 的 `ITCM` 只有 `64KB`、`DTCM` 只有 `128KB`，且通用 DMA1/2 通常不能直接访问 TCM。

#### Q20. 为什么 `STM32H723` 的 `MCUboot` 分区必须 `128KB` 对齐？如果用 `NUCLEO-G474` 会有什么区别？
- **一层答法**：Flash 只能按页/扇区擦除后才能写 0；STM32H723 内部 Flash 最小擦除扇区就是 **128KB**（`0x20000`），如果分区没对齐，擦除 `slot1` 的末尾会直接把旁边 `storage` 分区的配置或校准数据一并擦飞！
- **二层追问**：*如果新固件本身写错了 CAN 波特率连不上 A 核，怎么确保它不会自己把自己确认掉导致变砖？*
  - **答法**：见 `ADR-0003` 两阶段门禁：绝不在 `main()` 一开机就调 `boot_write_img_confirmed()`，必须进入 `BOOT_PENDING` 后收到 A 核合法 CRC16 握手帧才永久确认；否则看门狗复位后 `MCUboot` 检测 `image_ok != 1`，自动 `revert` 回旧 Golden Image。

#### Q21. Zephyr 硬件 ISR 里到底哪些 API 绝对不能调？
- **一层答法**：绝对禁止任何可能休眠阻塞的 API（如 `k_msleep`、`k_mutex_lock(..., K_FOREVER)`）、动态内存分配（`k_malloc`）以及直接 `printk` 串口同步刷写或重 CRC 计算；ISR 只允许 `k_msgq_put(..., K_NO_WAIT)`、`k_sem_give()` 或原子标志置位。

---

### 模块四：CAN-FD 总线、物理层与车规扩展

#### Q22. 为什么跨芯片主总线选 CAN-FD 而不是板上直接插一根网线跑 Ethernet + DDS？
- **一层答法**：CAN-FD 靠 11-bit ID 做**硬件非破坏性逐位仲裁**（高优急停帧物理层抢占管理帧），配合 MCU FDCAN 硬件滤波器几乎零 CPU/RAM 开销；而把 LwIP/TCP/IP + DDS 塞进 M7 会耗尽宝贵 RAM 并引入中断协议栈抖动。同时我们保留了百兆以太网口作为未来 Zonal 双总线演进槽（CAN-FD 跑实时安全 + Ethernet 跑高速 OTA）。

#### Q23. 为什么 `1Mbps` 经典 CAN 能通，一开 `5Mbps` CAN-FD BRS 就疯狂报错帧甚至 Bus-Off？
- **一层答法（真机排障高频题）**：主要 4 个物理与时钟原因：① 误用了不支持 5Mbps 的经典收发器（如 `TJA1050/SN65HVD230`）；② 总线两端缺少双 `120Ω` 终端电阻（并联应为 `60Ω`）导致 5Mbps 高速边沿信号反射；③ 外设时钟没选好导致数据段分频误差（所以我们专门配置 `PLL2_Q = 80MHz` 整除 1M 和 5M）；④ 收发器环路延迟（Loop Delay）过大未开启 TDC（Transceiver Delay Compensation）。

#### Q24. 你们预留的 `E2E`、`UDS`、`SecOC`、`NM` 车规槽位分别防什么故障？
- **一层答法**：① **E2E**（`Alive Counter` + `Data ID` + CRC）：防链路冻结一直发同一帧旧数据、丢包、乱序；② **UDS-DTC**：Flash 快照冻结帧记录（出事一瞬间的电压/温度/故障码），方便事后返修排障；③ **SecOC**（截断 HMAC + Freshness Value）：对 `OTA_BEGIN`/`CLEAR_FAULT` 等高危命令防伪造重放；④ **NM（网络管理）**：多节点协同睡眠与唤醒防亏电。

---

### 模块五：GPU Profiling、端侧压缩与世界模型系统（对齐 Colab 实战）

#### Q25. 为什么在 Colab L4 上开 `BF16` 混合精度，训练速度反而比 `FP32` 慢（`80.8ms → 94.3ms`），开 `torch.compile` 才提速到 `57.6ms`？
- **一层答法（必杀实测题）**：因为网络本身很轻量（~44 万参数），瓶颈不在 Tensor Core 浮点算力，而在 **Kernel Launch 开销与内存带宽（Memory/Launch-bound）**。单纯打开 `autocast(bf16)` 会在算子之间插入大量 `fp32 ↔ bf16` 类型转换小 Kernel，CPU 派单耗时反而超过计算收益；启用 `torch.compile` 后，Triton 把整组卷积/BN/激活/转换**融合成单个大 Kernel**，既消除了 Launch 空洞，又避免了中间结果反复写回显存，速度提升 **1.64x** 的同时显存暴降 **74%**！

#### Q26. `nvidia-smi` 显示 GPU 利用率 `95%`，就代表显卡吃满了吗？怎么按系统工程师标准做 Profiling？
- **一层答法**：绝对不代表！`nvidia-smi` 的 `GPU-Util` 只统计采样窗口内“有没有任意 CUDA Kernel 在跑”，哪怕只有一个极小的碎片算子或者在等显存搬运也会显示 95%。
- **二层追问**：*那用什么工具定位真实瓶颈？*
  - **答法**：用 `torch.profiler` 抓 3 个 step 导出 Chrome Trace 在 **Perfetto UI** 看时间线（或 `nsys`）：① 看 CUDA Stream 泳道有没有大段空白（往往是 DataLoader CPU 瓶颈或网络磁盘挂载 IO 阻塞）；② 看 CPU 泳道有没有高频 `cudaStreamSynchronize`（代码中不小心写了 `.item()` / `print(loss)` 制造了 **Sync Bubble**）；③ 看是不是全是几微秒的碎 Kernel（需要算子融合 / `fused=True` 优化器）。

#### Q27. 在 RDK X5 这类边缘 NPU 上做剪枝，为什么非结构化剪枝没用？如何做真正能提速的剪枝？
- **一层答法**：非结构化剪枝只是把部分权重置 `0`，张量矩阵维数一点没缩，在普通稠密硬件（BPU/多数 NPU）上乘法照算、带宽照占，实际 **0 加速**；只有**结构化剪枝**（如我们用 L1 通道重要性物理裁剪 `[32,64,128,256] → [16,32,64,128]`，或复杂网络用 `torch-pruning / DepGraph` 同步裁剪残差支路）才会实打实缩小矩阵与访存，再配合微调恢复和 **QAT（量化感知训练）** 导出静态 `ONNX (opset 13)` 编译进 BPU。

#### Q28. 你们选 JEPA 世界模型而不选像素 Diffusion 的系统级理由是什么？如何防表征坍塌？
- **一层答法**：端侧 10 TOPS BPU 算力与 `3GB` 容器内存无法承受多步像素去噪扩散；JEPA 彻底抛弃像素 Decoder，只在语义潜空间预测下一帧特征，把算力全花在几何与动力学上。
- **二层追问**：*不重建像素，怎么防止编码器偷懒把所有图全输出成 `0`（表征坍塌）？*
  - **答法**：双保险：① 冻结云端 `DINOv2` 语义老师做特征蒸馏锚定特征空间；② 加 **VICReg 方差正则**强制潜空间各维度标准差 `std >= 1.0`，并在训练中实时监控 `Latent Std`（V1 实测从 `0.311` 拉起并稳在 `1.04`）与反事实动作探针防止 `Action Collapse`。

#### Q29. 为什么纯单目视觉世界模型算不准距离？你在 V1 上复现出了什么现象？
- **一层答法**：单目透视投影在物理上丢失尺度（近小物体与远大物体像素成像等价），只能猜相对深度。我们在 V1 实测中看到：即使动力学误差降到 `0.0826`，由于全局池化拍扁空间坐标 + 短视规划 + 缺少硬几何防线，闭环 MPC 照样连续撞墙 42 次！因此上车必须结合 `RDK GS130W` 双目计算真实米制深度（RGB-D 或 2D Metric BEV），并由 L1 `LocalSafetyShield` 与 L0 M7 握有物理一票否决权。

#### Q30. 怎么看待和避免现在行业里反感的“AI 生成纯软演示项目”？
- **一层答法（定调收官题）**：我把仓库严格划分了 **Harness 与反催眠约束**：① `protocol.json` 唯一契约 + `check_all.py` 一键机械门禁拦截第三方依赖与跨容器越权导入；② 禁止堆砌纯软前端，全力冲刺真机可复现数据（例如 `RDK X5` `cyclictest`、`perf`、`SocketCAN` 真机捉虫实证、以及后续 `STM32H723` 逻辑分析仪波形与 BPU 击杀故障黑匣子回放）；③ 文档与代码审查把注释视作不可信声明，所有技术选型均明确写清 **Trade-off 与推翻条件**。
