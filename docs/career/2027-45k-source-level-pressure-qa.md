# 2027 45k+ 大厂 OS / RTOS / 具身系统层源码级与寄存器级压力面押题库（Q1–Q56）

> **适用目标**：具身智能 / 机器人软件系统层（Linux/C++/中间件）、大厂 OS/RTOS 内核研发、外企芯片与车控系统架构岗（目标薪资 40k~45k+）。  
> **编写铁律**：本题库 **56 道独立压力题**全部锚定本仓真实源码行号、寄存器位域、Linux 内核机制与真机实测数据（`RDK X5` `case-01`、`NUCLEO-H723ZG`、`model-lab` 与 `2026-12-13` 四视角联审发现），绝不编造未实测的 `M1.2/M2` 波形数据。

---

## 模块一：车规 MCU / NXP 数字钥匙背景迁移与跨层防线（Q1–Q10）

### Q1. AUTOSAR MCAL/RTE 与 Zephyr DeviceTree/`SYS_INIT`/`Zbus` 的底层映射与本质差异？
- **首问**：你之前做车规 NXP MCU（数字钥匙），转到 Zephyr RTOS 后，AUTOSAR 的 MCAL/BSW/RTE 和 Zephyr 架构在内存与调度实现上到底差在哪？
- **连环追问**：
  1. *`ZBUS_CHAN_DEFINE` 为什么说零 `malloc`？它的通道元数据和观察者列表在 ELF 的哪个段？*
  2. *AUTOSAR RTE 的 Sender-Receiver 通信如果是跨核或跨 OsApplication，和 Zephyr `Zbus` 在优先级反转上有什么异同？*
- **源码/寄存器级机理与答法**：
  - **初始化链**：AUTOSAR 靠静态生成 `EcuM` + `BswM` 初始化调用序列；Zephyr 靠 **DeviceTree (`nucleo_h723zg.overlay`) 编译期宏展开 + `Kconfig` 裁剪 + `SYS_INIT(fn, LEVEL, prio)`**，利用链接器脚本收集各驱动初始化函数指针到有序段中，按 `PRE_KERNEL_1 -> PRE_KERNEL_2 -> POST_KERNEL` 在进入 `main()` 前自动执行。
  - **RTE vs Zbus**：`ZBUS_CHAN_DEFINE`（`firmware-zephyr/src/main.c:45-60`）通过 GCC `__attribute__((section(...)))`（`STRUCT_SECTION_ITERABLE`）把通道结构体静态分配在 `.rodata`/`.bss`，零堆分配；通道数据靠内部二值信号量 `k_sem`（注意：默认不带优先级继承 PI！）保护 `memcpy`。
- **Design Trade-off**：
  - *选型*：选用 Zephyr `Zbus` 而非自研环形缓冲或硬编码全局结构体；*代价*：`Zbus` 默认二值信号量无 PI，且 Listener 回调运行在发布者上下文不能阻塞（我们在 `2026-12-13` 审计中捕获了 `main.c:145-172` 非原子 RMW 竞态，需配合 `k_mutex` 或单写者收口）；*推翻条件*：若跨核扩展到双核异构共享内存（如 STM32H745 M7+M4），需引入 `OpenAMP/RPMsg` 替代单核 `Zbus`。
- **反杀话术 & 死穴**：突出“从车规静态确定性思维迁移到开源生态，我能把 `Zbus` 直接看透到链接器段和 `k_sem` 抢占隐患”；死穴是把 `Zbus` 说成“无锁消息队列”（这正是 `main.c:7` 的典型 `STALE_COMMENT` 错觉）。

### Q2. NXP FlexCAN 与 STM32H7 FDCAN 在硬件架构与 Message RAM 管理上有什么差异？
- **首问**：你在 NXP 车规芯片上用过 FlexCAN，切换到 STM32H723 的 FDCAN，驱动层最需要注意的硬件差异是什么？
- **连环追问**：
  1. *STM32H7 的 FDCAN 为什么有专门的 10KB Message RAM（`0x4000AC00`）？配置错了会出什么问题？*
  2. *如果总线突然涌入 1000fps 的未知 ID 帧，怎么避免把 Bus 线程打满？*
- **源码/寄存器级机理与答法**：
  - NXP FlexCAN 通常按独立的 Message Buffer (MB) 槽位或增强型 Rx FIFO 分配控制寄存器；STM32H7 采用 Bosch M_TTCAN 核，多个 FDCAN 实例共享一块 **10KB SRAM（Message RAM）**，通过 `FDCAN_SIDFC`（标准 ID 滤波表基址）、`FDCAN_RXF0C`（RX FIFO0 基址与深度）、`FDCAN_TXBC`（TX FIFO/Queue 基址，STM32H723 TX FIFO 仅 **3 级硬件槽位**，见 `main.c:129` 潜在丢包风险）划定指针偏移。
  - 若 `main.c:297` 在 `can_add_rx_filter_msgq`（`315` 行）之前就 `can_start()`，会导致未配置 `SIDFC` 滤波器窗口内丢失首帧（四路联审新捕获缺陷）。
- **反杀话术 & 死穴**：结合 `main.c:302-316` 展示硬件滤波器直接按 `CAN_STD_ID_MASK` 硬件丢弃无关帧、保护 `Thread_Bus` 不被未知 ID 风暴唤醒；死穴是答不出 STM32H7 FDCAN 共享 Message RAM 和 TX 槽位限制。

### Q3. 车规 SecOC（安全车载通信）与 UDS/DTC 思想如何迁移到机器人 `0x301/0x302` 管理通道？
- **首问**：数字钥匙系统里极度看重防重放与安全诊断，你们机器人里 `0x301 CLEAR_FAULT` 和 `OTA_BEGIN` 如果被黑客或错乱进程重放怎么办？
- **连环追问**：
  1. *为什么 `main.c:239-262` 目前的 `CLEAR_FAULT` 实现存在严重安全漏洞？*
  2. *机器人为什么不直接照搬完整 AUTOSAR SecOC？*
- **源码/寄存器级机理与答法**：
  - 核验 `main.c:239-262`（红队 `FW-P1-1`）：当前代码收到一条 `CLEAR_FAULT` 就**无条件把 `veto_mask` 全清零**，即使硬件急停 `ESTOP_HW` 或 `OVERCURRENT` 物理故障依然存在也会被远程强行抹除！必须分级清理（仅清软件可恢复位 `HEARTBEAT_TIMEOUT | CRC_ERROR_BURST`，并先复核硬件引脚状态）。
  - 迁移数字钥匙 **SecOC（截断 CMAC + Freshness Value 单调计数器）** 思想：在 `SYS_MGMT_REQ` 的 `48B payload` 与 `seq_id` 中可无缝引入抗重放单调计数与 HMAC-SHA256 截断认证；UDS DTC 思想则落进 `storage_partition (128KB @ 0xe0000)` 的 Zephyr NVS 冻结帧中。
- **Design Trade-off**：P0/M1.2 阶段在高频 `100Hz` 的 `0x101` 上仅用 `CRC-16/CCITT`（省算力、微秒级）而不上对称加密 MAC，仅对低频高危 `0x301 (CLEAR_FAULT/OTA)` 预留 `SecOC` 鉴权槽位；推翻条件：当机器人接入不可信公网无线桥接直接暴露 CAN 接口时，必须强制启用 `0x301` 硬件加密验签。

### Q4. 车规 AUTOSAR E2E Profile 保护与你们 `protocol.json` + `CRC-16` 有什么差距？
- **首问**：你们跨核用 `CRC-16/CCITT-FALSE`（`omni_proto.h:135`），但如果通信链路“冻帧”（一直重发最后一帧合法 `0x101`，CRC 完全正确），M 核怎么识别？
- **连环追问**：*CAN-FD 物理层硬件已经有 CRC-17/CRC-21 了，为什么还要在应用层 `omni_proto.h` 再算一次软件 `CRC-16`？*
- **源码/寄存器级机理与答法**：
  - **两层含义**：① 物理层 CAN-FD CRC 只保护**两颗收发器芯片之间的差分线**，保护不了**A 核网关内存踩踏、SocketCAN 队列截断或双端代码版本漂移**（如 `struct` 改了一个字段未重新生成）；② 针对“冻帧攻击/驱动卡死重复发同一包”，车规 E2E 的核心是 **`Alive Counter (seq_id)` + `Data ID` + `CRC`**——目前 `main.c` 的 `last_seq` 只用于回填 `echo_cmd_seq` 算 RTT（`90` 行），尚未校验 `seq_id` 连续单调递增防冻帧，这是我从车规 E2E 视角规划的下一步加固点。
- **反杀话术 & 死穴**：直接给出 `omni_crc16_ccitt`（多项式 `0x1021`、初值 `0xFFFF`）和 `protocol.json` 单一真理源防漂移实证；死穴是说“CAN 硬件自带 CRC 所以不需要软件 CRC”。

### Q5. 车规双 Bank A/B Flash 无感切换 vs STM32H723 `128KB` 扇区 + `MCUboot swap-move` 容量陷阱？
- **首问**：NXP S32K/Aurix 很多支持硬件 A/B Bank Swap（改个寄存器就能切区），你们在 `STM32H723` 上用 `MCUboot swap-move` 有什么物理限制和隐蔽坑？
- **连环追问**：*你们 `nucleo_h723zg.overlay` 给 `slot0` 和 `slot1` 各分了 `384KB`，你的固件最大能编译到多少 KB？*
- **源码/寄存器级机理与答法**：
  - **高频绝杀纠偏**：很多人以为 `384KB` 槽位就能装 `~380KB` 固件（我们早期 `ADR-0003:16` 也曾这样误写），这是错的！`STM32H723` Flash 擦除最小粒度是 **128KB**（`0x20000`），`384KB` 等于 3 个扇区。`MCUboot` 在无独立 `scratch` 分区采用 `SWAP_USING_MOVE` 算法时，必须预留 **1 个物理扇区（128KB）做搬移腾挪中继**，再减去 `MCUboot` header 与末尾 swap status/trailer（约 4KB），**单槽真实可用应用上限只有 `~252KB`**！
  - 此外，STM32H723 是单 Bank 架构（或即便双 Bank 模式下擦写也受 `FLASH_CR` 阻塞），写入 `slot1` 期间若同 Bank 取指会产生总线 stall，因此规定 OTA 写 Flash 仅在 `IDLE_LOCKED` 态触发。
- **反杀话术 & 死穴**：直接算清 `384KB - 128KB - 4KB ≈ 252KB` 的物理扇区账本，这是只有真正啃过 `MCUboot` 底层状态机和 Flash 扇区表的人才能答出来的杀手锏。

### Q6. 数字钥匙 BLE/UWB 测距时间窗口抖动如何启发机器人 `LocalSafetyShield` 的过期 Fail-Closed？
- **首问**：数字钥匙做 BLE RSSI/UWB 测距和机器人视觉障碍物测距看似完全不搭边，你怎么把前者经验复用过来的？
- **连环追问**：*如果感知节点刚好在 `499ms` 时发来一帧障碍物距离 `2.5m`，随后感知容器 OOM 死了，这 `500ms` 窗口内车还在以 `0.8m/s` 前冲怎么办？*
- **源码/寄存器级机理与答法**：
  - 在数字钥匙 UWB TOF 测距中，NLOS 多径遮挡或射频丢包会导致测距时间戳滞后与异常尖峰，工程上必须做**窗口有效性门控 + 置信度降权 + 丢包收敛到锁门（Fail-Closed）**。
  - 迁移到 `edge-ros2/omni_gateway/safety_shield.py`：除 `obs_timeout_ms=500`、时钟倒退拦截（`140` 行 `now_ms < obs.updated_at_ms`）和 `NaN` 门卫外，我们在审计中发现 `confidence` 字段在 `134-165` 行竟被忽略（`GW-P1-2`），且 1D `min_dist_m` 无法应付迎面高速来车；因此我们在 `model-lab/tools/cbf_safety_filter.py` 引入了考虑障碍物速度 `(vx_obs, vy_obs)` 的 **2D ZCBF** 前向护栏。

### Q7. 车规硬件问答式看门狗（如 SBC FS26）与 OmniEdge 双级防假活看门狗？
- **首问**：车载芯片常用带 SPI 问答挑战（Challenger-Response）的外部 SBC 看门狗，你们 `OmniEdge` 怎么保证 A 核和 M 核不会双双“假活”？
- **连环追问**：*如果 A 核的独立心跳线程还在发 `0x101`，但仲裁线程死锁了怎么办？如果 M 核的 `ctrl_thread_fn` 自己卡死或被协作线程饿死呢？*
- **源码/寄存器级机理与答法**：
  - **A 核防假活**：`RTGatewayCore.step()`（`gateway_core.py:93-184`）把“读遥测 → 租约仲裁 → 安全护栏 → 组帧发送 `0x101`”强制收口在同一线程同一节拍内，一旦 `step()` 阻塞，心跳自然断流，M 核 `200ms` 硬拉 `SAFE_STOP`（策略 Y）。
  - **M 核防假活**：我们在红队审计 `FW-P1-5` 捕获到 `prj.conf:13` 的 `CONFIG_THREAD_ANALYZER_AUTO=y` 运行在协作优先级 `sysworkq (<0)` 上，会逆向阻塞 `prio=2` 的 `ctrl_tid`；修复方案是关闭自动分析器并开启 STM32 片上独立看门狗 **`IWDG`（由独立 `32kHz LSI` RC 振荡器驱动，即使主 PLL 停振仍能复位）**，且规定仅由 `ctrl_tid` 每次健康走完 `100Hz` 状态机闭环末尾才喂一次 `IWDG`。

### Q8. 车载 CAN-FD 物理层：`1Mbps` 正常但 `5Mbps BRS` 必 Bus-Off 的 4 大底层元凶？
- **首问**：真机对接 `NUCLEO-H723ZG` 和 `RDK X5 (TCAN4550)` 时，如果出现 `1Mbps` 握手全绿、一发 `64B 5Mbps BRS` 帧瞬间 `TEC/REC` 飙到 `255` 进 Bus-Off，你怎么排查？
- **答法**：按物理层到控制器寄存器 4 步排查：① 核查收发器芯片是否支持 `5Mbps`（禁用经典 `TJA1050`/`SN65HVD230`，必用 `TJA1044`/`TCAN1044`）；② 断电测 `CANH-CANL` 并联终端阻值必须在 **`55Ω~65Ω`**（双 `120Ω` 并联）且三方共地 `GND`；③ 核对 `PLL2_Q = 80MHz` 整除 `1M/5M`，确认 `FDCAN_DBTP` 采样点为 `75%`（`DTSEG1/DTSEG2`）；④ 检查 `FDCAN_DBTP.TDC=1` 与 `FDCAN_TDCR.TDCO` **收发器延迟补偿（Transceiver Delay Compensation）**——`5Mbps` 单 bit 仅 `200ns`，普通收发器环路延迟就达 `120~180ns`，不开 `TDC` 次级采样点（SSP）必采样错位！

### Q9. 如何诚实回应车规功能安全（ASIL-B/D / ISO 13849 PLd）与无硬件 STO 载板下的软件安全边界？
- **首问**：你没有双通道硬件继电器 STO/SBC 安全载板，敢不敢宣称这套底座满足 `ISO 13849 PLd` 或 `ASIL-B`？
- **答法（极高分工程诚实度）**：**绝对不能宣称满足物理 `PLd/ASIL-B`**！功能安全认证要求硬件冗余诊断覆盖率（DC）、硬件独立安全通路（如双路 MOS/继电器 STO 切断动力电）及经认证的编译器工具链。我们当前在软件层落地了**同源架构原则**（安全权威下沉至独立 MCU、单调看门狗、Fail-Closed 门禁、`BOOT_PENDING` 两阶段回滚、`Safety Veto` 不可篡改位图），同时在 `docs/kb/06-current-hardware-landing-playbook.md:27` 明确划清红线：待接入硬件双路 STO 与电源监控芯片后才具备硬件安全闭环条件。

### Q10. 车载下电时序（KL15/NM 睡眠）如何迁移到机器人的双轨掉电黑匣子落盘？
- **首问**：`Ops-Agent` 平时把前 30s 数据放内存里，如果机器人在野外直接被撞断电源怎么办？
- **答法**：借鉴车载节点网络管理（NM）下电序列：在 [ADR-0003](../adr/0003-open-tradeoffs-proposal.md#L30-L43) 中设计了**物理双电源轨 + `PRE_SHUTDOWN / SHUTDOWN_ACK` 握手协议**——M7 `Thread_Pwr` 监测动力轨欠压时立即拉高/保持算力轨延时供电 `15s` 并切 `SAFE_STOP`，通过 `0x301 PRE_SHUTDOWN` 通知 `Ops-Agent` 调用 `flush_pending()` 执行 `fsync + os.replace` 落盘，收到 `SHUTDOWN_ACK` 后才切断算力轨（若遇到极罕见整机核心电容直接击穿或 Kernel Panic，则是为了保护 TF 卡寿命与避免常态写卡 IO 抖动而做的显式 Trade-off）。

---

## 模块二：OS / Linux 实时内核源码与调度实证（Q11–Q22）

### Q11. 深度拆解 `RDK X5` `cyclictest 3098μs → 48μs` 的内核调度全路径源码机理！
- **首问**：你在 `RDK X5` 上把 100Hz 定时唤醒尾延迟从 `3098μs` 压到 `48μs`，这中间 Linux 内核从定时器中断到线程跑上 CPU 到底走了哪些函数？为什么 `SCHED_OTHER` 会拖到 3ms？
- **连环追问**：
  1. *`hrtimer` 到期唤醒线程时，是在中断上下文直接做上下文切换吗？*
  2. *`SCHED_FIFO` 是用红黑树找下一个任务的吗？时间复杂度是多少？*
- **内核源码级答法**：
  1. **唤醒路径**：硬件通用定时器（ARM Generic Timer）触发 IRQ → `hrtimer_interrupt()` → `__hrtimer_run_queues()` → `hrtimer_wakeup()` → `wake_up_process()` → `try_to_wake_up (ttwu)` → 核间中断 `RESCHEDULE_IPI` 或本地设 `TIF_NEED_RESCHED`。**中断返回前（`CONFIG_PREEMPT=y` 下）或 `schedule()` 时机**才发生上下文切换。
  2. **`3098μs` 根因**：`SCHED_OTHER` 属于 **CFS（`kernel/sched/fair.c`）**，按虚拟运行时间 `vruntime` 插入红黑树（$O(\log N)$）。8 核满载 `stress-ng` 时，每个核的 CFS `rq` 队列都在跑计算密集任务，刚醒来的线程虽然可能因为睡眠得到 `vruntime` 补偿，但仍受 **`sched_latency_ns` / `sched_min_granularity_ns`**、`CONFIG_HZ=100` 滴答抢占粒度以及跨核负载均衡迁移（`cpu-migrations=4`）和缺页中断（`page-faults=63`）影响，拖出 **`3098μs`** 长尾。
  3. **`48μs` 根因**：`SCHED_FIFO` 属于 **RT 调度类（`kernel/sched/rt.c`）**，维护 100 级优先级位图队列 `struct rt_prio_array`（`bitmap` + 链表），通过 `sched_find_first_bit()` **$O(1)$** 找到最高优先级线程并置位抢占，叠加 `cpuset (Core 6-7)` 隔离 CFS 干扰与 `mlockall` 消除缺页，尾延迟直接压降 **64.5 倍**！

### Q12. `CONFIG_PREEMPT` 与 `PREEMPT_RT` 的内核源码级本质鸿沟在哪？
- **首问**：既然 `RDK X5` 是 `Linux 6.1.83 #1 SMP PREEMPT`，有内核抢占了，为什么还要强调它不是硬实时、不能替代 `STM32H723`？
- **连环追问**：*`PREEMPT_RT` 补丁到底改了内核哪 3 块最核心的代码？它也有抢占不了的地方吗？*
- **内核源码级答法**：
  - `CONFIG_PREEMPT` 下，只要持有普通 **`spinlock_t`（`preempt_disable()`）**、处于 **硬中断（Hard IRQ）** 或 **软中断（`softirq` / `NET_RX` / `TIMER`）** 上下文，最高优先级的 `SCHED_FIFO 99` 线程也**绝对无法抢占**！遇到网卡/USB/eMMC 驱动长临界区就会产生几百微秒到毫秒级不可预测毛刺。
  - `PREEMPT_RT` 核心改造 3 件套：① 将绝大多数 `spinlock_t` 底层替换为支持优先级继承的 **`rt_mutex`**（允许睡眠和被抢占）；② 强制将硬件中断处理函数线程化（**Threaded IRQ**，`irq_thread`，可赋予 `SCHED_FIFO` 优先级）；③ 将 `softirq` 迁入按线程优先级调度的上下文执行。但即便在 `PREEMPT_RT` 下，`raw_spinlock_t`（调度器内部锁、中断控制器锁）和极简硬中断顶半部仍关中断。

### Q13. `/proc/sys/kernel/sched_rt_runtime_us = 950000` 触发的 RT 节流机制与防死机权衡？
- **首问**：如果一个 `SCHED_FIFO 80` 线程写了个 `while(1)` 死循环，RDK X5 会直接卡死吗？
- **连环追问**：*`sched_rt_runtime_us` 设成 `-1` 会怎样？在你们 `case-01` 实测里为什么保留 `950000`？*
- **内核源码级答法**：
  - 对应内核 `kernel/sched/rt.c` 的 **RT Bandwidth Throttling**机制：在每个周期 `sched_rt_period_us`（默认 `1,000,000 μs = 1s`）内，所有 RT 线程累计最多占用 `sched_rt_runtime_us`（默认 `950,000 μs = 950ms`）。一旦耗尽，`rt_rq->rt_throttled = 1`，内核强制挂起 RT 调度器 **50ms**，把 CPU 让给 `SCHED_OTHER`（保证 SSH、watchdogd、systemd 不会饿死）。
  - **Design Trade-off**：保留 `950000` 换来永不因为单核 bug 彻底失联变砖，代价是极端高算力 RT 任务每 1 秒可能遭遇一次 50ms 强制让步（我们 100Hz 网关每次运行不到 1ms，远低于 95% 门限，零感知）；如果改成 `-1` 关掉节流且发生死循环，整机连 Ctrl+C 都发不进去，只能硬拔电。

### Q14. `mm/mlock.c` 底层源码解析：为什么 `CAP_IPC_LOCK` 会直接绕过 `RLIMIT_MEMLOCK`？
- **首问**：`docker-compose.rdkx5.yml:18` 注释写 `SYS_NICE` 允许 `mlockall`，这是错的；但有人说只要加 `cap_add: IPC_LOCK` 和 `ulimits.memlock: 256m` 就行，这句话在内核源码里对吗？
- **连环追问**：*`mlockall(MCL_CURRENT | MCL_FUTURE)` 到底在内核里干了什么？为什么能把 `page-faults` 从 63 压到 46？*
- **内核源码级答法**：
  - **核心纠偏（四视角联审捕获）**：查看 Linux 内核 `mm/mlock.c` 中的 `can_do_mlock()` / `do_mlock()` 源码：`if (!capable(CAP_IPC_LOCK) && lock_limit == 0) return -EPERM;` 且校验配额时 **`if (capable(CAP_IPC_LOCK))` 会直接跳过 `RLIMIT_MEMLOCK` 上限检查**！也就是说，一旦容器拿了 `CAP_IPC_LOCK`，它想锁 8GB 物理内存就能锁 8GB（除非被 cgroup `mem_limit` 拦截），你配的 `ulimits.memlock` 对它形同虚设！更精细的做法是：若非 root 进程或可仅靠有界 `ulimits.memlock: 268435456 (256m)` 授权，不必盲目授 `CAP_IPC_LOCK`；若因容器内 UID=0 或库限制必须给 `IPC_LOCK`，则**必须死守 `mem_limit: 512m` 作为最终硬边界**。
  - `mlockall` 原理：遍历进程所有 VMA 打上 `VM_LOCKED` 标记，立即调用 `__mm_populate()` 触发预缺页分配物理页框并禁止内核 `kswapd` 换出到 Swap/ZRAM；加上 `MCL_FUTURE` 后，后续 `mmap/brk` 也会在建立映射时立刻分配物理页。

### Q15. `CONFIG_RT_GROUP_SCHED` 在 Docker 容器中引发 `EPERM` 的静默黑洞？
- **首问**：假设你把 `rt-gateway` 从 `RDK X5` 迁移到另一块开启了 `CONFIG_RT_GROUP_SCHED=y` 的工业板，容器也加了 `CAP_SYS_NICE`，为什么调 `pthread_setschedparam(SCHED_FIFO)` 还是报 `EPERM`？
- **答法**：内核 `kernel/sched/core.c` 的 `__sched_setscheduler()` 在启用 `CONFIG_RT_GROUP_SCHED` 时，会检查当前任务所属 `cpu` cgroup 节点下的 **`cpu.rt_runtime_us`**。Docker 默认创建的子 cgroup 中 `cpu.rt_runtime_us = 0`（除非宿主机 Docker daemon 配置了 `--cpu-rt-runtime` 或手动向子 cgroup 分配微秒配额）！一旦为 `0`，内核直接返回 `-EPERM`，无论你有多少 `CAP_SYS_NICE`！排查第一步就是查 `zcat /proc/config.gz | grep RT_GROUP_SCHED` 与 `/sys/fs/cgroup/cpu/.../cpu.rt_runtime_us`。

### Q16. 厂商 BSP 裁剪 `CONFIG_FTRACE` 后，怎么用替代证据链定位调度与锁反转？
- **首问**：很多面试官只背过“打开 `trace-cmd / ftrace` 看 `sched_wakeup` 和 `sched_switch`”，但 `RDK X5` 出厂内核直接裁掉了 `CONFIG_FTRACE` 和 `tracefs`，你怎么破案？
- **连环追问**：*`/proc/<pid>/task/*/status` 里的 `voluntary_ctxt_switches` 和 `nonvoluntary_ctxt_switches` 在内核调度器哪一行累加？各自代表什么物理意义？*
- **内核源码级答法**：
  - **无 ftrace 组合拳（`case-01` 真机验证）**：① `cyclictest -i 10000` 量化内核 `hrtimer` 纯唤醒尾延迟；② `perf stat -e context-switches,cpu-migrations,page-faults`（基于 `perf_event_open(2)` 系统调用统计内核软件/硬件事件计数）；③ 轮询/退场采集 `/proc/$PID/task/*/status` 的每个线程独立指标。
  - **核心区分**：`voluntary_ctxt_switches` 在线程主动调用 `sleep / read / futex(WAIT)` 以 `TASK_INTERRUPTIBLE` 退出 CPU 时累加；**`nonvoluntary_ctxt_switches` 在线程处于 `TASK_RUNNING` 态（正在干活或刚醒来）被更高优先级或时间片耗尽强行剥夺 CPU 时累加**！在 `case-01` Group 3a 中，我们正是看到 `ctrl` 的 `nonvoluntary=0` 而 `rx` 线程的 `nonvoluntary=6`、`cpu-migrations=13`、`Cpus_allowed_list: 0-7`，直接锁定了跨核抢占真凶。

### Q17. 为什么空载 `cyclictest Avg` (`96μs`) 反而不如满载隔离组 (`19μs`)？
- **首问**：看你们 `case-01` 的数据表，Group 0 空载无任何干扰，`cyclictest Avg` 是 `96μs`，Group 3a 满载 `stress-ng` 反而只有 `19μs`，是不是测错了？
- **答法（反直觉真机实证王牌）**：绝不是测错，是 Linux **CPUFreq `schedutil` 动态调频** 与 ARM **WFI/Idle 浅深睡眠退出延迟（cpuidle C-state）** 共同导致的！空载时 Cortex-A55 降频到 **`300 MHz`** 并频繁进入 CPU Idle 状态，定时器中断唤醒要先经历稳压/退出 Idle + 慢速执行内核唤醒路径；而满载隔离组下 CPUFreq 被拉满到 **`1500 MHz`（5 倍主频）**，`19μs` 是真实 5 倍时钟提速的体现！
- **Design Trade-off**：生产实时环境可通过将 Core 6-7 的 `scaling_governor` 锁死为 `performance`（`echo performance > /sys/devices/system/cpu/cpu6/cpufreq/scaling_governor`）消除调频抖动，代价是静态待机功耗和 SoC 温度小幅抬升（实测曾见温度 `38.7°C → 47.2°C`）。

### Q18. 复盘 `sim_mcore` `302μs → 75μs` 跨核锁竞争：`pthread_mutex_lock` 到底经历了什么？
- **首问**：`ctrl` 线程是 `SCHED_FIFO 80` 绑在 Core 7，`rx` 线程在 Core 0-5 上跑，凭什么能把 Core 7 的控制线程卡住 `302μs`？
- **内核源码级答法**：
  - `sim_mcore_canfd.c:50` 的 `g_state_mtx` 使用默认 `PTHREAD_MUTEX_INITIALIZER`（非 PI 锁），且 `rx` 线程在 `440` 行以 `SCHED_OTHER` 创建（核亲和 `0-7`）。
  - 故障时序：`rx` 线程恰好被内核调度器迁移到噪音核 Core 0–5 并成功通过用户态原子 CAS 拿到 `g_state_mtx`；此时在 `261` 行持锁期间还调用了 `fprintf(stderr, ...)` 系统调用（`SIM-P1-7`），随即被 Core 0–5 上正在跑的 `stress-ng`（CFS 时间片竞争/系统调用返回抢占）切走挂起！
  - 与此同时，Core 7 上的 `ctrl` 线程（FIFO 80）准时唤醒，执行 `pthread_mutex_lock(&g_state_mtx)` 时 CAS 失败，通过 **`futex(FUTEX_WAIT)`** 系统调用陷入内核态阻塞让出 CPU，必须干等 Core 0–5 上的 `rx` 重新被 CFS 调度上核并 `unlock` 发起 `FUTEX_WAKE` 后才能恢复——**`max_ctrl_jitter_us` 瞬间从 `54μs` 暴涨到 `302μs`**！

### Q19. `FUTEX_LOCK_PI` 与 SPSC 无锁环形队列在根治 `g_state_mtx` 反转上的底层取舍？
- **首问**：把进程全绑进 Core 6-7 让抖动从 `302μs` 降到了 `75μs`，如果面试官追问“能不能降到更低，甚至不用互斥锁”，你怎么改？
- **内核源码级答法**：
  1. **中策（`PTHREAD_PRIO_INHERIT`）**：开启锁属性 `PTHREAD_PRIO_INHERIT`，底层使用 **`futex(FUTEX_LOCK_PI)`** 挂接内核 `rt_mutex`。当高优 `ctrl (80)` 等锁时，内核调用 `rt_mutex_adjust_prio()` 临时把 `rx` 优先级抬升到 `80` 防止被同集群普通任务（如同在 Core 6 的非 RT 进程）插队，同时严格把 `fprintf` 踢出临界区。
  2. **上策（SPSC Wait-Free Ring / Double Buffer）**：`rx` 是单写者、`ctrl` 是单读者，只要用一个定长 SPSC 无锁环或双缓冲原子指针切换（仅用 C11 `atomic_store_explicit(..., memory_order_release)` 与 `atomic_load_explicit(..., memory_order_acquire)` 配 `DMB` 内存屏障），彻底消灭系统调用与阻塞等待！
- **Design Trade-off**：`mutex + PI` 开发简单且天然支持多字段原子快照与条件检查，适合 P0/M1 初期；SPSC/SeqLock 消除所有互斥阻塞但需极其严谨的内存序（Acquire-Release）与多字段因果一致性校验。

### Q20. `clock_nanosleep(TIMER_ABSTIME)` vs `nanosleep` 相对睡眠 & 追帧风暴控制？
- **首问**：为什么 `sim_mcore_canfd.c:153` 用 `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` 而不用 `usleep(10000)`？如果线程被卡顿了 `500ms`，代码里现在有什么隐患？
- **源码级答法**：
  - `usleep`/`nanosleep` 是相对睡眠，每次循环耗时（`t_exec`）都会累积叠加到下一个周期，导致 100Hz 变成 `98Hz` 漂移；`TIMER_ABSTIME` 指定绝对单调时刻 `next_tick` 唤醒（类似 Zephyr `k_sleep(K_TIMEOUT_ABS_MS)`，比 `main.c:196` 的相对 `k_msleep` 更精准），且配合 `while (rc == EINTR)` 处理信号中断后无需重新算剩余时间。
  - **隐患与修复（`FW-P1-4`）**：如果线程被阻塞 `500ms`，`next_tick` 只加了 `10ms` 仍远远落后于 `now`，接下来 `clock_nanosleep` 会连续 `50` 次不休眠立即返回，形成**追帧风暴（Burst Storm）**冲爆 CAN 发送邮箱！修复必须在 `now > next_tick + period` 时重同步 `next_tick = now`。

### Q21. `stress-ng --vm 2 --vm-bytes 256M` 到底是如何冲击实时线程的？
- **首问**：`stress-ng --cpu` 抢 CPU 好理解，为什么你们实验还要加 `--vm 2 --vm-bytes 256M`？它从哪些隐藏路径干扰 Core 7 上的实时线程？
- **内核源码级答法**：
  - `--vm` 不仅消耗 DDR 内存总线带宽（8 核 Cortex-A55 共享同一套 LPDDR 控制器与 L3/总线互连，造成 Cache Line 驱逐和访存延迟飙升），更会触发频繁 **`mmap/munmap` 与缺页异常（`do_page_fault`）**，争夺进程/全局页表锁与触发内核 **`kswapd0`** 内存回收扫描，导致未锁内存的实时线程代码段/栈被换出或遭遇分配阻塞。`mlockall` 把 RT 线程物理页锁死后，直接让 `page-faults` 从 63 降至 46。

### Q22. `cpuset` 隔离 Core 6-7 后，为什么硬件中断（IRQ）仍可能穿透隔离核？
- **首问**：把 `rt-gateway` 关进 `Core 6-7`、`stress-ng` 关进 `Core 0-5`，就真的彻底“一核清净”了吗？
- **答法**：不一定！Linux 外设硬件中断（如网卡 `eth0`、USB `GS130W`、TF 卡 `mmcblk`、CAN 接口 IRQ）如果不加约束，默认由 `irqbalance` 或内核路由到任意核心（很多板子默认全打在 Core 0，但部分驱动/多队列会打到其他核），硬中断直接无视 `SCHED_FIFO` 优先级打断 Core 6-7！真实生产必须配合 **`isolcpus` / `irqaffinity=0-5` 内核启动参数或动态修改 `/proc/irq/<num>/smp_affinity_list`**，把视觉 USB/存储中断全赶回 Core 0-5，只把 `can0` 中断留在 Core 6。

---

## 模块三：Zephyr RTOS & Cortex-M7 寄存器级底层（Q23–Q34）

### Q23. 手算 `STM32H723` `PLL2_Q = 80MHz` 时钟树配置与底层寄存器约束！
- **首问**：打开 `nucleo_h723zg.overlay:26-34`，你配了 `div-m = 4, mul-n = 120, div-q = 3` 算出了 `80MHz`，如果别人改成 `div-m = 1, mul-n = 30, div-q = 3` 结果也是 `80MHz`，STM32H7 芯片能正常工作吗？
- **连环追问**：*`FDCAN1` 是怎么知道自己该用 `PLL2_Q` 而不是默认的 `HSE` 或 `PLL1_Q` 的？对应哪个 RCC 寄存器？*
- **寄存器级答法**：
  - **绝对不行！** ST STM32H7 Reference Manual（RM0468）对 PLL 有严格 VCO 物理范围约束：
    1. **PLL 输入参考频率 (`ref2_ck = HSE / DIVM2`)**：若 `DIVM2 = 1`，`ref2_ck = 8MHz`；但 `PLL2` 要求内部 VCO 工作在高频段（通常 **`192 ~ 836 MHz`** 或中等 VCO `150 ~ 420 MHz`），若 `mul-n = 30` 乘出来的 VCO = `8 * 30 = 240MHz` 看似合法，但 **`ref2_ck` 超过最优 `1~2MHz` 或需切换 `RCC_PLLCFGR.PLL2RGE` 量程位**；更常见误配是 VCO 低于 `150MHz` 直接导致 **PLL 锁相环永远无法锁定（`RCC_CR.PLL2RDY` 死等超时）**！我们选 `DIVM2=4 -> 2MHz`、`DIVN2=120 -> VCO=240MHz`、`DIVQ2=3 -> 80MHz` 精准落入最优低抖动 VCO 区间。
    2. **寄存器细节**：`RCC_PLL2DIVR` 写入的硬件字段是 **`N-1`、`Q-1`**（Zephyr DTS 驱动自动减 1 写入）；`nucleo_h723zg.overlay:40` 的 `STM32_SRC_PLL2_Q FDCAN_SEL(2)` 最终配置 **`RCC_D2CCIP1R[29:28] (FDCANSEL) = 0b10`**，将 FDCAN 内核时钟切换至 `pll2_q_ck`。

### Q24. 从 `80MHz` 推导 `FDCAN_NBTP / FDCAN_DBTP / FDCAN_TDCR` 位时序与 `87.5%/75%` 采样点！
- **首问**：为什么你们非要凑出 `80MHz`？用 `48MHz` 不行吗？算一下 `1Mbps` 和 `5Mbps` 下的具体 TQ 和采样点参数。
- **寄存器级答法**：
  - CAN-FD 要求每个 Bit Time 切成整数个时间份额 **TQ（Time Quantum）**，且 **`5Mbps` 每位仅 `200ns`**。若时钟用 `48MHz`，`48 / 5 = 9.6` 不是整数，会产生巨大波特率偏差直接引发 CRC/Stuff Error！
  - **`80MHz` 精确整除账本**（`1 TQ = 12.5ns` when `Prescaler=1`）：
    - **仲裁段 `1Mbps`（`1000ns` = `80 TQ`, Prescaler=1）**：`Sync_Seg(1) + TSEG1(69) + TSEG2(10) = 80 TQ` → 采样点 = $(1 + 69) / 80 = \mathbf{87.5\%}$（精确匹配 `overlay:44`）。
    - **数据段 `5Mbps`（`200ns` = `16 TQ`, Prescaler=1）**：`Sync_Seg(1) + TSEG1(11) + TSEG2(4) = 16 TQ` → 采样点 = $(1 + 11) / 16 = \mathbf{75.0\%}$（精确匹配 `overlay:45`）。
  - **隐藏高频必考位域 `FDCAN_DBTP.TDC` & `FDCAN_TDCR`**：在 `5Mbps` 下，收发器（`TJA1044`）TXD 到 RXD 环路延迟约 `120~180ns`，几乎吃掉一整个 `200ns` Bit！必须开启 **TDC（发送延迟补偿）**，控制器通过测量 TX 引脚到 RX 引脚的延迟（写入 `TDCO` 偏移），将采样移至**次级采样点（SSP）**，否则发任意 64B 数据帧都会自己把自己判错丢弃。

### Q25. `STM32H723` `FLASH_CR` 128KB 扇区擦除、550MHz Wait State 与 `MCUboot` `~252KB` 真上限？
- **首问**：STM32H723 为什么一个扇区要做成 `128KB` 这么大？写 Flash 时 CPU 还能继续在同 Flash 上跑 `100Hz` 中断吗？
- **寄存器级答法**：
  - STM32H723 内部 Flash（`1MB`）共 8 个 **128KB** 扇区（单 Bank 结构），由 `FLASH_CR`（`SNB` 选择扇区号 `0~7`、`SER=1` 扇区擦除、`PG=1` 编程、`PSIZE` 并行位宽、`START=1` 触发）。整颗 `128KB` 扇区擦除耗时可达 **秒级（~1~2s）**，且**单 Bank 擦写期间，若 CPU 从同一 Bank 的 Flash 取指或读取常量表，AHB 总线将被硬件 Stall 死等直到擦写结束**——直接打穿 `200ms` 节拍！这也是工程铁律规定 **OTA 写 Flash 仅允许在 `IDLE_LOCKED` 或维护态、并配合中断隔离/RAM 代码执行** 的硬件根因。
  - 同时，`550MHz` 高主频下读取 Flash 必须正确配 `FLASH_ACR.LATENCY`（Wait States）及启用 L1 I-Cache 掩盖读延迟；叠加 `MCUboot swap-move` 必须留出 1 个 128KB 扇区搬移腾挪，384KB 槽位实际可用镜像上限仅 **`~252KB`**（非 `380KB`）。

### Q26. 彻底讲透 Cortex-M7 L1 D-Cache Write-Back 下的 DMA 脏数据双模态与 `DCIMVAC`/`DCCMVAC`！
- **首问**：STM32H723 开启 `CONFIG_DCACHE=y` 后，为什么同一个 DMA 驱动在 STM32F4/G4 上跑得稳如老狗，搬到 M7 上却会偶尔读到旧数据或数据莫名其妙被破坏？
- **连环追问**：*`Invalidate` 和 `Clean` 操作对应的 Cortex-M7 系统控制块寄存器叫什么？为什么缓冲区不按 32 字节对齐会酿成惨剧？*
- **寄存器级答法**：
  - Cortex-M7 内核带 **4KB/16KB（H723 为 32KB I-Cache + 32KB D-Cache）** 哈佛 L1 Cache，Cache Line 宽度为 **32 字节（8 words）**，默认采用 **Write-Back, Write-Allocate**。DMA 挂在 AHB/AXI 总线上直接读写物理 SRAM，**硬件不触发 Cache Snoop 一致性**，导致两类灾难：
    1. **Stale Read（DMA RX 读旧值）**：CPU 读过缓冲区 → 数据进 D-Cache；DMA 向 RAM 写入新传感器帧 → CPU 再读仍命中 D-Cache 旧副本！**解法**：DMA RX 完成后，软件写 `SCB->DCIMVAC`（Data Cache Invalidate by MVA to PoC，`sys_cache_data_invd_range()`）。
    2. **Dirty Eviction（CPU 脏行回写踩死 DMA）**：CPU 修改同一 32B Cache Line 内的邻近变量使其标为 **Dirty**；DMA 写完数据进 RAM 后，CPU 发生 Cache 替换（Eviction），把整条 32B Dirty Line 刷回 RAM，**覆盖掉相邻地址刚收到的 DMA 新字节**！因此 **`Invalidate` 前若缓冲区未严格 `__aligned(32)` 且大小凑整 32B，作废整条 Line 会把同 Line 上隔壁其他全局变量的未刷回修改一起抹杀！**
    3. **DMA TX 漏写**：CPU 写完发送帧还在 D-Cache Dirty 中，没刷回 RAM 就开 DMA 发出去全发了旧值！**解法**：DMA TX 前写 `SCB->DCCMVAC`（Clean，`sys_cache_data_flush_range()`）。

### Q27. M7 D-Cache 三种工业级解法的源码与性能 Trade-off 全对比？
- **首问**：面对 M7 D-Cache + DMA 问题，软件 Clean/Invalidate、MPU Non-Cacheable 和 DTCM 三种方案，你们在 `OmniEdge` 里怎么选？
- **答法与 Trade-off**：
  | 方案 | 底层机制 | 优势 | 付出代价 | 适用边界 |
  | :--- | :--- | :--- | :--- | :--- |
  | **1. 软件 Cache 维护** | `DCCMVAC` / `DCIMVAC` + `__aligned(32)` | 不消耗 MPU 表项，平时 CPU 读享受 Cache | 漏配对齐必踩内存；每次搬运增百 ns 级维护指令 | 大块动态/偶发 DMA 缓冲（如 Ethernet/SDIO） |
  | **2. MPU Non-Cacheable** | `MPU_RASR` 设 `TEX=001, C=0, B=0`（Zephyr `nocache` 段） | **天然免疫所有 DMA 不一致**，驱动零心智负担 | 消耗珍贵 16 个 MPU Region 之一；CPU 频繁读写该区变慢 | 固定 DMA 描述符环（FDCAN Message RAM / 串口 DMA 环） |
  | **3. DTCM / ITCM** | 紧耦合内存直连内核，完全旁路 Cache | **零 Cache Miss、550MHz 零等待周期确定性** | 容量极小（128KB DTCM），且通用 DMA1/2 无法直访 | 100Hz 控制状态机、栈、Zbus 核心控制块 |

### Q28. ARMv7E-M `MPU_RBAR`/`MPU_RASR` 16 Region 对齐规则与 `CONFIG_HW_STACK_PROTECTION`？
- **首问**：`FW-P1-6` 提到要开 `CONFIG_HW_STACK_PROTECTION=y`，如果没开会怎样？MPU 硬件栈保护到底是怎么实现的，为什么有时会占用额外 RAM？
- **寄存器级答法**：
  - Cortex-M7（ARMv7E-M）内置 **16 个 MPU Region**（由 `MPU_RNR` 选索引、`MPU_RBAR` 设基址、`MPU_RASR` 设属性/大小 `SIZE` 编码为 $2^{\text{SIZE}+1}$）。
  - **关键硬约束**：ARMv7E-M 的 MPU 要求 Region 大小必须是 2 的幂（最小 32B），且**基地址必须按 Region 大小本身自然对齐**（如 4KB 区起始地址低 12 位必须为 0；不像 ARMv8-M 随便设任意起止地址）！Zephyr `CONFIG_HW_STACK_PROTECTION=y` 会在上下文切换（`arch_swap` / PendSV）时，动态把一个 32B/64B 不可访问的 **MPU Guard Region** 贴在当前线程栈底（Stack Bottom）下方：一旦栈溢出踩中 Guard，立刻触发硬件 **`MemManage` 异常**报错定位，而不是静默踩坏隔壁全局变量 `.bss`！

### Q29. `ITCM (64KB)` / `DTCM (128KB)` vs `AXI SRAM (0x24000000)` 总线矩阵架构？
- **首问**：`STM32H723` 号称 `564KB RAM`，怎么拆成 `ITCM / DTCM / AXI SRAM / SRAM1~4` 这么多块？我能把 `ctrl_thread_fn` 和它用的 CAN 缓冲区全塞进 `DTCM` 吗？
- **寄存器级答法**：
  - M7 内核侧有 **64-bit ITCM**（`64KB @ 0x00000000`）和 **双 32-bit DTCM**（`128KB @ 0x20000000`），直连内核取指/数据总线，**以 `550MHz` 零等待周期运行，不经过 L1 Cache**，彻底消灭 Cache Miss 带来的微秒级抖动。
  - **致命坑**：外设总线上的通用 `DMA1 / DMA2` 挂在 D2 域矩阵上，**物理通路根本够不到 M7 私有的 `DTCM`**（只有挂在 D1 域的 MDMA 可以通过 AHBS 从接口访问 TCM）！所以正确分工是：**控制代码放 `ITCM`、状态机/线程栈放 `DTCM`、外设 DMA 缓冲放 `AXI SRAM (0x24000000)` 并用 MPU 设为 Non-Cacheable**。

### Q30. 不用示波器，如何在 M7 内部实现 `1.82ns` 分辨率的无侵入 Profiling？
- **首问**：怎么实测 `Thread_Ctrl` 一拍代码（比如算 CRC + 状态机 + `zbus_chan_pub`）到底耗时多少纳秒？
- **寄存器级答法**：
  - 读取 ARM CoreDebug 的 **DWT（Data Watchpoint and Trace）周期计数器**：
    1. 置位 `CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;`（解锁跟踪单元）；
    2. 清零 `DWT->CYCCNT = 0;` 并置位 `DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;`；
    3. 在 `ctrl_thread_fn` 入口和出口读 `uint32_t dt = end - start;`：在 `550MHz` 主频下，**1 cycle = $1 / 550\text{MHz} \approx \mathbf{1.818\text{ ns}}$**！
  - **注意陷阱**：`DWT->CYCCNT` 是 32 位寄存器，$2^{32} / 550\text{MHz} \approx \mathbf{7.81\text{ 秒}}$ 溢出回绕一次，绝对不能用它测跨几十秒的超时，只能用无符号减法 `(uint32_t)(t2 - t1)` 测单段短耗时。

### Q31. Zephyr `Zbus` 内部同步缺陷与 `main.c:145-172` 非原子 RMW 竞态拆解？
- **首问**：`main.c:26` 注释说 `Zbus` “内部自带并发保护”，为什么红队审计（`FW-P0-3`）还判 `ctrl_thread_fn` 有并发竞态和未初始化垃圾风险？
- **源码级答法（注释反催眠经典实例）**：
  - `Zbus` 的确保护了单次 `zbus_chan_read()` 和 `zbus_chan_pub()` 各自的拷贝不撕裂，但它**不保护“先 read → 修改 → 再 pub”跨两次调用的事务原子性（RMW）**！
  - 核验 `main.c:145-172`：① `cmd` 与 `safety` 栈变量未初始化，`(void)zbus_chan_read(..., K_MSEC(2))` 忽略返回码，一旦超时 `-EAGAIN`，栈垃圾直接上总线（复现见 `experiments/p0_repro/repro_fw_p0_c.c`）；② `150` 行读完 `safety` 到 `172` 行写回之间，若高优电源/IMU 插件向 `chan_safety_state` 置位 `OVERCURRENT`，会被 `172` 行的旧快照**静默抹杀**！此外，`Zbus` 内部通道锁是 `k_sem`（无优先级继承），不能靠它扛跨优先级长时间争抢。

### Q32. `main.c:217` 为何是典型 `STALE_COMMENT`？`__attribute__((packed))` 与 `UNALIGN_TRP` 真相！
- **首问**：`main.c:217` 写着“先 `memcpy` 到栈对齐结构体再解析，防止 Cortex-M7 开启严格对齐时总线异常”，这句话对吗？
- **寄存器级答法**：
  - **注释完全误导（`STALE_COMMENT #4`）**！查看 `omni_proto.h:65`：`omni_cmd_motion_hb_t` 带有 **`__attribute__((packed))`**，它的编译器自然对齐要求（`_Alignof`）就是 **`1` 字节**！在栈上声明 `omni_cmd_motion_hb_t pkt;` 并**不能保证 `pkt` 在 4 字节对齐地址上**，内部 `a_ts_ms (uint32_t)` 位于偏移 `+2` 字节处也天生是未对齐的！
  - 真正让它不触发 `SCB->CCR.UNALIGN_TRP`（UsageFault）的原因是：**GCC 看到结构体标了 `packed`，在编译期主动把所有成员读取降级为多条单字节指令 `LDRB` + 移位拼接**！反之，如果有人直接写 `omni_cmd_motion_hb_t *p = (omni_cmd_motion_hb_t *)buf;` 甚至提取 `&p->a_ts_ms` 作为 `uint32_t *` 传入普通函数（丢失 `packed` 属性），CPU 会生成 `LDR`/`LDRD` 指令，遇到 `UNALIGN_TRP=1` 或 `LDRD/LDM` 硬件强制对齐指令当场 **`HardFault / UsageFault`**！

### Q33. `main.c` 启动与周期调度三大隐藏竞态：`delay=0`、`can_start()` 顺序与 `k_msleep` 锯齿？
- **首问**：不看 `FW-P0-1`，`main.c` 的初始化和 `while` 循环里还有哪 3 个真机上电容易踩的时序坑？
- **源码级答法**：
  1. **线程抢跑 & 幽灵发送（`FW-P0-2`, `main.c:268-319`）**：`K_THREAD_DEFINE(..., 0)` 在 `main()` 还没配完 CAN 就启动调度；且 `!device_is_ready()` 时 `main()` 退出但 `ctrl_tid` 永久每 10ms 调 `can_send()`。应改为 `K_FOREVER` + `k_thread_start()`。
  2. **`can_start()` 早于 `can_add_rx_filter_msgq()`（`main.c:297 vs 315`）**：总线已经开启收发但硬件滤波器还没挂好，窗口期内抵达的首批 `0x101`/`0x301` 帧全被硬件丢弃！正确序：**`set_mode -> add_rx_filter -> can_start -> k_thread_start`**。
  3. **`k_msleep` 相对睡眠锯齿抖动（`main.c:194-196`）**：虽然算了 `next_tick += 10`，但调 `k_msleep(next_tick - k_uptime_get())` 是**相对休眠**，读取时间与进入休眠之间若被抢占跨过 1ms tick 边界就会多睡 1ms 产生锯齿抖动；应改用 Zephyr 内核原生 **`k_sleep(K_TIMEOUT_ABS_MS(next_tick))`**。

### Q34. 为什么 `CONFIG_THREAD_ANALYZER_AUTO` 会逆向抢占 `prio=2` 的实时线程？怎么用 `IWDG` 兜底？
- **首问**：`prj.conf:13` 只是开了个线程栈统计工具 `CONFIG_THREAD_ANALYZER_AUTO=y`，怎么会被红队评为影响 100Hz 实时性的 `P1` 缺陷（`FW-P1-5`）？
- **源码/内核级答法**：
  - 在 Zephyr 中，**负数优先级属于协作式线程（Cooperative Threads），一旦运行不可被任何抢占式线程（优先级 >= 0）打断**！`CONFIG_THREAD_ANALYZER_AUTO` 默认挂载在系统工作队列 **`sysworkq`（默认优先级 `-1`）** 上运行！每 10s 它会唤醒一次，遍历全系统所有线程的栈魔数区域（计算水位线）并通过日志输出——在此期间，**`prio=2` 的 `ctrl_tid` 根本抢占不了它**，直接在 100Hz 闭环里注入毫秒级毛刺！
  - 修复：关闭 `AUTO`，改为低优先级（如 `prio=10`）线程按需调用 `thread_analyzer_run()`；同时开启 STM32 硬件 **`IWDG`（`CONFIG_WATCHDOG=y`）**，仅在 `ctrl_tid` 正常走完一拍后喂狗。

---

## 模块四：SocketCAN / 机器人中间件 / 功能安全与隔离（Q35–Q44）

### Q35. `SocketCAN` 的 `O_NONBLOCK / EAGAIN` 坑与 `ENOBUFS` 发送背压如何处置？
- **首问**：讲讲你们在 `RDK X5` `vcan0` 首跑 `bench_ipc.py` 时抓出的 `BlockingIOError` 真机 Bug，以及真实物理总线 `can0` 上发太快报 `ENOBUFS` 怎么破？
- **源码/内核级答法**：
  - **读侧（`case-01` 真机捕获）**：Python `sock.settimeout(0.0)` 底层把 fd 切为 `O_NONBLOCK`。Linux `net/can/raw.c` 在接收队列空时返回 `-EAGAIN (11)`，Python 抛出 **`BlockingIOError`** 而非 `TimeoutError`！正统写法是**用 `select/selectors` 等待可读事件**，不要反复调用 `settimeout()` 改文件描述符标志。
  - **写侧（`ENOBUFS`）**：真实硬件 `can0` 如果物理断线（无 ACK 导致控制器一直重传）或发帧速率高于总线带宽，Linux 内核网卡队列（默认 `txqueuelen=10` 极小！）迅速填满，此时 `write/send` 会立刻抛 **`OSError(ENOBUFS = 105)`**（且若不处理直接崩掉网关进程）！
  - **修复与 Trade-off**：在 `RDK X5` 上拉高 `ip link set can0 txqueuelen 1024`，同时软件层**捕获 `ENOBUFS` 后按策略丢弃旧实时帧（实时控制宁可丢当前帧等下一个 10ms 新帧，绝不阻塞死等形成延迟积压）**，管理帧 `0x301` 则有限重试。

### Q36. `CAN_MTU (16B)` vs `CANFD_MTU (72B)`、`DLC=15` 栈越界读与标志位擦除漏洞？
- **首问**：开启了 `CAN_RAW_FD_FRAMES=1` 之后，内核是不是只会递上来 72 字节的 `struct canfd_frame`？`candecode.py` 和 `sim_mcore_canfd.c` 为什么一起中招？
- **源码级答法**：
  - **绝不是！** Linux SocketCAN 开启 `CAN_RAW_FD_FRAMES=1` 的含义是“**允许**接收 72B CAN-FD 帧”，但内核依然会同时递上来 **16B 经典 `struct can_frame`（`CAN_MTU=16`）** 以及 **16B CAN 错误帧（`CAN_ERR_FLAG`）**！
  - 在 `bench_ipc.py:213` 和 `candecode.py:130` 中无条件执行 `struct.unpack("<IBB2x64s", raw)`（要求 72B），只要总线上出现一条 16B 帧当场抛 `struct.error` 崩溃（`INF-P0-3`）！
  - 更危险的是 `sim_mcore_canfd.c:236` 只写了 `if ((size_t)nbytes < CAN_MTU) continue;`，若收到 16B 帧且 `frame.len` 字段位置恰为 `15`（经典 CAN 错误/恶意帧），后续 `244` 行就会把第 `16..71` 字节**未初始化的 C 栈内存**当有效数据读出！必须严格区分 `nbytes == CAN_MTU` 与 `nbytes == CANFD_MTU`，并在 `& 0x1FFFFFFF` 前先拦截 **`CAN_ERR_FLAG (0x20000000)` | `CAN_RTR_FLAG (0x40000000)` | `CAN_EFF_FLAG (0x80000000)`**。

### Q37. 为什么 Docker `network_mode: host` 会让视觉容器无需特权就能直接向 `can0` 注入控制帧？
- **首问**：`docker-compose.rdkx5.yml` 里只有 `rt-gateway` 配了 `cap_add: NET_ADMIN`，`ai-perception` 什么 capability 都没给，为什么红队说它也能伪造 `0x101` 控制底盘？
- **内核源码级答法**：
  - 核查 Linux 内核 `net/can/raw.c`：`CAP_NET_ADMIN` 只约束网络接口管理操作（`ip link set can0 up` / 设置波特率），而创建 `socket(AF_CAN, SOCK_RAW, CAN_RAW)` 并 `bind("can0")` 收发报文**在内核中没有任何 capability 检查**，任何能看到宿主网络命名空间的普通用户/容器进程都能直接往 `can0` 注入伪造 `0x101 (ACTIVE, vx=1000)` 或 `0x301 (CLEAR_FAULT)` 彻底绕过网关安全护栏（`INF-P0-1`）！
  - **解法**：`ai-perception` 与 `ops-agent` 必须移出 `network_mode: host`，接入独立的受控 Docker bridge 网络，从 Linux Network Namespace 层面物理彻底看不见 `can0`。

### Q38. `MotionArbiter` Fencing Token 击穿复现与 `MANUAL` 松手退回 `IDLE_LOCKED` 原理？
- **首问**：你们用“租约 + 单调递增 `lease_id`”防穿透，但在代码审计里怎么还是出了 `GW-P0-2` 级漏洞？
- **源码级答法**：
  - **故障机理（`arbiter.py:140-150`）**：当 `self._lease.owner == mode` 时，第 141-149 行直接把当前持有者的 `self._lease.lease_id` 原封不动返回给调用方 `"REACQUIRED"`，彻底忽略了 `force=False` 门禁！这意味着第 2 个独立的 `SCRIPT` 会话只要发起 `acquire_lease(SCRIPT)`，就能白嫖第 1 个正在运行的 `SCRIPT` 会话的 `lease_id`，两者并发混发速度相互覆盖。
  - **修复与状态机铁律**：同模式 `acquire_lease` 在 `force=False` 时必须一律返回 `ERR_BUSY`（续约走 `renew_lease(owner, lease_id)`），仅 `force=True` 时递增 `_next_lease_id` 废除旧令牌并清零旧速度。此外，**`MANUAL` 人工抢占并 `release_lease` 后必须退回 `IDLE_LOCKED` 而不是自动恢复之前的 `SCRIPT`**：因为人工紧急接管往往意味着现场出现了异常，自动续跑旧脚本会引发二次撞击！

### Q39. `RTGatewayCore.step()` `TOCTOU` 状态撕裂与单向锁序设计？
- **首问**：`MotionArbiter`、`LocalSafetyShield`、`RTGatewayCore._tlm_lock` 自己内部不都有锁吗，为什么 `gateway_core.py:101-184` 还需要额外加一把 `_step_lock`？
- **源码级答法**：
  - 各自加细粒度锁只能保证单个组件不崩，却保证不了**跨组件的因果一致性（TOCTOU）**！在 `gateway_core.py:106` 检查完 `_is_mcore_fault_active() == False` 并在 `127` 行拿到 `ACTIVE, vx=500` 后，如果此时 CAN 接收线程调 `on_mcore_telemetry(SAFE_STOP)`，`step()` 依然会用刚拿到的过期结果在 `178` 行发出 `ACTIVE` 速度帧（`GW-P0-3`）；同时多线程调 `step()` 还会导致 `_tx_seq_id`（`101` 行）自增产生重复序号。
  - **锁序铁律**：引入 `self._step_lock` 包裹整个 `step()` 纯内存计算，并严格规定全系统唯一单向锁序：**`_step_lock -> (_tlm_lock / arbiter._lock / shield._lock)`**，严禁 `on_mcore_telemetry` 反向获取 `_step_lock`，彻底免疫死锁。

### Q40. `LocalSafetyShield` IEEE 754 `NaN` 绕过与从 1D 标量护栏到 2D ZCBF 的跃迁？
- **首问**：如果一个粗心的 C/Python 护栏写着 `if obs.min_dist_m < 0.35: stop()`，传进一个 `float('nan')` 会发生什么？如果迎面冲来一个动态障碍物，1D 护栏为什么还会撞车？
- **源码/数学级答法**：
  - **IEEE 754 陷阱**：标准规定任何与 `NaN` 的大小比较（`NaN < 0.35`、`NaN >= 0.35`、`NaN == NaN`）全部返回 **`False`**！如果不先用 `math.isfinite()` 门卫过滤（`safety_shield.py:79,105`），一条异常 `NaN` 会直接跳过 `stop_dist` 和 `slow_dist` 全速撞墙！同时我们在审计中也捕获到 `safety_shield.py` 存储了 `obs.confidence` 却从未在 `filter_command()` 判定（`GW-P1-2`）。
  - **1D 护栏物理盲区 → 2D ZCBF（`model-lab/tools/cbf_safety_filter.py`）**：1D 标量护栏只看 `min_dist_m` 压低前进速度 $v_x$，面对**侧前方障碍物或迎面移动障碍物**，即使 $v_x = 0$ 原地不动依然会被撞！我们在 `cbf_safety_filter.py:7-12` 引入前瞻点偏移 $L$ 赋予角速度 $\omega_z$ 相对阶 1 控制权，构造 $h_i(x) = \|p - o_i\|^2 - R_{\text{safe}}^2$ 与 $\dot{h}_i + \alpha h_i \ge 0$ 半空间约束，在 2D 速度盒内求解精确 KKT 最小二乘投影，既能减速也能主动转向避让，多障碍物不可行时 Fail-Closed 锁零。

### Q41. `Ops-Agent` 黑匣子 `4x~8x` 内存膨胀与 `_writer_loop` 异常死锁复盘？
- **首问**：`blackbox_recorder.py` 标称有 `64MB` 内存硬上限，为什么在 `1GB` 内存的 `ops-agent` 容器里依然可能把容器打 OOM 或让 `close()` 死锁？
- **源码级答法**：
  - **内存膨胀账本（四视角联审新增）**：`RollingRingBuffer` 虽然卡死 `64MB`，但：① `post_frames` 单独也有 `64MB` 上限 + `max_pending_dumps=4` 队列；② 在 `_write_incident_files()`（`264-280` 行）中，一次性把 `all_frames` 转成包含 `payload.hex()`（2x 膨胀）与 JSON 键名的 `jsonl_lines` 列表，再用 `"\n".join(jsonl_lines)` 拼出**第二份巨型整文件字符串**，造成 **`4x~8x`（256~512MB）瞬时堆峰值**！改为流式逐行写盘即可消除。
  - **线程死亡死锁（`GW-P0-1`）**：`_writer_loop`（`300-308` 行）只有 `try...finally` 却没有 `except Exception:`。遇到 `ENOSPC` 写盘报错或不可序列化 `meta`，后台线程直接崩溃退出，主线程调用 `flush_pending()`（`queue.join()`）与满队列 `close()`（`put(None)`）**永久挂死**！

### Q42. Linux `ext4` 延迟分配（`delalloc`）下的崩溃一致性：`flush` + `fsync` + `rename` + `dir fsync`！
- **首问**：`blackbox_recorder.py:112-118` 已经用了“先写 `.tmp`，`fp.flush()` 后 `os.replace()`”，为什么红队还说（`GW-P1-1`）断电依然可能出现 0 字节文件或文件消失？
- **内核 VFS/ext4 机理答法**：
  - `fp.flush()` 只把 Python 用户态缓冲推入内核 **Page Cache**，并没有写进磁盘介质！
  - Linux `ext4` 默认开启 **延迟分配（Delayed Allocation, `delalloc`）**：`rename(2)`（`os.replace`）默认只保证目录项元数据操作顺序（在 `data=ordered` 模式下并不总是与新创建的临时文件物理块分配同步落盘，尤其在快速 `write -> close -> rename` 后突然掉电，内核可能只落了 `rename` 元数据，导致正式文件变成 **0 字节**或内容乱码）。
  - **工业级严格 4 步持久化**：① 写入 `.tmp` → `fp.flush()`；② **`os.fsync(fp.fileno())`** 强制把文件数据块与 inode 刷入非易失介质；③ `os.replace(tmp, target)` 同挂载点原子改名；④ 对**父目录打开 fd 执行 `os.fsync(dir_fd)`**，确保持久化新目录项！

### Q43. Bulkhead 舱壁隔离与 Page Cache 脏页回写干扰的真实物理边界？
- **首问**：把 `Ops-Agent` 拆到独立容器并绑在 Core 0-1，真的就和 Core 6-7 的 `RT-Gateway` 100% 物理绝缘、没有任何干扰了吗？
- **内核级答法**：
  - 绝非 100% 绝缘！Docker `cpuset` 和 `mem_limit` 隔离了 CPU 核时间片与进程内存 OOM 作用域，但**整个宿主机仍共享同一套 Linux VFS、块设备队列与全局 `vm.dirty_ratio` / `dirty_background_ratio` 页缓存机制**！如果 `Ops-Agent` 疯狂写盘把全局脏页推过 `dirty_ratio` 阈值，任何进程触发的内存分配或 `sync` 操作都有可能卷入同步回写（Direct Reclaim / Throttle）；同时 `Ops-Agent` 的 `cpu_shares: 256` 跨不同 `cpuset` 根本不起作用（`STALE_COMMENT #18`）。
  - 因此工程上必须双管齐下：常态零写盘（纯内存 64MB 环），仅故障时有限突发写 5~20MB，并建议给日志盘配 `cgroup blkio` / `io.max` 带宽限流（`cgroup v2`）及在真机 `M2` 阶段用 `B2` 压测实证 `100Hz` 抖动上界。

### Q44. `check_all.py` AST 静态隔离门禁如何被绕过？`app.py` 路径穿越漏洞怎么修？
- **首问**：你们在简历里把 `check_all.py` 当成工程治控王牌，如果一个开发者（或 AI）在 `rt-gateway` 里写了 `from ..ops_agent import blackbox_recorder` 或者 `import sqlite3`，你的门禁能拦住吗？
- **源码级答法（坦诚复盘 + 修补方案）**：
  - 在 `2026-12-13` 红队审计中，我主动自查出了 `check_all.py` 的 **4 条绕过盲区（`INF-P0-2`）**：① `93` 行 `if node.level > 0: continue` 跳过相对导入；② `20-26` 行黑名单漏了真正的模块名 `blackbox_recorder`；③ 未拦截 `importlib.import_module` / `__import__`；④ `sqlite3` 属于标准库、`open(..., "w")` 与 `write_bytes` 均未拦截。已制定展开相对导入+调用点检查的 AST 修复补丁。
  - 同理，`infra-platform/backend/app.py:110` 透传 `incident_id` 到 `load_incident` 存在 `../` 路径穿越读取漏洞（`INF-P0-6`），需在底层 `load_incident` 用 `^[A-Za-z0-9_-]{1,64}$` 正则 + `resolve().is_relative_to()` 根治，并对写接口加鉴权与默认 `127.0.0.1` 绑定。

---

## 模块五：端侧 AI / `TROS.B` ION 零拷贝 / `bayes-e` BPU 部署（Q45–Q52）

### Q45. `TROS.B` `/dev/ion` `dma_buf` 零拷贝 vs `sensor_msgs/Image` CDR 序列化的系统级开销账本？
- **首问**：在 `RDK X5` 上，为什么 `ai-perception` 容器内 `hobot_sensor -> hobot_dnn` 一定要用 `TROS.B` 的 `hbm_img_msgs` + `/dev/ion`，而不能用标准 ROS 2 `sensor_msgs/Image`？
- **连环追问**：*`/dev/ion` 零拷贝在底层传的到底是什么？为什么跨容器不能随便开 `--ipc=host` 共享？*
- **系统底层级答法**：
  - **标准 `sensor_msgs/Image` 拷贝链**：一帧 `640×480`（或双目 `1280×480`）图像约 `1~2MB`，30Hz 约 `30~60MB/s`：① 相机驱动拷贝进用户态 `std::vector<uint8_t>`；② FastDDS CDR 序列化拷贝；③ Socket/UDP 或 SHM 跨进程拷贝；④ 消费节点反序列化拷贝 + 再拷贝进 BPU 所需的物理连续 CMA/ION 内存！Cortex-A55 仅 8 核且共享窄 DDR 带宽，光 `memcpy` 与 Cache 污染就会吃光多核算力并拖出十余毫秒延迟。
  - **`TROS.B` ION 零拷贝**：ISP/双目驱动直接把帧写入 `/dev/ion` 分配的**物理连续内存块（`dma_buf`）**，`hbm_img_msgs` 在节点间传递的不是像素数组，而是 **`shm_id` / `dma_buf` 句柄与物理地址元数据（几十字节）**，下游 `hobot_dnn` 直接把物理地址交给 BPU DMA 引擎，全程 **0 次像素 `memcpy`**！
  - **边界隔离**：绝不开 `--ipc=host`，只把 `/dev/ion`、`/dev/bpu`、`/dev/video*` 和 `shm_size: 512m` 关在 `ai-perception` 单容器内，跨容器去向 `rt-gateway` 只发 `< 100B` 的 `min_dist_m` 数值。

### Q46. `docker-compose.rdkx5.yml` 中 FastDDS SHM 跨独立 `/dev/shm` 命名空间的静默死坑？
- **首问**：你们在 `docker-compose.rdkx5.yml` 里给三个容器配了 `network_mode: host`，但没配 `--ipc=host`，而是各自配了独立的 `shm_size`。直接拉起 ROS 2 节点跨容器发 `min_dist_m`，可能会遇到什么诡异的“发不出、收不到”现象？
- **中间件底层答法（四视角联审新增）**：
  - FastDDS 默认同时开启 **SHM Transport** 和 UDPv4 Transport，且当发现对端节点与自己拥有相同主机 IP（因共用 `network_mode: host`）时，**会优先走 SHM Transport**！
  - 发布方（如 `ai-perception`）会在自己容器**私有 `/dev/shm`** 下创建共享内存段（`/dev/shm/fastrtps_port*`），并通过本机端口广播路径；订阅方（`rt-gateway`）收到元信息后去**自己容器的私有 `/dev/shm`** 查找对应文件，结果根本找不到（`ENOENT`），造成跨容器 ROS 2 Topic 建链超时、频繁重连或高丢包！
  - **解法**：为跨容器进程显式注入 `FASTRTPS_DEFAULT_PROFILES_FILE` XML 关闭 SHM Transport 强制走 `UDPv4` loopback，或统一经 `zenoh-bridge-ros2dds` 走 TCP/UDP 桥接；`ai-perception` 容器**内部**保持 SHM + ION 零拷贝。

### Q47. Linux `cgroup` OOM Killer (`memory.oom_control` / `oom_score_adj`) 与 CMA 池耗尽防护？
- **首问**：当 `ai-perception` 发生内存泄漏突破 `3GB` 时，Linux 内核是如何确保只杀视觉进程而不误杀同机运行的 `rt-gateway` 的？
- **内核级答法**：
  - 在 Docker `mem_limit: 3g`、`memswap_limit: 3g` 约束下，该容器拥有独立的 **Memory Cgroup（`memcg`）**。当 `ai-perception` 匿名页 + Page Cache 突破 3GB 且无法回收时，触发的是 **cgroup 局部 OOM（`mem_cgroup_out_of_memory()`）** 而非全局系统 OOM，内核只扫描该 `memcg` 内的进程打分 `oom_badness()` 并 `SIGKILL` 内存大户，同宿主机上的 `rt-gateway` 毫发无伤！
  - 同时，为防范全局系统内存吃紧引发全局 OOM，我们为 `rt-gateway` 设定 **`oom_score_adj: -900`**、限定 **`pids_limit`**，并监控 `/proc/meminfo` 中 `CmaFree`（防止 `/dev/ion` 句柄泄漏耗尽全机连续物理 CMA 池导致相机和 BPU 全挂）。

### Q48. OpenExplorer `bayes-e` 部署三大暗坑：`nv12` CSC、`preprocess_on` 二次缩放 & 4ch RGB-D 拆分！
- **首问**：把 Colab 导出的 ONNX 转成 `RDK X5` `.bin` 模型时，`deploy_rdkx5/` 里的 YAML 暗藏了什么量化杀手？
- **实操/编译级答法**：
  1. **硬核纠偏（`encoder_bayese.yaml` vs `tiny_actor_bayese.yaml`）**：两者都指向同一个校准目录 `cal_data_dir: "./calib_images_112"` 且都设置了 `scale_value: 0.003921568627451 (1/255)`，但 `encoder` 写了 **`preprocess_on: False`**，`tiny_actor` 写了 **`preprocess_on: True`**！`preprocess_on: True` 会让校准器对目录内样本再乘一次 `scale_value`！两者共用同一份数据**必有一方发生二次 `/255`（数值坍缩至 `0~0.0039`）或未归一化（放大 255 倍）**导致 INT8 校准区间彻底崩坏，必须严格分目录并对齐数据类型契约。
  2. **`nv12` 硬件 CSC 与 Track 5 4ch RGB-D 冲突**：`input_type_rt: nv12` 利用 BPU 前端硬件零拷贝做 `YUV420SP -> RGB` 转换，省去 CPU `cvtColor`；但 Track 5 定义的 `4 通道 RGB-D (1x4x64x64)` 无法直接塞进只支持 3 通道的硬件 `nv12` 口，必须拆为 **`rgb (nv12, 1x3x64x64)` + `depth (featuremap, 1x1x64x64)`** 双输入头在 BPU 首层 Conv 后拼接。
  3. **静态导出防回退**：PyTorch 导出必须固定 `batch=1, dynamo=False, opset=11/13`，通过 `hb_mapper checker` 杜绝动态 Reshape / `GRU` 触发 BPU→DDR→CPU 乒乓回退。

### Q49. 结构化通道剪枝 (`DepGraph`) vs 非结构化剪枝，以及 `bpu_readiness_analyzer.py` 两大误判？
- **首问**：你们 Track 1 把编码器参数量从 `438K` 压到 `122K`（72.1%），为什么不用 PyTorch 自带的 `torch.nn.utils.prune` 剪掉 90% 权重？另外你们自己的 `bpu_readiness_analyzer.py` 评估准确率有缺陷吗？
- **答法**：
  - **非结构化 vs 结构化**：`torch.nn.utils.prune` 只是把零散权重置 `0` 并加掩码，张量维度（`[32,64,128,256]`）一点没缩小，在 BPU 这类稠密矩阵乘加硬件上 **0 加速、0 省带宽**；只有结构化剪枝（`torch-pruning` 基于 **`DepGraph` 依赖图** 同步裁剪卷积输出通道、BN `gamma/beta`、残差跳跃连接和下一层输入通道，物理变成 `[16,32,64,128]`）才能真正降低 MACs 和 DDR 访存，并配合 QAT/微调恢复精度。
  - **自检纠偏（`bpu_readiness_analyzer.py`）**：① Track 1 仅建模了 1 次编码 + 1 次预测（算出 `0.76ms`），**忽略了闭环 CEM 规划需要 `6×64 = 384` 次前向 rollout**（384x 算力低估，串行调 384 次仅启动开销就达 ~250ms）；② Track 3 在分析器第 `364` 行错建了 `MultiHeadAttention`，而真实 `track3_lerobot_pusht_act_qat.py:138-160` 是纯 `Conv+Linear`，`bayes-e` 原生算子率实际为 100%。

### Q50. GPU Profiling 经典反杀：为何 `BF16` 比 `FP32` 慢（`80.8→94.3ms`），而 `torch.compile` 反提速到 `57.6ms` 且显存 `-74%`？
- **首问**：大家都说开 `BF16` 混合精度训练翻倍提速，怎么你们在 Colab L4 上开 `BF16` 反而从 `80.81ms` 慢到 `94.34ms`？怎么排查出来的？
- **底层系统剖析答法**：
  - 用 `torch.profiler` 抓 3 个 step 导入 **Perfetto UI** 观测：这个紧凑世界模型（~44 万参数）根本不是 Tensor Core Compute-bound，而是典型的 **Kernel Launch-bound & Memory-bound**！
  - 单开 eager `autocast(bfloat16)` 时，为了满足部分算子（如 `LayerNorm` / Loss / BN）精度要求，PyTorch 在层间插入了海量微秒级 `fp32 ↔ bf16` 类型转换小 Kernel，CPU 派发 Launch Overhead 和空隙瞬间膨胀，总耗时反升至 **`94.34 ms`**！
  - 打开 **`torch.compile`** 后，**Triton 编译器把“Conv/Linear + BN + ReLU + 类型转换”纵向融合成少量大 Kernel**，既消灭了 CPU 派单空洞，又把中间激活留在 GPU SRAM/Register 里避免写回 HBM 显存，最终 step 耗时降至 **`57.59 ms`（1.64x 提速）**、峰值显存从 **`4521.8 MB` 暴降至 `1169.5 MB`（-74%）**！此外 Perfetto 也用于排查 `.item()`/`print(loss)` 导致的 `cudaStreamSynchronize` Sync Bubble。

### Q51. `SIGReg`（Epps-Pulley 经验特征函数）如何防 JEPA 表征坍塌？为什么 V1 会连撞 42 次墙？
- **首问**：JEPA 世界模型不重建图像，凭什么保证编码器不偷懒输出全零？为什么你们 V1 的 `Dynamics Loss` 降到了 `0.0826` 闭环还撞墙 42 次？
- **答法**：
  - **防坍塌机理（`track1_lewm_sigreg_fast_shield.py:159-180`）**：`SIGRegLoss` 在每步抽取 `sketch_dim=64` 个随机单位超球面方向投影 $z \cdot A$，计算批次样本的**经验特征函数（ECF）** $\hat{\phi}(t) = \frac{1}{N}\sum e^{it\langle z, a\rangle}$，并与标准正态分布特征函数 $\phi_{\mathcal{N}(0,1)}(t) = e^{-t^2/2}$ 做加权 $L_2$ 梯形积分（Epps-Pulley 统计量），配合 `z_all[:, 1:].detach()` 切断目标坍塌梯度，把 `Latent Std` 从 `0.311` 稳死在 `1.04`。
  - **V1 撞墙 42 次三根因**：① `AdaptiveAvgPool2d(1)` 把空间特征拍成 1D 向量丢失障碍物左右方位坐标（V2 改回 `7×7` 空间网格）；② 短视 6 步随机 MPC 采样吸死在障碍物背面；③ **单目透视尺度模糊 + 把保命权交给神经网络软惩罚**——这从第一性原理验证了 **L3 规划必须被 L1 确定性安全护栏硬约束**。

### Q52. `Async RTC` 异步动作块调度器的冻结前缀偏移缺陷与 `2D ZCBF` 协同机理？
- **首问**：VLA/世界模型推理只有 `15~25Hz`（耗时 2~4 个 10ms 拍），控制网关却是 `100Hz`，怎么桥接？你们 `rtc_chunk_scheduler.py` 自己测出什么隐蔽 Bug？
- **源码级答法**：
  - 采用 **Real-Time Chunking (RTC)** 思想：推理延迟的 `d` 拍内冻结执行旧动作块前缀（`RTC_FROZEN_PREFIX`），新块到达后在重叠区用余弦权值 $\alpha$ 平滑融合（`RTC_BLENDED`）+ 限斜率（`_slew_clamp`）+ 超时归零（`CHUNK_STALE`）。
  - **源码缺陷捕获（四视角联审新增）**：`rtc_chunk_scheduler.py:88,115` 存在**冻结前缀参考游标偏移缺陷**——`submit_chunk` 未记录本次推理是在旧 chunk 第几步发起的，直接用 `overlap_idx = self._cursor - self.inference_delay_steps` 隐含假定新推理必定从 `cursor=0` 起跑！若在旧块第 `k=4` 步才触发推理，耗时 2 拍在第 `6` 步返回，新块 `index 2` 才对应当前第 `6` 步，原公式会错取 `index 4` 引发相位跳变！修复需显式绑定 `infer_start_cursor`。最终所有 RTC 输出仍须经过 `2D ZCBF` 二次安全投影后才经 CAN-FD 下发 M7。

---

## 模块六：技术管理与 AI-Native 工程治控反杀话术（Q53–Q56）

### Q53. “你工作 2~3 年，之前在车企做 MCU 应用层，没有大规模量产机器人经历，怎么胜任 45k+ 系统层岗位？”
- **反杀话术**：
  1. **底层物理与确定性思维完全同源**：机器人控制底座本质上就是“小型化、多模态的分布式域控制器”——我在 NXP 车规生态实战过的 CAN-FD 位时序、硬看门狗、E2E 防冻帧/CRC、双区防变砖 OTA、状态机收敛与功耗/硬件故障处置，恰恰是很多纯互联网/纯算法背景转具身系统工程师最缺的物理安全底盘。
  2. **跨层架构与 Linux 实证补齐**：针对没有量产 A 核 Linux 底座的短板，我在 `OmniEdge Sentry` 上没有做玩具 Demo，而是真刀真枪在 `RDK X5 (aarch64)` 实机上无 `ftrace` 破获了 `cyclictest 3098→48μs` 和跨核锁反转 `302→75μs`、在 `STM32H723` 上啃透了 `PLL2_Q=80MHz` / `MCUboot swap-move` 252KB 扇区账本 / `D-Cache` DMA 一致性，并能用源码级证据链讲清每一步 Trade-off。

### Q54. “看你仓库文档、门禁、代码这么全，怎么证明这不是 AI 一键生成的‘纯软演示仓’？”
- **反杀话术**：
  1. **真机物理实证无可伪造**：纯 AI 生成仓最怕真机。我直接拿出了 `RDK X5` 实机 `cyclictest`、`perf stat`、`hrut_somstatus` 温升（`38.7→47.2°C`）与亲手抓出的 Linux `SocketCAN BlockingIOError` 真机 Bug；拿出了 `NUCLEO-H723ZG` 单板首启真实编译水位（`FLASH 44368B`, `ctrl_tid 504/2048 B`）与 Colab L4 的 `BF16` 降速/`torch.compile` 实测曲线。
  2. **主动自我审计的“红队伤疤”**：一般水项目只会吹自己“测试全绿”，我专门对全仓做四视角红队代码审计并沉淀独立 C11 复现桩 `experiments/p0_repro/repro_fw_p0_c.c`，把 `FW-P0-1~3`、`MCUboot` 252KB 纠偏、`check_all.py` 绕过漏洞、`rtc_chunk_scheduler` 游标缺陷全部白盒摊在台面上逐一拆解。

### Q55. “你们在研发里怎么用 AI / Agent 提效？如何防止 AI 写出‘测试全绿但藏着致命竞态’的代码？”
- **反杀话术（工程治控加分项）**：
  - 我们建立了严格的 **AI Coding Harness（四道防催眠防线）**：
    1. **单一真理源 + 机械只读门禁 (`check_all.py`)**：C/Python 协议双端生成并逐字比对，AST 静态扫描拦截网关层引入磁盘 IO/第三方重依赖；
    2. **强制负面路径与边界测试**：每个模块必须覆盖超时、并发抢占、越界/`NaN`、背压与故障恢复 4 类异常；
    3. **注释反催眠审计铁律（Anti-Hypnosis）**：审查代码时把一切注释视为不可信声明（已揪出 `main.c:7` 声称无锁、`:217` 声称对齐等 19 处 `STALE_COMMENT`）；
    4. **白板先手 + 显式 Trade-off**：任何核心状态机和锁序必须先讲清备选方案、代价与推翻条件再落代码，彻底杜绝“黑盒绿灯幻觉”。

### Q56. “3 分钟总结你在 `OmniEdge Sentry` 上含金量最高的一次真机排障与一次重大设计纠偏？”
- **黄金 3 分钟结构（可直接背诵口述）**：
  - **90 秒真机排障（`case-01` 跨核锁反转）**：在 `RDK X5` 8 核满载 `stress-ng` 压测下，我已经用 `SCHED_FIFO 80 + Core 7` 把 `cyclictest` 尾延迟压到了 `48μs`，但业务 100Hz 抖动却异常反弹到 `302μs`。因为厂商内核裁掉了 `ftrace`，我通过 `perf stat` 抓出 `cpu-migrations` 飙升到 `13` 次，再查 `/proc/$PID/task/*/status` 锁定到 `rx` 子线程仍以 `SCHED_OTHER` 在 Core 0-7 游走且被抢占 6 次——它在噪音核持 `g_state_mtx` 时被 `stress-ng` 切走，反向卡死了 Core 7 的 `FIFO 80` 线程！整进程 `cpuset` 隔离进 Core 6-7 后，抖动立刻收敛 4 倍至 `75μs`，最终更进一步明确需加 `PTHREAD_PRIO_INHERIT` 或改 SPSC 无锁环根治。
  - **90 秒重大架构纠偏（`MCUboot swap-move` 与 `RT-Gateway` 舱壁）**：早期设计文档认为 384KB `slot0/slot1` 能装 ~380KB 固件；我在深入核对 `STM32H723` 128KB 物理扇区与 `MCUboot` `swap-move` 腾挪机制后，及时纠正为 **`~252KB` 真实净上限**（减去 1 个 128KB 腾挪扇区与 trailer），避免后续引入网络/TLS 栈时直接撑爆 Flash 无法回滚；同时在容器安全侧推翻了“全容器 `network_mode: host` + 单纯加 `IPC_LOCK`”的早期方案，指出 `AF_CAN` 无 `CAP_NET_ADMIN` 即可越权注入控制帧与 `CAP_IPC_LOCK` 绕过 `RLIMIT_MEMLOCK` 的内核源码陷阱，最终收敛到独立 Bridge 隔离 + 有界 `memlock` + `FastDDS` 禁跨容器 SHM。
