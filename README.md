# `omni-edge-infra` (`OmniEdge Sentry`)

面向**端-边异构移动机器人**的软件定义实时底座与 AI-Native 工程治控基础设施。  
横跨 **MCU 硬实时安全域（Zephyr RTOS）↔ 边缘计算隔离域（Linux + Docker `cgroups` + ROS 2 / TROS.B）↔ 控制与白盒调优面（Agent Harness）**，以真机实测与机械红线门禁取代纯软演示。

> **快速导航**：[架构规范 RFC-001](docs/architecture.md) · [真机路线图 M1–M3](docs/roadmap.md) · [M1.1 真机排障案例 #1](docs/profiling/case-01-rdkx5-rt-scheduling.md) · [系统组件速查表](docs/patterns-cheatsheet.md) · [AI 工程宪法 AGENTS.md](AGENTS.md)

---

## 三域异构架构

```mermaid
flowchart LR
    subgraph A["Domain A: Real-Time Safety (STM32H723 / Zephyr)"]
        M7["Zephyr RTOS + Zbus + FDCAN1<br/>200ms Watchdog & Safety Veto<br/>MCUboot 双槽回滚"]
    end

    subgraph B["Domain B: Edge Compute (RDK X5 8GB / Linux cgroups)"]
        RT["Container 1: RT-Gateway (Core 6-7, SCHED_FIFO)<br/>ServiceRegistry / MotionArbiter / LocalSafetyShield"]
        AI["Container 2: AI-Perception (Core 2-5, 10 TOPS BPU)<br/>TogetheROS.Bot 零拷贝视觉感知"]
        OPS["Container 3: Ops-Agent (Core 0-1, 低优 IO)<br/>30s 环形黑匣子 + 原子落盘"]
        AI -- "只读观测快照 (带时间戳)" --> RT
        RT -. "故障事件 (严禁反向导入写盘)" .-> OPS
    end

    subgraph C["Domain C: Control Plane & Harness"]
        CTRL["运维控制台 + Glassbox Harness<br/>白盒实验账本 / 灵敏度探针 / 云端语义指令"]
    end

    M7 <-- "CAN-FD 1M/5Mbps<br/>唯一真理源 protocol.json" --> RT
    RT <-- "结构化 Action & 遥测" --> CTRL
    OPS -- "触发冻结取证报告" --> CTRL
```

---

## 真机工程里程碑进度

| 阶段 | 目标 | 当前状态 | 核心实证产出 |
| :--- | :--- | :---: | :--- |
| **P0** | 协议契约沙盒、`RT-Gateway`、`Ops-Agent`、`Glassbox Harness` 与全仓门禁 | ✅ **已封板** | `check_all.py` 6/6 门禁通过、33 项边界单测全绿 |
| **M1.1** | `RDK X5 (aarch64)` 8 核 Linux 实时域与调度抖动 Profiling | ✅ **已实证** | 尾延迟 `3098 μs → 48 μs`（**64.5× 压降**）、[排障案例 #1](docs/profiling/case-01-rdkx5-rt-scheduling.md) |
| **M1.2** | `STM32H723` (`NUCLEO-H723ZG`) + `TJA1051T/3` 物理 CAN-FD 闭环与 `MCUboot` | 🚧 **进行中** | 硬件已齐活，推进 Zephyr `FDCAN1` 点火与物理看门狗实测 |
| **M2** | `RDK GS130W` 双目 BPU 零拷贝、`cgroups` 三容器隔离与 OOM 故障注入 | ⏳ **待 M1.2 收口** | 验证 BPU 满载击杀视觉容器后的策略 X/Y 降级与黑匣子落盘 |
| **M3** | 高信噪比作品集证据包收口（波形、Profiling 对比与故障录屏） | ⏳ **待 M2 收口** | — |

---

## M1.1 真机实证摘要（`RDK X5 8GB`, `Linux 6.1.83 SMP PREEMPT aarch64`）

在 8× Cortex-A55 上使用 `stress-ng --cpu 8 --vm 2 --vm-bytes 256M` 制造满载算力与内存缺页噪音，通过 `cyclictest` + `perf stat` + SocketCAN (`vcan0`) + `/proc/<pid>/task/*/status` 对比四组真实调度策略：

| 指标 | 空载 `SCHED_OTHER` | 8 核满载 `SCHED_OTHER` (Baseline) | 满载 `SCHED_FIFO 80` + `mlockall` + `ctrl` 绑核 | 完整 `cpuset` 隔离（噪音 `0-5`，RT 独占 `6-7`） |
| :--- | :---: | :---: | :---: | :---: |
| **`cyclictest` Max 尾延迟 (μs)** | 343 | **3098 (3.1ms)** | **61** (↓50.8×) | **48** (↓64.5×) |
| **`sim_mcore` 控制抖动 (μs)** | 129 | **430** | **54** | **75** *(由半隔离异常回升 `302` 救回 4×)* |
| **`bench_ipc` RTT p50 / p99 (ms)** | 6.808 / 11.243 | 5.849 / 10.716 | 5.843 / 10.810 | **4.954 / 10.040** |

**现场抓出的 2 个真机工程发现（纯软 Mock 未暴露）**：
1. **跨核互斥锁争抢引发抖动反弹（`54 → 302 → 75 μs`）**：仅绑定 `ctrl` 线程到 Core 7 而放任普通优先级的 `rx` 收包线程游走至 Core 0–5 噪音区时，`rx` 持锁 `g_state_mtx` 被抢占导致 `cpu-migrations` 升至 13 次、`ctrl` 抖动飙回 `302 μs`；将整进程限制进 Core 6–7 后回落至 `75 μs`。
2. **Linux SocketCAN 非阻塞 `BlockingIOError`**：`bench_ipc.py` 剩余窗口归零调用 `settimeout(0.0)` 时，Linux `vcan0` 空队列抛出 `BlockingIOError (EAGAIN)` 而非 `TimeoutError`，首跑即定位修复并补入回归单测。

> 完整原始数据、内核配置约束（如出厂 BSP 裁剪 `CONFIG_FTRACE` 下的观测方案）与 Trade-off 分析见 [case-01-rdkx5-rt-scheduling.md](docs/profiling/case-01-rdkx5-rt-scheduling.md)。

---

## 核心工程设计原则

- **单一真理源协议生成（SSOT + Codegen）**：所有跨核 CAN-FD 帧结构统一定义于 [protocol.json](docs/contracts/protocol.json)，通过 [gen_protocol.py](tools/gen_protocol.py) 自动生成 C 结构体（`__attribute__((packed))` + `_Static_assert`）与 Python `struct` 编解码，杜绝双端手写漂移。
- **安全权威下沉与防假活（Watchdog & Anti-False-Liveness）**：A 核将仲裁（[arbiter.py](edge-ros2/omni_gateway/arbiter.py)）、本地安全护栏（[safety_shield.py](edge-ros2/omni_gateway/safety_shield.py)）与 `0x101` 心跳合入同一 [step()](edge-ros2/omni_gateway/gateway_core.py) 周期，防止独立喂狗线程产生“假活”；断流超 200ms 由 M 核行使硬件级 `Safety Veto` 强制锁停。
- **舱壁隔离与零依赖红线（Bulkhead Isolation）**：通过 [docker-compose.rdkx5.yml](docker/docker-compose.rdkx5.yml) 按核切分三容器，并把 30s 环形内存黑匣子（[blackbox_recorder.py](ops-agent/ops_agent/blackbox_recorder.py)）彻底隔离进 `Ops-Agent`；核心域坚持 **纯 Python 标准库零第三方依赖**。
- **AI-Native 机械门禁与白盒实验**：由 [AGENTS.md](AGENTS.md) 约束协作边界，任何提交前必须通过 [check_all.py](tools/check_all.py) 6 项只读静态/动态门禁；Agent 调参通过 [glassbox_harness.py](harness/glassbox_harness.py) 强制执行白名单与单调退步自动回滚。

---

## 仓库结构导航

```text
omni-edge-infra/
├── AGENTS.md                        # AI-Native 工程宪法、开发红线与防绿灯抽查规范
├── docs/
│   ├── architecture.md              # RFC-001 完整三域架构、状态机与安全边界
│   ├── roadmap.md                   # M1–M3 真机硬核冲刺路线图
│   ├── rfc-002-incarnation.md       # RFC-002 赛博灵魂受肉与 Body Manifest 规范
│   ├── patterns-cheatsheet.md       # 8 大核心系统架构模式速查与打卡题库
│   ├── adr/                         # 架构决策记录 (0001 协议 / 0002 STM32H723 / 0003 待拍板权衡)
│   ├── contracts/protocol.json      # 跨核 CAN-FD 协议唯一真理源 (v0.1.0)
│   ├── modules/                     # 各模块源码级设计说明与 Review 导览
│   └── profiling/                   # 真机系统级 Profiling 与故障复盘报告
├── firmware-zephyr/                 # Domain A: Zephyr RTOS 固件 + STM32H723/MCUboot 设备树
├── edge-ros2/                       # Domain B-1: RT-Gateway 实时网关核 (纯标准库实现)
├── ops-agent/                       # Domain B-3: 30s 触发式内存黑匣子与 .tmp 原子落盘
├── docker/                          # Linux vcan0 脚本与 RDK X5 三容器 cgroups 编排
├── harness/                         # SocketCAN/Mock 压测台、C 版 M-core 替身与白盒实验账本
├── infra-platform/                  # Domain C: 运维控制面与薄 FastAPI/WS 骨架 (已冻结)
├── tools/                           # gen_protocol.py / candecode.py / check_all.py 全仓门禁
└── tests/                           # 含负面/异常路径守卫的零依赖单元测试 (33 tests)
```

---

## 一键校验与真机复现

### 1. 本地全仓门禁（零第三方依赖，约 3 秒）

```bash
python -B tools/check_all.py
```

自动依次检查：C/Python 协议契约逐字同步、`.sh` 纯 LF 换行、核心域零第三方依赖 AST 扫描、`RT-Gateway` 磁盘 IO 隔离静态扫描、全量单元测试（33 项）、以及 Mock Harness 100Hz + 200ms 看门狗 SLO 门禁。

### 2. RDK X5 (`vcan0`) 真机闭环与调度对比复现

```bash
# 1) 拉起虚拟 CAN-FD (MTU=72) 并编译 C 版 M-core 替身
bash docker/setup_vcan.sh
gcc -O2 -Wall -Wextra -Werror -pthread -Ifirmware-zephyr/include harness/sim_mcore_canfd.c -o harness/sim_mcore_canfd

# 2) 运行隔离组：噪声限 Core 0-5，RT 进程绑定 Core 6-7 + SCHED_FIFO 80
taskset -c 0-5 stress-ng --cpu 6 --vm 2 --vm-bytes 256M --timeout 30s --quiet &
sudo taskset -c 6-7 ./harness/sim_mcore_canfd --iface vcan0 --sched-fifo 80 --cpu 7 &
sudo chrt -f 70 taskset -c 6 python3 -B harness/bench_ipc.py --transport socketcan --iface vcan0 --frames 300 --rate-hz 100
```
