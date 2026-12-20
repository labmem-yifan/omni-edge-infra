# `omni-edge-infra` (`OmniEdge Sentry` · `v0.2.0`)

面向**端-边异构具身机器人**的**软件定义通用受肉实时底座**（支持轮式底盘 / 柔体触手 / 灵巧手多体 Zonal SOA 扩展）与 AI-Native 工程治控基础设施。  
横跨 **MCU 硬实时安全域（Zephyr RTOS + `body_adapter` 铁笼）↔ 边缘计算隔离域（Linux `cgroups` + 双 BPU 零拷贝 + `C++20 RTC` 网关 + `Koopman-MPC`）↔ 控制与白盒调优面（Agent Harness）**，以真机实测与机械红线门禁取代纯软演示。

> **快速导航**：[架构规范 RFC-001](docs/architecture.md) · [柔体受肉与 RTC RFC-003](docs/rfc-003-agentic-continuum-tentacle.md) · [真机路线图 M1–M3](docs/roadmap.md) · [Linux RT 压测 #1](docs/profiling/case-01-rdkx5-rt-scheduling.md) · [Python vs C++20 压测 #4](docs/profiling/case-04-rdkx5-python-vs-cpp20-rtc-bench.md) · [System 1 全栈实测 #5](docs/profiling/case-05-rdkx5-sys1-fullstack-vision-koopman-rt.md) · [30 条真机踩坑战例](docs/career/real-hardware-war-stories-and-pitfalls.md) · [AI 工程宪法 AGENTS.md](AGENTS.md)

---

## 三域异构通用架构（`v0.2.0`）

```mermaid
flowchart LR
    subgraph A["Domain A: Real-Time Safety (STM32H723 / Zephyr)"]
        M7["Zephyr RTOS + Zbus + FDCAN1<br/>4函数 body_adapter 安全铁笼<br/>200ms Watchdog & Safety Veto"]
    end

    subgraph B["Domain B: Edge Compute (RDK X5 8GB / Linux cgroups)"]
        RT["Core 6-7: C++20 RT-Gateway<br/>SCHED_FIFO 70 + mlockall + RTC<br/>ServiceRegistry / MotionArbiter / Shield"]
        AI["Core 2-5: 双 BPU (DStereoV2.4_int8 + YOLOv12n)<br/>硬件 JPU 共享内存零拷贝<br/>MPPI+2D ZCBF / Recursive Koopman-MPC"]
        OPS["Core 0-1: Ops-Agent (低优 IO)<br/>30s 环形黑匣子 (fsync + pre_checkpoint)"]
        AI -- "连续 Action Chunk & 观测快照" --> RT
        RT -. "故障事件 (严禁反向导入写盘)" .-> OPS
    end

    subgraph C["Domain C: Control Plane & Harness"]
        CTRL["Cloud VLM/ER + Glassbox Harness<br/>白盒实验账本 / 灵敏度探针 / 运维骨架"]
    end

    M7 <-- "1M/5Mbps CAN-FD (protocol.json v0.2.0)<br/>四端生成: C11 / Python / C++20 / DBC" --> RT
    RT <-- "结构化目标 & 遥测" --> CTRL
    OPS -- "触发冻结取证报告" --> CTRL
```

---

## 工程里程碑进度（截至 `v0.2.0-sys1-cpp20-koopman`）

| 阶段 | 目标 | 当前状态 | 核心实证产出 |
| :--- | :--- | :---: | :--- |
| **P0** | 契约沙盒、`RT-Gateway`、`Ops-Agent`、`Glassbox Harness` 与全仓门禁 | ✅ **已封板** | `check_all.py` **7/7** 门禁通过、**118 项**边界单测全绿 |
| **M1.1** | `RDK X5 (aarch64)` 8 核 Linux 实时域与调度抖动 Profiling | ✅ **已实证** | 尾延迟 `3098 μs → 48 μs`（**64.5× 压降**）、[案例 #1](docs/profiling/case-01-rdkx5-rt-scheduling.md) |
| **M1.2** | 物理 `1M/5Mbps CAN-FD` 闭环、Policy X/Y 熔断与黑匣子断电加固 | ✅ **主体完成** | `can0` `1000/1000` 零丢发、黑匣子 `fsync` 死亡窗口 `40s → 0.05s`；`MCUboot` 双区回滚在 [feat/m1-2-mcuboot-dcache](https://github.com/labmem-yifan/omni-edge-infra/tree/feat/m1-2-mcuboot-dcache) 待实刷 |
| **M2** | 双 BPU 并发零拷贝、`cgroup v2 OOM` 硬隔离与 `MPPI+2D ZCBF` 连续大脑 | ✅ **已实证** | `DStereoV2.4_int8 + YOLOv12n` `bpu0=61%~68% / 48.1°C`、OOM `exit=137` 精准隔离 |
| **v0.2.0 / P1–P2** | `N=16` 通用受肉契约、`body_adapter` 铁笼、`C++20 RTC`、`Koopman-MPC` 与全栈实测 | ✅ **已实证** | 四端代码生成、`C++20` `500Hz` 加速 **`167.4×`**、`Koopman-MPC` `18.89 mm`、[案例 #4](docs/profiling/case-04-rdkx5-python-vs-cpp20-rtc-bench.md) / [案例 #5](docs/profiling/case-05-rdkx5-sys1-fullstack-vision-koopman-rt.md) |
| **P3** | 柔体触手物理样机组装、M 核 `v0.2.0` 固件升级与 5s 自标定闭环 | 🚧 **下一步** | 硬件选型已对齐 `shoggoth-mini`（`3× ST3215 12V 30kg` + `TPU 95A`），待采购与合装 |

---

## 核心真机实证摘要（`RDK X5 8GB`, `Linux 6.1.83 SMP PREEMPT aarch64`）

### 1. `M1.1` Linux 实时调度与 `cpuset` 隔离（[case-01](docs/profiling/case-01-rdkx5-rt-scheduling.md)）
- 8 核 `stress-ng` 满载下，默认 `SCHED_OTHER` 唤醒尾延迟 **`3098 μs`**；启用 `SCHED_FIFO 80 + mlockall + cpuset (Core 6-7)` 后压降至 **`48 μs`（64.5×）**；同时现场抓出“仅绑控制线程漏绑收包线程引发跨核锁争抢”（`54 → 302 → 75 μs`）。

### 2. `P2.2` 热路径 `Python 3.10 vs C++20` + `RTC` 消融（[case-04](docs/profiling/case-04-rdkx5-python-vs-cpp20-rtc-bench.md)）

| 分组 | 运行时 & 调度 | `compute_us p50 / p99 / max` | `tick_jitter_us p99 / max` | `hot_minor` | 结论 |
| :--- | :--- | :---: | :---: | :---: | :--- |
| **G2 加压 RT** (`500Hz, N=10000`) | Python 3.10 (`Core 6, FIFO 70`) | `980.46 / 1108.46 / 1557.92` | `75.48 / 114.48` | `223` | 单计算已占 **`55.4%`** 周期 |
| **G2 加压 RT** (`500Hz, N=10000`) | **C++20** (`Core 6, FIFO 70, mlock`) | **`3.54 / 6.62 / 12.12`** | **`21.22 / 74.46`** | **`0`** | **`p99` 快 `167.4×`**，仅占 **`0.33%`** |
| **G3 同核 CFS** (`500Hz, N=5000`) | Python 3.10 (`Core 2-5`, 混跑) | `871.79 / 1031.63 / 21170.27` | **`14388.84 / 28946.38`** | `120` | 丢 `7.2~14.5` 拍 |
| **G3 同核 CFS** (`500Hz, N=5000`) | C++20 (`Core 2-5`, 混跑) | `4.42 / 7.83 / 124.38` | `106.18 / 7561.34` | `20` | **无 RT 保护，C++ 仍卡 `7.56 ms`** |

- **`500Hz RTC` 消融**（`inject_delay=200ms`）：`max_step_delta` `1700 → 321 ticks`（**`5.30×`**），`max_jerk` 降低 **`5.39×`**，额外耗时仅 `+0.45 μs`。
- 含 **Amdahl 定律 + 三层性能税 + Roofline** 理论估算推导（粗估 `20×3×3 ≈ 180×`，吻合实测 `167.4×`）。

### 3. `System 1` 全栈双 BPU 同框实测（[case-05](docs/profiling/case-05-rdkx5-sys1-fullstack-vision-koopman-rt.md)）

| 层级 | 模块（硬件 / 语言） | 实测速度 / 延迟 | 关键边界 |
| :--- | :--- | :---: | :--- |
| **立体视觉** | `DStereoV2.4_int8` + 硬件 JPU（`BPU`） | **`9.82 Hz`**（`428` 帧, 有效像素 `99.63%`） | 锁 `10 fps` 留散热余量 |
| **语义检测** | `YOLOv12n` 共享内存（`BPU`） | **`9.33 Hz`**（`407` 帧, `infer=22ms`） | 与双目合计 **`bpu0=61%~68%`、`48.1°C`** |
| **连续大脑** | `:8091 MPPI (K=32,H=10) + 2D ZCBF`（Py） | **`10.0 Hz`**（`solve=33.5~40.3 ms`） | A55 单核极限 `~25~30 Hz` |
| **柔体自适应** | `Recursive Koopman-MPC + UKF`（Py, A55） | `p50=10.05 ms / p99=10.41 ms` | 误差 **`18.89 mm`**（vs PCC `31.98` / Broyden `43.55`），顶死 `100Hz` |
| **实时网关** | `C++20 RT-Gateway + RTC`（`Core 6, FIFO 70`） | **`500Hz`**: `compute p99=13.29 μs`, `jitter max=88.87 μs` | 双 BPU 下 DDR 争抢使 `p99` 翻倍，仍仅占周期 `0.66%`、**`hot_minor=0`** |
| **物理总线** | `1M/5Mbps CAN-FD`（`can0 ↔ STM32H723`） | **`100Hz` `1000/1000`**, `compute p99=87.29 μs` | **`ERROR-ACTIVE (tx 0 rx 0)`**，零错误零新增丢包 |

---

## 核心工程设计原则

- **单一真理源四端生成（SSOT + Codegen）**：跨核通用契约 [protocol.json](docs/contracts/protocol.json)（`v0.2.0`, `wire_hash=0x12D43D97`, `N=16`）由 [gen_protocol.py](tools/gen_protocol.py) 自动生成 C11（[omni_proto.h](firmware-zephyr/include/omni_proto.h)）、Python（[proto.py](edge-ros2/omni_gateway/proto.py)）、C++17/20（[omni_proto_v2.hpp](edge-ros2/cpp_gateway/include/omni_proto_v2.hpp)）与 DBC（[omni_proto.dbc](docs/contracts/omni_proto.dbc)），支持双向语义化版本区间握手与双帧同步。
- **4 函数 `body_adapter` 安全铁笼**：新身体只需实现 [body_adapter.h](firmware-zephyr/include/body_adapter.h) 4 个极薄函数，由 [body_safety_cage.c](firmware-zephyr/src/body_safety_cage.c) 与静态门禁严禁动态分配、阻塞 CAN、写 Flash 或越界执行。
- **舱壁隔离与防断电黑匣子**：通过 [docker-compose.rdkx5.yml](docker/docker-compose.rdkx5.yml) 硬隔离三容器；[blackbox_recorder.py](ops-agent/ops_agent/blackbox_recorder.py) 强制 `fsync` + 目录 `fsync` + `pre_checkpoint`（将断电丢失窗口压至 `~0.05s`）并隔离 `RT-Gateway`。
- **核心域零第三方依赖 & 机械门禁**：`edge-ros2/omni_gateway/`、`ops-agent/ops_agent/`、`tools/`、`harness/`、`experiments/m3_tentacle_koopman/` 保持纯 Python 3.12 标准库；提交前必须通过 [check_all.py](tools/check_all.py) **7 项**静态/动态门禁。

---

## 仓库结构导航

```text
omni-edge-infra/
├── AGENTS.md                        # AI-Native 工程宪法、开发红线与防绿灯抽查规范
├── docs/
│   ├── architecture.md              # RFC-001 完整三域架构、状态机与安全边界
│   ├── rfc-002-incarnation.md       # RFC-002 赛博灵魂受肉与 Body Manifest 规范
│   ├── rfc-003-agentic-continuum-tentacle.md  # RFC-003 柔体触手受肉、RTC 与 Koopman-MPC 设计
│   ├── roadmap.md                   # M1–M3 真机硬核冲刺路线图
│   ├── patterns-cheatsheet.md       # 核心系统架构模式速查与面试打卡题库
│   ├── adr/                         # 架构决策记录 (0001–0004)
│   ├── contracts/                   # protocol.json (v0.2.0 唯一真理源) + omni_proto.dbc
│   ├── profiling/                   # case-01 ~ case-05 真机 Profiling 与对比报告
│   └── career/real-hardware-war-stories-and-pitfalls.md  # #1–#30 真机踩坑与风险台账
├── firmware-zephyr/                 # Domain A: Zephyr RTOS + body_adapter 安全铁笼
├── edge-ros2/
│   ├── omni_gateway/                # RT-Gateway 网关核 + frame_sync 握手/双帧同步
│   └── cpp_gateway/                 # C++17/20 零堆 RTC 实时网关与 RDK X5 构建脚本
├── ops-agent/                       # Domain B-3: 触发式防断电内存黑匣子 (fsync + pre_checkpoint)
├── experiments/
│   ├── m1_m2_full_loop/             # 物理 5Mbps CAN-FD 桥接、Policy X/Y、cgroup OOM 与双 BPU 探针
│   ├── m2_continuous_brain/         # 双 BPU 连续大脑 (:8091 MPPI + 2D ZCBF QP)
│   ├── m2_cpp_bench/                # RDK X5 Python vs C++20 与 System 1 全栈实测脚本及原始日志
│   └── m3_tentacle_koopman/         # 纯标准库 Recursive Koopman-MPC + UKF + 三路消融
├── docker/                          # Linux vcan0 脚本与 RDK X5 三容器 cgroups 编排
├── harness/                         # bench_ipc / bench_py_vs_cpp / glassbox_harness
├── infra-platform/                  # Domain C: 运维控制面与薄 FastAPI/WS 骨架 (已冻结)
├── tools/                           # gen_protocol.py / candecode.py / check_all.py
└── tests/                           # 含 C11/C++ ABI 与负面路径守卫的单元测试 (118 tests)
```

---

## 一键校验与复现

```bash
# 1. 全仓 7 项只读门禁（契约四端同步 / .sh 纯 LF / 零依赖 / 隔离扫描 / C 安全铁笼 / 118 单测 / SLO）
python -B tools/check_all.py

# 2. 本地 Python vs C++17/20 + RTC 消融对照基准
python -B harness/bench_py_vs_cpp.py --frames 200 --rate-hz 100

# 3. 柔体触手三路消融（Analytic PCC vs Local Broyden vs Recursive Koopman-MPC）
python -B -m experiments.m3_tentacle_koopman.run_ablation

# 4. RDK X5 真机一键复现（P2.2 基准与 System 1 全栈同框）
bash experiments/m2_cpp_bench/run_rdkx5_p2_2_bench.sh
bash experiments/m2_cpp_bench/run_rdkx5_sys1_fullstack_bench.sh
```
