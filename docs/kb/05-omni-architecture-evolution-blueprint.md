# 05. `omni-edge-infra` 演进总蓝图：从 M1–M3 真机闭环到 Omni 多形态底座

> **本章核心作用**：把第 01–04 章的全球产业趋势、物理与控制边界、功耗热电规律及量产交付门槛，全部**收束落地回 `omni-edge-infra` 自身的代码、契约与路线图**，同时严防战线失控——明确哪些今天绝不能乱改（保护 M1–M3 冲刺节奏），哪些作为下一阶段正规 RFC/ADR 演进方向。

---

## 一、现状红绿灯体检：我们的真实站位

对照 [2026-12-13-redteam-code-audit.md](../audits/2026-12-13-redteam-code-audit.md)（全仓工程红队审计）与 [tier1-architecture-gap-review.md](../../model-lab/docs/tier1-architecture-gap-review.md)（一流研究差距评审）：

| 维度 | 当前状态（已打赢的硬核地基） | 对标行业一流 / Omni 终局的关键缺口 |
| :--- | :--- | :--- |
| **跨核通信与契约** | `docs/contracts/protocol.json` 单一真理源生成 C/Py 协议；`check_all.py` 43 项测试全绿；零第三方核心依赖 | 当前绑死 `SocketCAN`（`RDK X5 ↔ STM32H7`）与单一 `vx/wz` 差速车语义；缺少高带宽共享内存通道与多关节通用原语槽位 |
| **实时与安全隔离** | `M1.1` 真机实测 `cyclictest Max 3098μs → 48μs`（64.5x）；`M1.2` M7 已点亮；`Ops-Agent` 黑匣子严格物理剥离出 `RT-Gateway` | `LocalSafetyShield` 目前是一维标量减速（`cbf_safety_filter.py` 证明斜向对抗会碰撞）；尚无硬件双通道 `STO/SBC` 接线与高温 DVFS 降级状态机 |
| **受肉（Incarnation）适配** | `RFC-002` 已确立 `L3→L2→L1→L0` 信任根切分、`Body Manifest v1` 与四步验证流水线思想 | `Body Manifest` 缺执行器物理（QDD vs 谐波、掉电抱闸）、热电上限与 `Active SysID` 包络；`Micro-Probe` 停留在极性验证，未带 `RMA` 在线摩擦/负载估计 |
| **端侧 AI 与数据飞轮** | `model-lab/` 已打通 5 条 Colab Track（`LeWM` / `Shortcut` / `ACT+QAT` / `Dreamer→65K` / `RGB-D+RTC+CBF+OOD`）及 `mcap_to_lerobot_bridge` | 尚未在 `RDK X5` 真机上完成 `horizon_mapper` INT8 `.bin` 上板与 `cgroups` CPU/RAM/BPU 实测（`case-03` 待执行） |

---

## 二、`Body Manifest v2` 演进草案（面向下一阶段 RFC，不改现有 v0.1.0）

结合第 02、03、04 章推导出的物理与安全硬约束，未来 `RFC-002` 升级版 `Body Manifest v2` 应在现有 `kinematic_bounds` 与 `sensors` 之外，强制增加 **4 个系统工程契约块**：

```json
{
  "manifest_version": "2.0-draft",
  "body_id": "omni-wheeled-amr-v1",
  "actuator_physics": {
    "drive_type": "PLANETARY_QDD_OR_DC_GEAR",
    "gear_ratio": 19.2,
    "backdrivable": true,
    "torque_sensor_present": false,
    "power_loss_behavior": "FREE_ROLL_NO_HOLD_BRAKE"
  },
  "power_thermal_envelope": {
    "battery_wh": 148.0,
    "bus_voltage_v": 14.8,
    "max_peak_current_a": 20.0,
    "soc_throttle_warn_c": 74.0,
    "soc_throttle_critical_c": 80.0,
    "brownout_cutoff_v": 12.6
  },
  "safety_channel": {
    "has_hw_sto": false,
    "has_hw_sbc_brake": false,
    "watchdog_timeout_ms": 200,
    "cbf_footprint_radius_m": 0.22
  },
  "sysid_bounds": {
    "probe_max_speed_ratio": 0.15,
    "probe_duration_ms": 200,
    "online_rma_enabled": false
  }
}
```

### 为什么这 4 个字段决定“真 Omni”能否安全上机？
1. **`actuator_physics.power_loss_behavior`**：告诉 L2 Adapter 与急停编排器——切 `STO` 断电时这具躯体是“原地锁死”、“自由滑行”还是“重臂自由砸落（必须先走 `SS1` 归位再锁 `SBC` 抱闸）”！
2. **`power_thermal_envelope`**：直接对接 [power_thermal_budget.py](../../model-lab/tools/power_thermal_budget.py) 逻辑，让 `RT-Gateway` 知道不同机壳与芯片的真实节流温度与欠压线。
3. **`safety_channel.cbf_footprint_radius_m`**：让 [cbf_safety_filter.py](../../model-lab/tools/cbf_safety_filter.py) 的 2D 安全护栏无需硬编码车身半径，换上大躯体或挂载机械臂后直接按 Manifest 自动放大避障安全包络。
4. **`sysid_bounds`**：将安全微动测试（Micro-Probe）与后续在线 `RMA` 辨识的激励极限锁死在物理安全域内。

---

## 三、通信传输抽象与功耗/热感知控制状态机

### 1. `Transport` 抽象的三代硬件平滑平替路径
遵循 `AGENTS.md` “保留抽象，不自造中间件”原则，网关接口 `IRobotTransport` 未来通过薄适配层覆盖三类物理拓扑：
- **Gen 1（当前真机）**：`RDK X5 + STM32H723` → **`SocketCAN (CAN-FD)`**（1~5Mbps，已验证确定性调度）；
- **Gen 2（单颗异构融合芯片，如 `RDK S100P`）**：同片 A78AE + Cortex-R52 → **`RPMsg / 共享内存环形缓冲区`**（纳秒/微秒级跨核，省去 CAN 物理收发开销，仍保留同一套 `omni_proto` 二进制帧语义）；
- **Gen 3（多肢体高维平台，如 `Jetson Orin/Thor` + 多足/双臂）**：A 核多容器/多节点之间用 **`iceoryx2` 零拷贝共享内存 + `zenoh-bridge-ros2dds`**，底盘/关节用 **`EtherCAT` 或多路 `CAN-FD`**。

### 2. 热/电感知分层降级控制状态机（接入 `RTGatewayCore` 的蓝图）

```mermaid
stateDiagram-v2
    [*] --> NORMAL_FULL_POLICY
    NORMAL_FULL_POLICY --> THERMAL_THROTTLE_DEGRADED : "SoC Temp >= throttle_warn_c"
    THERMAL_THROTTLE_DEGRADED --> NORMAL_FULL_POLICY : "Temp <= warn - 6C (迟滞防抖)"
    NORMAL_FULL_POLICY --> LOW_BATT_SAFE_LIMP : "V_bus <= brownout_warn_v"
    THERMAL_THROTTLE_DEGRADED --> LOW_BATT_SAFE_LIMP : "V_bus <= brownout_warn_v"
    LOW_BATT_SAFE_LIMP --> PRE_SHUTDOWN_FLUSH : "V_bus <= cutoff_v (持续300ms)"
    PRE_SHUTDOWN_FLUSH --> HARDWARE_SAFE_HALT : "Ops-Agent fsync 黑匣子完成"
```

- **`NORMAL_FULL_POLICY`**：`S2 (15Hz 世界模型/VLA) + S1 (RTC + 2D CBF) + S0 (100Hz/1kHz M7)` 全速协同；
- **`THERMAL_THROTTLE_DEGRADED`**：主动把 `S2` 推理降频或切换为蒸馏剪枝后的 `Tiny Edge Actor`（省去热功耗、避开 Linux 内核随机 DVFS 长尾抖动），同步收紧底盘最高加速度限制以削减电机向腔体的二次加热；
- **`LOW_BATT_SAFE_LIMP`**：禁止高功耗动作、优先触发自动返航或安全停靠；
- **`PRE_SHUTDOWN_FLUSH`**：冻结所有主动运动指令（M 核锁零或下发 `SS1`），通知 `Ops-Agent` 在 `300~500ms` 窗口内落盘关机前最后一段黑匣子轨迹，避免断电撕裂文件。

---

## 四、防走偏双阶段实施护栏（Phase A vs Phase B）

**这是本知识库最重要的一条纪律护栏**——防止学了太多宏观全景和远期架构后，反而把当下最重要的主线拖垮：

### Phase A：2026–2027 真机实证与高薪系统岗冲刺期（**当前唯一最高优先级，严格执行 [docs/roadmap.md](../roadmap.md)**）
- **绝对纪律**：**不扩写新功能外围、不碰量产合规文档/Yocto、不盲目换多形态硬件。**
- **聚焦 3 件事把简历含金量打到 45k+ 顶格**：
  1. **完成 M1.2 真机 CAN-FD + M7 硬实时闭环**：按 [case-02-m7-canfd-mcuboot-dcache-plan.md](../profiling/case-02-m7-canfd-mcuboot-dcache-plan.md) 跑通 `RDK X5 ↔ NUCLEO-H723ZG` 100Hz 往返、故意复现并修复 DMA/D-Cache 一致性 Trap、`MCUboot` 断电回滚与 Stack High-Water Mark 实测；
  2. **完成 M2 BPU 容器隔离闭环**：按 [case-03-m2-bpu-isolation-plan.md](../profiling/case-03-m2-bpu-isolation-plan.md) 把 `model-lab` 训练出的剪枝模型转 `bayes-e` `.bin` 部署进 `AI-Perception` 容器，用 Docker `cgroups` 压测“视觉满载 + 故意内存爆炸时 `RT-Gateway` 心跳 `P99` 依然稳在毫秒级以内”；
  3. **完成 M3 AI-Native 黑匣子 + RCA 排障门面**：真机复现 `candecode + GlassboxHarness + mcap_to_lerobot_bridge` 完整排障与数据闭环，并按 `docs/audits/2026-12-13-redteam-code-audit.md` 修复关键高危工程隐患。

### Phase B：长期“OMNI / 道成肉身”开源与产品化演进期（待 Phase A 闭环后再解锁）
1. **将 `2D ZCBF` 护栏（`cbf_safety_filter.py`）与 `RTC` 调度器（`rtc_chunk_scheduler.py`）正式并入 `edge-ros2/` 网关并升级协议 v0.2**；
2. **落地 `Body Manifest v2` 与 `Safe Micro-Probe` 扩展辨识**，并接上**第二具完全异构的物理躯体**（推荐低成本桌面双轴云台或微型机械臂，实证同一套 `RT-Gateway + Ops-Agent + Incarnation Adapter` 零改内核切换两具身体）；
3. **补齐产品化基建**：`SquashFS/EROFS` 只读根文件系统 + `RAUC` A/B OTA、`HIL` 温箱压测台架、以及带硬件 `STO/SBC` 的安全载板。

---

## 五、全局设计权衡（Design Trade-offs）

- **备选方案 A（立刻推翻 `omni-edge-infra` 当前协议与架构，直接重写通用 `Manifest v2 + ROS2/iceoryx2 + RAUC` 全套）**：
  - **为何坚决反对**：会直接破坏已通过 43 项单测的 P0/M1.1 稳定基座，推迟 `NUCLEO-H723ZG` 上板与 `RDK X5` BPU 实测至少 2~3 个月，陷入“永远在搭架子却没有一组真机 Profiling 实证数据”的开源烂尾陷阱。
- **选择“Phase A 保真机纵切实证、Phase B 按 RFC 渐进吸纳 Omni 远期蓝图”**：
  - **选择理由**：既保证了 2027 年求职核心筹码（真实的 M7 DMA/Cache、Linux PREEMPT_RT、BPU `cgroups` 隔离与 AI 压测数据）按期交付，又把“道成肉身”与“行业一线架构/量产壁垒”全部体系化沉淀为可演进的 RFC 蓝图与仿真工具。
  - **付出代价**：Phase A 期间部分远期设计（如多机械臂关节总线协议、`Body Manifest v2` 与 `RAUC` 只读根文件系统）仅以规格草案与独立原型工具存在于 `docs/kb/` 与 `model-lab/`，暂未进入 `firmware-zephyr/` 或 `edge-ros2/` 生产环。
  - **推翻条件**：一旦 M1–M3 全部真机闭环实测数据归档封存（或正式进入商业硬件产品立项），即可立刻解除 Phase A 冻结令，按 Phase B 顺序开启 `v0.2` 契约与多躯体真机受肉。
