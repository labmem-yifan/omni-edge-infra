# `omni-edge-infra` 系统架构定稿（RFC-001）

> **文档状态**：Baseline Finalized（Rev 1.1，已完成首轮红队 Review 修订；随阶段演进通过 ADR 增量修订）  
> **关联契约**：[protocol.json](file:///D:/Projects/omni-edge-infra/docs/contracts/protocol.json)（`v0.1.0`）  
> **关联决策**：[0001-p0-sandbox-and-protocol-contract.md](file:///D:/Projects/omni-edge-infra/docs/adr/0001-p0-sandbox-and-protocol-contract.md)

---

## 一、需求基线、开源能力边界与最终产品定义

### 1.1 核心需求清单

1. **目标定位**：打造一套具备真实交付潜力的端-边异构移动机器人软件定义底座与 AI-Native 基础设施，打通 **“底层 RTOS 与总线确定性 + 异构资源隔离 + SOA 软件定义 + 层次化 & 端到端 VLA 协同 + 可观测黑匣子 + AI-Native 调优/排障 Harness”**。
2. **开发原则**：
   - 不做硬件画板与电路焊接，外设与车架选用现成集成件；
   - 底层 100Hz/1kHz 电机闭环（抗饱和 PID、速度斜坡限制、里程计解算）封装为标准模块；
   - 坚持 **0 元沙盒前置验证 + 纯软全速先行 + 硬件单变量纵切点火**。
3. **关键架构能力**：
   - **M-core + A-core + NPU 异构打通**：明确各域边界，并通过 `Stress-Lab` 主动顶着性能上限理解 **功耗（Power/DVFS）、内存（RAM/zram/Zero-Copy）与算力调度**。
   - **SOA 强软件定义**：原子服务目录与开机能力自发现，实现硬件与业务脚本/AI 编排解耦。
   - **双执行通道并行**：同时支持 **云边 System 2 + 端侧 Mini-VLA / Skill 执行** 与 **确定性控制脚本**，支持安全互斥仲裁与互相嵌套。
   - **极致模块化扩展**：可无痛加装陀螺仪、抗倾覆保护、机械手等外设，并利用 Zephyr `Zbus` 插件化逐个消化车规功能（E2E / UDS-DTC / NM / SecOC）。
   - **AI-Native 工程闭环**：内置确定性 `Agent Harness`，驱动调优 Agent 与根因分析（RCA）Agent。

### 1.2 开源底座复用与自研边界

| 层次 | 复用的开源项目 / 标准底座 | 复用范围（不重造轮子） | 自研核心（架构与 Infra 含金量） |
| :--- | :--- | :--- | :--- |
| **M-core RTOS 与 OTA** | `zephyrproject-rtos/zephyr` + `MCUboot` | 抢占式线程调度、设备树（`.overlay`）、FDCAN 驱动、`Zbus`、双槽签名与回滚 | 跨核状态机、200ms 看门狗与 `Safety Veto`、插件化模块骨架、电源时序 |
| **A-core + NPU 感知** | `D-Robotics TogetheROS.Bot (TROS.B)` | `hobot_sensor`、`hobot_dnn`、`hobot_stereonet`、`hobot_codec`、`hbm_img_msgs` 零拷贝 | 三容器 `cgroups` 硬隔离、25Hz 视觉 3D 接地、后台“语义哨兵”与 Mini-VLA 部署 |
| **通信与导航骨架** | `ROS 2`（DDS + `zenoh-bridge-ros2dds`）+ `linorobot2` | 标准消息/Service/Action/Lifecycle 模型、URDF/TF/EKF/`SLAM Toolbox`/`Nav2` 骨架 | `can_gateway_node`、SOA 动态能力注册表、双通道 `Arbiter` 与 `Local Safety Shield` |
| **观测与工程范式** | `MCAP` + `foxglove_bridge`；借鉴 `zenbedded` / `OpenMower V2` | 行业标准录像格式与实时可视化；无代理/安全看门狗工程思想 | 30s 内存环缓冲触发式黑匣子、Web OTA 平台、`Agent Harness` 与 `Stress-Lab` |

### 1.3 最终产品定义：`OmniEdge Sentry`

- **产品定位**：一款**软件定义的端-边异构移动智能巡检与寻物终端**，同时作为面向 `RDK X5 + STM32` 的**开源 Robotics Infra 参考底座**。
- **物理形态**：桌面/室内轻量级轮式智能移动终端（无需机械臂，体积小巧，可在家中或工位稳定运行）。
- **4 个 3 分钟现场可验证的核心交付场景**：
  1. **双通道自主任务（确定性脚本 + 云边/端侧 VLA）**：Web 后台下发确定性巡检脚本按线运行；后台 NPU“语义哨兵”识别目标或异常后抢占租约，触发云端 VLM/LLM 决策并调度本地视觉接地或端到端 Mini-VLA 精准靠近停靠（全程受本地避障护栏兜底）。
  2. **故障隔离、触发式黑匣子与 AI 根因诊断（RCA）**：现场 `kill -9` 杀掉视觉容器时，车辆平滑降级悬停、实时心跳不断且容器自愈；断总线/杀网关时 M 核 200ms 内硬切 `SAFE_STOP`。系统自动落盘含故障前 30s + 后 10s 的 `.mcap` 黑匣子，Web 端回放同时由 RCA Agent 直接定位根因。
  3. **Web 一键安全 OTA 与防变砖自动回滚**：Web 后台向 STM32 推送故意埋错的新固件 → 经 CAN-FD 快速刷写 → 重启自检失败 → `MCUboot` 自动回滚至上一版可用镜像并上报闭环状态。
  4. **AI-Native `Stress-Lab` 与自调优闭环**：拉满 8 核 + 10 TOPS NPU + 内存限额压测，复现未隔离时控制端 P99 延迟飙红 → 启动 Tuning Agent，经 `Agent Harness` 自动完成多轮绑核/调度优先级/限流迭代，把系统压回 SLO 达标区并输出量化对比报告。

---

## 二、硬件路线、总线选型与预算/调试预期

### 2.1 目标硬件与平替路线

- **主路线（高性价比异构双芯）**：
  - **算力主控（A-core + NPU）**：`D-Robotics RDK X5 (8GB)`（8 核 Cortex-A55 @ 1.5GHz + 10 TOPS INT8 BPU + 原生 CAN-FD 接口 + 双 MIPI CSI + Wi-Fi 6，原生 Ubuntu 22.04 + ROS 2 + TROS.B；配套 64GB 高速 TF 卡、散热与专用 `DC 5V/5A Type-C` 电源）。
  - **实时安全控制（M-core）**：`STM32H723`（`ST 官方原装 NUCLEO-H723ZG`，Cortex-M7 @ 550MHz，1MB Flash / 564KB RAM，原生 3x FDCAN + 板载 RJ45 百兆以太网 + 板载 `STLINK-V3E` 含虚拟串口，原厂免焊排针）+ 3.3V 免焊 CAN-FD 收发器（如 `TJA1044` / `TCAN1044`，**禁用不支持 CAN-FD 高速段的 `TJA1050` / `SN65HVD230`**）+ `SH1.0 3P` 转杜邦线对接 RDK X5 板载 `TCAN4550`（自带板载 `120Ω` 终端电阻开关）；详见 [ADR-0002](adr/0002-mcore-stm32h723-selection.md)。
  - **功率监控外设**：`INA260` 电流电压传感器模块（I2C 接入 M 核，用于软件 Power Manager 与功耗画像）。
- **平滑平替路线**：若后续需要纯本地离线运行 3B–7B 端侧 VLM/VLA 或使用 CUDA / TensorRT / Isaac ROS，可凭借 Docker 容器与契约抽象，将算力主控平滑替换为 `NVIDIA Jetson Orin Nano Super (8GB, 67 TOPS Sparse INT8, LPDDR5 102 GB/s)`。

### 2.2 为什么跨芯片主总线选 CAN-FD 而不是 Ethernet？

1. **硬件级确定性与零协议栈开销**：CAN-FD 由帧 ID 做纯硬件非破坏性仲裁（高优控制/急停报文硬件抢占管理帧），配合 MCU FDCAN 硬件过滤器几乎零 CPU/RAM 开销；而 MCU 跑以太网需挂 `LwIP`/TCP/IP 协议栈，消耗大量 RAM 并引入队列与广播抖动。
2. **总线菊花链扩展**：CAN-FD 天然支持一拖多串联（底盘、IMU、BMS、未来关节电机/机械手），无需在小车内塞入多口以太网交换机。
3. **抗干扰与车规生态兼容**：差分总线天然抗电机电磁干扰，且直接对齐 E2E、UDS、NM、SecOC 等车规协议栈实践。
4. **带宽足以覆盖 OTA**：5Mbps 数据段速率下，64B 帧滑窗传输 100KB–256KB Zephyr 固件仅需约 2–5 秒。
5. **保留 Ethernet/`zenoh-pico` 双总线演进位**：`protocol.json` 与 M 核 `Thread_Bus` 保持传输抽象；由于 `NUCLEO-H723ZG` 原生板载 RJ45 百兆网口，后续可在不换板前提下平滑演进为“CAN-FD 跑实时安全控制 + 以太网跑快速 OTA / `zenoh-pico` 原生 SOA 节点”的 Zonal 双总线架构（详见 [ADR-0002](adr/0002-mcore-stm32h723-selection.md)）。

### 2.3 调试工具、装车供电隔离与预算预期

- **必备调试小工具**：`NUCLEO-H723ZG` 板载 `STLINK-V3E`（自带 SWD 烧录与虚拟串口）且 `RDK X5` 板载 `CH340` Micro-USB 调试串口，因此**无需额外购买 `ST-Link V2` 与 `USB 转 TTL`**，仅需备 2 根带数据传输功能的 Micro-USB 数据线即可；另配 8 通道 24MHz 简易 USB 逻辑分析仪（配合 `PulseView` 测 I2C/UART/CAN 及 `Thread_Ctrl` GPIO 翻转周期）和入门级数字万用表（测电源与总线 `60Ω` 终端并联阻值）。前期直接利用 RDK X5 原生 `can0` + `candump` 抓包，无需先购入昂贵独立 USB-CAN-FD 分析仪。
- **P5 装车独立双电源轨规范（强约束）**：严禁电机动力与算力主板共用未经隔离的大电流回路。装车时采用物理独立的双电源轨：**算力轨**由独立 `5V/5A` 稳压模块或大功率 PD 移动电源专供 RDK X5，**动力轨**由带保护板的 `12V` 锂电池独立供电机驱动与底盘，防止电机启停瞬间拉低电压导致 A 核掉电重启或损坏 TF 卡文件系统。
- **分期预算与周期预期**：桌面开发期（P1–P4）约 `¥1,250 ~ ¥1,550`；实体装车期（P5，现成带编码器轮式底盘 + 双轨供电 + 相机/可选激光雷达）约 `¥450 ~ ¥1,200`；在 Google AI Ultra 辅助下，全量交付周期约 `3 ~ 4 个月`。

---

## 三、三域隔离拓扑与运行机制

```text
+-----------------------------------------------------------------------------+
| [Domain C: Control Plane & AI-Native Infra] (Web 控制台 / PC / 云端)         |
|  - Web Ops & OTA Console (FastAPI + TSDB + React/Vue)                       |
|  - Cloud VLM / LLM (System 2 慢思考: 0.2~1 Hz, 输出结构化 Action Primitives)  |
|  - Tuning / RCA Agent  <--->  Agent Harness (Replay / Metrics / SLO Guard)  |
+--------------------------------------+--------------------------------------+
                                       │ HTTP / WebSocket / Foxglove / Zenoh
+--------------------------------------▼--------------------------------------+
| [Domain B: Edge Compute Domain] (RDK X5: 8x Cortex-A55 + 10 TOPS BPU, 8GB)  |
|  Ubuntu 22.04 Host + Docker cgroups 硬隔离                                  |
|  ├── Container 1 [RT-Gateway] (Core 6-7 独占绑核 + 高优先级, 无重模型/无大IO)|
|  │    ├── can_gateway_node (SocketCAN can0 <-> ROS 2 实时Topic/事件)        |
|  │    ├── soa_registry & lifecycle_orchestrator (能力自发现与总编排)         |
|  │    ├── motion_arbiter (Script vs VLA 租约仲裁 + 优先级抢占)               |
|  │    ├── local_safety_shield (本地障碍物/动力学护栏一票否决)                |
|  │    └── power_sequencer (软硬协同安全下电守护)                             |
|  ├── Container 2 [AI-Perception] (Core 2-5 + --memory=3g + BPU)             |
|  │    ├── TROS.B 原生 DDS 零拷贝图像链 (hobot_sensor/dnn/stereonet/codec)   |
|  │    └── Mini-VLA / Visual Grounding (25Hz 3D 接地 + 10-20Hz 端到端小策略) |
|  └── Container 3 [Ops-Agent] (Core 0-1 + 低优 Best-Effort)                  |
|       ├── mcap_blackbox (30s 内存环缓冲 + 故障触发低IO落盘写入器)            |
|       └── cloud_vla_bridge + zenoh-bridge-ros2dds + foxglove + ota + harness|
+--------------------------------------+--------------------------------------+
                                       │ 物理总线: CAN-FD (can0, 1M/5Mbps, 64B)
+--------------------------------------▼--------------------------------------+
| [Domain A: Real-Time Safety Domain] (STM32H723 M7 + Zephyr RTOS + MCUboot) |
|  - 硬件 ISR       : FDCAN RX / 急停 GPIO / 编码器捕获 (快进快出, 严禁阻塞)    |
|  - Thread_Ctrl    : 最高优抢占 (100Hz 闭环 + 200ms 看门狗 + 状态机)          |
|  - Thread_Bus     : CAN-FD 收发与 CRC-16/CCITT-FALSE 校验                    |
|  - Thread_Pwr     : 10Hz INA260 采样 + 过流/欠压判决 + 栈水位上报            |
|  - Thread_OTA     : 最低优事件唤醒 (仅 IDLE_LOCKED/维护态写 Flash + MCUboot) |
|  - Zephyr Zbus    : 静态零 malloc 发布-订阅总线 (含全局 Safety Veto 位图)     |
+-----------------------------------------------------------------------------+
```

### 3.1 Domain A（M-core）职责与调度规则

- **定位**：不是哑透传节点，而是**运动控制执行闭环 + 安全最终裁判 + 电源时序管家**。A 核仅下发整车目标速度 `(vx_mm_s, wz_mrad_s)`，M 核完成逆运动学、双轮 PID 与硬件编码器里程计闭环。
- **Zephyr 线程优先级模型**（数字越小优先级越高）：
  1. `ISR`：仅将 CAN 帧写入 `k_msgq` 或置位硬件急停原子标志。
  2. `Thread_Ctrl`（当前 P0 `prio=2`，`10ms / 100Hz`）：检查 200ms 心跳看门狗与 `Safety Veto` 位图 → 维护状态机 → 刷新控制输出 → 发布 `TLM_CHASSIS_FAST`。
  3. `Thread_Bus`（当前 P0 `prio=3`）：阻塞读取 `can_rx_msgq` → 校验 CRC16 → 更新 `chan_motion_cmd` 或处理 `SYS_MGMT_REQ`（收到 `CLEAR_FAULT` 时必须先清零运动目标并刷新 `rx_uptime_ms`，再清 `veto_mask` 并回发 `SYS_MGMT_RSP`）。
  4. `Thread_Pwr`（中优先级 `10Hz`）：读取 `INA260` 与 MCU 温度、`CONFIG_THREAD_ANALYZER` 栈水位，触发欠压/过流否决与 `PRE_SHUTDOWN` 时序。
  5. `Thread_OTA`（最低优先级，平时挂起）：仅在 `IDLE_LOCKED`/维护态写入 MCUboot Secondary Slot，防止擦写 Flash 抢占实时总线。
- **模块化插件骨架（Zephyr `Zbus`）**：通过 `CONFIG_ZBUS=y` 在编译期静态分配通道（零 `malloc`）。当前 P0 已落地 `chan_motion_cmd` 与 `chan_safety_state`；后续加装陀螺仪（`mod_imu.c` 发布 `chan_imu`）、抗倾覆（`mod_anti_tipover.c` 订阅 `chan_imu` 并置位 `TIPOVER` 否决位）均实现零耦合插拔。

### 3.2 Domain B（A-core）三容器隔离设计

- **`Container 1 [RT-Gateway]`**：`cpuset` 独占 Core 6–7 + 高调度优先级，与重 AI 负载及突发磁盘 IO 彻底物理隔离；仅运行轻量级实时网关、仲裁、安全护栏、状态编排与关机守护，确保算力/IO 打满时 100Hz 心跳零抖动。
- **`Container 2 [AI-Perception]`**：限核 Core 2–5 + `--memory=3g` 硬上限 + 挂载 BPU 设备；内部维持 `TROS.B` 原生图像零拷贝，发生 OOM 或超时仅重启本容器，由编排器降级车速，绝不连累 `RT-Gateway`。
- **`Container 3 [Ops-Agent]`**：运行于 Core 0–1 的 Best-Effort（低 CPU/IO 权重）服务，承载 **`mcap_blackbox` 环形缓冲与磁盘落盘写入器**、云端桥接、`zenoh-bridge-ros2dds`、`foxglove_bridge`、`ota_agent` 及 `Agent Harness`。将黑匣子磁盘落盘隔离至此容器，可避免故障发生瞬间几十 MB 写卡抖动反噬 `RT-Gateway` 的实时心跳。

---

## 四、通信中间件、SOA 架构与协议契约

### 4.1 分层通信中间件

| 链路 | 技术选型 | 设计理由 |
| :--- | :--- | :--- |
| **M-core ↔ A-core** | `SocketCAN (can0)` + STM32 `FDCAN` + `protocol.json` 代码生成 | 硬件确定性仲裁，不把重型 DDS 塞入 MCU |
| **`AI-Perception` 容器内部** | `ROS 2` 默认 DDS + `TROS.B` 零拷贝（`hbm_img_msgs`） | 保持与 `TROS.B` 原生硬件编码/图像零拷贝完全兼容，避免强切 RMW 引发兼容风险 |
| **跨容器 / 车云无线延伸** | `ROS 2` + `zenoh-bridge-ros2dds` | 仅桥接轻量级结构化感知结果、SOA 服务与遥测，既享 Zenoh 跨网穿透又不破坏内部零拷贝 |
| **运维与可观测** | `MCAP` + `foxglove_bridge` (WebSocket) + FastAPI (REST/WS) | 行业标准回放格式 + 轻量前后端交互 |

### 4.2 CAN-FD ID 分域规划与 P0 帧契约（`docs/contracts/protocol.json` `v0.1.0`）

- **ID 分域规划**：`0x100~0x1FF` 底盘运动与安全；`0x200~0x2FF` 传感器与电源遥测；`0x300~0x3FF` 系统管理与 OTA；`0x400~0x4FF` **预留扩展执行器域**（云台/机械手）。
- **总线参数**：`can0`，MTU `64B`，仲裁段 `1Mbps` / 数据段 `5Mbps`，看门狗超时 `200ms`。所有帧尾部强制携带 `CRC-16/CCITT-FALSE`，C 端编译期通过 `_Static_assert` 校验帧长 `<= 64B`。

| CAN ID | 帧名 | 方向 | 周期 | 长度 | 核心字段 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `0x101` | `CMD_MOTION_HB` | A → M | 100Hz | 16B | `seq_id(u16)`, `a_ts_ms(u32)`, `vx_mm_s(i16)`, `wz_mrad_s(i16)`, `req_state(u8)`, `exec_mode(u8)`, `flags(u8)`, `reserved(u8)`, `crc16(u16)` |
| `0x201` | `TLM_CHASSIS_FAST` | M → A | 100Hz | 26B | `seq_id(u16)`, `m_ts_ms(u32)`, `echo_cmd_seq(u16)`, `vx_act_mm_s(i16)`, `wz_act_mrad_s(i16)`, `ticks_l(i32)`, `ticks_r(i32)`, `fsm_state(u8)`, `reserved(u8)`, `fault_bits(u16)`, `crc16(u16)` |
| `0x202` | `TLM_POWER_HEALTH` | M → A | 10Hz | 16B | `bus_mv(u16)`, `curr_ma(i16)`, `power_mw(u32)`, `mcu_temp_dc(i16)`, `min_stack_free(u16)`, `cpu_pct(u8)`, `pwr_state(u8)`, `crc16(u16)` |
| `0x301` | `SYS_MGMT_REQ` | A → M | 事件 | 58B | `msg_type(u8)`, `payload_len(u8)`, `seq_id(u16)`, `arg_u32(u32)`, `payload(bytes[48])`, `crc16(u16)` |
| `0x302` | `SYS_MGMT_RSP` | M → A | 事件 | 58B | `msg_type(u8)`, `status(u8)`, `seq_id(u16)`, `arg_u32(u32)`, `payload(bytes[48])`, `crc16(u16)` |

- **已定义枚举与位图**：
  - `fsm_state`：`BOOT_PENDING(0)`, `IDLE_LOCKED(1)`, `ACTIVE(2)`, `DEGRADED_LOW_PWR(3)`, `SAFE_STOP(4)`, `SHUTDOWN_WAIT(5)`, `LOW_POWER_SLEEP(6)`
  - `exec_mode`：`NONE(0)`, `MANUAL(1)`, `SCRIPT(2)`, `VLA(3)`
  - `mgmt_msg_type`：`CLEAR_FAULT(1)`, `PRE_SHUTDOWN(2)`, `SHUTDOWN_ACK(3)`, `TIME_SYNC(4)`, `CAPABILITY_QUERY(5)`, `CAPABILITY_REPORT(6)`, `OTA_BEGIN(16)`, `OTA_CHUNK(17)`, `OTA_COMMIT(18)`
  - `safety_veto_bits`：bit0 `HEARTBEAT_TIMEOUT`, bit1 `OVERCURRENT`, bit2 `UNDERVOLTAGE`, bit3 `TIPOVER`, bit4 `ESTOP_HW`, bit5 `CRC_ERROR_BURST`
  - `capability_bits`：bit0 `CHASSIS_DIFF`, bit1 `IMU_6DOF`, bit2 `POWER_INA260`, bit3 `ARM_EXTENSION`

### 4.3 SOA 软件定义核心机制

1. **流式遥测与原子服务严格分离**：
   - 只读流式遥测（Pub/Sub）：`/odom_fast`、`/sensor/imu`、`/power/metrics`、`/perception/objects`、`/diagnostics`。
   - 标准化原子服务目录（Service / Action）：`ChassisService`（`Move` / `EmergencyStop` / `SetPowerMode`）、`PerceptionService`（`LocateTarget3D` / `CaptureSnapshot`）、`NavigationService`（`NavigateTo` / `RotateSearch`）、`BlackboxService`（`DumpIncident`），以及扩展预留 `ManipulatorService`（`MoveJoints` / `Grasp`）。
2. **动态服务发现与 `Capability Manifest`（类 SOME/IP-SD）**：开机握手时 M 核通过 `CAPABILITY_REPORT` 上报 `capability_mask`，A 核 `Service Registry` 动态激活对应原子服务与技能插件并同步 `Capability Manifest` 给脚本引擎与云端 VLA。
3. **Lifecycle 治理**：所有关键 SOA 节点挂接 ROS 2 `Lifecycle`（`Unconfigured → Inactive → Active → Finalized`），未就绪拒绝请求，过载时按状态机受控降级。

---

## 五、双执行通道（层次化 & 端到端 VLA + 确定性控制脚本）并行架构

### 5.1 云边协同快慢双脑 + 端到端 Mini-VLA

- **System 2（云端 VLM/LLM 慢思考，0.2–1Hz）**：接收车端变化驱动压缩后的关键帧与语义上下文，通过 Function Calling 输出结构化 Action Primitives（如 `approach_target`、`patrol_room`、`dock_to_marker`），**永不直出底层轮速**。
- **System 1（车端 RDK X5 快执行与 4 层适配，含端到端小策略闭环）**：
  1. `Cloud-Edge Bridge`：状态变化驱动抽帧压缩 + 上下文组装，断网/超时优雅退避。
  2. `Visual Grounding & Mini-VLA Policy`：
     - **25Hz 视觉 3D 接地**：把云端语义标签实时映射为局部 3D 坐标与目标速度；
     - **轻量级端到端 Mini-VLA（Visuomotor Policy）**：针对“纯视觉对准指定颜色地标/充电座自动停靠”等高频闭环技能，基于自采 `MCAP` 轨迹转换数据集训练轻量级 Vision-to-Action 策略（输出连续 `(vx, wz)` Action Chunk），量化部署在 NPU（或局域网 PC 推理回传）以 10–20Hz 执行，完整打通“采集 → 训练 → 量化部署 → 策略受控执行”的 VLA 闭环。
  3. `Skill Executor`：将高层原语拆解为本地闭环状态机、确定性 `Nav2` 调用或激活 Mini-VLA 策略。
  4. `Local Safety Shield`：结合深度/雷达障碍物距离与动力学限制将 `/cmd_vel_raw` 裁剪为 `/cmd_vel_safe`。

### 5.2 并行与仲裁逻辑

```text
[确定性脚本引擎 (Script Runner)]          [VLA 通道 (System 2 规划 + 接地/Mini-VLA)]
  • 固定巡检 / 标定 / 精准靠桩               • 自然语言理解 / 动态找物 / 视觉策略停靠
  • 可嵌套调用 vla_inspect() 子步骤          • 可通过 Tool Call 触发注册的 Script 原语
               │                                           │
               └──────────► [ Mode & Lease Manager ] ◄─────┘ (同一时刻仅一个 Owner 持租约)
                                       │
                                       ▼
                        [ Priority Command Arbiter ]
        (优先级: M核硬安全 > Local Safety Shield > 人工遥控 MANUAL > 当前租约 Owner)
                                       │
                                       ▼
                              CAN-FD -> M-Core
```

- **数据流常驻并行**：即使正在运行确定性脚本，`AI-Perception` 与黑匣子仍在后台并行充当**“语义哨兵”**，识别到异常事件立即发布 `EVENT_ANOMALY`，触发编排器抢占脚本并切入 VLA 或安全告警。
- **控制权单一租约互斥**：任意时刻仅允许一个 `exec_mode`（`MANUAL` / `SCRIPT` / `VLA`）持有运动租约，彻底消除指令打架。

---

## 六、状态机、故障隔离、黑匣子与车规扩展槽

### 6.1 M-core 主状态机与故障隔离矩阵

```text
[BOOT_PENDING] --(自检 + 心跳确认)--> [IDLE_LOCKED] --(req=ACTIVE & veto==0)--> [ACTIVE]
      │                                     ▲                                      │
      │(未确认重启)                         │(SYS_MGMT: CLEAR_FAULT)               │(>200ms超时 /
      ▼                                     │                                      │ 过流 / 重大Veto)
[MCUBOOT_ROLLBACK]                     [SAFE_STOP] <-------------------------------+
                                            │
                                (持续欠压触发 PRE_SHUTDOWN)
                                            ▼
                                     [SHUTDOWN_WAIT] --(SHUTDOWN_ACK 或超时15s)--> [LOW_POWER_SLEEP]
```

| 故障场景 | 检测者 | 隔离动作（防扩散） | 恢复策略 |
| :--- | :--- | :--- | :--- |
| **NPU 推理超时或 `AI-Perception` 容器 OOM** | A 核 `lifecycle_orchestrator` | 仅将 `AI-Perception` 置 `Inactive` 并降级巡航/悬停；`RT-Gateway` 照常喂心跳，不触发硬急停 | 容器重启后重新 `Configure → Activate` |
| **A 核卡死或 `RT-Gateway` 崩溃** | M 核 200ms 看门狗 | M 核立即清零目标速度并锁入 `SAFE_STOP` | A 核恢复后发送 `CLEAR_FAULT` 并恢复健康心跳 |
| **电池持续欠压** | M 核 `Thread_Pwr` | M 核先切断动力轨进入 `SHUTDOWN_WAIT`，发 `PRE_SHUTDOWN`；A 核停容器 `sync` 后回 `SHUTDOWN_ACK` | 防止 Linux 突然掉电损坏文件系统 |
| **OTA 坏固件跑飞** | `MCUboot` + 看门狗 | `BOOT_PENDING` 未在窗口期完成自检确认，重启自动回滚上一版 Golden Image | 零人工现场救砖 |

### 6.2 触发式 MCAP 黑匣子规范

- **常态缓存**：运行于 `Container 3 [Ops-Agent]`，订阅 `/cmd_vel`、`/odom_fast`、`/power_health`、`/diagnostics`、`/lifecycle_events`，在内存中维护最近 `30s` 滚动环形缓冲（硬上限 `64MB`）。
- **触发落盘**：当 `fault_bits` 跳变、`SAFE_STOP` 触发、Lifecycle 非预期降级、NPU P99 超阈值或 Web 手动抓取时，冻结前 `30s` 并追加录制故障后 `10s`，以低 IO 优先级导出 `<incident_id>.mcap` 与 `meta.json`（含 `git_sha`、MCU 固件版本、`cgroups` 配置与内核日志尾部），**同时可复用为 Mini-VLA 模仿学习轨迹数据源**。

### 6.3 预留车规级扩展槽（基于 `Zbus` 插件化逐步消化）

1. **E2E 端到端保护**：将 `seq_id` 升级为 `Alive Counter`（0–15）+ `Data ID` 参与 CRC 计算，防冻结、重放与乱序。
2. **UDS 风格诊断与 DTC 快照**：基于 Zephyr `NVS`/`Settings` 在 Flash 记录故障码及车速/电压/温度冻结帧，并在 `SYS_MGMT` 扩展读/清历史故障指令。
3. **AUTOSAR NM 风格网络管理**：实现 `Bus-Sleep ↔ Prepare Bus-Sleep ↔ Repeat Message ↔ Normal` 睡眠唤醒协同。
4. **轻量级 SecOC**：对 `CLEAR_FAULT`、`OTA_BEGIN` 等高危 `SYS_MGMT` 指令增加截断 `HMAC-SHA256` MAC 与 Freshness Value 鉴权。

---

## 七、AI-Native `Agent Harness` 与 `Stress-Lab`

### 7.1 `Agent Harness` 原子接口与 SLO 门禁

Harness 对 Tuning / RCA Agent 仅暴露 4 个确定性工具，并用硬 SLO 门禁防止盲调：

1. `harness.apply_profile(profile)`：仅允许调整白名单旋钮（`gateway_cpu_cores`、`gateway_sched_prio`、`ai_cpu_quota`、`npu_fps_cap`、`can_tx_batch_ms`），禁止置空实时核或关闭看门狗。
2. `harness.run_workload(mcap_input, duration_s)`：以标准化输入回放负载保证横向对比公平。
3. `harness.collect_metrics(run_id)`：采集 `ctrl_rtt_p50_ms`、`ctrl_rtt_p99_ms`、`can_drop_cnt`、`mcu_min_stack_bytes`、`npu_fps`、`npu_p99_ms`、`fault_triggered`。
4. `harness.evaluate_slo(report)`：
   - **P0 沙盒阶段门禁（已落地于 `harness/bench_ipc.py`）**：`rtt_p99_ms <= 15.0`、`drop_count <= max(2, 2%)`、`watchdog_tripped == true` 且 `watchdog_trip_ms <= 280.0`、`fault_cleared == true`。
   - **目标真机硬件阶段门禁**：`ctrl_rtt_p99_ms <= 5.0`、`can_drop_cnt == 0`、`npu_fps >= 20.0`、`mcu_min_stack_bytes >= 512`；未过门禁自动回滚配置。

### 7.2 `Stress-Lab` 极限压测与 RCA 闭环

- **内存压限实验**：收窄容器内存对比开关 `zram` Swap 对 RTT P99 的影响；对比 `TROS.B` 零拷贝与普通图像拷贝开销；通过 `CONFIG_THREAD_ANALYZER` 观测 M 核线程栈高水位。
- **算力抢占与热节流实验**：打满 8 核 A55 + 10 TOPS BPU 多模型并发 + 硬件视频编码，验证未隔离时的 P99 飙升与热降频，再通过绑核、`SCHED_FIFO` 与 NPU 帧率限流压回阈值。
- **功耗与 DVFS 实验**：结合 `INA260` 实时功率流与 Linux `cpufreq`（`performance`/`schedutil`/`powersave`），量化功耗与延迟权衡并自动切换电源档位。
- **RCA Agent**：以触发式 `.mcap` + `meta.json` + M 核健康指标为输入，按时间戳关联跨层日志与代码库，输出根因定位与修复建议。

---

## 八、待决开放权衡点（后续需通过 ADR 拍板）

1. **MCUboot `BOOT_PENDING` 确认权边界**：M 核新固件仅靠本地自检确认，还是必须等收到 A 核合法心跳才调用 `boot_write_img_confirmed()`（需避免 A 核同步升级重启超过窗口期导致的误回滚）。
2. **黑匣子极端断电持久化**：纯内存环形缓冲（零日常磁盘开销，但怕整机突然断电/Kernel Panic 丢失前 30s）vs 轻量 `mmap` 循环日志分区。
3. **容器间 `/dev/shm` 独立配额与共享内存隔离**：在 `AI-Perception` 内部启用 `TROS.B` 零拷贝、`zenoh-bridge-ros2dds` 对外桥接的前提下，如何配置各容器独立 shm 配额边界避免互踩。

---

## 九、六阶段纵切路线图（P0–P5）与推进节奏

### 9.1 执行推进策略（AI 辅助下的稳态节奏）

在 Google AI Ultra 辅助下，本项目**保留全部核心架构能力不裁剪**，但遵循以下节奏控制物理风险与认知消化带宽：

1. **纯软沙盒全速先行**：未买硬件前，用 AI 高效在本地/Docker 沙盒提前打通 SOA `Service Registry`、双通道 `Arbiter`、`MCAP` 黑匣子、`Agent Harness` 与 Web 运维后台骨架；
2. **硬件单变量纵切点火**：实板阶段每次只引入 **1 个物理变量**（串口点灯 → CAN-FD 链路 → MCUboot 回滚 → NPU 接入 → 装车底盘），避免跨层故障并发；
3. **车规扩展插件化逐个消化**：E2E / UDS-DTC / NM / SecOC 通过 Zephyr `Zbus` 插件方式在周末逐个模块接入并亲自完成代码 Review 与逻辑分析仪波形确认。

### 9.2 阶段总表（P0–P5）

| 阶段 | 目标与载体 | 核心交付物 | 阶段验收标准 | 当前状态 |
| :--- | :--- | :--- | :--- | :--- |
| **P0** | 0 元纯软沙盒与契约闭环 | Monorepo 骨架、`protocol.json` + 双端生成器、Zephyr `native_sim` 源码、Docker `vcan0` 配置、`bench_ipc.py` | 单元测试全绿；100Hz 收发统计 RTT；停发心跳 200ms 内进入 `SAFE_STOP` 并可 `CLEAR_FAULT` 恢复 | **Mode A 已验证通过**（4 项单元测试全绿，Mock 100Hz 0 丢包；已修复 `main.c` `CLEAR_FAULT` 刷新时间戳与 `SYS_MGMT_RSP`）；Mode B 待装 WSL2/Docker |
| **P1** | STM32 实板底软与 OTA | STM32H723 (`NUCLEO-H723ZG`) Zephyr `Zbus` 插件化固件（含 TCM/MPU 与 DMA Cache 一致性配置）、真实 CAN-FD 链路、`MCUboot` 双区签名与回滚 | 断线 200ms 硬件急停；故意刷入坏固件重启自动回滚 | Pending（硬件已下单，待收货后结合 Mode B 联调点火） |
| **P2** | RDK X5 三容器与黑匣子 | A-core `can_gateway_node`、SOA `Service Registry` + `Lifecycle`、隔离于 `Ops-Agent` 的 30s 触发式 `MCAP` 黑匣子 | 杀掉上层节点触发故障，自动生成含故障前 30s 的 `.mcap` 并在 Foxglove 回放 | Pending |
| **P3** | NPU 混部、Mini-VLA 与 `Stress-Lab` | `TROS.B` 25Hz 3D 接地、`Arbiter`（Script vs VLA）、端到端 `Mini-VLA` 视觉停靠小策略、`Local Safety Shield`、功耗/内存/算力压测 | NPU 满载 20+ FPS 下 M 核心跳波动满足 SLO，Mini-VLA 轨迹受护栏裁剪无碰撞 | Pending |
| **P4** | AI-Native Harness 与 Agent | `Agent Harness` 工具集 + Tuning Agent + RCA Agent 闭环 | 制造核争抢瓶颈，Tuning Agent 自动迭代寻优使配置重新通过 SLO 门禁 | Pending |
| **P5** | Web 运维台与实体小车合体 | FastAPI + TSDB + Web 监控/OTA 控制台；接入现成轮式底盘 + 独立双电源轨 + `linorobot2`/Nav2 联调 | 完整端到端演示：`OmniEdge Sentry` 巡检/VLA 交互 → 故障黑匣子 RCA → Web 一键 OTA | Pending |

### P0 Mode A 实测记录与下一步入口

- **实测结果**：在 `D:\Projects\omni-edge-infra` 下运行 `python -B -m unittest discover -s tests -v` 通过全部 4 项测试；运行 `python -B harness/bench_ipc.py --transport mock --frames 50 --rate-hz 100` 实现 50 帧 0 丢包、`rtt_p99_ms = 10.676`、停发心跳 `209.26 ms` 准确切入 `SAFE_STOP`、`CLEAR_FAULT` 恢复且 `slo_passed = true`。
- **下一步可选推进方向**：
  1. 初始化 `git init` 与 `.gitignore` 锁定干净工程基线；
  2. 在本机安装 WSL2（Ubuntu 22.04）与 Docker Desktop，拉起 Mode B（`vcan0` + Zephyr `native_sim` + ROS 2 容器）联调；
  3. 同步在纯软件沙盒提前落地 P2/P3 的 `Service Registry` + 双通道 `Arbiter` 原型与 `Ops-Agent` 内存环形缓冲 `MCAP` 黑匣子模块。
