# RFC-003 (v2): 对齐 2026 顶会一线的 Agentic × 绳驱柔性触手通用受肉系统（RTC + Recursive Koopman-MPC + ER/WAM + `Python vs C++20` 对照）

- **状态**：Proposed v2（已对齐 Physical Intelligence `RTC`、CoRL/RSS `Recursive Koopman-MPC`、DeepMind `Gemini Robotics-ER` / NVIDIA `Agentic WAM` 路线；硬件采购核验完成，待白板评审与今晚下单）
- **关联文档**：[RFC-002 `Incarnation`](rfc-002-incarnation.md) | [ADR-0004 `v0.2` 通用协议与安全铁笼](adr/0004-embodiment-agnostic-v02-and-dual-transport.md) | [docs/roadmap.md](roadmap.md)
- **分支基线**：`feat/m2-continuous-bpu-brain`

---

## 1. 文档定位与核心命题

本规范是 `omni-edge-infra` 从“纯轮式避障验证”迈向**“对齐 2026 顶会与业界第一线的异构通用具身智能系统”**的完整真机工程设计文档。目标是用 **~￥480–550 零焊接桌面级硬件成本**，做出一套兼具**前沿学术辨识度**与**硬核系统层实证**的完整闭环。

### 1.1 为什么选「绳驱柔性触手」而不是普通小车或刚性机械臂？

1. **打破同质化**：当前开源社区绝大多数个人项目停留在“差速避障小车”或“复现 SO-ARM101 夹积木”，面试官与评审一眼审美疲劳。对数螺线型绳驱柔性触手（*SpiRobs / Shoggoth-Mini* 路线）兼具生物柔顺外观与极强视觉冲击力。
2. **天然倒逼出“为什么必须用在线世界模型辨识 + Agentic Control”**：
   - 刚性 6 轴臂有精确解析的 DH 参数矩阵，写死公式就能指哪打哪；
   - TPU 柔性触手具有无限维、非线性、绳索迟滞与重力下垂特性，传统离线常曲率解析公式算不准——**必须依赖 `GS130W` 双目 + 本体载荷融合观测、在线递归 Koopman 动力学世界模型与 Agentic 故障自修复**，才真正验证了 RFC-002 的“赛博灵魂自适应受肉”。
3. **本征物理安全 & 零沉没成本**：
   - 所有电机集中固定在底座内部，柔性臂体零电机、零硬金属碰撞面，桌面测试撞手撞杯子零伤害；
   - 动力核心选用通用 **飞特 `STS3215` 12V 串行总线舵机**，未来随时可拆下补买 2 颗无损转型为 6-DOF 刚性机械臂（SO-ARM101），**0 沉没成本**。

### 1.2 为什么选「Agentic Control + 10Hz 递归 Koopman-MPC + M7 硬安全」？

基于 2026 年具身智能最新架构实证（*Agentic WAM / AW-0 / X-Harness* 路线）：
- **纯端到端模仿学习 VLA** 极度依赖昂贵的人类遥操作数据，面对多步长程任务与未见物理扰动时成功率常卡在 ~30%，且一旦失败容易陷入重复动作；
- **Agentic Control**（Embodied Reasoning + 执行前世界模型推演 + 黑匣子自诊断修复）在多步任务上可将成功率拉升至 **>80%**，零样本泛化且**无需购买昂贵主从示教臂**；
- **物理边界不变**：大模型单轮推理耗时仍在 `2–15 s`，严禁直接接入 100Hz 控制环。因此最合理的三层分工是：
  - **System 2（Domain C，0.1–1 Hz）**：Embodied Reasoning Agent 负责任务拆解、执行前 Koopman 世界模型推演验证、以及失败后结合视觉与 50ms 黑匣子的自然语言根因归因与自修复；
  - **System 1 + 条件反射夹层（Domain B，10–100 Hz）**：RDK X5 上跑双目 + 舵机本体 UKF 融合、**在线 `Recursive Koopman-MPC` 连续控制**、`ZCBF` 数学安全裁剪，以及兼容 `RTC`（Frozen-Prefix + Soft-Mask）的 **C++20 `RT-Gateway`**；
  - **System 0（Domain A，100 Hz 硬实时）**：STM32H723 Zephyr 掌管 200ms 心跳看门狗、过载/过温/接触事件上报与 `Torque Enable = 0` 一票否决软卸力。

### 1.3 2026 顶会与业界第一线技术路线对齐矩阵

| 系统层级 | 2025–2026 一线 / 顶会标杆 | 从创客版（v1）升级到本规范（v2）的关键跃迁 | 本地 RDK X5 (10 TOPS) 落地 vs 云端/GPU 边界 |
| :--- | :--- | :--- | :--- |
| **异步执行层** | **Physical Intelligence (`π0.5 / π0.6`) `Real-Time Chunking (RTC)`** | 从简单线性插值升级为 **Frozen-Prefix 冻结前缀 + Soft-Mask 指数衰减平滑拼接**，彻底消除 `100–300ms` 异步推理延迟造成的边界加速度尖峰（Jerk） | **全本地 C++20 `RT-Gateway` 落地**；天然同时兼容本地 10Hz Koopman-MPC 与未来远端 WAM/VLA 策略接入 |
| **软体动力学与控制** | **CoRL / RSS 软体机器人前沿 (`Recursive Koopman Operator` + `Koopman-MPC`)** | 从局域线性 `3×3` Broyden 雅可比升级为**升维观测空间在线 RLS Koopman 线性化动力学模型**（含历史滞后记忆），微秒级求解，并设三路消融实验验证 | **全本地 C++20 落地**（低维矩阵运算耗时微秒级，无需 GPU） |
| **高层具身智能** | **Google DeepMind `Gemini Robotics-ER` + NVIDIA `Agentic WAM (AW-0)`** | 从普通函数调用升级为 **“先想象再执行（Pre-Execution Rollout）”** + 自然语言故障归因：Agent 的每个目标先在在线 Koopman 世界模型里快推演检验碰撞/张力，出错后读 50ms 黑匣子生成归因与修复策略 | Agentic 推理走云端/桌面大模型 API；轻量 **Koopman 物理世界模型推演跑在本地**；保留 **WAM-Ready 异步接口** |
| **多模态感知与接触** | **RSS `Visuo-Proprioceptive / Tactile Fusion`** | 从纯视觉开环追踪升级为 **10Hz 双目 3D 尖端 + 100Hz `STS3215` 多绳 `pos/load/current` UKF 融合**：既支持短时遮挡续航，又用**载荷残差**零成本实现本体接触检测（`CONTACT_DETECTED`） | **全本地落地**；无需额外购买昂贵视触觉传感器即可验证闭环接触感知 |
| **诚实算力边界（不吹牛）** | **NVIDIA `Cosmos / GR00T 2`（10B+ 视频扩散 WAM）** | 明确不在 10 TOPS `RDK X5` 上硬塞 10B+ 像素扩散视频模型；而通过 **`protocol.json v0.2` + `RTC` 异步 Action Chunk 契约** 实现 **WAM-Ready 热插拔** | 未来只需接入桌面 GPU / `Jetson Thor` / 云端 WAM 端点，边缘实时底座零重写 |

---

## 2. 三域端到端系统架构

```mermaid
flowchart TD
    subgraph DomainC["Domain C: Embodied Reasoning & Agentic Harness (0.1-1 Hz, Python)"]
        Agent["VLM / Coding Agent (ER 风格空间推理与故障自然语言归因)"]
        Tools["5 Typed Tools: observe / simulate_world / set_goal / self_babble / inspect_blackbox"]
        Agent --> Tools
    end

    subgraph DomainB["Domain B: RDK X5 8GB (Ubuntu 22.04 + cgroup v2)"]
        subgraph Core25["Core 2-5 (MemoryMax=3G, Swap=0)"]
            Cam["GS130W 双目 + DStereoV2.4 + YOLOv12n (BPU ~60%)"]
            UKF["UKF 视-本体融合 (尖端 3D + 遮挡续航 + 载荷残差接触检测)"]
            KMPC["10Hz 在线 Recursive Koopman-MPC + 世界模型预演 + ZCBF 安全夹层"]
            Cam --> UKF --> KMPC
        end
        subgraph Core67["Core 6-7 (SCHED_FIFO 70, mlockall)"]
            GW["C++20 / Python 100Hz RT-Gateway (RTC Frozen-Prefix + Soft-Mask)"]
        end
        subgraph Core01["Core 0-1 (CPUWeight=25)"]
            BB["Ops-Agent 旁路黑匣子 (pre_checkpoint + fsync ~50ms)"]
        end
        KMPC -->|"HTTP :8091 RTC Action Chunk (chunk_id, d, 1.0s)"| GW
    end

    subgraph DomainA["Domain A: NUCLEO-H723ZG (Zephyr RTOS, System 0)"]
        Wdg["ctrl_tid 100Hz + 200ms 看门狗 + BodyManifest 握手"]
        Cage["4 函数安全铁笼: body_adapter_sts3215.c"]
        Wdg --> Cage
    end

    subgraph Body["柔性物理本体 (~480-550 RMB)"]
        Adapter["Waveshare Bus Servo Adapter (A) (跳线 A=UART)"]
        Servos["3-4x STS3215 12V 30kg 总线舵机 (pos/load/current/temp)"]
        Tentacle["TPU 95A 对数螺线触手 + 大力马鱼线 + 尖端色标/ArUco"]
        Adapter -->|"半双工 1Mbps"| Servos --> Tentacle
    end

    Tools -->|"JSON Schema + Pre-Check 约束 (禁直控电机)"| KMPC
    Tools -.->|"只读复盘 & 故障归因"| BB
    GW <-->|"物理 5Mbps CAN-FD (v0.2 0x101/0x201/0x301)"| Wdg
    GW -.->|"100Hz 本体遥测 (pos/load/current)"| UKF
    GW -.->|"SocketCAN 只读旁听"| BB
    Cage <-->|"空余 USART @ 1Mbps (TX-TX / RX-RX + 共地)"| Adapter
    Tentacle -.->|"双目视觉闭环"| Cam
```

---

## 3. 经三次核验的硬件 BOM、电气红线与实操避坑

> **信息可信度分级**：下文标注 **[已查证]** 的参数均来自 Waveshare 官方 Wiki、Feetech STS3215 手册及开源仓源码说明；标注 **[到货实测]** 的项须在通电前用万用表/丝印二次核对。

### 3.1 开源机械结构参考蓝图

- **主参考（3 舵机 1:1 可复现）**：`mlecauchois/shoggoth-mini` —— 官方确认使用 **3 颗 `STS3215` 舵机 + TPU 3D 打印柔性触手 + 鱼线肌腱驱动**。
- **参数化几何与仿真生成工具**：`ZhanchiWang/Open-Spiral-Robots`（*OpenSpiRobs*）—— 支持 GUI / Web 调节对数螺线参数，直接导出 **STEP/STL（3D 打印）** 与 **MuJoCo XML（离线仿真）**。

### 3.2 今晚淘宝精确采购清单（总计 ~￥480–550，全程 0 焊接）

| # | 物料名称与必须核对的规格 | 数量 | 参考单价/小计 | 关键防坑红线 |
| :-: | :--- | :-: | :-: | :--- |
| 1 | **飞特 `STS3215` 串行总线舵机**（**`12V` / `30kg·cm` 版**，12-bit 磁编码器） | **4 颗**（3 颗驱动 + 1 颗备用或末端卷曲/第二段预留） | ￥85–95/颗 ≈ **￥360** | **[已查证红线]** 务必买 **`12V / 30kg`** 版！市面上有外观几乎一样的 `7.4V / 19kg` 版，插 12V 会直接烧毁驱动板 |
| 2 | **微雪 `Bus Servo Adapter (A)`**（或飞特 `FE-URT-1`，同时带 USB-C 和 MCU UART 接口） | 1 块 | **￥25–35** | **[已查证红线]** 见 3.3 跳线与**直连线序（TX→TX, RX→RX）**说明 |
| 3 | **`12V 6A ~ 10A` 直流开关电源适配器**（DC `5.5×2.1mm` 圆头） | 1 个 | **￥35–45** | **[已查证电流账]** 单颗 `STS3215` 堵转电流约 **`2.7 A`**，4 颗极限同时堵转 `4 × 2.7 = 10.8 A`；柔性触手虽极少 4 颗同时死堵，但买 **6A–10A** 比 3A/5A 抗压降稳得多，绝不能用电脑 USB 供电 |
| 4 | **大力马 PE 编织鱼线**（4 编或 8 编，`0.6–0.8mm` / 8–10 号，无弹性抗拉） | 1 卷 | **￥15** | 不要买普通透明尼龙单丝线（弹性大、拉长蠕变会让视觉标定漂移） |
| 5 | **M2 / M3 不锈钢螺丝螺母小盒装**（+ 赠送杜邦线/扎带） | 1 盒 | **￥10** | 固定舵机与绕线轮用 |
| 6 | **淘宝 3D 打印代打（下单后再发 STL，约 ￥50–70）**：刚性底座 + 绕线轮（**`PLA+` / `PETG`**）+ 柔性触手本体（**`TPU 95A`**）+ 亮色/ArUco 尖端帽 | 1 套 | **￥50–70** | 绕线轮参考直径 `D = 24 mm`（单圈收放线 `πD ≈ 75.4 mm`），尽量落在单圈 12-bit 绝对编码器 `0–4095` 范围内，避免上电多圈歧义 |

### 3.3 三大硬件接线致命坑（下单与上电前必读）

1. **`Waveshare Bus Servo Adapter (A)` 跳线帽模式切换 [已查证]**：
   - 输入电压范围 `9–12.6V`，**必须与舵机额定电压一致（12V）**；
   - **跳线位置 `B`（USB 模式）**：插 PC / RDK X5，用于**新舵机到货后逐个修改 ID（设为 `1 / 2 / 3 / 4`）与检查波特率（默认 `1 Mbps`）**；
   - **跳线位置 `A`（UART 模式）**：切给 STM32H723 硬实时串口控制时使用。
2. **UART 线序反常识大坑 [已查证，来自 Waveshare 官方 Wiki]**：
   - 在 **跳线 `A`（MCU UART 模式）** 下，该转接板对外部 MCU（3.3V 逻辑）采用的是**直连线序（Non-Crossed）**，**不是常规串口的交叉线序！**
     - 转接板 **`TX` → STM32 `TX`**
     - 转接板 **`RX` → STM32 `RX`**
     - 转接板 **`GND` → STM32 `GND`（强制共地，缺了必乱码）**
   - **[到货实测]**：接线前仍需对照所买批次转接板背面丝印确认一遍，防止商家换版修订。
3. **`STS3215` 关键手册参数核验 [已查证]**：
   - 额定电压 `12V`、堵转力矩 `~30 kg·cm`、减速比 `1:345`、空载转速 `~0.222 s/60° (45 RPM)`、堵转电流 `~2.7 A`；
   - 12-bit 磁编码器（`4096 步/圈`，分辨率 `0.088°/步`），支持**单圈绝对位置**与**`±7` 圈多圈位置模式**；
   - 协议：TTL 半双工异步串口，默认 **`1,000,000 bps (1 Mbps)`，8N1**，最多菊花链挂载 253 颗；
   - 实时遥测：位置、速度、负载（Torque %）、工作电流、输入电压、内部温度（过温保护约 `70°C`）。

### 3.4 `NUCLEO-H723ZG` 引脚与总线时序预算

- **已占用引脚**（见 [nucleo_h723zg.overlay](../firmware-zephyr/boards/nucleo_h723zg.overlay)）：
  - `FDCAN1`：`PD0 (RX)`、`PD1 (TX)`，仲裁段 `1 Mbps` / 数据段 `5 Mbps`；
  - 调试串口控制台：`USART3`（ST-LINK VCP，`PD8/PD9`）。
- **新增舵机串口总线 [到货实测引脚]**：
  - 选用一块空闲硬件 `USART`（如 `USART2` 或 `USART6` Zio 引脚），配置为 `1 Mbps` 8N1 接至 Waveshare Adapter (A)。
- **100Hz（`10 ms` 周期）总线耗时账本**：
  - `SYNC_WRITE` 广播 4 颗目标位置（约 `35 B` @ `1 Mbps`）≈ `0.35 ms`；
  - `SYNC_READ` 轮询 4 颗遥测（位置/负载/电流/温度，约 `60 B` + 半双工收发切换等待）≈ `1.2 ms`；
  - **总 UART 耗时 `< 2.0 ms`**，在 `10 ms` 控制周期内仍留有 **`> 8.0 ms`** 充裕余量（含 CAN-FD 收发与安全裁剪）。

---

## 4. 核心软件子系统设计

### 4.1 `protocol.json v0.2` 触手通道与 `RTC` 异步块契约（对齐 ADR-0004）

严格采用“**不变安全信封 + 通用 `N-DOF` 通道数组 + 开机自报家门 `BODY_MANIFEST`**”：

- **`BODY_MANIFEST`（`0x301/0x302` 握手帧）**：
  - `protocol_version_hash`（A/M 核不一致硬锁 `IDLE_LOCKED / VERSION_MISMATCH`）；
  - `embodiment_id = 2`（`TENDON_TENTACLE_3DOF`；4 舵机版为 `TENDON_TENTACLE_4DOF`）；
  - `dof_count = 3`（或 `4`），`ctrl_space = POSITION_TICKS`（`0–4095`，可选 `0.1 mm` 绳长增量）；
  - 每通道物理限位 `[min_ticks, max_ticks]`、最大单拍步长 `max_delta_ticks`、过载阈值 `max_load_permille`、过温硬限 `65°C`（比舵机内部 `70°C` 保护提前 `5°C` 主动降额/卸力）。
- **高频控制与遥测（`0x101 / 0x201`）**：
  - 控制：`int16 cmd_vec[N]`（M 核在调用 `body_apply_cmd()` 前强制按 `BODY_MANIFEST` 裁剪并限速）；
  - 遥测：`int16 pos_vec[N]`、最高舵机温度 `max_temp_c`、峰值负载 `max_load_pm`、总电流 `total_current_ma`、`veto_bits`（含 `HEARTBEAT_TIMEOUT | TENDON_OVERLOAD | SERVO_OVERTEMP | VERSION_MISMATCH`）及非否决事件位 **`CONTACT_DETECTED`**（由视-本体载荷残差触发）。
- **A 核异步 `RTC`（Real-Time Chunking）元数据契约（`HTTP :8091/chunk`）**：
  - 每个 Action Chunk 携带 `chunk_id`、预期推理延迟对应的冻结前缀步数 `prefix_horizon_d`（`d = ceil(latency_ms / dt_ms)`）与软融合衰减常数 `blend_tau_ms`；
  - `RT-Gateway` 在新旧块交接时，前 `d` 步严格锁死执行旧块（**Frozen Prefix**），其后窗口按指数衰减权重 `w(k) = exp(-(k - d) / τ)`（**Soft Mask**）平滑过渡至新块，彻底避免异步延迟或未来接入远端 WAM/VLA 时产生加速度尖峰。
- **4 函数安全铁笼（`firmware-zephyr/include/body_adapter.h`）**：
  - `body_init()` / `body_apply_cmd(safe_vec, n)` / `body_read_state(out_vec, n)` / `body_emergency_stop()`；
  - **急停语义**：`body_emergency_stop()` 广播 **`Torque Enable = 0`（软卸力松弛）**，防止鱼线拉断、TPU 撕裂或舵机堵转烧毁；严禁在 `body_adapter_sts3215.c` 中使用 `malloc`、`K_FOREVER` 或无超时阻塞。

### 4.2 CoRL/RSS 级软体建模：`Recursive Koopman-MPC` + UKF 视-本体接触融合

1. **UKF 视-本体多模态融合与零成本接触检测**：
   - 将 **10Hz `GS130W` 双目 3D 尖端坐标** $p_{\text{tip}} \in \mathbb{R}^3$（尖端配高对比度色标/ArUco）与 **100Hz `STS3215` 本体遥测**（`pos, load, current`）送入轻量化 UKF/EKF 融合：
     - **短时遮挡续航**：尖端标记被目标短暂遮挡 `0.3–1.0 s` 时，靠 Koopman 预测与本体绳长维持连续状态估计；
     - **本体接触检测（`CONTACT_DETECTED`）**：实时计算载荷残差 $r_i = |\text{load}_{i,\text{meas}} - \hat{\text{load}}_{i,\text{free}}(q, \dot q)|$，连续多拍超阈值即判定触手碰到了物体/外力，同时反馈给 `ZCBF`（防硬顶）与 Agentic 推理层。
2. **开机 5 秒自我探索（Self-Babbling）→ 在线递归 Koopman 算子（RLS）**：
   - 克服局域线性雅可比无法表达软体迟滞与全局弯曲的短板，构造包含**当前尖端位姿、速度估计、当前绳长与上拍绳长滞后记忆**的升维观测量 $\psi(x_k) \in \mathbb{R}^{m}$（$m \approx 12\text{–}18$）：
     $$\psi(x_{k+1}) \approx A_k\,\psi(x_k) + B_k\,u_k$$
   - 在线使用带遗忘因子 $\lambda \in (0.95, 0.99]$ 的**递归最小二乘（RLS）**实时更新矩阵 $(A_k, B_k)$，无需离线 GPU 训练即可自动适应重力下垂、材料蠕变与轻负载变化；
   - **10Hz `Koopman-MPC` + `ZCBF` 安全夹层**：在升维线性空间快速推演 `H=10` 步（`1.0s`）输出连续 `RTC` 动作块，经 `ZCBF` 施加三重硬约束：① 工作空间球体边界（防撞镜头/桌面）；② 舵机负载上限（防断线）；③ 最小张力防松弛下限（防脱槽打结）。
3. **强制三路软体建模消融实验（写进 Profiling 报告）**：
   - 在同一套真机轨迹基准下定量对比 **RMSE（跟踪误差 mm）**、**求解耗时（ms）**、**抗负载突变恢复时间**：
     1. `Baseline 1`：常曲率解析公式（PCC Analytic）
     2. `Baseline 2`：局域在线 `3×3` Broyden 雅可比
     3. `Ours`：**在线 `Recursive Koopman-MPC`（含滞后记忆提升）**

### 4.3 Domain C Embodied Reasoning + Agentic WAM 闭环契约（零裸控权）

对齐 DeepMind `Gemini Robotics-ER` 与 `Agentic WAM (AW-0)` 理念，云端/本地强推理 Agent 仅允许通过以下 5 个 JSON Schema 强类型工具交互，**无法绕过 `ZCBF` 与 M7 安全裁判**：

| 工具名 | 职责 | 返回关键信息 |
| :--- | :--- | :--- |
| `observe_scene()` | 获取双目快照、3D 目标列表、UKF 融合尖端位姿与本体接触/健康遥测 | 图像摘要、目标 `(x,y,z)`、`CONTACT_DETECTED`、各舵机负载/温度、`veto_bits` |
| `simulate_in_koopman_world(goal_or_traj)` | **执行前“想象预演”**：在本地在线 Koopman 世界模型内快推演候选轨迹 | 是否撞工作空间边界、预测峰值载荷、预期轨迹误差与可行性布尔值 |
| `run_self_babbling_cal(amp_mm)` | 触发安全受限的自标定序列，初始化或重置 Koopman `(A, B)` 矩阵 | 一步预测残差、矩阵条件数、各通道耦合度 |
| `set_continuous_goal(target_xyz, mode, speed_limit)` | 仅在通过 `simulate_in_koopman_world` 后下发连续空间目标 | 是否被 `ZCBF` 裁剪、`RTC chunk_id` 与预计到位时间 |
| `inspect_blackbox_and_tune(incident_id)` | 读取 `pre_checkpoint + fsync` 黑匣子做 **ER 风格自然语言故障归因** 并提交限幅参数修正 | 故障前 30s 位置/载荷/接触残差曲线、自然语言根因、降速/增阻尼/重标定决策 |

**端到端杀手级演示剧本（Imagine → Act → Contact/Stall → Blackbox ER Attribution → Self-Repair）**：
Agent 先调用 `simulate_in_koopman_world()` 预演目标路径确认安全 → 下发轨迹并通过 `RTC` 平滑追踪 → 人工轻按制造接触/堵转 → UKF 报 `CONTACT_DETECTED` / M7 触发 `TENDON_OVERLOAD` 软卸力进 `SAFE_STOP` → `Ops-Agent` 在 `~50 ms` 内物理落盘前 30s 黑匣子 → Agent 调用 `inspect_blackbox_and_tune()` 生成自然语言故障归因（指出过载通道与受力时刻）→ 自动降速/增大阻尼并重跑 `run_self_babbling_cal()` → 经复位确认后恢复平滑追踪。

---

## 5. 严格的 `Python vs C++20` 与 `RTC` 对照实验设计

按“**先证明 Trade-off 真实存在，再决定哪一层必须 C++ 化**”的工程原则，设计严格控制变量的同板真机 A/B 基准：

### 5.1 控制变量（两边 100% 一致）

- **硬件链路**：同一台 `RDK X5 (8GB)` + `NUCLEO-H723ZG` + 物理 `5 Mbps can0`；
- **OS 隔离条件**：同一 `cgroup v2`（`Core 6–7`、`SCHED_FIFO 70`、`mlockall(MCL_CURRENT|MCL_FUTURE)`、`LimitMEMLOCK=256M`）；
- **并发干扰负载**：同时开启 `Core 2–5` 双 BPU `~60%` 满载 + `Core 0–1` `20MB fdatasync` 突发写盘；
- **协议与样本量**：同一份 `protocol.json v0.2`（`gen_protocol.py` 同源生成），常规测试 **`N = 10,000` 帧（100s @ 100Hz）** + 压力测试 **`500Hz`**。

### 5.2 对照对象

- **Baseline（Python）**：`canfd_chunk_executor.py`（纯 Python 3.12 标准库，零外部依赖）；
- **Target（C++20）**：新建 `rt_gateway_cpp`（`g++ -O2 -std=c++20`，热路径零堆内存分配 `no malloc/new`、`clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`、直接引用自动生成的 `omni_proto_v2.hpp`）；
- **RTC 拼接消融**：在同一 `RT-Gateway` 内注入 `150–300 ms` 人工异步块延迟，对比 **硬切换（Hard-Switch） / 朴素线性混合 vs `RTC`（Frozen-Prefix + Soft-Mask）**。

### 5.3 采集指标与决策红线

| 指标维度 | 采集方式 | 决策判据（Trade-off 边界） |
| :--- | :--- | :--- |
| 周期抖动 `tick_jitter` | `p50 / p95 / p99 / p99.9 / max (μs)` | 若 C++ 将 `p99 / max` 尾部抖动降低 **≥ 5×** 且消灭长尾毛刺，则硬实时域必须上 C++ |
| 跨核往返延迟 `RTT` | `p50 / p99 / max (μs)`（A 发 → M 回 `echo_cmd_seq`） | 量化协议编解码与调度唤醒开销 |
| 缺页中断 & GC 毛刺 | `getrusage(ru_minflt, ru_majflt)` + Python GC 计数 | 验证零堆分配 + `mlockall` 实效 |
| `RTC` 边界平滑度 | 块交接瞬间的 **最大加速度尖峰 / Jerk（ticks/s²、ticks/s³）** | 量化 Frozen-Prefix + Soft-Mask 对 `150–300ms` 延迟下抖动的抑制倍数 |
| 资源占用 | 单核 CPU %、常驻物理内存 RSS (MB) | 评估边缘算力/内存余量 |
| 工程维护代价 | 代码行数（LOC）、构建/交叉编译复杂度、调试耗时 | 若某模块延迟瓶颈在网络/LLM（`2–15 s`），严禁盲目用 C++ 重写增加维护成本 |

**预期工程分层结论（待真机数据实证或推翻）**：
- **`100Hz–1kHz` RT-Gateway（含 `RTC`）、UKF 融合、`Recursive Koopman-MPC` 与 `ZCBF`** → **C++20**（消灭 GIL 与 GC 尾延迟）；
- **`0.1–1 Hz` Embodied Reasoning Agent Harness、协议生成器、`candecode` 与黑匣子离线分析** → **保留 Python**（网络耗时占 99.99%，开发迭代效率优先）。

---

## 6. 显式 Design Trade-off 汇总表

| 决策点 | 备选方案 | 当前选择 | 真实付出的代价 | 什么条件下推翻重选 |
| :--- | :--- | :--- | :--- | :--- |
| 1. 执行器路线 | 达妙 `DM4310` CAN-FD（6 轴 ~￥4,500+）vs 刚性 `SO-ARM101` | **4× `STS3215` 12V 串口总线舵机（~￥360）** | 齿隙大于无刷减速机；非原生 1kHz 纯力矩模式；总线带宽受限于 1Mbps 半双工 | 预算升至 ￥5,000+ 且必须做 1kHz 动态柔顺力控/高频冲击吸收时，切换 `DM4310` CAN-FD 关节 |
| 2. 触手自由度 | 双段 6 绳（需 6+ 舵机 + 更复杂穿线） | **单段 3 绳（配 1 颗备用/扩展）** | 无法做 S 型双曲率绕障 | 跑通单段 3D 追踪 + Koopman 闭环后，需实现 S 型抓取或绕障时再扩展第二段 |
| 3. 软体建模与控制 | 离线 MuJoCo RL vs 局域 `3×3` Broyden / 常曲率 PCC | **5s Self-Babbling + 在线 `Recursive Koopman-MPC`（含三路消融）** | 升维观测与 RLS 更新比 `3×3` Broyden 多约 1 个数量级矩阵计算与调参（遗忘因子 `λ`、正则项） | 若三路消融实证在慢速轻载下 Broyden 误差已满足需求且无滞后恶化，则降级回轻量方案 |
| 4. 异步块交接 | 硬切换（Hard-Switch）/ 朴素时间集成（ACT 早期） | **`RTC`（Frozen-Prefix + Soft-Mask）** | 需额外维护 `chunk_id` / `d` 延迟估计与软融合窗口，且对前 `d` 步内突发外扰响应稍慢（靠 `ZCBF` 与 M7 硬急停兜底） | 推理耗时 `< 5 ms` 同步闭环足够快时，可省掉冻结前缀复杂度 |
| 5. 接触感知方案 | 专用视触觉皮肤（GelSight / 磁触觉阵列，￥500–3,000+） | **UKF + `STS3215` 载荷/电流残差本体接触检测** | 空间分辨率低（只能感知“受了外力/碰了东西”，无法分辨精确接触纹理与多点位置） | 需要精细灵巧抓握/打滑纹理检测时，再叠加视触觉传感器接入 `v0.2` 扩展通道 |
| 6. 高层智能范式 | 本地 10B+ 视频扩散 WAM（Cosmos/GR00T 2）vs 纯模仿 VLA | **Embodied Reasoning Agent + 本地轻量 Koopman 预演（`WAM-Ready` 异步接口）** | 不具备互联网级像素视频物理想象能力；受 LLM API 网络延迟限制 | 接入桌面 GPU / `Jetson Thor` / 云端 WAM 服务时，直接挂载至既有 `RTC` Action Chunk 接口 |
| 7. 实现语言边界 | 全 Python 或 全 C++ | **实时热路径 C++20 + Agentic/工具链 Python（经 A/B 实测裁决）** | 需同步维护 C / C++20 / Python 三端同源契约与交叉构建 | 若 100Hz 严格实测发现 Python `p99.9` 已完全满足需求且无 500Hz–1kHz 计划，则保持单语言 |

---

## 7. 分阶段落地排期与验收门禁

1. **P0 — 今晚下单 & 硬件核验（快递在途期间不空转）**
   - 按 3.2 表下单物料 #1–#5（`STS3215 12V` ×4、`Waveshare Adapter (A)`、12V 6A–10A 电源、大力马鱼线、螺丝）；
   - 确认打印方案（`shoggoth-mini` / `Open-Spiral-Robots` STL），发淘宝 3D 打印代打（PLA+ 底座 + TPU 95A 触手）。
2. **P1 — 通用化契约升级 `v0.2` + `RTC` 接口（白板先手，无硬件即可单测）**
   - `gen_protocol.py` 增加 `--emit-dbc` 与 `C++20` 头文件导出；
   - 落地 `protocol.json v0.2`（安全信封 + `N-DOF` + `BODY_MANIFEST` + `CONTACT_DETECTED` + 版本哈希握手）与 `body_adapter.h` 4 函数安全铁笼及静态禁令门禁。
3. **P2 — `Python vs C++20` 与 `RTC` 严格同板基准对照**
   - 在 `RDK X5 + NUCLEO-H723ZG` 跑完 100Hz (`N=10,000`) 与 500Hz 压力对照，及 `150–300ms` 延迟下 `RTC vs Hard-Switch` 边界平滑度实测，输出完整 Profiling 报告（写入 `docs/profiling/`）。
4. **P3 — 柔性触手组装、三路消融与 ER/Agentic 闭环**
   - 先用 Adapter 跳线 **`B` (USB)** 逐颗设置舵机 ID `1–4` 与中位标定；
   - 再切跳线 **`A` (UART)** 接入 STM32H723 空余 `USART`（核对 `TX→TX / RX→RX` + 共地）；
   - 完成 **PCC vs Broyden vs `Recursive Koopman-MPC` 三路消融**，并跑通 **Koopman 预演 → `RTC` 追踪 → 接触/堵转 → 50ms 黑匣子落盘 → ER 自然语言故障归因与自修复** 完整闭环。

---

*注：本 RFC 落地期间严格遵循仓内约束——`protocol.json v0.1.0`、`firmware-zephyr/src/main.c`、`edge-ros2/` 核心在 P1 白板评审拍板前保持冻结，所有新改动须通过 `python -B tools/check_all.py` 全绿门禁。*
