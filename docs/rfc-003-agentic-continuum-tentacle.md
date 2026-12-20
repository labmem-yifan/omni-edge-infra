# RFC-003: Agentic Control × 绳驱柔性触手通用受肉系统设计规范（含 `v0.2` 升级与 `Python vs C++` 对照实验）

- **状态**：Proposed（硬件采购核验完成，待用户拍板下单并经白板先手评审后推进 P1–P3）
- **关联文档**：[RFC-002 `Incarnation`](rfc-002-incarnation.md) | [ADR-0004 `v0.2` 通用协议与安全铁笼](adr/0004-embodiment-agnostic-v02-and-dual-transport.md) | [docs/roadmap.md](roadmap.md)
- **分支基线**：`feat/m2-continuous-bpu-brain`

---

## 1. 文档定位与核心命题

本规范是 `omni-edge-infra` 从“纯轮式避障验证”迈向**“异构通用具身智能系统（Agentic Control + 实时系统层 + 柔性本体）”**的完整真机工程设计文档。目标是用 **~￥480–550 零焊接桌面级硬件成本**，做出一套兼具**前沿学术辨识度**与**硬核系统层实证**的完整闭环。

### 1.1 为什么选「绳驱柔性触手」而不是普通小车或刚性机械臂？

1. **打破同质化**：当前开源社区绝大多数个人项目停留在“差速避障小车”或“复现 SO-ARM101 夹积木”，面试官与评审一眼审美疲劳。对数螺线型绳驱柔性触手（*SpiRobs / Shoggoth-Mini* 路线）兼具生物柔顺外观与极强视觉冲击力。
2. **天然倒逼出“为什么必须用在线自适应 + Agentic Control”**：
   - 刚性 6 轴臂有精确解析的 DH 参数矩阵，写死公式就能指哪打哪；
   - TPU 柔性触手存在**绳索拉伸迟滞、导管摩擦、重力下垂与负载形变**，传统离线解析公式根本算不准——**必须依赖 `GS130W` 双目实时观测尖端 + 在线视觉雅可比自标定 + Agentic 闭环自诊断纠错**，才真正验证了 RFC-002 的“赛博灵魂自适应受肉”。
3. **本征物理安全 & 零沉没成本**：
   - 所有电机集中固定在底座内部，柔性臂体零电机、零硬金属碰撞面，桌面测试撞手撞杯子零伤害；
   - 动力核心选用通用 **飞特 `STS3215` 12V 串行总线舵机**，未来随时可拆下补买 2 颗无损转型为 6-DOF 刚性机械臂（SO-ARM101），**0 沉没成本**。

### 1.2 为什么选「Agentic Control + 10Hz 视觉伺服/MPPI + M7 硬安全」？

基于 2026 年具身智能最新架构实证（*Agentic WAM / AW-0 / X-Harness* 路线）：
- **纯端到端模仿学习 VLA** 极度依赖昂贵的人类遥操作数据，面对多步长程任务与未见物理扰动时成功率常卡在 ~30%，且一旦失败容易陷入重复动作；
- **Agentic Control**（强推理/强代码大模型 + 结构化工具调用 + 黑匣子自诊断）在多步任务上可将成功率拉升至 **>80%**，零样本泛化且**无需购买昂贵主从示教臂**；
- **物理边界不变**：大模型单轮推理耗时仍在 `2–15 s`，严禁直接接入 100Hz 控制环。因此最合理的三层分工是：
  - **System 2（Domain C，0.1–1 Hz）**：Agentic Control 负责任务拆解、自标定触发、目标规划与故障黑匣子根因自修复；
  - **System 1 + 条件反射夹层（Domain B，10–100 Hz）**：RDK X5 上跑双目 3D 追踪、在线视觉雅可比 `J` + MPPI/DLS 连续控制与 `ZCBF` 数学安全裁剪；
  - **System 0（Domain A，100 Hz 硬实时）**：STM32H723 Zephyr 掌管 200ms 心跳看门狗、过载/过温保护与 `Torque Enable = 0` 一票否决软卸力。

---

## 2. 三域端到端系统架构

```mermaid
flowchart TD
    subgraph DomainC["Domain C: Agentic Control Harness (0.1-1 Hz, Python)"]
        Agent["VLM / Coding Agent (System 2)"]
        Tools["4 Typed Tools: observe / set_goal / self_babble / inspect_blackbox"]
        Agent --> Tools
    end

    subgraph DomainB["Domain B: RDK X5 8GB (Ubuntu 22.04 + cgroup v2)"]
        subgraph Core25["Core 2-5 (MemoryMax=3G, Swap=0)"]
            Cam["GS130W 双目 + DStereoV2.4 + YOLOv12n (BPU ~60%)"]
            Tip["3D 尖端 & 目标追踪 (针孔 K 反投影)"]
            Jac["10Hz 在线视觉雅可比 + MPPI/DLS + ZCBF 安全夹层"]
            Cam --> Tip --> Jac
        end
        subgraph Core67["Core 6-7 (SCHED_FIFO 70, mlockall)"]
            GW["100Hz RT-Gateway & ActionChunk 线性插值 (Python vs C++20 对照)"]
        end
        subgraph Core01["Core 0-1 (CPUWeight=25)"]
            BB["Ops-Agent 旁路黑匣子 (pre_checkpoint + fsync ~50ms)"]
        end
        Jac -->|"HTTP :8091 Action Chunk (1.0s)"| GW
    end

    subgraph DomainA["Domain A: NUCLEO-H723ZG (Zephyr RTOS, System 0)"]
        Wdg["ctrl_tid 100Hz + 200ms 看门狗 + BodyManifest 握手"]
        Cage["4 函数安全铁笼: body_adapter_sts3215.c"]
        Wdg --> Cage
    end

    subgraph Body["柔性物理本体 (~480-550 RMB)"]
        Adapter["Waveshare Bus Servo Adapter (A) (跳线 A=UART)"]
        Servos["3-4x STS3215 12V 30kg 总线舵机 (绞盘)"]
        Tentacle["TPU 95A 对数螺线触手 + 大力马鱼线 + 尖端色标/ArUco"]
        Adapter -->|"半双工 1Mbps"| Servos --> Tentacle
    end

    Tools -->|"JSON Schema 约束 (禁止直控电机)"| Jac
    Tools -.->|"只读复盘"| BB
    GW <-->|"物理 5Mbps CAN-FD (v0.2 0x101/0x201/0x301)"| Wdg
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

### 4.1 `protocol.json v0.2` 触手通道契约（对齐 ADR-0004）

严格采用“**不变安全信封 + 通用 `N-DOF` 通道数组 + 开机自报家门 `BODY_MANIFEST`**”：

- **`BODY_MANIFEST`（`0x301/0x302` 握手帧）**：
  - `protocol_version_hash`（A/M 核不一致硬锁 `IDLE_LOCKED / VERSION_MISMATCH`）；
  - `embodiment_id = 2`（`TENDON_TENTACLE_3DOF`；4 舵机版为 `TENDON_TENTACLE_4DOF`）；
  - `dof_count = 3`（或 `4`），`ctrl_space = POSITION_TICKS`（`0–4095`，可选 `0.1 mm` 绳长增量）；
  - 每通道物理限位 `[min_ticks, max_ticks]`、最大单拍步长 `max_delta_ticks`、过载阈值 `max_load_permille`、过温硬限 `65°C`（比舵机内部 `70°C` 保护提前 `5°C` 主动降额/卸力）。
- **高频控制与遥测（`0x101 / 0x201`）**：
  - 控制：`int16 cmd_vec[N]`（M 核在调用 `body_apply_cmd()` 前强制按 `BODY_MANIFEST` 裁剪并限速）；
  - 遥测：`int16 pos_vec[N]`、最高舵机温度 `max_temp_c`、峰值负载 `max_load_pm`、总电流 `total_current_ma`、`veto_bits`（含 `HEARTBEAT_TIMEOUT | TENDON_OVERLOAD | SERVO_OVERTEMP | VERSION_MISMATCH`）。
- **4 函数安全铁笼（`firmware-zephyr/include/body_adapter.h`）**：
  - `body_init()` / `body_apply_cmd(safe_vec, n)` / `body_read_state(out_vec, n)` / `body_emergency_stop()`；
  - **急停语义**：`body_emergency_stop()` 广播 **`Torque Enable = 0`（软卸力松弛）**，防止鱼线拉断、TPU 撕裂或舵机堵转烧毁；严禁在 `body_adapter_sts3215.c` 中使用 `malloc`、`K_FOREVER` 或无超时阻塞。

### 4.2 无精确模型自适应受肉（Self-Babbling + 在线视觉雅可比）

1. **视觉尖端追踪**：在触手尖端加装一枚高对比度亮色帽或小型 ArUco 标记，利用已验证的 `GS130W` 双目深度与针孔内参 `K`（见 [polar_world_state.py](../experiments/m2_continuous_brain/polar_world_state.py)）提取漂移极低的 3D 尖端坐标 $p_{\text{tip}} = (x, y, z)^\top$。
2. **开机 5 秒自我探索（Self-Babbling）**：
   - 在安全微小幅值内（如各绳先后微动 `±5 mm` / `±250 ticks`），同步记录输入变化 $\Delta q \in \mathbb{R}^3$ 与双目观测尖端位移 $\Delta p \in \mathbb{R}^3$；
   - 最小二乘初始化局域雅可比矩阵 $J_0 \in \mathbb{R}^{3\times 3}$（物理含义：**“每拉动 1 单位第 $i$ 根绳，尖端在 $(x, y, z)$ 三个方向各挪动多少毫米”**）。
3. **10Hz 在线适应（Broyden Rank-1 更新）+ 安全控制**：
   - 运行期间持续根据实际视觉反馈在线修正 $J$（自动适应重力下垂、摩擦迟滞与挂载轻物）：
     $$J_{k+1} = J_k + \alpha \frac{(\Delta p_k - J_k \Delta q_k)\,\Delta q_k^\top}{\|\Delta q_k\|^2 + \varepsilon}$$
   - 使用阻尼最小二乘（DLS）或 MPPI 采样生成 `H=10` 步连续 `Action Chunk` 绳长指令；
   - **`ZCBF` 安全夹层**施加三重硬约束：① 工作空间球体边界（防撞镜头/桌面）；② 舵机负载上限（防断线）；③ 最小张力防松弛下限（避免鱼线脱槽打结）。

### 4.3 Domain C Agentic Control 工具契约（零裸控权）

云端/本地强推理 Agent 仅允许通过以下 4 个 JSON Schema 强类型工具交互，**无法绕过 `ZCBF` 与 M7 安全裁判**：

| 工具名 | 职责 | 返回关键信息 |
| :--- | :--- | :--- |
| `observe_scene()` | 获取双目快照、3D 目标列表、触手尖端 3D 坐标与健康遥测 | 图像摘要、目标 `(x,y,z)`、各舵机负载/温度、`veto_bits` |
| `run_self_babbling_cal(amp_mm)` | 触发安全受限的自标定序列，重构视觉雅可比 $J$ | 标定残差、条件数、各通道耦合矩阵 |
| `set_continuous_goal(target_xyz, mode, speed_limit)` | 下发连续空间目标（如指向/轻拨/跟随/复位） | 是否被 `ZCBF` 裁剪、预计到位时间 |
| `inspect_blackbox_and_tune(incident_id)` | 读取 `pre_checkpoint + fsync` 黑匣子复盘故障，并提交经范围校验的参数建议 | 故障前 30s 负载/位置曲线、限速/阻尼/重新标定决策 |

**端到端杀手级演示剧本（Failure → Blackbox → Self-Repair）**：
人工轻按住触手制造堵转 → M7 触发 `TENDON_OVERLOAD` 软卸力进 `SAFE_STOP` → `Ops-Agent` 在 `~50 ms` 内落盘前 30s 黑匣子 → Agent 调用 `inspect_blackbox_and_tune()` 定位具体过载通道与尖端偏移 → 自动降速/增大阻尼并重新执行 `run_self_babbling_cal()` → 经人工/复位流程后恢复平滑追踪。

---

## 5. 严格的 `Python vs C++` 实时化对照实验设计

按“**先证明 Trade-off 真实存在，再决定哪一层必须 C++ 化**”的工程原则，设计严格控制变量的同板真机 A/B 基准：

### 5.1 控制变量（两边 100% 一致）

- **硬件链路**：同一台 `RDK X5 (8GB)` + `NUCLEO-H723ZG` + 物理 `5 Mbps can0`；
- **OS 隔离条件**：同一 `cgroup v2`（`Core 6–7`、`SCHED_FIFO 70`、`mlockall(MCL_CURRENT|MCL_FUTURE)`、`LimitMEMLOCK=256M`）；
- **并发干扰负载**：同时开启 `Core 2–5` 双 BPU `~60%` 满载 + `Core 0–1` `20MB fdatasync` 突发写盘；
- **协议与样本量**：同一份 `protocol.json v0.2`（`gen_protocol.py` 同源生成），常规测试 **`N = 10,000` 帧（100s @ 100Hz）** + 压力测试 **`500Hz`**。

### 5.2 对照对象

- **Baseline（Python）**：`canfd_chunk_executor.py`（纯 Python 3.12 标准库，零外部依赖）；
- **Target（C++20）**：新建 `rt_gateway_cpp`（`g++ -O2 -std=c++20`，热路径零堆内存分配 `no malloc/new`、`clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)`、直接引用自动生成的 `omni_proto_v2.hpp`）。

### 5.3 采集指标与决策红线

| 指标维度 | 采集方式 | 决策判据（Trade-off 边界） |
| :--- | :--- | :--- |
| 周期抖动 `tick_jitter` | `p50 / p95 / p99 / p99.9 / max (μs)` | 若 C++ 将 `p99 / max` 尾部抖动降低 **≥ 5×** 且消灭长尾毛刺，则硬实时域必须上 C++ |
| 跨核往返延迟 `RTT` | `p50 / p99 / max (μs)`（A 发 → M 回 `echo_cmd_seq`） | 量化协议编解码与调度唤醒开销 |
| 缺页中断 & GC 毛刺 | `getrusage(ru_minflt, ru_majflt)` + Python GC 计数 | 验证零堆分配 + `mlockall` 实效 |
| 资源占用 | 单核 CPU %、常驻物理内存 RSS (MB) | 评估边缘算力/内存余量 |
| 工程维护代价 | 代码行数（LOC）、构建/交叉编译复杂度、调试耗时 | 若某模块延迟瓶颈在网络/LLM（`2–15 s`），严禁盲目用 C++ 重写增加维护成本 |

**预期工程分层结论（待真机数据实证或推翻）**：
- **`100Hz–1kHz` RT-Gateway、插值器、视觉雅可比热路径与 `ZCBF`** → **C++20**（消灭 GIL 与 GC 尾延迟）；
- **`0.1–1 Hz` Agentic Control Harness、协议生成器、`candecode` 与黑匣子离线分析** → **保留 Python**（网络耗时占 99.99%，开发迭代效率优先）。

---

## 6. 显式 Design Trade-off 汇总表

| 决策点 | 备选方案 | 当前选择 | 真实付出的代价 | 什么条件下推翻重选 |
| :--- | :--- | :--- | :--- | :--- |
| 1. 执行器路线 | 达妙 `DM4310` CAN-FD（6 轴 ~￥4,500+）vs 刚性 `SO-ARM101` | **4× `STS3215` 12V 串口总线舵机（~￥360）** | 塑料/金属混合舵机齿隙大于无刷减速机；非原生 1kHz 纯力矩模式；总线带宽受限于 1Mbps 半双工 | 预算升至 ￥5,000+ 且必须做 1kHz 动态柔顺力控/高频冲击吸收时，切换 `DM4310` CAN-FD 关节 |
| 2. 触手自由度 | 双段 6 绳（需 6+ 舵机 + 更复杂穿线） | **单段 3 绳（配 1 颗备用/扩展）** | 无法做 S 型双曲率绕障 | 跑通单段 3D 追踪 + 在线雅可比闭环后，需实现 S 型抓取或绕障时再扩展第二段 |
| 3. 触手控制策略 | 离线 MuJoCo 强化学徒（RL）vs 写死常曲率解析公式 | **5s Self-Babbling + 10Hz 在线视觉雅可比（Broyden）** | 依赖双目无严重遮挡（尖端色标需可见）；初次探索需 5s 空间微动 | 需要盲操/全遮挡接触操作时，补充本体拉绳力传感器或混合 Sim-to-Real RL 先验 |
| 4. 高层智能范式 | 纯端到端模仿学习 VLA（需主从双臂采数）vs 纯云端 LLM 裸控 | **Agentic Control（0.1–1 Hz）+ 端侧视觉伺服/MPPI（10 Hz）** | 任务依赖 LLM 网络延迟与 Token 成本；不支持 50Hz 纯端到端微操作灵巧插入 | 需要高频精细接触操作（如插线/叠衣）且具备 GPU 训练资源时，叠加端侧轻量 WAM/VLA 策略头 |
| 5. 实现语言边界 | 全 Python 或 全 C++ | **实时热路径 C++20 + Agentic/工具链 Python（经 A/B 实测裁决）** | 双语言构建与协议生成维护成本（需同步维护 C++/Python/C 三端契约） | 若 100Hz 严格实测发现 Python `p99.9` 已满足硬件需求且未来无 500Hz–1kHz 升级计划，则保持单语言更省心 |

---

## 7. 分阶段落地排期与验收门禁

1. **P0 — 今晚下单 & 硬件核验（快递在途期间不空转）**
   - 按 3.2 表下单物料 #1–#5（`STS3215 12V` ×4、`Waveshare Adapter (A)`、12V 6A–10A 电源、大力马鱼线、螺丝）；
   - 确认打印方案（`shoggoth-mini` / `Open-Spiral-Robots` STL），发淘宝 3D 打印代打（PLA+ 底座 + TPU 95A 触手）。
2. **P1 — 通用化契约升级 `v0.2`（白板先手，不碰真机也能全测）**
   - `gen_protocol.py` 增加 `--emit-dbc` 与 `C++20` 头文件导出；
   - 落地 `protocol.json v0.2`（安全信封 + `N-DOF` + `BODY_MANIFEST` + 版本哈希握手）与 `body_adapter.h` 4 函数安全铁笼及静态检查门禁。
3. **P2 — `Python vs C++20` 严格同板基准对照**
   - 在 `RDK X5 + NUCLEO-H723ZG` 跑完 100Hz (`N=10,000`) 与 500Hz 压力对照，输出完整实测对比表与 Profiling 报告（写入 `docs/profiling/`）。
4. **P3 — 柔性触手组装、受肉标定与 Agentic 闭环**
   - 先用 Adapter 跳线 **`B` (USB)** 逐颗设置舵机 ID `1–4` 与中位标定；
   - 再切跳线 **`A` (UART)** 接入 STM32H723 空余 `USART`（核对 `TX→TX / RX→RX` + 共地）；
   - 跑通 **5s Self-Babbling → 10Hz 视觉追踪 → 人工堵转触发 `TENDON_OVERLOAD` → 50ms 黑匣子落盘 → Agent 自诊断降速恢复** 全链路真机演示。

---

*注：本 RFC 落地期间严格遵循仓内约束——`protocol.json v0.1.0`、`firmware-zephyr/src/main.c`、`edge-ros2/` 核心在 P1 白板评审拍板前保持冻结，所有新改动须通过 `python -B tools/check_all.py` 全绿门禁。*
