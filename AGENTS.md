# `omni-edge-infra` 项目协作规则与工程铁律

## 1. 项目定位与当前进度

- **项目名称**：`omni-edge-infra` —— 面向端-边异构移动机器人的软件定义底座（`OmniEdge Sentry`）与 AI-Native 运维/调优基础设施。
- **核心技术栈**：
  - **Domain A（Real-Time Safety Domain）**：`STM32H723`（`NUCLEO-H723ZG`，Cortex-M7 @ 550MHz）+ `Zephyr RTOS`（`Zbus` 解耦 + `MCUboot` 双区签名回滚 + TCM/MPU 确定性隔离）。
  - **Domain B（Edge Compute Domain）**：`D-Robotics RDK X5 (8GB)`（8 核 Cortex-A55 + 10 TOPS BPU/NPU + 原生 CAN-FD）+ Ubuntu 22.04 + Docker `cgroups` 三容器硬隔离 + ROS 2（`AI-Perception` 内部保持 `TogetheROS.Bot` 原生零拷贝，跨容器/车云通过 `zenoh-bridge-ros2dds` 桥接）+ 触发式 `MCAP` 黑匣子。（保留容器与契约抽象，支持后续平滑平替 `NVIDIA Jetson Orin Nano Super`。）
  - **Domain C（Control Plane & AI-Native Infra）**：FastAPI + 时序库 + Web 控制台 + `Agent Harness`（Tuning / RCA Agent）+ 云端 VLM/LLM（System 2），协同车端轻量级端到端 Mini-VLA（System 1）。
- **当前进度**：**真机点火阶段（转入 M1–M3 硬核真机里程碑）**。
  - **纯软基座已封板**：P0 契约沙盒、`RT-Gateway` 神经中枢（`ServiceRegistry`/`MotionArbiter`/`LocalSafetyShield`）、`Ops-Agent` 触发式黑匣子、白盒 `Agent Harness` 与 `candecode` 已全部落地，全仓 `check_all.py` 32 项单测绿灯；`infra-platform/` Web 骨架冻结，不再投入纯软外围扩张。
  - **真机状态**：`RDK X5 (8GB)` 已完成开箱点亮并打通免密 SSH（`ubuntu` / `aarch64` / `can0` / `vcan` / `/opt/tros/humble` 就绪）；`NUCLEO-H723ZG`（M7）及线材待到货。
  - **当前优先级**：严格按 [docs/roadmap.md](docs/roadmap.md) 冲刺 **M1（真机物理闭环 + Profiling）→ M2（端侧 BPU 隔离闭环）→ M3（AI-Native 工程治控门面）**。

## 2. 用户背景与协作约定（必须遵守）

- **沟通与文档语言**：全程使用**中文**（对话回复、架构评审、ADR、文档及关键注释）。
- **开发者画像与终极目标（2027 满三年跳槽用）**：2 年车载 MCU 应用层开发背景（数字钥匙 / 车规 NXP 生态），具备前后端与 NLP/Transformer 背景；目标岗位为**具身智能/机器人软件系统层（Linux/C++/中间件）、大厂 OS/RTOS 研发、外企芯片/系统岗（目标 40k~45k+）**。本项目核心使命是补齐此前大厂 RTOS Leader 面暴露出的**跨层系统架构设计经验**与**真机系统性能/排障实证**。
- **工程分工与开发优先级红线**：
  1. **不卷硬件电路与焊板子**：外围传感器与底盘使用现成免焊集成模块，主攻软件系统层、RTOS 子系统架构、Linux 调度/内存/零拷贝与端侧 AI 协同。
  2. **不陷入电机 PID 调参细节**：M 核 100Hz/1kHz 底层运动闭环直接封装为接口干净的标准模块。
  3. **不自造 OS 或传输中间件**：复用 `Zephyr RTOS`、`Linux`、`ROS 2`（DDS + `zenoh-bridge-ros2dds`）、`SocketCAN`、`TogetheROS.Bot`、`MCUboot`、`MCAP`；仅编写薄且清晰的跨核网关与系统编排层。
  4. **用户核心把关项**：系统边界、接口契约、安全状态机、资源隔离、真机 Profiling 排障与 `Agent Harness` 设计；重大架构变动按 **RFC 评审**节奏对齐。
  5. **停止堆砌纯软外围功能（聚焦 M1–M3 真机硬核里程碑）**：严禁再扩张花哨 Web 前端页面、纯软 Mock 或非核心外围脚本，避免仓库沦为“AI 生成纯软演示仓”；不做视觉模型训练，全部精力优先服务 `docs/roadmap.md` 中的三大真机实证里程碑。
  6. **文档与设计必讲 Trade-off**：所有模块实现文档、架构评审与重要改动说明，不得只陈述最终结果，必须显式说明“有哪些备选方案、为何选择当前方案、付出了什么代价、什么条件下需要推翻重选”。
  7. **白板先手设计模式（Whiteboard-First Mode，强制支持）**：新增核心子系统或重大架构决策时，**默认先由用户完成白板初稿设计**：
     - Agent **严禁抢先给出完整设计方案或接口代码**，仅提供需求场景、约束边界与待解问题；
     - 待用户输出模块划分、核心接口签名与 Trade-off 草案后，Agent 切换为**大厂 OS / 系统 Leader 压力面视角**追问并点评，待收敛拍板后再落地代码与文档。
  8. **防“绿灯幻觉”协作铁律（Anti-Green-Light Audit，强制执行）**：凡涉及 **Zephyr 调度/内存/状态机、Linux RT 调度/中断/零拷贝、以及关键架构 Trade-off** 时：
     - 必须简明讲清 **Why**（选型理由、放弃的替代方案、边界条件在哪）；
     - **每完成一个小里程碑，Agent 必须切换大厂 OS/RTOS Leader 对用户发起 3~5 个深度追问抽查**，确认用户真正吃透底层机理后再进入下一步，杜绝“只有测试全绿但本人面试答不上来”。

## 3. 工程防崩铁律（Hard Rules）

1. **单一真理源契约（禁止双端手写同步）**
   - 跨核 CAN-FD 协议的唯一真理源是 `docs/contracts/protocol.json`。
   - **严禁手改**自动生成产物：`firmware-zephyr/include/omni_proto.h` 与 `edge-ros2/omni_gateway/proto.py`。
   - 任何协议修改必须先改 `docs/contracts/protocol.json`，再运行 `python tools/gen_protocol.py` 并通过契约同步单元测试。
2. **安全权威下沉与强隔离**
   - **M-core 是硬实时执行与安全最终裁判**：拥有 200ms 心跳看门狗与 `Safety Veto` 一票否决权；ISR 中严禁阻塞、动态分配或重计算；OTA 写 Flash 仅允许在 `IDLE_LOCKED` 或维护态触发。
   - **云边与端侧 VLA 隔离**：严禁云端 VLM/LLM 直接输出底盘轮速，必须输出结构化 Action Primitives；车端 System 1（含规则型 Skill Executor 与轻量端到端 Mini-VLA 策略）均必须经车端 `Arbiter`（控制租约仲裁）与 `Local Safety Shield`（本地避障护栏）校验裁剪后才能下发。
   - **A 核容器隔离**：`RT-Gateway`、`AI-Perception`、`Ops-Agent` 严格通过 Docker `cgroups` 隔离 CPU 核、内存上限与调度优先级；**禁止将 `mcap_blackbox` 磁盘落盘写入器放入 `RT-Gateway`**（应拆入 `Ops-Agent` 或独立低 IO 容器），防止视觉 OOM 或故障突发磁盘 IO 拖垮实时心跳。
3. **纵切闭环与 SLO 门禁**
   - 严禁未过当前阶段验证就堆叠下一阶段特性。每次协议、固件或 Harness 改动后，必须先跑通 P0 基线验证（可直接运行统一全仓只读门禁 `python -B tools/check_all.py`）：
     ```powershell
     python tools/gen_protocol.py
     python -B tools/check_all.py
     ```
4. **重大取舍必记 ADR**
   - 涉及通信通道、OTA 确认权、黑匣子持久化策略、容器共享内存边界、硬件替换或调度策略的重大决策，必须在 `docs/adr/` 新增或更新 ADR，并同步更新 `docs/architecture.md`。
5. **依赖克制与可复现**
   - P0 协议生成器、本地模拟沙盒与基础单元测试保持**纯 Python 3.12 标准库零第三方依赖**。
   - 容器环境与 Zephyr 固件依赖必须锁版本，保证沙盒与真机行为可复现。
6. **AI 协作研发 Harness 与注释反催眠约束（强制执行）**
   - **单模块纵切 + 独立 Commit**：一次只落地 1 个子模块（`设计拍板 → 源码 → 边界单测 → check_all.py 全绿 → 独立 commit`），严禁跨多域一次性堆叠未验证代码。
   - **强制负面/边界单测（防自嗨）**：每个新子模块的单测必须显式覆盖至少 4 类异常路径（超时、并发抢占冲突、非法/越界输入、背压或故障恢复），禁止只测 Happy Path。
   - **核心域零第三方依赖红线**：`edge-ros2/omni_gateway/`、`tools/`、`harness/` 坚持纯 Python 3.12 标准库零第三方依赖；`FastAPI` 等外部依赖仅允许隔离在独立的 `infra-platform/` 目录并锁死 `requirements.txt`。
   - **一键全仓只读门禁**：每次交付或提交前必须通过 `python -B tools/check_all.py`（含契约同步、`.sh` 纯 LF、核心域纯标准库扫描、`RT-Gateway` 磁盘 IO 隔离静态扫描、全量单元测试及 Mock Harness SLO 校验）。
   - **每次交付必附「3 分钟人工 Review 导览」**：输出代码后必须指明最关键的 3 个状态流转、并发锁点与 Trade-off 在哪几行，确保用户保持对系统核心机制的掌控。
   - **注释反催眠规范（防锚定偏见）**：
     - 生产模块源码只写克制精准的 **`Why`、硬件物理约束与调用前置条件**，严禁写空洞的“自证安全”注释（如 `/* 已保证无竞态 */`）或复述代码的废话；
     - AI Reviewer 审查或排障时必须将**一切注释视为不可信声明**，只认实际执行代码与单测行为；发现注释与代码不一致必须按 `STALE_COMMENT` 修正；
     - 长篇通俗原理与逐段导读统一下沉至 `docs/modules/*.md`。

## 4. 仓库导航与新对话启动清单

- `docs/roadmap.md`：**2027 跳槽导向真机冲刺路线图（M1–M3 硬核里程碑、冻结边界与防绿灯抽查机制，优先级最高）**。
- `docs/patterns-cheatsheet.md`：**系统架构 8 大经典组件速查与面试抽查题库**（开发碰到对应模块时从中抽题反考并更新掌握度打卡）。
- `docs/architecture.md`：RFC-001 完整系统架构定稿、产品目标、接口契约、状态机与 P0–P5 路线图（**动手改动跨层架构前必读**）。
- `docs/rfc-002-incarnation.md`：RFC-002 `Incarnation`（AI-Native 赛博灵魂自适应受肉）架构规范。
- `docs/adr/`：架构决策记录（当前已含 `0001` 协议契约、`0002` STM32H723 选型、`0003` 开放权衡草案）。
- `docs/contracts/protocol.json`：CAN-FD 协议契约定义（v0.1.0）。
- `tools/gen_protocol.py` / `tools/candecode.py` / `tools/check_all.py`：契约生成器、人类可读解码器与全仓只读门禁。
- `firmware-zephyr/`：M-core Zephyr 固件（`Zbus` 通道、100Hz 控制与 200ms 看门狗、`native_sim.overlay`、`nucleo_h723zg.overlay`）。
- `edge-ros2/`：A-core 实时网关（`proto.py`、`ServiceRegistry`、`MotionArbiter`、`LocalSafetyShield`、`RTGatewayCore`）。
- `ops-agent/`：Container 3 黑匣子引擎（独立于 `RT-Gateway`，30s 触发式原子落盘）。
- `docker/`：Linux `vcan0` 沙盒与 RDK X5 三容器隔离编排（`docker-compose.rdkx5.yml`）。
- `harness/`：`bench_ipc.py`（RTT/看门狗基准）与 `glassbox_harness.py`（白盒实验账本与灵敏度探针）。
- `tests/`：零依赖全量单元测试与负面路径守卫。
- `infra-platform/`：Domain C Web 运维控制台骨架（纯标准库 `ControlPlaneService` + 薄 FastAPI/WS + 单页前端）。
