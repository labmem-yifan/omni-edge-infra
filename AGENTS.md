# `omni-edge-infra` 项目协作规则与工程铁律

## 1. 项目定位与当前进度

- **项目名称**：`omni-edge-infra` —— 面向端-边异构移动机器人的软件定义底座（`OmniEdge Sentry`）与 AI-Native 运维/调优基础设施。
- **核心技术栈**：
  - **Domain A（Real-Time Safety Domain）**：`STM32H723`（`NUCLEO-H723ZG`，Cortex-M7 @ 550MHz）+ `Zephyr RTOS`（`Zbus` 解耦 + `MCUboot` 双区签名回滚 + TCM/MPU 确定性隔离）。
  - **Domain B（Edge Compute Domain）**：`D-Robotics RDK X5 (8GB)`（8 核 Cortex-A55 + 10 TOPS BPU/NPU + 原生 CAN-FD）+ Ubuntu 22.04 + Docker `cgroups` 三容器硬隔离 + ROS 2（`AI-Perception` 内部保持 `TogetheROS.Bot` 原生零拷贝，跨容器/车云通过 `zenoh-bridge-ros2dds` 桥接）+ 触发式 `MCAP` 黑匣子。（保留容器与契约抽象，支持后续平滑平替 `NVIDIA Jetson Orin Nano Super`。）
  - **Domain C（Control Plane & AI-Native Infra）**：FastAPI + 时序库 + Web 控制台 + `Agent Harness`（Tuning / RCA Agent）+ 云端 VLM/LLM（System 2），协同车端轻量级端到端 Mini-VLA（System 1）。
- **当前进度**：**P0 沙盒阶段**。
  - **Mode A（本地纯 Python 零依赖沙盒）**已跑通（协议生成、单元测试、100Hz Mock IPC RTT 与 200ms 看门狗 SLO 闭环；已同步修齐 Zephyr 端 `CLEAR_FAULT` 状态刷新与 `SYS_MGMT_RSP` 应答）。
  - **Mode B（WSL2 + Docker `vcan0` + Zephyr `native_sim` + ROS 2 Humble）**配置已就绪，待本机启用 WSL2/Docker 后联调；实体开发板与底盘在 P0 充分验证后分期采购。

## 2. 用户背景与协作约定（必须遵守）

- **沟通与文档语言**：全程使用**中文**（对话回复、架构评审、ADR、文档及关键注释）。
- **开发者画像与目标**：2 年车载 MCU 应用层开发背景（数字钥匙 / 车规 NXP 生态），具备前后端/数据库全栈与 BERT 时代 NLP/Transformer 研究背景。本项目核心目标是补齐**嵌入式底软体感、异构资源管理、SOA 系统架构大局观与 AI-Native Agent Harness 工程化能力**，最终交付具备真实展示与复用意图的完整作品。
- **工程分工与边界**：
  1. **不啃硬件画板与焊接**：外围传感器与底盘使用现成集成模块，不要求手画 PCB。
  2. **不陷入电机 PID 调参细节**：M 核 100Hz/1kHz 底层运动闭环（抗饱和 PID、速度斜坡限制、编码器里程计解算）直接封装为接口干净的标准模块。
  3. **不自造 OS 或传输中间件**：复用 `Zephyr RTOS`、`Linux`、`ROS 2`（DDS + `zenoh-bridge-ros2dds`）、`SocketCAN`、`TogetheROS.Bot`、`MCUboot`、`MCAP` 与 `foxglove_bridge`；仅编写薄且清晰的跨核网关与 SOA 编排适配层。
  4. **用户核心把关项**：系统边界、接口契约、安全状态机、资源隔离、故障排查与 `Agent Harness` 设计；重大架构变动按 **RFC 评审**节奏对齐，鼓励质疑与双向 Review。
  5. **AI 辅助下的稳态推进节奏（保留完整蓝图，不暴力砍功能）**：依托高阶 AI Coding 提速纯软件模块研发，但严格执行**“纯软沙盒全速先行 + 硬件单变量纵切点火 + `Zbus` 插件化逐个消化车规扩展”**，为物理硬件联调、实车数据采集与个人架构/波形消化留出 Review 带宽，防止被 LLM 架空。
  6. **文档与设计必讲 Trade-off**：所有模块实现文档、架构评审与重要改动说明，不得只陈述最终结果，必须显式说明“有哪些备选方案、为何选择当前方案、付出了什么代价、什么条件下需要推翻重选”，确保用户持续吸收系统架构思考。
  7. **白板先手设计模式（Whiteboard-First Mode，强制支持）**：新增核心子系统或重大架构决策（如 SOA `Service Registry`、双通道 `Arbiter`、触发式黑匣子、`Power Manager`、各类 ADR）时，**默认先由用户完成白板初稿设计**（或当用户说出“白板模式 / 考我 / 我先设计”时）：
     - Agent **严禁抢先给出完整设计方案或接口代码**，仅提供需求场景、约束边界与待解问题；
     - 待用户输出模块划分、核心接口签名（入参/出参/超时/错误码/并发归属）与 Trade-off 草案后，Agent 切换为**大厂 OS / 系统 Leader 压力面视角**，围绕故障边界、并发竞态、队列背压、掉电/OOM 异常路径与扩展性连续追问并点评；
     - 待用户收敛拍板后，再由 Agent 高速落地正式代码、单测与 ADR 文档。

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

- `docs/architecture.md`：RFC-001 完整系统架构定稿、产品目标、接口契约、状态机与 P0–P5 路线图（**动手改动跨层架构前必读**）。
- `docs/adr/`：架构决策记录（当前已含 `0001-p0-sandbox-and-protocol-contract.md`、`0002-mcore-stm32h723-selection.md`）。
- `docs/contracts/protocol.json`：CAN-FD 协议契约定义（v0.1.0）。
- `tools/gen_protocol.py`：C / Python 双端编解码生成器。
- `tools/check_all.py`：全仓只读静态红线检查 + 全量单测 + Mock SLO 一键门禁入口。
- `firmware-zephyr/`：M-core Zephyr 固件（`Zbus` 通道、100Hz 控制与 200ms 看门狗、`native_sim.overlay`）。
- `edge-ros2/`：A-core 网关与生成的 `omni_gateway.proto` 编解码包。
- `docker/`：Linux `vcan0` + Zephyr `native_sim` + ROS 2 Humble 沙盒容器配置。
- `harness/`：`Agent Harness` 压测脚本（`bench_ipc.py`）与 SLO 门禁。
- `tests/`：P0 零依赖本地单元测试（`test_p0_sandbox.py`）。
- `infra-platform/`：（后续阶段规划）Web 运维监控、MCAP 回放、OTA 控制台与 Agent 后端。
