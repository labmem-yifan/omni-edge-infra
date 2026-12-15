# `omni-edge-infra` 对标 2025–2026 全球第一流具身智能与系统研究的差距审计（Principal Architect Review）

> **对标基线**：2025–2026 顶会（`ICLR` / `ICRA` / `RSS` / `CoRL` / `CVPR` / `ICML` / `NeurIPS` / `ECCV`）与全球一线具身公司技术报告（**Figure AI `Helix / Helix 02`**、**Physical Intelligence `π0.5 / Knowledge Insulation / RTC`**、**1X Technologies `Redwood / 1XWM`**、**NVIDIA `Cosmos 3 / GR00T N1.5–N1.7 / DreamZero / FLARE / Isaac Lab-Arena`**、**Meta FAIR `V-JEPA 2-AC / LeWM`**、**AgiBot `GO-1 / ViLLA`**、**Tesla `FSD/Optimus Occupancy Flow & World Sim`**）。  
> **审计态度**：不吹捧自家仓库，直接用一线工业界和顶会最新共识做“照妖镜”，指出 `omni-edge-infra` **哪些地方已经站在一线起跑线上**、**哪些地方如果停步不前就会出厂即落后**，以及哪些差距在本仓 `model-lab/` 已补齐原型、哪些应严格按 2027 面试 ROI 排期。

---

## 一、先看底气：本仓已经对齐全球一线共识的 5 个核心判断

对照 2025–2026 一线技术报告，`omni-edge-infra` 最初的几项关键架构选型其实经受住了最严苛的时间检验：

1. **快慢双脑 + 硬件安全脊髓分层（对齐 `Figure Helix 02` / `Gemini Robotics`）**：
   - Figure AI 在 `Helix` → `Helix 02` 明确了 **S2（7B VLM ~7Hz 慢推理）→ S1（80M @ 200Hz 反应策略）→ S0（10M @ 1kHz 反射平衡层）**；Google `Gemini Robotics` 拆分为 `ER` + `On-Device`。
   - 本仓早早定下的 **Domain C (Cloud System 2) → Domain B (`AI-Perception` System 1 + `RT-Gateway`) → Domain A (`STM32H723` 硬安全与底层闭环)** 在拓扑层级上完全同构。
2. **Plug-and-Play 运行时安全护栏（对齐 `AEGIS` / `FreeBar` / `ShieldVLA`）**：
   - `ICRA / RSS / CoRL 2025–2026` 一致否定“靠重训大模型保安全”，工业界主流做法是在冻结策略出口挂载独立、轻量的 **运行时安全屏蔽层**。本仓 `LocalSafetyShield` + M7 `Safety Veto` 完美踩中该路线。
3. **`Zenoh` + `MCAP` 现代化通信与数据底座（对齐 `ROS 2` 2025–2026 演进）**：
   - `rmw_zenoh` 已成为 ROS 2 对抗无线丢包与跨机桥接的官方答案，而 `MCAP` 彻底取代 `.bag`；本仓 `zenoh-bridge-ros2dds` 与触发式 `MCAP` 黑匣子选型零过时。
4. **单一真理源 + 机械红线门禁（`check_all.py`）+ 真机调度隔离（`case-01`）**：
   - `RDK X5` 上实证 `3098 μs → 48 μs` 与跨核 `g_state_mtx` 排障、`SocketCAN BlockingIOError` 修复，属于多数纯算法仓库完全缺失的真系统功底。

---

## 二、残酷直面差距：与第一流研究/工业界之间的 8 大架构鸿沟

### 鸿沟 1：Python `RT-Gateway` (GIL/GC) + 跨容器缺 `iceoryx2` 零拷贝 vs C++/Rust `200Hz–1kHz` 实时执行器
- **一线标准**：`Figure Helix` S1 跑 **`200 Hz`**、S0 跑 **`1 kHz`**；`ROS 2` 2025–2026 高频 IPC 全面转向基于 Rust 无中心守护进程无锁共享内存的 **`iceoryx2` (`rmw_iceoryx2`)**——从 64B 到 16MB 载荷端到端延迟稳定在 **`4–12 μs`**，而传统 DDS 默认序列化拷贝在 1MB+ 载荷下延迟飙至 **`10–100+ ms`**。
- **本仓差距**：目前 `edge-ros2/omni_gateway/`（`RTGatewayCore` / `MotionArbiter` / `LocalSafetyShield`）全量用 **Python** 编写，受制于 GIL、GC 停顿与动态对象分配；且容器之间依赖普通 ROS 2/Zenoh 传递状态，未接入 `LoanedMessage` 零拷贝通道。当前只跑 `100Hz` 尚可，一旦冲向 `200–500Hz` 或接入多路高频感知，Python 尾延迟将成瓶颈。
- **演进路径**：保持 Python 版本作为可测试性极佳的架构参考与控制面原型；在真机高频扩展阶段，用 **C++20 / Rust (`iceoryx2`)** 重写核心 100–500Hz 网关数据面（`Arbiter + Shield + SocketCAN`）。

### 鸿沟 2：S2↔S1 依赖 JSON 文本原语（0.2–1Hz）vs 隐式潜空间 / 3D 空间表征桥接（`Helix` / `ViLLA` / `Knowledge Insulation` / `MolmoAct`）
- **一线标准**：
  - `Physical Intelligence` 在 **Knowledge Insulation（NeurIPS 2025）** 证明：直接在 VLM 上用连续动作误差微调会毁掉语义理解，必须在动作专家与 VLM 间插入 **Stop-Gradient + FAST 离散动作 Token**（提速 7.5×）；
  - `AgiBot GO-1` 的 **`ViLLA`** 在 VLM 与 Action Expert 之间插入 **Latent Planner（隐式动作 Token）** 弥合“语义-执行鸿沟”；
  - `MolmoAct` / `ECoT` / `CoT-VLA` 用 **3D 空间坐标链或子目标视觉帧** 而非纯 JSON 文本指令驱动下层。
- **本仓差距**：`Domain C (System 2)` 仍计划以 `0.2–1Hz` 输出离散 JSON `Action Primitives`（如 `approach_target`），语义带宽过窄且缺乏 3D 空间锚定与隐式潜动作桥接。
- **演进路径**：近期在云边接口层增加 **3D 空间目标坐标/潜状态锚点**（类似 `MolmoAct` 空间指令），而在本地策略侧引入 `Knowledge Insulation`（冻结视觉特征隔离连续回归梯度）+ `FLARE` 未来潜表征对齐。

### 鸿沟 3：`LocalSafetyShield` 仅做 1D 标量距离硬减速 vs 数学级 `CBF-QP` 安全滤波器 + `Occupancy Flow`
- **一线标准**：`ICRA / RSS / CoRL 2025–2026` 的 **`AEGIS`、`FreeBar`、`ShieldVLA`** 以及 `Tesla Occupancy Flow` 已把安全护栏建立在 **Control Barrier Functions（控制障碍函数，CBF）** 之上：
  - 基于相对速度矢量与多障碍物几何约束，在连续控制空间求解最小偏离投影 $\dot{h}(x, u) + \alpha h(x) \ge 0$；
  - 对动态逼近的障碍物（行人、另一台机器人），不仅刹车，还能**在满足安全不等式的前提下自动给出最小幅度侧向绕行角速度 $\omega_z$**。
- **本仓差距**：现役 `edge-ros2/omni_gateway/safety_shield.py` 只吃一个标量 `min_dist_m`，且仅在 `vx > 0` 时线性压低线速度——**对迎面走来的动态障碍物、侧后方障碍物及旋转碰撞完全无能为力**（即使本车把 `vx` 刹成 `0`，迎面障碍物照样撞上来！）。
- **已落地补强原型**：已在 `model-lab/tools/cbf_safety_filter.py` 用纯标准库实现 **2D 差分车动态多障碍物 ZCBF 投影滤波器**（带前瞻偏移点 $L$ 赋予角速度 $\omega_z$ 相对阶 1 控制权），并用仿真实验量化证明其全面优于 1D 标量护栏。

### 鸿沟 4：`GlassboxHarness` 只测系统延迟 SLO，缺「世界模型策略评测 (`1XWM` / `WorldEval`)」与「防捷径 OOD 扰动 (`LIBERO-Pro`)」
- **一线标准**：
  - `1X Technologies (1XWM)` 提出 **“Evaluating Bits, not Atoms”**——用世界模型在发版前批量评测海量罕见家庭场景；
  - `WorldEval (2025)` & `dWorldEval (ICML 2026)` 揭露了传统生成式世界模型的致命陷阱：**“视觉自我修正幻觉”**（策略明明撞了或没抓到，世界模型为了讨好训练分布自己脑补成成功画面！），因此必须检验**动作因果忠实度**；
  - `LIBERO-Pro / LIBERO-Plus (2025–2026)` 证明很多分数 >90% 的 VLA 只是死记硬背了固定轨迹坐标，一扰动障碍物位置/初始朝向/光照就雪崩。
- **本仓差距**：`harness/glassbox_harness.py` 对底层系统调参已有极佳的“灵敏度反证”，但对上层 AI 策略和世界模型本身，还缺少 **OOD 扰动测试集、世界模型幻觉自检（Action-Causal Check）与 Rank Correlation（评测排名相关性）校验**。
- **已落地补强原型**：已在 `model-lab/tools/world_eval_harness.py` 实现离线的 **OOD 扰动 + 世界模型动作因果幻觉审计 + 检查点排名相关性检验器**。

### 鸿沟 5：数据飞轮尚停留在“CAN 帧记录”，未接入同步相机外参、`Rerun v0.32+` 与「无动作人类视频隐式动作预训练」
- **一线标准**：`Rerun v0.32+` 已能零代码反射解析任意 ROS 2 `.mcap` 并直接作为 PyTorch DataLoader；`UniVLA`、`AgiBot GO-1`、`LAPA`、`GR00T N1.7` 都在利用**无动作人类第一视角视频**提取潜动作预训练策略。
- **本仓差距**：`ops-agent` 目前只重点缓冲 CAN 控制与遥测字节，尚未形成带硬件时间戳同步的多视角图像+深度+内参/外参 `MCAP` 规范（以及向 `Rerun` / `LeRobot v3` 的自动化流转）。
- **已落地过渡桥梁**：`model-lab/tools/mcap_to_lerobot_bridge.py` 已先把 CAN 控制与底盘状态对齐转入 `LeRobot` 格式；后续 M2 接通 `GS130W` 后补齐图像帧时间戳同步即可闭环。

### 鸿沟 6：`RFC-002 Incarnation` 靠 LLM 合成 Adapter 代码 vs `EmbodiX / CrossFormer / PolyMorph` 的「URDF 图结构条件化」
- **一线标准**：`CoRL / ICLR / RSS 2025–2026` 的 `EmbodiX`、`CrossFormer`、`PolyMorph`、`SOMO` 直接将机器人的 **URDF/MJCF 运动学树与几何尺寸** 编码进策略网络（Topology-Aware Attention + 动态动作头掩码），实现零样本跨形态迁移，而不是让 LLM 在运行期现场写胶水代码。
- **客观评价（重要！）**：`RFC-002` 把 **L0/L1 安全信任根彻底冻结 + 第 4 步真机低功率微幅探针校验电机线方向** 是极具系统工程亮点的设计（大部分纯学术论文忽略了电工接线反接和硬件烧毁风险！）；需要升级的是 **L2 层**——从“LLM 临时写 Python Adapter”逐步演进为 **“Body Manifest / URDF 结构化参数直接驱动确定性运动学投影与策略条件化”**，减少对在线代码合成的依赖。

### 鸿沟 7：早期实验沉溺于 2D 俯视无遮挡“完美地图” vs 第一视角 RGB-D 遮挡、双目噪点与异步延迟
- **一线标准**：真实移动机器人看到的是第一视角窄视野、动态遮挡、地面反光和双目视差空洞，同时承受 `50–150ms` 策略推理延迟。
- **已落地补强赛道**：本轮新增 **Track 5**（[track5_ego_rgbd_rtc_cbf_ood.py](file:///d:/Projects/omni-edge-infra/model-lab/tracks/track5_ego_rgbd_rtc_cbf_ood.py)），直接构造**第一视角 3D 光线投射走廊渲染器（64×64 4 通道 RGB-D + 真实双目高斯/空洞噪声）**，在 **LIBERO-Pro 风格 OOD 障碍物偏移 + 2 步异步推理延迟**下，同屏实测对比 `Sync Raw` vs `Async RTC + 标量护栏` vs `Async RTC + 2D CBF 安全滤波器`！

### 鸿沟 8：双芯分立总线 (`RDK X5 + STM32H723`) vs 单芯片大小脑异构 SoC (`RDK S100` `Nash + Cortex-R52`)
- **一线标准**：2025–2026 新一代机器人主控（如地平线 `RDK S100`: `80–128 TOPS Nash BPU` + 片上集成 `Cortex-R52` 实时核）已把“大小脑异构”做进单颗 SoC，内部通信走共享内存 / `RPMsg` 而非物理 CAN-FD 线束。
- **本仓定位与应对**：双芯 `RDK X5 + STM32H723` 作为学习与求职载体反而**更有面试区分度**（真实踩过 5Mbps 物理总线、硬件滤波、双槽 OTA 与电源时序）；只需保持 `protocol.json` 与网关的传输后端抽象（`SocketCAN` ↔ 未来片内 `RPMsg / SHM`），架构即可无缝迁移至 `RDK S100` 或 `Jetson Orin Nano Super`。

---

## 三、2026–2027 行动优先级矩阵（防止迷失在论文海洋，紧扣跳槽 ROI）

| 优先级 | 动作项 | 所属领域 | 为何现在做 / 为何暂缓 |
| :---: | :--- | :--- | :--- |
| **P0 (立刻真机)** | 完成 `M1.2` (`STM32H723` `FDCAN1` + `MCUboot` + `DMA/D-Cache`) 与 `M2` (`RDK X5` BPU 零拷贝 + 故障击杀) | 系统/RTOS 硬实证 | **大厂 OS/具身系统岗 40k+ 的入场券**，任何花哨模型都替代不了真机实证 |
| **P1 (烧 Colab 额度)** | 跑通 `model-lab/notebooks/` 的 **Track 1 (`Fast-LeWM`)、Track 3 (`LeRobot+FLARE+QAT`)、Track 5 (`第一视角 RGB-D + RTC + CBF + OOD`)** | 具身算法+部署闭环 | 产出真实 GPU Profiling、Pareto 剪枝曲线与 `opset=11` ONNX，直接补齐“懂模型部署与端侧加速”的加分项 |
| **P1 (近期可反哺主仓)** | 把 `model-lab/tools/` 验证成熟的 **2D `CBF` 滤波器** 与 **`RTC` 异步动作块调度器** 在 M2/M3 阶段合入 `edge-ros2` | 运行时安全与调度升级 | 代码量小、纯标准库、面试聊起 `CBF` 和 `Real-Time Chunking` 极具统治力 |
| **P2 (2027 进阶/备选)** | 用 C++20/Rust (`iceoryx2`) 重写高速数据面、接入 `Rerun v0.32+`、切换 `Jetson Orin Nano Super` 跑 `SmolVLA` | 性能极致化 | 等 M1–M3 全部收齐后再投入，切忌在硬件未稳时过早重写 |
