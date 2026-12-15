# 2025–2026 具身世界模型、VLA 与边缘部署系统架构全景调研（防落后定标版）

> **调研基准时间**：2026-12-13  
> **核心目标**：确保 `omni-edge-infra`（`STM32H723 + RDK X5` 底座及后续 `Jetson Orin Nano Super / RDK S100` 平替路线）在 **模型范式、调度中间件、数据飞轮与边缘加速技术** 上全面对齐 2025–2026 全球最新前沿，**绝不“出厂即落后”**。

---

## 第一章：2025–2026 前沿世界模型（Frontier World Models）五大流派

| 模型 / 工作 | 机构与定位 | 核心机理与突破 | 端侧适用性 & 工程结论 |
| :--- | :--- | :--- | :--- |
| **`Genie 3`** | Google DeepMind | 文本生成交互式物理世界，**`720p @ 24fps`**、分钟级时间与物理一致性，支持智能体动态交互与场景重塑 | 纯云端大模型级交互仿真器；适合在 `Domain C` 构造离线长时域评测环境 |
| **`NVIDIA Cosmos 3`** | NVIDIA Physical AI | 开放权重全模态大模型（Mixture-of-Transformers），统一视觉推理、视频/音频生成与动作预测，配合 `Cosmos NIMs` 微服务生态 | 预训练体量庞大；适合作为云端 `System 2` 或离线合成极端故障场景视频 |
| **`Dreamer 4`** | Hafner 等 (MBRL) | 可扩展 Transformer 世界模型 + **Shortcut Forcing** 目标，实现像素级高保真实时“梦境推演”，可纯粹基于离线数据在想象空间练出复杂长程控制策略（如 Minecraft） | “云端做梦 + 端侧极简 Actor 蒸馏”（Track 4）的理想理论源头 |
| **`V-JEPA 2` & `V-JEPA 2-AC`** | Meta FAIR | 互联网规模无标注视频自监督预训练 + 冻结视频编码器后仅用少量机器人交互数据（如 `DROID`）训练动作条件预测头，实现零样本机械臂目标到达 | 经典 **云端 Pre-train + 少量机器人 Post-train** 范式；适合当语义特征 Teacher |
| **`LeWorldModel (LeWM)` & `Fast-LeWM`** | Maes et al. (2026, Mila/NYU/FAIR/Brown) | 彻底抛弃 EMA / Stop-Gradient 复杂技巧，仅凭 **“下一帧潜状态预测 + `SIGReg`”两项损失** 即从像素稳定端到端训练；~15M 参数单卡数小时训通，MPC 比 `DINO-WM` 快 **`48×`**；`Fast-LeWM` 进一步用**并行动作前缀预测**取代串行自回归 rollout | **2026 年最适配 `RDK X5` 端侧部署的世界模型架构（Track 1 核心底座）** |

### 1.1 `LeWM` 的数学核心：`SIGReg`（Sketched Isotropic Gaussian Regularizer）
`LeWM` 依据 **Cramér-Wold 定理**（若高维分布沿所有一维随机单位方向的投影都等于一维标准正态 $\mathcal{N}(0,1)$，则联合分布必为各向同性高斯 $\mathcal{N}(0, I)$）：
1. 在超球面 $\mathbb{S}^{D-1}$ 上随机采样 $M$ 条单位方向 $A \in \mathbb{R}^{D \times M}$，把批表征 $Z \in \mathbb{R}^{N \times D}$ 投影为 $\text{proj} = ZA$；
2. 用 **Epps-Pulley 经验特征函数（ECF）加权 $L^2$ 距离** 在区间 $t \in [0.2, 4.0]$ 上积分逼近 $\varphi^*(t) = e^{-t^2/2}$：
   $$\text{SIGReg}(Z) = \frac{1}{M}\sum_{m=1}^{M} \int_{0.2}^{4.0} \left|\frac{1}{N}\sum_{n=1}^{N} e^{i t (ZA)_{nm}} - e^{-t^2/2}\right|^2 e^{-t^2/2}\,dt$$
- **工程收益**：当编码器试图坍塌成常数向量（如全零）时，$\hat{\varphi}_m(t) \equiv 1$，`SIGReg` 产生极大惩罚梯度瞬间推开分布；且只需 **1 个标量正则超参**，大幅降低小样本真机数据的调参脆弱性。

---

## 第二章：2025–2026 最大范式迁移 —— 世界动作模型（WAM）与隐式动作（Latent Actions）

传统 VLA 把动作当成静态“看图说话”直接回归，缺乏对物理后果的因果推演；2025–2026 年研究重心已全面转向 **World Action Models（WAMs）**——联合建模未来世界演进与动作分布：

1. **显式联合视频-动作生成派**：
   - **`DreamZero`（NVIDIA GEAR Lab）**：14B 视频扩散骨干同时联合去噪视频帧与动作，通过系统级优化实现 **`7 Hz`** 闭环控制与跨本体零样本迁移；
   - **`WorldVLA`（阿里达摩院）** & **`UWM`（UW & TRI）**：在单一自回归或扩散 Transformer 中耦合图像理解/生成与动作输出，利用解耦时间步混训有动作机器人轨迹与海量无动作人类视频。
2. **隐式潜动作 & 无像素税派（对端侧具身工程启发最大！）**：
   - **`FLARE`（NVIDIA Future Latent Representation Alignment）**：不付逐像素视频生成的天价算力税，仅用辅助损失把扩散/Transformer 策略的中间表征对齐到**未来观测的潜空间特征**——零推理额外开销却让策略天生具备“物理前瞻感”；
   - **`UVA`（Unified Video Action Model）**：训练时视频头和动作头共享潜表征，**测试推理时直接跳过视频生成头**，兼顾物理表征与高控制频率；
   - **`UniVLA`（智源 BAAI & OpenDriveLab）**：在 DINO 等语义特征空间提取**无标注视频的“隐式伪动作（Latent Actions）”**，打通跨机器人本体预训练；
   - **`VLA-JEPA`**：将 JEPA 潜空间预测直接嵌入 VLA 骨架，代表了轻量物理推理的主流演化方向。

> **架构定标结论**：对于 `omni-edge-infra` 的端侧策略（Track 3），在 `ACT` 主干上外挂 **`FLARE` 未来潜表征对齐辅助损失**，能在**推理期零额外算力损耗**的前提下引入世界模型物理前瞻！

---

## 第三章：前沿 VLA 模型版图对比（云端 System 2 vs 端侧 System 1）

| 模型家族 | 研发方 | 核心动作范式 | 关键性能与亮点 | 适合 `omni-edge-infra` 的位置 |
| :--- | :--- | :--- | :--- | :--- |
| **`π0 / π0.5 / π0-FAST`** | Physical Intelligence | VLM + **Flow Matching** 连续动作专家；`π0-FAST` 用离散频域动作 Tokenizer 提速 | `π0.5` 专攻 10–15 分钟长程移动操作开放泛化 | 开源权重（`openpi`/`LeRobot`），适合工作站/云端或 Thor 级设备 |
| **`GR00T N1.5 / N1.6 / N1.7`** | NVIDIA Isaac | 跨本体多视角多模态 VLA，融入 *EgoScale* 人类视频预训练与 Isaac Sim 合成数据 | `N1.6 (3B)` 在 Orin Nano Super 实测 `273.19 ms (3.66 Hz, 5.33 GB)` | 适合大算力主机 / Jetson Thor；Orin Nano 8GB 下内存贴近上限 |
| **`OpenVLA` → `OpenVLA-OFT`** | Stanford / TRI | 从离散文本自回归动作全面升级为 **并行解码 + 连续动作块 + L1 回归** | 动作生成吞吐暴涨 **`~26×`**，LIBERO 达 90%+ | 证明了“并行动作块（Action Chunking）”全面胜过逐 Token 文本自回归 |
| **`Gemini Robotics (1/2/ER)`** | Google DeepMind | 云边双脑：**`ER`** 负责高阶空间推理与工具调用，**`On-Device`** 负责端侧低延迟执行 | 高灵巧度双臂与人形控制标杆（受限 API/早期访问） | 与本仓 `Domain C (System 2) + Domain B (System 1)` 分层同构 |
| **`Figure Helix 2.5`** | Figure AI | 商业闭源全身双层 VLA 控制栈 | 高频全身协调与长班次商业操作 | 闭源参考标杆 |
| **`SmolVLA (450M)`** | Hugging Face (`LeRobot`) | 轻量 VLM + Flow-Matching 动作块 + **异步推理**（吞吐 `+30%`） | Orin Nano Super 实测：双摄 `107.55 ms (9.30 Hz, 1.78 GB)`，单摄 `~83 ms (~12 Hz)` | **Orin Nano Super 端侧首选轻量通用 VLA** |

---

## 第四章：2025–2026 边缘推理加速、调度与压缩核心技术栈

想要让端侧策略跑进 `20–100 Hz` 且不顿挫，单靠“剪小模型”已经过时，2025–2026 最核心的系统+算法协同手段是以下 4 项：

1. **异步调度突破：`Real-Time Chunking (RTC)`（Physical Intelligence）& `Legato`**
   - **痛点**：传统同步推理时，每算完一个动作块机器人就要停下来等 50~150ms，导致底盘走走停停（顿挫）。
   - **解法**：机器人执行当前动作块的同时，后台异步计算下一块；**冻结**推理窗口内已承诺执行的前 $d$ 步前缀动作，通过**推理期 Inpainting（或训练期条件化 `Legato`）** 把新生成动作块平滑缝合到重叠边界，彻底隐藏模型推理延迟！
   - **本仓落地**：已在 `model-lab/tools/rtc_chunk_scheduler.py` 落地纯标准库原型，直接对接 `AI-Perception (10–25Hz) → RT-Gateway (100Hz)`！
2. **训练无关（Training-Free）加速：`VLA-Cache` 与 `EfficientVLA`**
   - **`VLA-Cache`**：利用机器人相邻帧背景高度静态的时序连续性，按层自适应复用静态视觉 Token 的 KV Cache，仅重算动态关键区域；
   - **`EfficientVLA`**：联合做语言层间冗余剪枝 + 任务感知视觉 Token 裁剪 + 扩散动作头时序特征缓存（在 CogACT 等模型上无明显掉点实现 **`~1.9×`** 加速）。
3. **动作感知低比特量化：`ActQuant` / `HoloQ-VLA` / `BitVLA` & `horizon_plugin_pytorch`**
   - 连续动作空间对舍入误差极敏感，LLM 常规 PTQ 直接量化到低比特易导致机器人高频震荡；
   - 动作导向量化通过保护关键动作通道实现 W4A4 甚至 sub-4bit 压缩；而在 `RDK X5` 上，必须使用 **`horizon_plugin_pytorch` QAT / QDQ** 伪量化微调后再转 `ONNX` 给 `hb_mapper`。
4. **单步扩散前沿：`Shortcut Models`（Frans, Hafner, Levine, Abbeel）**
   - 网络显式条件化步长 $\mathbf{s}_\theta(x_t, t, d)$，用 $d=0$ 流匹配 + $d \to 2d$ EMA 自洽引导实现单阶段 1/2/4 步生成（Track 2 核心实现）。

---

## 第五章：3D 空间世界模型与移动机器人导航底座

1. **单目几何基座革命：`Depth Anything V3 (DA3)` & `VGGT`**
   - **`DA3`**：原生支持多图像/视频流联合估计时空一致的 3D 几何与相机位姿，使普通 RGB 相机在没有激光雷达时也能直接向 ROS 2 Nav2 吐出稠密一致的 `sensor_msgs/PointCloud2`；
   - **`VGGT` & `VGGTWorld-VLA`**：前馈统一相机位姿、稠密深度、点图重建与点追踪，并与意图动作结合预测条件化 3D 场景演进。
2. **体素与高斯记忆：`OccWorld` / `GaussianWorld` & `NWM`**
   - 用 3D 占据栅格或 3D Gaussian Splatting 替代静态 2D 代价地图，持续记住被临时遮挡的动态障碍物；`Navigation World Models (NWM)` 基于条件扩散 Transformer (CDiT) 在第一视角视频上预测候选轨迹未来画面评分。
   - **对 `omni-edge-infra` 的启示**：仍坚持**物理测距与软规划分离**——`RDK GS130W` 双目 (`hobot_stereonet`) 负责 `LocalSafetyShield` 硬安全红线（L1），未来可扩展接 `DA3`/2D Metric BEV 给世界模型输入真米制空间表征。

---

## 第六章：2025–2026 中间件、数据飞轮与四档边缘芯片对比

### 6.1 现代机器人软件数据底座共识
- **通信层**：`rmw_zenoh` 已成为 ROS 2 官方对抗无线丢包与跨机桥接的主流方案，社区已出现 `lerobot-robot-ros2-zenoh` 直连策略与底层（完全印证本仓在 `architecture.md` 选定 `zenoh-bridge-ros2dds` 的前瞻性！）。
- **记录与可视化层**：`MCAP` 已彻底取代旧式 `.bag`；**`Rerun (v0.32+)`** 已进化为物理 AI 统一数据层——支持对任意 ROS 2 `.mcap` 的反射自动反序列化，且原生提供 PyTorch DataLoader 直接把 `.rrd` 日志喂给模型训练。
- **模仿学习底座**：**`LeRobot (v3)`** 标准化了图像+状态+动作+`delta_timestamps` 格式（如 `lerobot/pusht`）。

### 6.2 四档边缘计算芯片硬指标对比（2026 实证矩阵）

| 平台 | 算力与核心架构 | 内存与带宽 | 编译/推理栈 | 实测策略能力边界（公开基准 + 架构预算） |
| :--- | :--- | :--- | :--- | :--- |
| **`D-Robotics RDK X5` (当前主控)** | **10 TOPS INT8** (`Sunrise 5` / **`bayes-e`** BPU) + 8× Cortex-A55 | 8GB (`AI-Perception` 容器限 **`3GB`**) | `OpenExplorer` (`onnxsim` + `hb_mapper`, **`march: bayes-e`**) → `.bin` + `hbm_runtime` (**切勿用 `nash-e`**) | `<5M` 参数纯 CNN/Linear 策略（**`Tiny Actor` / `Fast-LeWM` / 剪枝 QAT `Edge ACT`**）跑 **20–100+ Hz**；**不可直接运行 450M+ VLA 或多步扩散** |
| **`D-Robotics RDK S100 / S100P`** | **80–128 TOPS** (`Nash` BPU，支持 160+ ONNX 算子) + **片上集成 `Cortex-R52` 实时 MCU（“大小脑异构”）** | 更大容量高带宽内存 | 新一代 `OpenExplorer` (`nash-e/m`) | 单芯片物理集成 A 核 + BPU + R52 安全岛，与本仓 `RDK X5 + STM32H723` 双芯理念高度同源 |
| **`NVIDIA Jetson Orin Nano Super`** *(平滑平替)* | **67 TOPS (Sparse) / 33 TOPS (Dense)** INT8 (Ampere GPU) | 8GB LPDDR5 (**`102 GB/s`**), 15–25W `MAXN_SUPER` | `ONNX` → `TensorRT` (FP16 / INT8) | 公开 TensorRT 实测基准：<br>• `ACT / Diffusion Policy`：**`12.65–45 ms` (`22–40+ Hz`, `<1GB`)**<br>• `SmolVLA (450M)`：2-cam **`107.55 ms` (`9.3 Hz`, `1.78 GB`)**，1-cam `~83 ms` (`12 Hz`)<br>• `EVO1 (775M)` / `X-VLA (0.9B)`：`~3.0 Hz`<br>• `GR00T-N1.6 (3B)`：`273.19 ms` (`3.66 Hz`, `5.33 GB`) |
| **`NVIDIA Jetson Thor` (`T3000/T5000`)** | Blackwell 架构，高达 **`2,070 FP4 TFLOPS`** | 大容量高带宽统一内存 | TensorRT-LLM / Isaac | 原生本地跑 3B–14B 级 VLA / `DreamZero` WAM |

---

## 第七章：`omni-edge-infra` 防落后 5 项架构升级定标（含 Trade-off）

1. **升级 #1：引入 `Real-Time Chunking (RTC)` 异步动作块桥接（`AI-Perception 10–25Hz` ↔ `RT-Gateway 100Hz`）**
   - *做法*：使用 [rtc_chunk_scheduler.py](file:///d:/Projects/omni-edge-infra/model-lab/tools/rtc_chunk_scheduler.py) 冻结推理窗口前缀、平滑混合新旧 chunk 重叠区、超期断流自动归零。
   - *Trade-off*：牺牲了极少数边界重规划响应速度（$d$ 帧内不突变），换来彻底消除 `Mini-VLA` 在 10–25Hz 推理间隔时的底盘顿挫。
2. **升级 #2：Edge `ACT` 叠加 `FLARE` 隐式世界对齐损失（Track 3）**
   - *做法*：训练期强制策略表征对齐未来视觉特征，推理期**直接丢弃对齐头**，0 额外延迟获得“隐式世界模型”前瞻。
3. **升级 #3：世界模型采用 `LeWM (SIGReg)` + `Fast-LeWM` 并行前缀（Track 1）**
   - *做法*：弃用高脆性手工调参和串口循环 rollout，用单标量 `SIGReg` + 单次并行前缀头适配 `RDK X5` 静态图编译器，同时始终由 L1 `LocalSafetyShield` 握有一票否决。
4. **升级 #4：打通 `ops-agent` `.omni_bb.jsonl/.mcap` → `LeRobot` 数据飞轮**
   - *做法*：通过 [mcap_to_lerobot_bridge.py](file:///d:/Projects/omni-edge-infra/model-lab/tools/mcap_to_lerobot_bridge.py) 把真机运行黑匣子自动转成 `LeRobot` 训练集，真正实现“车跑得越多、策略越聪明”（后续可无缝接入 `Rerun v0.32+`）。
5. **升级 #5：建立 `OpenExplorer bayes-e` 编译前置体检门禁**
   - *做法*：所有端侧模型必须先过 [bpu_readiness_analyzer.py](file:///d:/Projects/omni-edge-infra/model-lab/tools/bpu_readiness_analyzer.py) 与 `opset=11` + `onnxsim` + `hb_mapper checker`，绝不让带 `GRU`/动态 Reshape 的模型上板踩 CPU Fallback 雷。
