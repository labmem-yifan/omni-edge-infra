# 06. 结合当前真实可用硬件的 `omni-edge-infra` 落地实战手册

> **目标读者**：此时此刻坐在桌前、手头已经摆着现有开发板和调试线材的你。  
> **核心原则**：不谈需要 `Jetson Thor` / 几万元人形本体才能干的远期架构，**把前 01–05 章所有前沿认知、功耗热电规律与产品化经验，全部压缩裁剪成一套能在你手头现有硬件上“明天就开始按周落地、4 周出硬核真机实证”的最小可行路径**。

---

## 一、盘点当前真实硬件家底与物理天花板（不自欺的边界表）

根据仓库已验证基线（[case-01-rdkx5-rt-scheduling.md](../profiling/case-01-rdkx5-rt-scheduling.md)、[zephyr-bringup-sop.md](../modules/zephyr-bringup-sop.md)、[roadmap.md](../roadmap.md)），你当前桌面的**真实硬件资产与明确缺失项**如下：

| 硬件/算力组件 | 当前真实就绪状态（已实测/在途） | 物理能力天花板与约束 |
| :--- | :--- | :--- |
| **算力主控：`D-Robotics RDK X5 (8GB)`** | **已点亮并打通免密 SSH**（`aarch64`, `Linux 6.1.83 SMP PREEMPT`, `/opt/tros/humble`, `can0/TCAN4550`, `vcan0`）；实测 `cyclictest Max 48μs`、温升 `38.7°C → 47.2°C` | 1. 算力 `10 TOPS INT8 (bayes-e)`、**3–6W 低功耗**，绝不能硬塞 3B/7B VLM 或扩散视频模型；<br>2. BSP 出厂裁剪了 `ftrace`，且**非 `PREEMPT_RT`**；<br>3. TF 卡为普通可写 `ext4`（非只读 `EROFS`），断电易损坏 |
| **硬实时控制核：`NUCLEO-H723ZG`** | **已于 2026-12-12 完成首启**（`Cortex-M7 @ 550MHz`, `COM3 @ 115200`, `PLL2_Q=80MHz`, `PD0/PD1`, `FLASH 44368B`, `RAM 14592B`, `ctrl_tid` 栈水位 `24%`） | 1. 板载有 `STLINK-V3E` + 百兆网口，但**无物理 CAN-FD 差分收发器**，必须外挂 3.3V 收发器模块；<br>2. 片内 Flash 擦除粒度 **128KB/扇区**，切 `MCUboot` 后必须按扇区严格对齐 |
| **总线、调试与视觉外设** | 3.3V CAN-FD 收发器（如 `TJA1051T/3`/`TJA1044`）、`SH1.0 3P` 线材、`24MHz` 逻辑分析仪、万用表、`RDK GS130W` 双目 | 24MHz 逻辑分析仪在 CAN-FD `5Mbps` BRS 数据段仅有约 `4.8x` 过采样，只能辅助抓波形与 GPIO 翻转周期，总线包校验以 RDK X5 `candump` 为准 |
| **云端/PC 开发算力** | Windows PC（可装 WSL2 Docker）+ Google Colab L4 / A100 额度（已验证 Track 1 剪枝产出静态 ONNX） | Colab 仅作训练/蒸馏/剪枝离线产蛋，**真正转 `.bin` 必须在 x86 WSL2 的地瓜 OpenExplorer Docker 内完成** |
| **当前明确没有的硬件（严禁假装有）** | 暂无 `Orin/Thor/S100P`、暂无现成四足/机械臂/带电机轮式底盘与动力锂电、暂无 `INA260`、暂无硬件双通道 `STO/SBC` 安全载板 | 不能测真机高功率再生制动和四足/人形续航；但可通过 **M7 虚拟物理仿真 + < RMB 800 免焊增量外设** 实证所有软件机制 |

### 在你现有硬件上“能落” vs “不能落”的一刀切清单
- **立刻 100% 能落地且面试极其值钱的**：
  1. `RDK X5 ↔ STM32H723` 真机 `1M/5Mbps` CAN-FD `100Hz` 闭环、物理拔线 `200ms` 硬看门狗、D-Cache/DMA 故障复现、`MCUboot` 故意刷坏回滚（`M1.2`）；
  2. `GS130W` 双目 + `TROS.B` ION 零拷贝 vs 跨容器拷贝量化对比 + `model-lab` 剪枝蒸馏模型转 `bayes-e .bin` 上板实测 + 10 TOPS 满载杀视觉容器隔离实证（`M2`）；
  3. 桌面级**虚拟躯体（M7 内闭环反馈）** 或 低成本 **2-DOF 云台 / 450 元级带编码器小车** 真机 `Safe Micro-Probe` 与 `Ops-Agent` 黑匣子 RCA（`M3`）。
- **现有硬件物理不可行（不要白费力气硬怼的）**：
  1. 在 `RDK X5` 上跑通本地端到端 `7B VLM` / `SmolVLA-450M`（`Orin Nano Super` 都只有 ~9.3Hz）或高分辨率像素扩散世界模型；
  2. 没有硬件双通道 `STO/SBC` 继电器板与物理抱闸时，宣称自己满足 `ISO 13849 PLd`；
  3. 不带外接电驱与 `INA260` 时，编造任何整机电机功耗或电池续航实测值。

---

## 二、补全唯一断层：从 Colab 模型到 `RDK X5` 真机 BPU 的完整实操链

很多人在 Colab 训完 `.onnx` 就以为结束了，但在 `RDK X5` 上真正跑进 `AI-Perception` 容器还要跨过 **OpenExplorer (OE) 模型编译与端侧部署** 这道关卡（对齐 [deploy_rdkx5/README.md](../../model-lab/deploy_rdkx5/README.md) 与 [case-03-m2-bpu-isolation-plan.md](../profiling/case-03-m2-bpu-isolation-plan.md)）：

```mermaid
flowchart LR
    C["1. Colab L4/A100<br/>(蒸馏/50%剪枝 + opset=11 static ONNX)"] -->|"下载 *.onnx + 校准样本"| W["2. 本地 PC WSL2 Docker<br/>(地瓜 OpenExplorer 工具链)"]
    W -->|"onnxsim + hb_mapper checker (bayes-e)"| K["3. 检查算子零 CPU 回退<br/>(无 GRU/动态 Reshape)"]
    K -->|"hb_mapper makertbin (INT8 PTQ)"| BIN["4. 产物: *.bin + hb_perf 报告"]
    BIN -->|"scp 到 RDK X5 /userdata/omni_models/"| RDK["5. RDK X5 实机基准<br/>(hrt_model_exec perf + hrut_somstatus)"]
    RDK -->|"接入 hobot_dnn + docker-compose"| ROS["6. ai-perception 容器<br/>(Core 2-5 / 3GB / 只传 min_dist_m)"]
```

### 在你现有 `RDK X5` 上最容易踩的 3 个 BPU 编译细节
1. **架构参数锁死 `march: bayes-e`**：生成 `.bin` 而非 `S100` 的 `.hbm` 或 `X3` 的 `bernoulli2`（已预置模板在 [model-lab/deploy_rdkx5/](../../model-lab/deploy_rdkx5/)）。
2. **`input_type_rt` 与零拷贝对齐**：`hobot_sensor` 输出双目/MIPI 图像在板端 BPU 零拷贝通道里通常是 **`nv12`**（YUV420SP），而 Colab 默认按 RGB 训。若实机推理接相机零拷贝通道，必须让 `.yaml` 中的 `input_type_train: rgb`、`input_type_rt: nv12`，由 BPU 硬件免费完成 `NV12→RGB` 色彩转换与归一化，绝不要在 Python/CPU 里用 OpenCV `cvtColor` 转一圈再送进 BPU（CPU 搬运瞬间把延迟打爆）。
3. **验证算子回退（CPU Fallback）**：执行 `hb_mapper checker` 后必须确认主干 `Conv2d / Linear / ReLU` 全部落在 `BPU` 上；如果发现某层跌回 CPU，直接参考 [deploy_rdkx5/README.md](../../model-lab/deploy_rdkx5/README.md) 改网络层或激活函数，不要硬着头皮上板测试。

---

## 三、结合当前家底的“三档低成本真实落地阶梯”

按照**投入成本由 0 到 < RMB 1,000** 渐进解锁，**每一步都能单独收口成一个硬核作品或面试证据**，哪怕你今天 1 分钱不额外花也能先把 第 0 档 100% 跑满：

### 第 0 档：RMB 0 追加投入 —— 桌面真机硬件在环台架（Week 1–2 立刻干）
*利用现有硬件：`RDK X5 + NUCLEO-H723ZG + CAN-FD 收发器 + 逻辑分析仪 + GS130W`*
1. **双板真物理 CAN-FD 闭环（`M1.2`）**：接通 `PD0/PD1 ↔ 收发器 ↔ RDK X5 TCAN4550`，测通 `1M/5Mbps` 100Hz 往返、物理拔线 `200ms` 红灯急停、复现 D-Cache 脏数据陷阱（或在 M7 中配置 MPU 无缓存段修复）、以及 `MCUboot` 故意刷入损坏镜像回滚；
2. **M7“虚拟躯体 HIL 受肉”验证 `RFC-002`**：在暂时还没有实体电机底盘之前，直接在 M7 `Thread_Ctrl` 里用纯整数算术模拟一阶底盘惯性、轮速编码器 `ticks_l/r` 累加及故障注入——这样 **整个 A 核 `RT-Gateway`、`SocketCAN`、200ms 看门狗与 `Safe Micro-Probe` 跑的是 100% 真实的物理总线和真双核时序**，零风险！
3. **`GS130W` 双目 + `TROS.B` 三容器压测（`M2`）**：把 `GS130W` 摆在桌面上，用手/水杯在相机前晃动模拟障碍物逼近，实测 `ai-perception` 容器内 `TROS.B` 零拷贝提取最近障碍距离触发 `LocalSafetyShield`，并现场 `docker kill -s KILL omni_ai_perception` 实录心跳不断、`Ops-Agent` 原子写黑匣子。

### 第 1 档：RMB 150 ~ 800 —— 接入第一具“真正会动的物理躯体”（二选一，全免焊）
当你把第 0 档（`M1.2 + M2`）全绿通关后，若想进一步打破“桌子上的台架”印象，有两个极其克制的物理升级方案：

- **方案 1A：桌面安全首选（预算 ~RMB 150–250，无地面场地与碰撞风险）**
  - **采购清单**：现成免焊 **2-DOF PWM 舵机云台（架起 `GS130W` 双目）** + **`INA260` I2C 电压电流传感器模块** + **独立 `5V/6V 3A` 舵机电源适配器**（绝对不从 `NUCLEO` 3.3V 取电！）。
  - **能真机实证什么**：① M7 `Thread_Ctrl` 真正输出 `PWM` 驱动双轴云台做视觉目标追踪（`look_at`）；② 故意触发视觉容器被杀时云台立刻平稳悬停归中（`SAFE_STOP`）；③ 用 `INA260` 采集真实的云台堵转电流毛刺与 `RDK X5` 动态整机功率波形，验证“03 章”电气章节！

- **方案 1B：真实地面移动底盘（预算 ~RMB 450–800，需要少量桌面/地面空间）**
  - **采购清单**：现成免焊**带霍尔/光电编码器差速小车车架 + 直流电机驱动板** + **`INA260` 模块** + **严格物理双电源轨**（`5V/5A PD` 充电宝专供 `RDK X5`；`12V` 带保护板航模/工具锂电池专供电机驱动，两边仅信号共地 `GND`，严禁共功率正极！）。
  - **能真机实证什么**：① 真车跑 `100Hz` 闭环追踪与前向障碍物制动；② 真机演示 [rfc-002-incarnation.md](../rfc-002-incarnation.md) Step 4 `Safe Micro-Probe`（故意反接一组编码器/电机线，上电微动 200ms 立刻捕获 `ticks` 符号相反自动锁死并精准报出“左轮极性接反”！）；③ 与 `03b` 仿真矩阵里 `Wheeled AMR + RDK X5 (3.41h / 44.4°C)` 真机对表。

### 第 2 档：增量 ~RMB 200 —— 用“总价 < 千元”真机跑通“OMNI 一魂双体”
如果你同时选配了 **1A（2-DOF 云台）** 和 **1B（2-DOF 差速底盘）**，**同一块 `RDK X5` + 同一份 `RT-Gateway / Ops-Agent` 代码无需重写内核**，只需要拔插更换 M7 侧底板配置（不同 `capability_mask` 与 `Body Manifest`）：
- 接云台时，`Body Manifest` 屏蔽 `approach` 原语，灵魂自动映射为 `look_at (yaw, pitch)`；
- 接小车时，`Body Manifest` 激活 `CHASSIS_DIFF`，同一套 `GS130W` 视觉感知 + `LocalSafetyShield` 立即无缝变为底盘避障巡航！
- **简历与开源震撼度**：直接拿出两段实拍录屏——同一个赛博灵魂（同一套 A 核代码与架构）在 5 分钟内分别受肉于“云台”与“轮式小车”，全部走完 4 步 Harness 与故障看门狗验证。

---

## 四、针对你手头硬件的 5 个必避“真机暗坑”拆雷清单

在真正动手插线和起容器之前，按以下 5 条逐项核对，可避免至少 80% 的硬件烧板、变砖与莫名卡顿：

1. **防烧 `NUCLEO` 与 `RDK X5` 供电掉电崩卡**
   - `RDK X5` 吃满双目 + BPU + Wi-Fi 时瞬态电流极高，**劣质手机充或电脑 USB 口带不动会反复重启并损坏 TF 卡 `ext4`** → 务必使用真 `5V/5A` 独立供电，并**提前用工具做一张 TF 卡完整冷备镜像**；
   - 任何时候接入舵机/电机，**动力正极必须独立电源**，绝不能从 `NUCLEO` 的 `5V/3V3` 或 `RDK X5` 引脚取电机大电流。
2. **`docker-compose.rdkx5.yml` 上板前必须补全实时与设备权限**
   - 查看现有 [docker-compose.rdkx5.yml](../../docker/docker-compose.rdkx5.yml) 会发现目前 `devices:` 被注释了，且 `rt-gateway` 虽写了 `SYS_NICE` 和 `NET_ADMIN`，但**真机调用 `mlockall()` 必须额外加上 `IPC_LOCK` 与 `ulimits: memlock: -1`**（`case-03` 第二节已提醒），否则容器启动即报 `ENOMEM` 权限拒锁。
3. **CAN-FD 物理接线的“3 查铁律”**
   - 查收发器耐压/型号（严禁拿 `TJA1050` / `SN65HVD230` 硬跑 5Mbps）；
   - 查断电终端阻值（`CANH`–`CANL` 间万用表必须测出 `55Ω~65Ω`）；
   - 查 `三方共地 GND`（`RDK X5`、`3.3V 收发器`、`NUCLEO-H723ZG` 的 `GND` 必须接在一起）。
4. **`MCUboot` 上线后切换烧录方式**
   - 第 1 拍单板裸跑直接往 `G:\ (NOD_H723ZG)` 拖 `.bin` 很爽；但一旦开启 `MCUboot` 双区（`slot0 @ 0x08020000`，`128KB` 对齐），**严禁把无签名的裸 `zephyr.bin` 往 `0x08000000` 拖**！改用 `west build --sysbuild` 生成 `signed` 镜像并用 `STM32CubeProgrammer` / `west flash` 按分区刷写（详见 [case-02](../profiling/case-02-m7-canfd-mcuboot-dcache-plan.md)）。
5. **BSP 无 `ftrace` 时不要被网上教程带偏**
   - 如 `case-01` 已实测：`RDK X5` 出厂内核关闭了 `CONFIG_FTRACE`，照着博客去 `mount debugfs / trace_pipe` 只会报错找不到文件；真机直接上 **`cyclictest` + `perf stat` + `/proc/<pid>/task/*/status` + `hrut_somstatus` + `pidstat -w -u`** 五件套即可交出同等甚至更硬的调度、缺页与热节流证据链。

---

## 五、结合现有硬件的 4 周真机落地排期表

| 周次 | 核心里程碑 | 在现有硬件上的可执行动作与实测产物 |
| :--- | :--- | :--- |
| **Week 1** | **M1.2 上半场（物理 CAN-FD 通车）** | 按 `case-02` 接通 `NUCLEO ↔ RDK X5 can0`，`1M/5Mbps` 跑通 `bench_ipc.py`，抓逻辑分析仪波形，完成拔线 `200ms` 看门狗急停实测填入 `case-02`。 |
| **Week 2** | **M1.2 下半场（M7 硬核陷阱 + 回滚）** | 在 M7 实操复现并修复 `DMA/D-Cache` 不一致或抢占实证，切通 `MCUboot` 双区并实测损坏固件自动回滚；同步先在 M7 里写入 0 成本“虚拟物理编码器”验通 `RFC-002` 闭环。 |
| **Week 3** | **M2（BPU 转换 + 三容器压力闭环）** | 在本地 WSL2 OE Docker 把 Colab Track 1/4 导出的静态 ONNX 编译为 `bayes-e .bin`；接入 `GS130W`，按 `case-03` 跑通 `TROS.B` 零拷贝对比 + 满载 BPU 击杀视觉容器实测。 |
| **Week 4** | **第 1 档实体躯体（云台或小车）+ M3 收口** | 接入 150–800 元免焊云台或双轨小车 + `INA260`，验证实体运动急停、极性探针与真实功耗温升曲线，全部图表与录屏收口进根目录作品集，通过 3–5 道 Leader 追问打卡。 |

---

## 六、设计权衡（Design Trade-offs）

- **备选方案 A（立刻再花 ¥3,000–¥8,000 升级 `Jetson Orin Nano Super` 并购置现成机械臂/四足平台）**：硬件牌面华丽、可直接跑更大参数开源 VLA 仓库。
  - **为何当前不选**：① 换平台会推翻已实测落地的 `M1.1` RDK X5 基线、`case-02` 计划与 `deploy_rdkx5` 部署链，白白浪费 1 个月适应新 BSP；② 对系统层/RTOS 岗位面试而言，用 `10 TOPS / 4.5W` 极小端侧算力 + `M7` 硬实时做出极限隔离、剪枝量化与零拷贝调度，技术含金量和系统掌控度远高于“花高价买大 GPU 跑现成 GitHub demo”。
- **选择“榨干当前 `RDK X5 + NUCLEO-H723ZG`，配合 < ¥800 最小免焊物理躯体”**：
  - **付出代价**：无法在本地端侧展示复杂长程双臂灵巧操作（仅能展示底盘/云台闭环 + 云边分层原语），且需要自己手配双电源轨与 WSL2 OE 模型转换环境。
  - **推翻条件**：当你已经拿齐 **M1 + M2 + 第 1 档躯体全部真机数据与黑匣子录屏**，且明确要进军多自由度操作臂（如 `lerobot` 真机抓取）或需要在纯断网离线条件下跑 3B+ 级端侧 VLA 时，再依据第 05 章 `Transport` 与容器抽象平替升级至 `Jetson Orin Nano Super` 或 `RDK S100P`。
