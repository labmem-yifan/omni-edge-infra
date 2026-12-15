# `omni-edge-infra` 全量具身系统工程知识库总索引（Knowledge Base）

> **定位**：面向 **`OmniEdge Sentry / Incarnation（道成肉身）`** 的长期系统级工程百科全书。  
> 它把 **2026 全球具身智能产业全景**、**“通用灵魂 × 任意躯体”的第一性原理理论边界**、**功耗/散热/电气生存物理账本**、**规模化产品交付的 8 道死亡之墙**，与本仓库现有的 **RT-Linux / Zephyr M7 真机实证（M1–M3）** 和 **`model-lab/` 端侧世界模型栈** 完整织成一张可执行的工程知识网。

---

## 一、全仓知识拓扑图

```mermaid
flowchart TD
    KB["docs/kb/ 全量工程知识库"] --> P1["01. 2026 行业全景 Big Picture"]
    KB --> P2["02. OMNI 道成肉身理论与物理边界"]
    KB --> P3["03. 功耗/电池/热节流/电气生存"]
    P3 --> P3B["03b. 多形态功耗与热节流仿真矩阵"]
    KB --> P4["04. 产品化交付 8 道墙与功能安全"]
    KB --> P5["05. omni-edge-infra 演进总蓝图"]
    KB --> P6["06. 当前真实硬件 4 周落地实战手册"]

    P1 -.对标.-> ML1["model-lab 7章前沿综述"]
    P2 -.深化.-> RFC2["RFC-002 Incarnation 规范"]
    P3B -.工具.-> PT["model-lab/tools/power_thermal_budget.py"]
    P4 -.审计对照.-> AUD["2026-12-13 红队代码审计"]
    P5 -.服从短期护栏.-> RM["docs/roadmap.md M1-M3 真机路线"]

    RM --> C1["Case-01: RDK X5 64.5x RT 调度实证"]
    RM --> C2["Case-02: M7 CAN-FD + MCUboot + D-Cache"]
    RM --> C3["Case-03: BPU cgroups 隔离计划"]
    ML1 --> GAP["8项一流架构差距审计"]
    GAP --> NB["5条 Colab Track + RDK X5 部署包"]
```

---

## 二、知识库章节速览

| 文档 | 核心解决的问题 | 关键交付结论 |
| :--- | :--- | :--- |
| [01-industry-big-picture-2026.md](01-industry-big-picture-2026.md) | **别人是怎么做的？** 全球与中国 12 家头部具身团队如何打技术、数据与商业仗？ | 拆解“通用大脑 / 垂直整合 / 世界仿真卖水人 / 中国量产实用派”四大流派及 `RECAP`、`RTC`、`Shadow Mode` 四大隐性护城河 |
| [02-omni-incarnation-theory-and-boundaries.md](02-omni-incarnation-theory-and-boundaries.md) | **“道成肉身（Omni）”在理论上到底成立吗？边界在哪？** | 切分可零样本迁移层、结构化条件层、必须在线 `RMA` 辨识层，以及不可逾越的 **执行器物理墙（QDD/谐波/肌腱）** 与 **TCB 不可约简定理** |
| [03-power-thermal-electrical-engineering.md](03-power-thermal-electrical-engineering.md) | **真机落地的功耗、续航、热节流与电气烧板怎么解？** | 算力芯片（3W→130W）与整机（45Wh→2.25kWh）实账、DVFS 温升撕裂 `RTC` 延迟的机理、再生泵升电压/堵转 Brownout 防线与分级降级 |
| [03b-power-thermal-simulation-matrix.md](03b-power-thermal-simulation-matrix.md) | **多形态 × 多算力定量对比数值是多少？** | 由 `power_thermal_budget.py` 生成的 8 组对照矩阵：揭示 40°C 下 Orin 25W 触发 DVFS 直接打穿 `20ms` SLO |
| [04-productization-bottlenecks-and-safety-cert.md](04-productization-bottlenecks-and-safety-cert.md) | **从 GitHub Demo 到规模化出货卡在哪里？** | 深度拆解 `ISO 10218:2025`（网安绑定功能安全）、`STO/SBC`、只读根文件系统 + `RAUC/Mender`、`SIL→HIL→Shadow→AutoEval` 与 BOM/遥操比经济学 |
| [05-omni-architecture-evolution-blueprint.md](05-omni-architecture-evolution-blueprint.md) | **`omni-edge-infra` 自身架构怎么从 M1-M3 演进到 Omni 平台？** | 给出 `Body Manifest v2` 演进草案、`Transport` 抽象、热感知降级状态机，并严守 Phase A（2027 跳槽 M1-M3）与 Phase B（多体拓展）的防走偏护栏 |
| [06-current-hardware-landing-playbook.md](06-current-hardware-landing-playbook.md) | **结合我现在桌上的真实硬件，明天到底能落地什么？** | 盘点 `RDK X5 + NUCLEO-H723ZG + GS130W` 天花板、打通 Colab→OE→BPU 断层、给出 0 元至 <¥1000 三档“一魂双体”落地阶梯与 5 个拆雷清单 |

---

## 三、按目标推荐的三条阅读路径

### 路径 A：架构师与战略复盘（看清方向与天花板，约 45 分钟）
1. [01-industry-big-picture-2026.md](01-industry-big-picture-2026.md)（对齐全球玩家坐标系）
2. [02-omni-incarnation-theory-and-boundaries.md](02-omni-incarnation-theory-and-boundaries.md)（看清 [rfc-002-incarnation.md](../rfc-002-incarnation.md) 的物理极限）
3. [04-productization-bottlenecks-and-safety-cert.md](04-productization-bottlenecks-and-safety-cert.md)（认清真实交付门槛）
4. [05-omni-architecture-evolution-blueprint.md](05-omni-architecture-evolution-blueprint.md)（明确个人与平台两阶段演进路径）

### 路径 B：真机系统、功耗与安全排障（面向 OS/RTOS/嵌入式系统工程）
1. **立刻动手落地方案**：[06-current-hardware-landing-playbook.md](06-current-hardware-landing-playbook.md)（立足当前 `RDK X5 + NUCLEO-H723ZG` 的 4 周排期与拆雷清单）
2. 功耗热电原理与量化矩阵：[03-power-thermal-electrical-engineering.md](03-power-thermal-electrical-engineering.md) + [03b-power-thermal-simulation-matrix.md](03b-power-thermal-simulation-matrix.md)
2. 真机实证与执行剧本：[case-01-rdkx5-rt-scheduling.md](../profiling/case-01-rdkx5-rt-scheduling.md)、[case-02-m7-canfd-mcuboot-dcache-plan.md](../profiling/case-02-m7-canfd-mcuboot-dcache-plan.md)、[case-03-m2-bpu-isolation-plan.md](../profiling/case-03-m2-bpu-isolation-plan.md)
3. 工程质量自检：[2026-12-13-redteam-code-audit.md](../audits/2026-12-13-redteam-code-audit.md) 与 [patterns-cheatsheet.md](../patterns-cheatsheet.md)
4. 长期基线规范：[architecture.md](../architecture.md)、[roadmap.md](../roadmap.md)、[adr/0003-open-tradeoffs-proposal.md](../adr/0003-open-tradeoffs-proposal.md)

### 路径 C：端侧世界模型与 AI 算法上机（面向 `model-lab/` 与 Colab/RDK X5）
1. 前沿综述与差距：[2026-edge-world-model-landscape.md](../../model-lab/docs/2026-edge-world-model-landscape.md) & [tier1-architecture-gap-review.md](../../model-lab/docs/tier1-architecture-gap-review.md)
2. BPU 就绪与训练教程：[bpu_readiness_matrix.md](../../model-lab/docs/bpu_readiness_matrix.md) & [world-model-edge-compression-handbook.md](../study/world-model-edge-compression-handbook.md)
3. 5 条 Colab 实验轨道：`model-lab/notebooks/01`～`05_*.ipynb` 与部署包 [deploy_rdkx5/README.md](../../model-lab/deploy_rdkx5/README.md)
4. 面试转化：[2027-interview-playbook-and-resume.md](../career/2027-interview-playbook-and-resume.md)

---

## 四、知识库维护铁律（Design Trade-off）

- **备选方案**：把所有行业洞察、功耗预算和产品化知识分散记在零散聊天记录或各模块末尾。**缺点**：跨项目记忆迅速碎片化、无定量工具校核、后续新人或 Agent 无法追溯决策依据。
- **选择集中式 `docs/kb/` + 可执行纯标准库仿真器**：文字负责讲清机理与权衡，代码负责锁死数学一致性并通过 `tools/check_all.py` 门禁。
- **付出代价**：文档维护需要与 `roadmap.md`、`rfc-002-incarnation.md` 保持语义同步。
- **推翻条件**：当 `omni-edge-infra` 拆分为独立的固件、网关与算法多仓库时，应将 `docs/kb/` 抽离为跨仓公共架构门户（RFC Portal），仅在各自代码库保留模块 ADR。
