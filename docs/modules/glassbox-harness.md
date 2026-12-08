# 白盒 Agent Harness 模块文档（`harness/glassbox_harness.py`）

> **对应文件**：
> - 核心引擎：[glassbox_harness.py](file:///d:/Projects/omni-edge-infra/harness/glassbox_harness.py)
> - 负面与联调单测：[test_glassbox_harness.py](file:///d:/Projects/omni-edge-infra/tests/test_glassbox_harness.py)

---

## 一、设计动机（解决什么真痛点？）

纯黑盒终点门禁会让 Tuning Agent 在长上下文调参中陷入两类经典失败：
1. **Reward Hacking（目标钻空子）**：比如为了压低 P99，偷偷将实时核核数改错或把帧率上限降到不可用；
2. **False Optimum（假最优解）**：由于下游某个配置根本未生效、或中间缓冲区长期饱和钳位，参数动了指标却卡在差位不动，Agent 就会误判“已经达到物理极限最优解”。

`glassbox_harness.py` 用四道确定性护栏框住 LLM 探索：
- **白名单旋钮检查 (`validate_profile`)**：禁止置空实时核、越界调度优先级或调整超出 `[1, 20]ms` 的心跳间隔；
- **白盒体检摘要 (`GlassboxDiagnostics`)**：强迫每次评测同时交出参数回显、饱和率、分支计数与分位数指标；
- **灵敏度反证 (`run_sensitivity_probe`)**：强行大幅扰动输入配置，若指标几乎纹丝不动立即报错 `SUSPECT_PIPELINE_BUG`；
- **单调最优自动回滚 (`ExperimentLedger`)**：未击败历史最优、触碰红线或参数未实际生效时，绝不采纳。

---

## 二、设计权衡（Design Trade-offs）

- **备选方案**：① 只依赖 Prompt 要求 Agent 自觉汇报中间态；② 每轮将数万行全量明细日志塞入 LLM 上下文。
- **为何选白盒摘要结构化 + 灵敏度探针**：Prompt 约束极易在多轮上下文后发生目标漂移；而全量日志又会污染窗口与烧爆 Token。只吐 `GlassboxDiagnostics` 固定结构摘要并在异常时触发黑匣子下钻，兼顾了抗欺骗与上下文精简。
- **付出代价**：真机每接入一个新参数旋钮（例如 `zram` 大小），需显式添加到 `TuningProfile` 白名单及 `param_applied_echo` 核对中，多出少量维护成本。
- **何时扩展**：上 RDK X5 后，只需把 `eval_fn` 指向真实的 `cgroups`/`stress-ng`/NPU 负载执行器，无需改动 `ExperimentLedger` 本身。
