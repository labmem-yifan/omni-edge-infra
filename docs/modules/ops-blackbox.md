# `Ops-Agent` 触发式黑匣子模块文档（`ops-agent/blackbox_recorder.py`）

> **对应文件**：
> - 黑匣子录制与落盘引擎：[blackbox_recorder.py](file:///d:/Projects/omni-edge-infra/ops-agent/ops_agent/blackbox_recorder.py)
> - 边界与并发单测：[test_blackbox_recorder.py](file:///d:/Projects/omni-edge-infra/tests/test_blackbox_recorder.py)
> - 配套架构决策草案：[0003-open-tradeoffs-proposal.md](file:///d:/Projects/omni-edge-infra/docs/adr/0003-open-tradeoffs-proposal.md)

---

## 一、核心设计目标

1. **物理隔离**：代码严格放在独立 `ops-agent/` 包（运行于 Core 0–1 的 Best-Effort 容器），受 `tools/check_all.py` 静态拦截保证永远不会被 `RT-Gateway` 引用；
2. **有界内存（防自己 OOM）**：常态只保留最近 `30s` 数据且严格受 `max_memory_bytes`（默认 `64MB`）双重硬约束，单帧超限直接拒绝，写盘队列满时背压计数丢弃；
3. **故障后续录与风暴合并**：故障瞬间冻结前 30s 并续录后 10s，短时间内连续触发多条报错自动合并入同一事故编号，避免把 TF 卡打死；
4. **断电安全**：通过 `.tmp` 写完 flush 后 `os.replace` 原子替换，绝不出现解析失败的半残文件。

---

## 二、设计权衡（Design Trade-offs）

- **备选方案**：每次触发黑匣子直接同步调用 `open().write()` 写正式路径；或者 P0 就强制绑定第三方 C++ `mcap` 依赖。
- **为何选后台有界队列 + `.omni_bb.jsonl` 标准库格式 + `.tmp` 原子替换**：保持核心可观测基座在纯 Python 3.10+ 零第三方依赖下即可全量单元测试与回放，等 RDK X5 安装好 ROS 2 `rosbag2/mcap` 写入器后只需外挂一层格式转换即可无缝输出标准 `.mcap` 给 Foxglove Studio。
- **付出代价**：JSONL+hex 体积约为二进制 MCAP 的 2–2.5 倍（当前仅在故障触发的 40s 窗口落盘一次，TF 卡空间消耗可忽略）。
