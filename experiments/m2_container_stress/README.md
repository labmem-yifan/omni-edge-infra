# M2 `RDK X5` 三容器硬隔离压测与画图工具包

> **归属里程碑**：`M2`（对齐 `docs/profiling/case-03-m2-bpu-isolation-plan.md` 与 `docker/docker-compose.rdkx5.yml`）  
> **隔离边界**：本实验包完全独立于冻结核心域（`edge-ros2/`、`ops-agent/`、`harness/`、`tools/`），所有画图与指标聚合严格使用纯 Python 3.12 标准库零第三方依赖。

---

## 一、上机前检查清单（必做防雷）

1. **Docker 权限与有界锁内存 (`mlockall`) 检查**：
   - 上板拉起 `docker/docker-compose.rdkx5.yml` 前，务必确认宿主机设备节点（`/dev/bpu`、`/dev/ion`、`/dev/video*`、`can0`）映射已取消注释，且 `rt-gateway` 服务配置了**有界 `ulimits.memlock: 268435456`（256MB）**；
   - **严禁同时授予 `CAP_IPC_LOCK` (`IPC_LOCK`)**：一旦容器拥有 `CAP_IPC_LOCK`，Linux 内核会直接绕过 `RLIMIT_MEMLOCK` 上限检查，导致异常内存锁页失控；必须不配 `IPC_LOCK`，让内核严格按 `256MB` 上限约束 `mlockall()`。
2. **宿主机 RT 运行时间上限**：
   - 检查 `/proc/sys/kernel/sched_rt_runtime_us` 为默认 `950000`（95%），严禁设 `-1` 防止用户态死循环锁死 SSH。
3. **CAN-FD 物理接口**：
   - 确认 `can0` 已按 `1M / 5Mbps` 拉起（`ip -details link show can0` 无 `BUS-OFF`）。

---

## 二、执行命令流

### 1. 离线 `--dry-run` 与模拟全链路验证（开发机零硬件即可验证）

```bash
# 1) 验证压测脚本参数与命令序列（纯 LF，零容器依赖）
bash experiments/m2_container_stress/run_m2_stress.sh --mode all --duration 10 --dry-run

# 2) 使用 --generate-demo 验证纯标准库统计 + 两张矢量 SVG + Markdown + JSON 产物
python -B experiments/m2_container_stress/plot_m2_results.py \
  --input-dir /tmp/m2_demo_out \
  --generate-demo
```

### 2. `RDK X5` 真机压测与一键出图

```bash
# 1) 在 RDK X5 宿主机执行完整实验 A（TROS.B 零拷贝对比）+ 实验 B（10 TOPS 满载 + 20MB 写卡 + 策略 X/Y 击杀）
bash experiments/m2_container_stress/run_m2_stress.sh \
  --mode all --duration 30 --iface can0 --out-dir ./m2_real_logs

# 2) 生成实机量化对比报告与矢量 SVG
python3 -B experiments/m2_container_stress/plot_m2_results.py \
  --input-dir ./m2_real_logs
```

产物清单：
- `m2_rt_jitter_comparison.svg`：实验 A/B 各阶段 `RT-Gateway` 100Hz 抖动箱线图 + `A1/A2` 延迟与 CPU 柱状对比图；
- `m2_fault_isolation_timeline.svg`：实验 B `B1 -> B2 -> B3(策略 X) -> B4(策略 Y)` 全程 `CmaFree` 水位、RT 抖动与容器 CPU 隔离时间线；
- `m2_summary.json` & `m2_report.md`：结构化指标汇总（含 `p50/p95/p99/max`、`CmaFree` 最低水位、策略 X/Y 恢复时间）。

---

## 三、实机记录对照表（真机数据严禁预填）

| 实验项 / 阶段 | 关键指标 | `RDK X5` 实测值 `[待 M2 实测填入]` | 门禁基线 |
| :--- | :--- | :---: | :---: |
| **Exp A1 (`TROS.B` 零拷贝)** | 端到端感知延迟 `p50 / p99` | `[ ] / [ ] ms` | 显著低于 A2 |
| **Exp A2 (跨容器 Image 拷贝)** | `rt-gateway` CPU / 缺页 | `[ ]% / [ ]` | 量化反面代价 |
| **Exp B2 (BPU + 20MB 突发写盘)** | `RT-Gateway` 100Hz 抖动 `max` | `[ ] μs` | `<= 200 μs` |
| **Exp B3 (策略 X: 杀 `ai-perception`)** | `rt-gateway` 存活 / 零速接管 | `[ ] / [ ] ms` | 心跳不断、速度归零 |
| **Exp B4 (策略 Y: 杀 `rt-gateway`)** | M7 看门狗切 `SAFE_STOP` | `[ ] ms` | `<= 215 ms` |

---

## 四、Design Trade-offs（设计权衡）

1. **纯标准库矢量 SVG 绘图 vs 依赖 `matplotlib / numpy`**：
   - **备选方案**：在 `plot_m2_results.py` 中直接调用 `matplotlib` 出 PNG。
   - **为何选择纯标准库直出 SVG**：① 严格守住仓库核心自动化工具零第三方依赖红线，在刚刷好系统、只有 `python3` 的 `RDK X5` 极简容器/宿主机上也能 0 安装直接出图；② 矢量 SVG 可无限放大不糊，便于直接嵌入面试作品集与技术文档。
   - **付出代价**：需要在脚本内手写坐标映射、箱线图与折线布局逻辑，图表种类受限于预定义的对比与时间线模板。
   - **推翻条件**：当未来需要交互式 3D 点云或百万级高密波形下钻分析时，再将原始 `.jsonl` 导入独立分析环境（`infra-platform` / Notebook）用专业可视化库渲染。
2. **故障击杀后“策略 X 零速保活” vs “策略 Y 直接停喂狗”**：
   - **选择**：视觉感知崩溃优先走策略 X（`LocalSafetyShield` 裁剪为 0 速但保持 100Hz 心跳），仅当实时网关本身进程崩溃时才触发策略 Y（M7 `200ms` 硬件看门狗锁死 `SAFE_STOP`）。
   - **付出代价**：多维护一层感知超时状态机，且无法靠单次视觉重启就自动恢复高速运动（需清障/重获租约）。
   - **为何值得**：策略 X 避免因短暂视觉 OOM 重启引发硬急停抱死或需要人工 `CLEAR_FAULT` 介入，同时保留 `RT-Gateway` 遥测与故障上报通路；策略 Y 则是最后一道不可绕过的物理保险丝。
