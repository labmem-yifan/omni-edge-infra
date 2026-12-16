# M2 端侧 BPU 隔离闭环与零拷贝压测方案（`RDK X5` + `TROS.B`）

> **归属里程碑**：`M2`（见 [docs/roadmap.md](../roadmap.md)）  
> **前置基线**：`M1.1` 已在 `RDK X5` 验证 `cpuset (Core 6-7) + SCHED_FIFO 80 + mlockall` 使 `cyclictest` 最大尾延迟从 `3098 μs → 48 μs`；`M1.2` 完成 `STM32H723` 真机 CAN-FD 物理互联与 200ms 看门狗。  
> **状态说明**：`2026-12-16` 已完成 **`systemd-run --scope` 真实 Linux 内核 `cgroup v2` 硬隔离 + OOM Killer (`SIGKILL/137`) + 物理 `5Mbps CAN-FD` 三域并发闭环实测**，以及 **双 BPU 模型并发（`DStereoV2.4_int8 + YOLOv12n / DOSOD`）与 `dstereo_occnet` 上机实测**（为控制板端 40GB 存储余量避免塞入 `docker.io` 大镜像，先用内核原生 `cgroup v2` scope 精确复现 Compose 同款 `AllowedCPUs / MemoryMax / MemorySwapMax=0 / CPUWeight` 语义；Docker Compose 容器跑批与实验 A 纯 `TROS.B` 零拷贝对照仍保留为后续待测项）。

---

## 一、实验目标与系统架构边界

验证在 `RDK X5 (8GB)` 真实三容器硬隔离架构（[docker-compose.rdkx5.yml](../../docker/docker-compose.rdkx5.yml)）下：
1. **端侧零拷贝性能账本**：量化 `TogetheROS.Bot (TROS.B)` 容器内基于 `/dev/ion` + `hbm_img_msgs` 共享内存零拷贝 vs 跨容器常规序列化的 CPU、内存与延迟代价；
2. **故障舱壁隔离实证（`Bulkhead Isolation`）**：在 10 TOPS BPU 满载 + 突发黑匣子写卡压力下，故意 `kill -9` 或触发 `OOM` 击杀视觉感知容器 `omni_ai_perception`，验证：
   - **策略 X（感知失联、网关存活）**：`RT-Gateway` 100Hz 心跳与 `LocalSafetyShield` 不受干扰、低抖动维持平滑停稳；
   - **策略 Y（网关失联、M7 终极兜底）**：击杀 `omni_rt_gateway` 后 `200ms` 内 M7 硬件看门狗切入 `SAFE_STOP`；
   - **黑匣子取证**：`Ops-Agent` 在低优核 `Core 0-1` 完成故障前 30s + 后 10s `.mcap` 原子落盘且不拖垮实时核。

```text
[Container 2: ai-perception] (Core 2-5, mem=3g, shm=512m, /dev/bpu, /dev/ion)
   GS130W 双目 -> hobot_sensor -> hobot_stereonet / hobot_dnn (TROS.B 容器内零拷贝)
                                        │
                      (仅传递几十字节 min_dist_m / target_3d，绝不传大图!)
                                        ▼
[Container 1: rt-gateway] (Core 6-7, mem=512m, SCHED_FIFO + mlockall, 无黑匣子写盘)
   RTGatewayCore (LocalSafetyShield + MotionArbiter + 100Hz can0) ---> STM32H723 (M7)
                                        │
[Container 3: ops-agent] (Core 0-1, mem=1g, cpu_shares=256)
   RollingRingBuffer (64MB) -> 触发后 .tmp -> os.replace 落盘 .mcap
```

---

## 二、上机前 Docker 环境核查（必改前置项）

启动 `docker compose -f docker/docker-compose.rdkx5.yml up -d` 前，确认以下宿主机与 Compose 配置已就绪：
1. **宿主机设备节点权限**：核对 `/dev/bpu`、`/dev/ion`、`/dev/video*` 与 `can0` 在 `RDK X5` 实际节点路径与组权限；
2. **`mlockall` 权限闭环（对齐 Linux `mm/mlock.c` 语义）**：确认 `rt-gateway` 服务配置包含 `SYS_NICE`、`NET_ADMIN` 与有界 `ulimits.memlock: 268435456`（`256MB`）；因 Linux `mm/mlock.c` 中 **`CAP_IPC_LOCK` 会直接跳过 `RLIMIT_MEMLOCK` 检查**，导致 `memlock: -1` 失去硬上限保护，**推荐优先配置有界 `ulimits.memlock: 268435456`（`256MB`）而不额外授予 `CAP_IPC_LOCK`**（仅当宿主机 `dockerd` 禁止无 cap 抬升 rlimit 时，才退回 `IPC_LOCK` + `mem_limit: 512m` 兜底）；
3. **RT 调度运行时间限额**：检查宿主机 `/proc/sys/kernel/sched_rt_runtime_us`（默认 `950000`），避免误设 `-1` 导致死循环锁死整机 SSH。

---

## 三、实验 A：`TROS.B` 零拷贝 vs 跨容器常规拷贝定量对比

### 3.1 测试负载与对照组设计
- **输入源**：`RDK GS130W` 双目图像流（或离线回放标准分辨率 `640×480 @ 25/30Hz` 双目帧），经过 `hobot_stereonet` / 轻量 BPU 推理节点输出深度与最近障碍物距离。
- **对照组 A1（推荐架构：`TROS.B` 容器内零拷贝 + 结构化小消息跨界）**：
  - `hobot_sensor → hobot_dnn/stereonet` 全部部署在 `ai-perception` 同一容器内，Topic 使用 `hbm_img_msgs/msg/HbmMsg1080P`（基于 ION 物理连续内存指针传递）；
  - 仅提取 `min_dist_m`（`< 100B`）通过 ROS 2 / Zenoh 发给 `rt-gateway`。
- **对照组 A2（反面基线：跨容器传递完整图像或关闭零拷贝）**：
  - 使用标准 `sensor_msgs/msg/Image` 经 DDS UDP/TCP 序列化反序列化跨容器传给消费端（模拟未做好边界隔离、直接把图像拉出容器的错误架构）。

### 3.2 采集命令与实测记录表
```bash
# 容器维度 CPU / MEM / 内存带宽观测
docker stats --no-stream omni_rt_gateway omni_ai_perception omni_ops_agent

# BPU 利用率与系统调用 / 上下文切换观测 (RDK X5 工具链)
hrut_somstatus   # 观测 BPU 占用率、CPU 频率、SoC 温度
pidstat -w -u -p $(pgrep -f rt_gateway) 1 20
```

| 观测指标 | 对照组 A1（`TROS.B` 零拷贝 + 仅传数值） | 对照组 A2（标准 `Image` 序列化拷贝） | 差异倍数 & 根因分析 |
| :--- | :---: | :---: | :--- |
| `ai-perception` CPU 占用 (`Core 2-5`) | `[待 M2 实测]` % | `[待 M2 实测]` % | 零拷贝省去用户态↔内核态与 CDR 序列化开销 |
| `rt-gateway` CPU 占用 (`Core 6-7`) | `[待 M2 实测]` % | `[待 M2 实测]` % | 仅解析 64B 结构化消息 vs 吞吐几十 MB/s 图像流 |
| 端到端感知延迟 (采集→护栏可用) `p50 / p99` | `[待 M2 实测]` ms | `[待 M2 实测]` ms | 对比 ION 物理地址零拷贝与内存复制链路 |
| `rt-gateway` 内存驻留与缺页次数 | `[待 M2 实测]` | `[待 M2 实测]` | 确认 `rt-gateway` 零图像缓冲区增长 |

---

## 四、实验 B：10 TOPS BPU 满载 + 故障击杀（策略 X / Y 与黑匣子隔离）

### 4.1 施压与故障注入剧本
1. **Step 1（制造极端并发底座）**：
   - `ai-perception` 拉满双目深度 + 检测推理（BPU 占用尽量推高，并用压力脚本将容器内存逼近 `3g` 上限）；
   - `ops-agent` 同步触发 1 次 `~20MB` `.mcap` 黑匣子连续写卡（模拟故障高 IO 突发）。
2. **Step 2（观测隔离基线）**：记录满载下 `rt-gateway` 100Hz 心跳间隔 `p50 / p99 / max` 抖动，与 `M7` 回传 `echo_cmd_seq` 零丢帧情况。
3. **Step 3（注入视觉容器崩溃 — 验收策略 X）**：
   ```bash
   # 场景 3a：直接 SIGKILL 击杀视觉感知进程/容器
   docker kill -s SIGKILL omni_ai_perception
   # 场景 3b：在容器内故意分配 >3GB 内存，触发 Linux cgroup OOM Killer 自杀
   ```
   - **观测点 1（`RT-Gateway` 保活）**：`omni_rt_gateway` 容器不得重启、不触发宿主机级联 OOM；
   - **观测点 2（`LocalSafetyShield` Fail-Closed）**：感知超时窗口一过，`LocalSafetyShield` 立刻将下发给 `0x101` 的速度裁剪为 `(0, 0)`，**100Hz 心跳继续按时送达 M7**，M7 维持 `IDLE_LOCKED/悬停` 而非断流硬拉闸；
   - **观测点 3（`Ops-Agent` 取证）**：检测到 `Lifecycle` / 感知断流事件后自动冻结前 30s + 后 10s 并原子生成 `.mcap` + `meta.json`。
4. **Step 4（注入网关崩溃 — 验收策略 Y）**：
   ```bash
   docker kill -s SIGKILL omni_rt_gateway
   ```
   - **观测点**：`STM32H723` 侧逻辑分析仪抓到 `200ms ~ 215ms` 内点亮红灯 `PB14`、状态跳变 `SAFE_STOP (veto=0x0001)` 且实测速度锁死为 `0`。

### 4.2 压测结果记录表

| 测试阶段 | `RT-Gateway` 100Hz Max 抖动 (μs) | CAN-FD 丢帧数 | `AI-Perception` 状态 | M7 `FSM` 状态 | 黑匣子产物检查 |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **B1: BPU 满载 + 无黑匣子写盘** | `[待 M2 实测]` | `[待 M2 实测]` | Running (`~25 FPS`) | `ACTIVE` | 内存环 64MB 内稳定滚存 |
| **B2: BPU 满载 + `Ops-Agent` 突发写卡** | `[待 M2 实测]` | `[待 M2 实测]` | Running | `ACTIVE` | 无 `.tmp` 残留，完整 `.mcap` |
| **B3: `SIGKILL` / `OOM` 击杀视觉容器** | `[待 M2 实测]` | `[待 M2 实测]` | Dead → Restarting | `ACTIVE/IDLE_LOCKED` (速度=0) | 自动抓取前后 40s 事故黑匣子 |
| **B4: `SIGKILL` 击杀 `RT-Gateway`** | *(已终止)* | *(断流)* | Running / 任意 | **`SAFE_STOP` (`<=215ms`)** | 记录 `HEARTBEAT_TIMEOUT` 事件 |

---

## 五、核心 Design Trade-offs 与防绿灯自查问题

### 5.1 本阶段核心架构 Trade-off
1. **容器内保留 DDS 零拷贝 + 跨容器只传结构化小消息 vs 全仓强切统一传输层**：
   - **选择**：`AI-Perception` 内部原封不动保留 `TROS.B` 原生 DDS + ION 零拷贝；跨容器与车云通过轻桥接只传结构化感知结果。
   - **代价**：多了一层跨容器接口适配代码，无法在 `Ops-Agent` 无痛录制原始高清视觉图像流。
   - **为何值得**：彻底避开魔改官方 `TROS.B` 图像 RMW 引发的兼容性黑洞，同时把大内存图像零拷贝的复杂性牢牢关在 3GB 笼子里。
2. **黑匣子落盘独立至 `Ops-Agent` (Core `0-1`, `cpu_shares=256`) vs 放进 `RT-Gateway`**：
   - **代价**：故障事件通知多一次跨进程 IPC，极端情况（整机秒断电）需要依赖双电源轨 + `PRE_SHUTDOWN` 有序落盘。
   - **收益**：Linux 内核 Page Cache 脏页回写、JSON 序列化和磁盘 IO 阻塞永远不会击穿 Core `6-7` 的 `RT-Gateway` 100Hz 控制环。

### 5.2 M2 验收 Leader 抽查自测题
1. *为什么 `TROS.B` 零拷贝需要给 `ai-perception` 单独挂载 `/dev/ion` 和较大的 `shm_size`，而不能直接用 `--ipc=host` 偷懒？*
2. *当 `ai-perception` 容器内部发生内存泄漏达到 `3g` 上限时，Linux 内核 cgroup OOM Killer 是怎么决定杀谁的？为什么 `omni_rt_gateway` 不会被牵连？*
3. *同样是停下来，为什么“感知容器挂了由 `LocalSafetyShield` 零速保持心跳（策略 X）”优于“直接让网关停止喂狗触发 M7 `SAFE_STOP`（策略 Y）”？*

---

## 六、2026-12-15 RDK X5 裸机原生隔离与 BPU 量化实测基线（前置实证）

> **说明**：板端当前尚未安装 `docker`，本轮先使用 **Linux 原生进程隔离（`taskset` 核绑定 + `chrt`/`cyclictest` + `stress-ng` + 20MB `oflag=sync` 原子写盘）+ 真实 `GS130W` 双目与 `hrt_model_exec` 硬件压测** 提前获取物理基线；原始全量日志见 [2026-12-15-rdkx5-bpu-isolation-report.txt](../../experiments/m2_bpu_profile/2026-12-15-rdkx5-bpu-isolation-report.txt) 与压测脚本 [run_bpu_isolation_bench.sh](../../experiments/m2_bpu_profile/run_bpu_isolation_bench.sh)。待后续装入 Docker 后再补三容器 `cgroup OOM` 对照。

### 6.1 官方双目模型 BPU 量化与并发线程对比（`hrt_model_exec perf` 实测）

| 模型文件 | 线程数 | Frame Count | 平均单帧/线程延迟 | 单线程 Min/Max 延迟 | 实测吞吐 FPS | 工程结论 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `DStereoV2.5_int16.bin` | `1` | `40` | **`62.45 ms`** | `62.17 / 63.20 ms` | **`16.01 FPS`** | 默认高精版，单线程即打满单个 BPU |
| `DStereoV2.5_int16.bin` | `4` | `80` | `242.88 ms` | `63.57 / 248.01 ms` | `16.16 FPS` | 4 线程仅排队增加 3.9 倍延迟，吞吐仅 +0.9% |
| `DStereoV2.5_int16_96.bin` | `1` | `40` | **`54.15 ms`** | `53.86 / 54.89 ms` | **`18.46 FPS`** | 减视差范围（96），延迟降 13.3% |
| `DStereoV2.5_int16_96.bin` | `4` | `80` | `210.43 ms` | `55.49 / 215.31 ms` | `18.65 FPS` | 同样受限于单核 BPU 队列饱和 |
| `DStereoV2.4_int8.bin` | `1` | `40` | **`45.69 ms`** | `45.39 / 46.52 ms` | **`21.88 FPS`** | **INT8 相对 V2.5 INT16 提速 +36.7%，延迟降 26.8%** |
| `DStereoV2.4_int8.bin` | `4` | `80` | `177.20 ms` | `47.31 / 181.01 ms` | `22.14 FPS` | 多模型并发时应选 INT8 + 单推理队列 |

### 6.2 三域并发极限施压下的核间实时性 + 策略 X 断流实测

- **并发负载组合（15s 同步施压）**：
  - BPU 侧：`DStereoV2.5_int16` 25fps 实流满载（压测前 **`bpu0 ratio=93%`**，`70.5°C` → 压测后 **`73.1°C`**）；
  - IO 侧（`Core 0-1`）：20MB `oflag=sync` 原子写盘（`dd + mv`），实测耗时 **`15,137 ms`**；
  - 算力侧（`Core 2-5`）：`stress-ng --cpu 4` 占满 4 个 A55 核；
  - 实时侧（`Core 6`）：`cyclictest -t1 -p80 -a 6 -i 1000 -D 15s`（`15,000` 次循环）。
- **Core 6 实测尾延迟**：**`Min = 7 μs | Act = 47 μs | Avg = 23 μs | Max = 262 μs`**（`0.262 ms` 最大唤醒抖动，比 10ms / 100Hz 控制周期低 **38 倍**）。
- **策略 X（`SIGKILL` 击杀视觉感知后）实测结果**：
  - **击杀前**（`min_dist=0.193m`）：`POST /action (approach 0.45 m/s)` → **`VETOED` (`vx_safe=0, OBSTACLE_STOP_FORWARD`)**；
  - **执行 `killall -9` 击杀全部视觉/ROS节点后 `+700ms`**：`:8090` 桥接网关进程**全程存活未崩**（`uptime_s=1044.2s, depth_age_ms=774ms`），同请求立刻确定性切换为 **`VETOED (0, 0) ['PERCEPTION_STALE']`**，2D ZCBF 同步输出 **`FAIL_CLOSED_PERCEPTION_STALE`**。

### 6.3 `25fps` vs `10fps` 降帧温控与 BPU 算力余量实测对比

| 运行参数 (`DStereoV2.5_int16.bin`) | `bpu0` 占有率 (`ratio`) | DDR / BPU / CPU 裸板温度 | 说明 |
| :--- | :---: | :---: | :--- |
| `mipi_image_framerate:=25.0` | **`93%~100%`** | `70.5~77.9°C / 70.3~77.6°C / 69.3~76.5°C` | BPU 基本打满，长时间裸板逼近 `80°C` 节流线 |
| `mipi_image_framerate:=10.0` | **`57%`** | **`59.4°C / 58.8°C / 57.9°C`** | **降温 ~14°C（相比压力后峰值），释放 ~43% BPU 余量供后续端侧感知/VLA** |

---

## 七、2026-12-16 真机内核 `cgroup v2 OOM` 隔离 + 双 BPU 并发实测（Experiment B Live）

### 7.1 `cgroup v2` 硬隔离下真实 `OOM Killer` + `20MB fsync` + 100Hz 物理 `CAN-FD`（全量三域并发）
- **原始日志**：[2026-12-16-cgroup-oom-isolation-live.txt](../../experiments/m1_m2_full_loop/logs/2026-12-16-cgroup-oom-isolation-live.txt) 与 [2026-12-16-policy-xy-live.txt](../../experiments/m1_m2_full_loop/logs/2026-12-16-policy-xy-live.txt)。
- **三域并发架构映射（等效 `docker-compose.rdkx5.yml` 同款内核 `cgroup v2` 参数）**：
  - **Domain A + RT-Gateway (`Core 6-7`, `SCHED_FIFO 70`)**：`canfd_vision_bridge.py` @ `100Hz` 跑满 10s 物理 `5Mbps can0` ↔ `STM32H723`；
  - **AI-Perception OOM 炸弹 (`Core 2-5`, `MemoryMax=256M`, `MemorySwapMax=0`)**：`systemd-run --scope --unit=omni-oom-test` 按 `16MB/step` 持续分配物理内存直到触发内核 OOM Killer；
  - **Ops-Agent 突发落盘 (`Core 0-1`, `CPUWeight=25`, `MemoryMax=512M`)**：`20MB` 同步写入并 `os.fsync()` 刷卡。
- **真机实测硬证据**：
  1. **真实内核 OOM 精准击杀**：内存分配到 **`240 MB`** 后进程被内核 `SIGKILL` 击杀（`exit_code = 137`），`dmesg` 捕获完整证据：`Memory cgroup out of memory: Killed process 14774 (python3) total-vm:281748kB, anon-rss:261480kB`（限定在 `/system.slice/omni-oom-test.scope` 内）；
  2. **低优 Core 0-1 盘 I/O 完成**：并发期间 `20MB fsync` 实测耗时 **`1306.7 ms`**；
  3. **Core 6-7 100Hz 实时总线纹丝不动**：`frames_sent = 1000`, `tlm_rx_count = 1004`, **`crc_errors = 0`**, `active_ticks = 999`, `last_fsm_state = 2 (ACTIVE)`, `last_echo_cmd_seq = 999`, Python 主循环抖动 **`p50 = 12.93 μs | p99 = 774.03 μs | max = 937.75 μs`**，`can0` `berr-counter tx 0 rx 0`、`bus-off 0`。

### 7.2 单 10 TOPS BPU 多模型并发 & `dstereo_occnet` 实板实测
> 原始日志：[2026-12-16-bpu-concurrency-occnet-live.txt](../../experiments/m1_m2_full_loop/logs/2026-12-16-bpu-concurrency-occnet-live.txt)

| 端侧 BPU 并发组合 (`10 FPS`) | BPU 占比 (`bpu0/ratio`) | 实测帧率 & 推理延迟 | 板载温控 (`DDR/BPU/CPU`) | 工程选型结论 |
| :--- | :---: | :--- | :---: | :--- |
| **`DStereoV2.5_int16` 单模型** | `64%` | 深度 `9.69 Hz` | `~49.1°C` | 单深度高精版，已占近 2/3 BPU |
| **`DStereoV2.4_int8` + `YOLOv12n (640x640 nv12)`** | **`58% ~ 60%`**（峰值 `67%`） | 深度 **`9.980 Hz`** (`std 2.68ms`) + 检测 **`9.863 Hz`** (`std 3.15ms`, `preprocess=2.0ms`, **`infer=22.0ms`**) | **`47.5 / 46.5 / 46.9 °C`** | **主力双 BPU 方案：仍留 ~40% BPU 与 >30°C 热余量** |
| **`DStereoV2.4_int8` + `DOSOD (44MB 开放词汇)`** | **`100%`** | BPU 打满饱和 | `49.8 ~ 50.5 °C` | `DOSOD` 模型过大吃光余量，不与稠密双目长期并发 |
| **`dstereo_occnet` (`32x64x96`)** | 节点正常拉起 `/dstereo_occnet_node/voxel` 话题 | 首测默认 `1920x1080` 报错；传 `640x352` 旋转参数后话题已注册，仍需补测固定 `hz` | `~42.4 ~ 43.3°C` | 3D 体素占用作为后续重语义感知可选项，当前优先 `V2.4_int8 + YOLOv12n` |

- **关键桥接 Trade-off（`hobot_codec` 硬件 JPU 零 CPU 转换）**：`hobot_stereonet` 发布的 `/StereoNetNode/rectify_left_image` 为标准 ROS `sensor_msgs/Image (nv12)`，而 `dnn_node_example` (`YOLOv12n`) 与 `hobot_dosod` 仅原生订阅 `/hbmem_img`（`hbm_img_msgs/HbmMsg1080P`），且 `hobot_codec` 禁止 `nv12 -> nv12` 直转；我们串联 `hobot_codec_encode (nv12 -> jpeg)` + `hobot_codec_decode (jpeg -> shared_mem nv12 /hbmem_img)` 复用片上硬件 JPU 零改动打通双 BPU 订阅链。代价是多一跳 JPEG 编解码（有轻微压缩失真与几毫秒 JPU 耗时）；若后续追求极致零压缩保真，则需改写 C++ `rclcpp::Node` 直接封装 `/StereoNetNode/rectify_left_image` 写入 ION 共享内存。
