# M1 + M2 全链路 CAN-FD + 视觉闭环实验包 (`m1_m2_full_loop`)

本目录打通 **Domain B（RDK X5：`TROS.B` 视觉深度 `:8090` + `RTGatewayCore` 100Hz 仲裁护栏 + `SocketCAN can0`）** 与 **Domain A（STM32H723 Zephyr 200ms 看门狗与安全否决状态机）** 的端边协同闭环，并将故障黑匣子原子落盘完全隔离于独立 Container-3 旁路进程 `ops_blackbox_sidecar.py`。

---

## 1. 硬件接线提醒（必看）

在 RDK X5 与 NUCLEO-H723ZG（外接 CAN-FD 收发器）物理上电联调前，务必逐一核对：

1. **三线对接不可反接**：`CANH <-> CANH`、`CANL <-> CANL`、**`GND <-> GND`（必须共地，防止共模电压漂移导致显性/隐性电平误判或 BUS-OFF）**。
2. **120Ω 终端电阻**：高速 CAN-FD 数据段跑 5Mbps（BRS），总线两端必须各自挂接 120Ω 终端电阻（万用表断电测 `CANH-CANL` 间阻值应约为 **60Ω**）。
3. **收发器供电**：确认 H723 与 RDK X5 侧 CAN-FD 收发器（如 TJA1042/TCAN1042）VCC 与 Vio 电平匹配，未供电的收发器会把总线拉死。

---

## 2. 真机与离线启动 SOP

### 2.1 RDK X5 配置 `can0`（1M/5Mbps CAN-FD）

```bash
# 仅预览命令（Dry Run）
bash experiments/m1_m2_full_loop/setup_can0_rdkx5.sh --dry-run

# 真机执行配置并检查链路详情与统计
bash experiments/m1_m2_full_loop/setup_can0_rdkx5.sh
```

期望看到 `bitrate 1000000`、`dbitrate 5000000`、`FD` 开启及 `txqueuelen 1024`。

### 2.2 启动端侧视觉桥接 (`:8090`)

```bash
source /opt/tros/humble/setup.bash
python3 -B experiments/m2_world_brain/rdkx5_stereo_bridge.py --port 8090
```

确认无代理直连探活：

```bash
curl --noproxy '*' -s http://127.0.0.1:8090/health
```

### 2.3 启动旁路黑匣子 Sidecar（Container 3 / Core 0-1）

```bash
taskset -c 0,1 python3 -B experiments/m1_m2_full_loop/ops_blackbox_sidecar.py \
  --iface can0 \
  --dump-dir blackbox_dumps
```

### 2.4 启动 100Hz 实时闭环桥接器（Container 1 / Core 6-7）

```bash
# 若 M7 当前处于上电锁止或历史 SAFE_STOP，可附加 --clear-fault 先下发 0x301 CLEAR_FAULT
taskset -c 6,7 python3 -B experiments/m1_m2_full_loop/canfd_vision_bridge.py \
  --transport socketcan \
  --iface can0 \
  --vision-url http://127.0.0.1:8090/snapshot?no_image=1 \
  --nom-vx-mm-s 250 \
  --rate-hz 100 \
  --clear-fault
```

### 2.5 一键演练 Policy X & Policy Y 故障注入

```bash
# 预览步骤
bash experiments/m1_m2_full_loop/run_policy_xy_demo.sh --dry-run

# 真机执行（Stage 1 闭环 -> Stage 2 杀视觉触发 Policy X -> Stage 3 SIGSTOP 网关触发 M7 SAFE_STOP + 黑匣子落盘）
bash experiments/m1_m2_full_loop/run_policy_xy_demo.sh
```

### 2.6 离线无硬件冒烟测试（Windows / CI 可跑）

```bash
# 100Hz Mock M-core 闭环（未启动 :8090 时自然触发 PERCEPTION_STALE 锁零且保持 100Hz 心跳）
python -B experiments/m1_m2_full_loop/canfd_vision_bridge.py --transport mock --duration-s 0.5 --nom-vx-mm-s 300

# Sidecar 离线故障注入原子落盘验证
python -B experiments/m1_m2_full_loop/ops_blackbox_sidecar.py --mock-fault --dump-dir blackbox_dumps
```

---

## 3. 常见故障排查

| 现象 | 可能原因 | 排查手段 |
| :--- | :--- | :--- |
| `RTNETLINK answers: Device or resource busy` | `can0` 已处于 `UP` 状态直接修改比特率 | 使用 `setup_can0_rdkx5.sh` 先 `ip link set can0 down` 再配置 |
| `can0` 报 `BUS-OFF` 或 `TX-ERR` 飙升 | `CANH/CANL` 接反、缺共地 `GND`、或缺 120Ω 电阻 | 断电测 `CANH-CANL` 约 60Ω；核对三线与 M7 波特率 `1M/5M` 一致 |
| `:8090` 明明活着但桥接器一直 `PERCEPTION_STALE` | 系统代理拦截 localhost，或 `stereonet` 未出帧导致 `depth_age_ms > 500` | 检查 `curl --noproxy '*' http://127.0.0.1:8090/snapshot?no_image=1` 中 `min_dist_m` 与 `depth_age_ms` |
| 下发速度后 M7 仍输出 0 且 `fsm_state=4 (SAFE_STOP)` | M7 曾触发过看门狗超时或硬故障锁存 | 启动桥接器时加 `--clear-fault` 发送 `0x301 CLEAR_FAULT` 显式清故障 |
| `SocketCAN recv` 偶发丢帧或延迟抖动 | 非实时核调度抢占或 `txqueuelen` 默认仅 10 | 确认 `txqueuelen 1024`，并将桥接器绑核到 `Core 6-7`（与 `Core 0-1` 的 sidecar 隔离） |

---

## 4. 设计权衡（Design Trade-offs）

### Trade-off 1：后台线程轮询 `:8090` HTTP localhost vs 在 100Hz 主环内直连 ROS 2 C++ 节点

- **备选方案**：
  - **方案 A（当前实现）**：由独立守护线程以 ~20Hz 轮询 `http://127.0.0.1:8090/snapshot?no_image=1`（显式配置 `urllib.request.ProxyHandler({})` 绕过代理），校验 `min_dist_m` 与 `depth_age_ms` 合法后写入 `LocalSafetyShield`；100Hz 主线程 `step()` 只读取内存快照。
  - **方案 B**：将 `RTGatewayCore` 重写为 C++ ROS 2 节点，通过 `rmw` / TogetheROS.Bot 共享内存零拷贝直接订阅 `/StereoNetNode/stereonet_depth`。
- **为何选方案 A**：在保持 `RTGatewayCore` 纯 Python 标准库零依赖、可在 Windows/Linux/RDK X5 秒级复现与单测的前提下，将所有 HTTP/JSON I/O 隔离到后台线程，保证 100Hz 控制主环绝对不阻塞；且 `:8090` 或 `stereonet` 崩溃时，500ms 后自动触发 `PERCEPTION_STALE` 锁零并维持 100Hz 心跳（Policy X）。
- **付出的代价**：20Hz HTTP JSON 轮询引入约 10~50ms 的感知采样延迟与少量用户态序列化开销，不适合高频视觉伺服。
- **推翻重选条件**：当系统升级为 >50Hz 视觉伺服/端到端高频 MPC、要求感知到控底端到端延迟 `<10ms` 且 C++ ROS 2 容器构建链冻结后，应迁移至方案 B（C++ SHM 零拷贝订阅）。

### Trade-off 2：`ops_blackbox_sidecar.py` 独立旁路进程 vs 在 `canfd_vision_bridge.py` 进程内写黑匣子

- **备选方案**：
  - **方案 A（当前实现）**：`ops_blackbox_sidecar.py` 作为独立 Container-3 进程运行在 `Core 0-1`，通过内核 `AF_CAN` 多播旁路订阅 `0x101`/`0x201`，触发 `SAFE_STOP` 后异步原子写入 `blackbox_dumps/`；`canfd_vision_bridge.py` 内严禁任何黑匣子写盘。
  - **方案 B**：在 `canfd_vision_bridge.py` 内部直接实例化 `TriggeredBlackboxRecorder` 写盘。
- **为何选方案 A**：严格遵守 `AGENTS.md` 硬铁律，将突发写盘（30s+10s 序列化、`os.replace`、page-cache 回收）与 100Hz 实时心跳物理隔离；更重要的是，当演练 **Policy Y（`SIGSTOP`/`SIGKILL` 网关进程）** 时，进程内黑匣子会随网关一起冻结或死亡，只有独立的旁路 sidecar 才能完整录下 M7 在 200ms 后切入 `SAFE_STOP` 的事故现场！
- **付出的代价**：内核 SocketCAN 需多投递一份帧副本给 sidecar 进程，并增加一个守护进程的运维管理成本。
- **推翻重选条件**：仅在无多进程/无 SocketCAN 多播能力的裸机单核环境下才退回单进程内嵌无锁环形队列。
