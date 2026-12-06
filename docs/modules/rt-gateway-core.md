# `RT-Gateway` 神经中枢模块实现文档（SOA Registry + Arbiter + Safety Shield）

> **对应文件**：
> - 服务与能力注册中心：[registry.py](file:///d:/Projects/omni-edge-infra/edge-ros2/omni_gateway/registry.py)
> - 双通道独占租约仲裁器：[arbiter.py](file:///d:/Projects/omni-edge-infra/edge-ros2/omni_gateway/arbiter.py)
> - 本地避障与动力学护栏：[safety_shield.py](file:///d:/Projects/omni-edge-infra/edge-ros2/omni_gateway/safety_shield.py)
> - 100Hz 神经中枢编排器：[gateway_core.py](file:///d:/Projects/omni-edge-infra/edge-ros2/omni_gateway/gateway_core.py)
> - 负面与边界单元测试：[test_rt_gateway_core.py](file:///d:/Projects/omni-edge-infra/tests/test_rt_gateway_core.py)

---

## 一、核心架构与单向数据流

`RT-Gateway` 并非把上层 `Behavior Tree` 或复杂并行状态机搬进 100Hz 控制环，而是把“**谁在运行（上层并行）**”和“**谁能动轮子（底层互斥）**”切开，在网关内部拆成四个正交组件：

```text
  [M7 CAPABILITY_REPORT] ──▶ [ServiceRegistry] (能力门禁 / 服务TTL健康表 / Manifest)
  [A-core 服务心跳]      ──┘

  [MANUAL / SCRIPT / VLA] ─▶ [MotionArbiter]   (无排队互斥租约 Lease + 两级超时检查)
                                    │
                                    ▼ ResolvedMotion
  [AI-Perception 深度]   ──▶ [LocalSafetyShield] (硬限幅 / 感知断流锁零 / 贴脸仅禁前进)
                                    │
                                    ▼ ShieldDecision
  [M7 TLM_CHASSIS_FAST]  ──▶ [RTGatewayCore.step(100Hz)] ──▶ CmdMotionHb (0x101 -> CAN-FD)
                              (M核 SAFE_STOP 一票否决 > 护栏 > 租约)
```

---

## 二、白板拍板拍定的 4 个核心机制

1. **防“假活”的一体化心跳循环（策略 X vs 策略 Y）**
   - 当 `AI-Perception` OOM 或超时时，**策略 X**：`RTGatewayCore.step()` 仍每 `10ms` 向 M 核发送 `CmdMotionHb`，但把 `req_state` 置 `IDLE_LOCKED`、速度压零，绝不让非控制容器拖垮整机；
   - 当 `RT-Gateway` 自身发生死锁时，**策略 Y**：由于发心跳与仲裁、护栏收口于同一 `step()` 调用，死锁会自然停发心跳，`200ms` 后由 M7 看门狗硬切 `SAFE_STOP`。
2. **无等待队列、带令牌校验的两级租约 (`MotionArbiter`)**
   - `Lease` 严格单一职责，仅保存 `(owner, lease_id, expires_at_ms)`；
   - **两级超时**：单帧指令超过 `cmd_timeout_ms`（默认 `200ms`）未更新先将速度归零停稳；超过 `lease_ttl_ms`（默认 `500ms`）未续约才彻底收回租约；
   - 每次抢占成功递增 `lease_id` 并立即清空前任残留速度，彻底封堵“旧 `VLA` / `SCRIPT` 线程延迟发包穿透”。
3. **`MANUAL` 松手显式退回 `IDLE_LOCKED`**
   - 人工紧急接管并释放后，控制权立即归 `ExecMode.NONE` / `FsmState.IDLE_LOCKED`（速度 0），绝不自动弹回先前被打断的 `SCRIPT`，防止现场环境已变化时发生二次窜车。
4. **本地避障与失明兜底 (`LocalSafetyShield`)**
   - `min_dist_m < 0.35m`：**只把正向推进 `vx > 0` 压为 `0`**，保留原地转向与倒车脱困能力；
   - `0.35m <= min_dist_m < 1.0m`：线性压缩正向速度上限；
   - 感知观测缺失或断流 `> 500ms`（以及时钟倒退、`NaN`/`Inf`）：全轴强制锁死 `(0, 0)`。

---

## 三、设计权衡（Design Trade-offs）

### Trade-off 1：Fail-Fast 拒绝冲突 vs 等待队列（Wait Queue）
- **备选方案**：在仲裁器内部维护优先级队列，让被阻塞的 `VLA`/`SCRIPT` 排队等前任释放。
- **为何选 Fail-Fast**：运动控制指令具有强时效性。队列里积压数秒前的期望速度一旦在释放瞬间自动出队执行，极易引发碰撞。实时控制层只负责“此刻放行或拒回 `ERR_BUSY`”，重试调度交还上层编排器。
- **付出代价**：上层 `SkillRunner` 需要自己处理 `ERR_BUSY` 重试或暂停逻辑。

### Trade-off 2：单 `step()` 同步仲裁喂狗 vs 独立后台喂狗线程
- **备选方案**：单独起一个后台线程专职每 `10ms` 给 M 核发心跳。
- **为何选单 `step()` 收口**：独立喂狗线程在仲裁/护栏逻辑死锁时仍会继续喂狗，制造“假活”，使 M 核 200ms 看门狗彻底失效。
- **付出代价**：调用 `step()` 的宿主循环本身必须保持轻量化、零阻塞锁与零磁盘/网络 IO（已由 `tools/check_all.py` 静态隔离检查守住）。

### Trade-off 3：`MANUAL` 松手退回 `IDLE_LOCKED` vs 挂起保存现场并自动弹回 `SCRIPT`
- **备选方案**：`Arbiter` 维护模式栈，`MANUAL` 释放后 `pop()` 恢复 `SCRIPT`。
- **为何选退回 `IDLE_LOCKED`**：人工接管往往意味着环境已发生预期外改变（如人为挪动障碍物或改移车辆位置），且原 `init` 前提可能不再成立，自动恢复继续跑旧轨迹风险极高。
- **付出代价**：人工接管结束后，需要由操作员或上层编排器显式重新触发任务。

### Trade-off 4：贴脸 `< 0.35m` 仅禁前进 vs 全轴抱死 `(0, 0)`
- **备选方案**：一旦 `< 0.35m`，同时锁死 `vx`（含倒车）和 `wz` 旋转。
- **为何选保留转向与倒车**：全轴抱死会导致机器人在墙角彻底“死锁”，必须依赖人工搬离；只卡死正向推进既能防撞，又能让上层恢复策略或遥控原地转身/后退脱困。
- **付出代价**：前提假设车辆周围主要障碍威胁来自前方双目视角（后续加装后向超声或环视雷达时，只需扩展分向距离字段即可平滑升级）。

---

## 四、后续接线清单（明天 RDK X5 到货后）
- 当前已通过 `MockMCoreSimulator` 验证完整策略 X 与策略 Y 闭环；
- 明天 RDK X5 到手后，只需在外部创建一个薄 ROS 2 Node 壳，分别把 `/cmd_vel_*` 回调接到 `arbiter.submit_command()`、把 `TROS.B` 深度距离接到 `shield.update_observation()`、把 100Hz Timer 接到 `gw.step() -> SocketCanTransport.send()` 即可零返工上真机。
