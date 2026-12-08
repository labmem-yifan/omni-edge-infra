# RFC-002: Incarnation（受肉）—— AI-Native 赛博灵魂自适应硬件受肉架构规范

> **状态**：Draft / RFC Review  
> **作者**：yifan & Antigravity  
> **关联基线**：`docs/architecture.md`（RFC-001）、`docs/contracts/protocol.json`、`edge-ros2/omni_gateway/`

---

## 一、核心命题

**Incarnation（受肉 / 具身降临）** 解决的核心工程问题：  
> 当同一个 **AI-Native 赛博灵魂**（云端 System 2 性格与规划 + 本地 `AI-Perception` 双目空间感 + `Ops-Agent` 情景记忆与自我调优）被安放到一具全新的、未知物理形态的躯体上时（桌面无轮赛博体 → 双轴云台 → 差分轮式底盘 → 机械手扩展），**如何在无需工程师通宵手写驱动胶水与调参的前提下，让灵魂安全、确定性地“接管并激活”这具躯体？**

---

## 二、信任边界划分：可变 Adapter 层 vs 冻结安全信任根（TCB）

为彻底避免 LLM 产生幻觉直接烧坏电机或撞墙，系统严格切分“允许 LLM 自适应合成的层”和“绝对冻结不可变的层”：

| 层级 | 允许在线合成 / 修改？ | 包含组件 | 职责说明 |
| :--- | :--- | :--- | :--- |
| **L3: 赛博灵魂策略层** | **是**（在线推理） | Cloud VLM/LLM、SkillRunner、Mini-VLA | 只发抽象语义意图或归一化整车目标 `(vx, wz)`，严禁直接读写 GPIO/PWM/电机寄存器 |
| **L2: 自适应受肉 Adapter 层** | **是**（受 Harness 门禁校验后热加载） | **Incarnation Adapter**、`ShieldConfig` 参数包、SOA `BehaviorSpec` 映射表 | 根据 `Body Manifest` 自动把灵魂原语（`look_at` / `approach` / `halt`）翻译成底层 `omni_gateway` 指令与护栏参数 |
| **L1: 运行时闸门层** | **否**（代码冻结，仅接受白名单参数注入） | `MotionArbiter`、`LocalSafetyShield`、`RTGatewayCore` | 独占租约仲裁、断流锁零、硬限幅与 100Hz 统一心跳 |
| **L0: 物理硬件信任根 (TCB)** | **否**（绝对禁止 LLM 在线改写） | `STM32H723` Zephyr `Thread_Ctrl`、200ms 看门狗、`Safety Veto`、`MCUboot` | 硬件级急停一票否决、编码器闭环、电源欠压保护与双区固件回滚 |

---

## 三、`Body Manifest` 躯体自述规范

每当新躯体上电通过 CAN-FD `SYS_MGMT_REQ(CAPABILITY_QUERY)` 完成握手后，A-core 结合 M 核 `capability_mask` 与本地配置合成标准化 `Body Manifest`（JSON），作为 LLM 生成 Adapter 的唯一事实输入：

```json
{
  "body_id": "omni-desk-chassis-v1",
  "protocol_version": "0.1.0",
  "mcore_target": "stm32h723zg",
  "capability_mask": 7,
  "capabilities": ["CHASSIS_DIFF", "IMU_6DOF", "POWER_INA260"],
  "kinematic_bounds": {
    "max_vx_mm_s": 800,
    "min_vx_mm_s": -400,
    "max_wz_mrad_s": 1500,
    "wheel_base_mm": 240
  },
  "sensors": {
    "stereo_camera": {"model": "RDK_GS130W", "fps": 25, "min_reliable_m": 0.25}
  },
  "forbidden_primitives": ["arm_grasp"]
}
```

---

## 四、受肉四步准入流水线（Harness-Verified Self-Incarnation）

**铁律**：LLM 生成的任何受肉 Adapter **严禁直接跳过门禁接管真机**，必须闯过 4 道确定性关卡：

```text
  [1. Body Manifest 读取]
          │  M 核 CAPABILITY_REPORT + 动力学硬上限
          ▼
  [2. LLM 合成 Adapter & 白名单配置]
          │  生成动作映射函数 + ShieldConfig + BehaviorSpec
          ▼
  [3. 虚拟躯体沙盒门禁 (Mock / vcan0 + check_all.py)]
          │  - 静态检查：零第三方依赖、不绕过 LocalSafetyShield
          │  - 负面测试：注入贴脸障碍物 / 感知断流 / NaN 必过
          │  - SLO 测试：100Hz RTT + 200ms 看门狗必过
          ▼  (未过则把白盒报错 + 黑匣子轨迹打回 LLM 重试，上限 3 轮)
  [4. 真机低功率微幅探针自检 (Safe Micro-Probe)]
          │  - 在安全区以 <= 15% 极限速度微动 200ms
          │  - 核对 M 核回传 ticks_l/ticks_r 符号方向与命令一致（防电机线接反！）
          ▼
  [Incarnation Confirmed] 签发受肉完成事件，激活灵魂控制权
```

---

## 五、设计权衡（Design Trade-offs）

- **备选方案 A（纯手写静态 HAL）**：稳妥但每次更换底盘/云台均需人工改动代码并重新全测，不具备“AI 原生自适应受肉”能力；
- **备选方案 B（直接允许 LLM 动态生成/刷写 MCU C 固件）**：灵活度最高但风险致命，一次校验疏漏即可烧毁电机驱动或失效看门狗；
- **选择当前 L2 受控合成方案**：把创新集中于 **Adapter 映射与动力学配置合成**，同时用 **`check_all.py` + `GlassboxHarness` + M7 TCB** 彻底封死物理越界。
- **付出代价**：需要在躯体侧维护一份准确的 `Body Manifest`（若物理限幅填写错误，第 4 步微幅探针校验可及时拦截方向接反但难以测出极限高速边界）。
