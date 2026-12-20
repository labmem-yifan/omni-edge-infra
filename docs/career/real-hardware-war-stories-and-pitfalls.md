# OmniEdge 真机踩坑全集与面试高杀伤力战例手册（War Stories & Pitfalls）

> **用途**：专门用于 2027 跳槽面试（具身智能/机器人系统层、Linux/RTOS、AI 系统岗）与技术交流“实战复盘”。  
> **真实性铁律**：本文所有 **22 个踩坑战例** 均严格来自 `2026-12` 在 **D-Robotics RDK X5 (8GB) + GS130W 双目 + STM32H723 (`NUCLEO-H723ZG`) + Colab L4 + Gemini 4** 上亲手排障的真实日志、报错与量化数据，**绝无任何编造指标**。

---

## 开篇：按面试场景速查“吹牛一句话”

| 面试/交流高频问题 | 对应战例 | 一句话高密度话术（直接背） | 核心量化实证 |
| :--- | :--- | :--- | :--- |
| **硬件/BSP Bringup 怎么排错？** | 战例 #1~#3 | “双目上来全挂，我从 `i2cdetect` 物理总线定界 + `spdlog` 容器权限定位 + `EEPROM` 外参旋转矩阵逐层扒出来，免拆机用软件参数翻正左右目通道。” | 稳定输出 **`15.557 Hz`**，周期标准差 **`0.79 ms`**，`baseline = 0.079985 m` |
| **为什么不能把云端大模型放进控制环？** | 战例 #7~#8 | “我们把 Gemini 4 真机接进 RDK X5 桌面闭环测过：云端成功一轮也要 **`9.3~9.6s`**，还有读超时和 `Free Tier 20 RPD` 限流；必须做成**事件触发 System 2 + 本地毫秒级 `LocalSafetyShield` / `2D ZCBF` 异步兜底**。” | 云端 **`9304.8 ms` (4142 tokens)** vs 端侧 **`<1 ms` 拦截** |
| **怎么做端侧大模型/世界模型部署与 Profiling？** | 战例 #11~#13 | “小模型跑 L4 时光开 `BF16` 因为 Kernel Launch 成瓶颈反而比 `FP32` 慢 17%，上 `torch.compile` 算子融合才真正起飞；做 50% 结构化剪枝后参数压到 `27.9%`，但真机裸板 25fps BPU 跑满会冲到 **`77.9°C`**，必须做好热预算隔离。” | 显存 **`4521.8 MB → 1169.5 MB` (-74%)**，耗时 **`80.81 → 57.59 ms/step`**，编码器 **`438K → 122K`** |
| **Linux 实时调度、并发锁、ROS 2 踩过什么深坑？** | 战例 #4、#15~#16 | “在厂商裁剪 `ftrace` 的 Linux 6.1.83 上用 `cyclictest + perf + /proc` 定位出核迁移与跨核 `mutex` 反转；在 ROS 2 视觉桥接里通过**锁外解析 + 不可变快照 + QoS 兼容原则**保住 A55 不被高频图像拖垮。” | 最大唤醒尾延迟 **`3098 μs → 48 μs` (64.5x)**，控制抖动 **`302 μs → 75 μs`** |

---

## 第一篇：硬件与嵌入式 Linux 驱动 Bringup（`RDK X5 + GS130W`）

### 战例 #1：双目 MIPI FPC 排线盲插与 `i2cdetect` 逐总线物理定界
- **现场报错**：接上 GS130W 启动 `mipi_cam` 报错 `[mipi_cam]: [init]->cap capture init failture.`；内核 `dmesg` 刷屏 `i2c_designware 341d0000.i2c: controller timed out` 与 `340f0000.i2c: controller timed out`。
- **定位指令**：
  ```bash
  ls -l /sys/bus/i2c/devices/
  sudo i2cdetect -y -r 4
  sudo i2cdetect -y -r 6
  dmesg | grep -i -e i2c -e mipi -e sc132 -e cam | tail -n 20
  ```
- **根因与解法**：
  - RDK X5 两路 MIPI 座子物理映射到固定 I2C 控制器：`CAM1 (mipi_host0) → i2c-6 (341d0000.i2c)`、`CAM2 (mipi_host2) → i2c-4 (340f0000.i2c)`；
  - 第一次两根排线均插反（触发 `controller timed out`）；翻正后二次排查发现 **`i2c-6` 已扫出 `0x33`（SC132GS）+ `0x50`（标定 EEPROM）**，而 **`i2c-4` 仍全 `--`**，精准锁定只需重插 `CAM2`，重插后 `i2c-4` 扫出 **`0x32`** 一次点亮。
- **面试话术**：“碰到双目初始化失败别盲换线，先看原理图或 sysfs 找出 `mipi_host` 绑定的 I2C 控制器，用 `i2cdetect` 验证 Sensor 7-bit 从地址（`0x33`/`0x32`）和 `EEPROM (0x50)` 是否 ACK，能一分钟内把问题定界到物理层接触还是驱动软件。”
- **面试官追问**：`i2c_designware controller timed out` 和扫出 `--`（NACK）有什么本质区别？
  > **标准答**：`timed out` 多半是总线被拉死或上电/MCLK/I2C 引脚接反导致 SDA/SCL 电平异常总线锁死；全 `--` 则是总线电气畅通发了 Start+Addr，但从设备没复位/没供电或引脚未接触好导致无 ACK。

### 战例 #2：厂商包硬编码 `/userdata/.roslog` 导致 4 个 ROS 2 节点集体自杀
- **现场报错**：非 root 用户 `sunrise` 启动双目后，`stereonet_model_node`、`mipi_cam`、`hobot_codec_republish`、`websocket` 全部立刻 `exit code -6`：
  `terminate called after throwing an instance of 'spdlog::spdlog_ex': Failed opening file /userdata/.roslog/...: Permission denied`。
- **定位指令**：查看 `/opt/tros/humble/share/hobot_stereonet/launch/stereonet_model_web_visual.launch.py` 第 28 行。
- **根因与解法**：厂商 launch 脚本硬编码了 `os.environ['ROS_LOG_DIR'] = '/userdata/.roslog'`，但 rootfs 默认没有对普通用户 `sunrise` 建目录并赋权。永久解法：`sudo mkdir -p /userdata/.roslog && sudo chown -R sunrise:sunrise /userdata/.roslog`。
- **面试话术**：“厂商 BSP launch 脚本硬编码非标准日志路径把 `ROS_LOG_DIR` 指到只读或 root 专属 `/userdata` 分区，导致 `spdlog` 抛 C++ 未捕获异常直接 SIGABRT (`exit -6`)，属于典型的非 root 容器化部署前置坑。”

### 战例 #3：EEPROM 标定矩阵 90° 旋转引发 `fx=0, baseline=nan` + 零拆机软件翻正左右目
- **现场报错**：跑官方默认 `stereonet_model_web_visual_v2.5_int16.launch.py` 时，节点日志死循环告警：`Haven't received any camera info from topic /image_combine_raw/right/camera_info`，且内参全部显示 **`fx=0, fy=0, baseline=nan`**！接着又报 `top is not left image, please swap the mipi cables...`。
- **定位指令**：
  ```bash
  ros2 topic echo --once /image_combine_raw/right/camera_info
  ```
- **根因与解法**：
  - 抓包 `camera_info` 发现出厂 `EEPROM` 投影矩阵 `P` 旋转了 90°（`P[0]=0, P[1]=880.1, P[7]=70394.7`），而旧版非 component launch 漏传了 `mipi_rotation` 参数导致立体节点拒收标定矩阵；
  - 改用官方零拷贝组件版 `stereonet_model_web_visual_component.launch.py`，透传 **`mipi_rotation:=90.0 mipi_lpwm_enable:=True`**，并在不动物理排线的前提下通过 **`mipi_channel:=0 mipi_channel2:=2`** 对调左右通道；
  - **修复实测**：解出真实内参 `fx=248.912626, fy=161.061111, baseline=0.079985 m (~80mm), HFOV=104.245°`，`/StereoNetNode/stereonet_depth` 稳定 **`15.557 Hz`**（`std dev 0.79 ms`）。
- **面试话术**：“双目深度节点显示 `fx=0 / baseline=nan` 时往往不是硬件坏了，而是 CameraInfo 的投影矩阵旋转方向与图像流不匹配被算法端丢弃；另外物理 FPC 排线左右接反时不需要冒险带电重拔，直接通过 MIPI host channel 参数做逻辑映射对调即可。”

### 战例 #4：深度话题真实编码 `mono16`（小端 uint16 mm）与 ROS 2 QoS 兼容坑
- **现场事实**：直接用 `ros2 topic echo --once --no-arr /StereoNetNode/stereonet_depth` 实查，输出居然是 **`encoding: mono16`、`width: 640`、`height: 352`、`step: 1280`、`is_bigendian: 0`**（小端 uint16 毫米），而非一般教程默认假设的 `16UC1` 或 `32FC1`（浮点米）。
- **根因与解法**：在 [depth_grid_core.py](file:///d:/Projects/omni-edge-infra/experiments/m2_world_brain/depth_grid_core.py#L64-L116) 中显式兼容 `mono16`/`16UC1`/`32FC1` 并校验 `is_bigendian` 与 `step`；同时在 [rdkx5_stereo_bridge.py](file:///d:/Projects/omni-edge-infra/experiments/m2_world_brain/rdkx5_stereo_bridge.py#L251-L256) 订阅侧统一用 `ReliabilityPolicy.BEST_EFFORT + DurabilityPolicy.VOLATILE`（DDS 中 `BEST_EFFORT` 订阅者可同时匹配 `RELIABLE` 和 `BEST_EFFORT` 发布者，反之则会静默收不到一帧数据）。
- **面试官追问**：ROS 2 里为什么推荐传感器消费者用 `BEST_EFFORT` 而不是 `RELIABLE`？
  > **标准答**：一是因为 DDS 兼容矩阵下 `BEST_EFFORT` Sub 能同时兼容 `RELIABLE` 和 `BEST_EFFORT` Pub，不会因为 QoS 不匹配静默断流；二是在无线或高频视觉流下，`RELIABLE` 重传旧帧会制造队头阻塞和无意义延迟，机器人只关心最新一帧。

### 战例 #5：裸板跑满 `DStereoV2.5_int16` 升温实证（`44°C → 67°C → 77.9°C`）
- **现场实测数据**：
  - 刚开机空载：`DDR 45.0°C / BPU 44.0°C / CPU 44.0°C`
  - 刚点亮 `DStereoV2.5_int16 (25fps)`（`bpu0=1000MHz, ratio=100%`）：`DDR 67.0°C / BPU 66.8°C / CPU 65.7°C`
  - 连续运行数十分钟后（`sudo hrut_somstatus`）：**`DDR 77.9°C / BPU 77.6°C / CPU 76.5°C`**（`bpu0 ratio=98%`）
- **工程权衡**：由于物理排线安装后暂时无法把主板塞回黑色金属散热框（强塞会压折 FPC 排线），裸板 + 单风扇持续满载 `bpu0=100%` 会逼近 `80°C` 热节流线；因此后续 M2 多模型并发或长期挂机时，必须通过 `mipi_image_framerate:=10.0` 降帧、换量化版 `v2.4_int8` 或加风道将结温压回安全区间（详见 [docs/kb/03-power-thermal-electrical-engineering.md](../kb/03-power-thermal-electrical-engineering.md)）。

---

## 第二篇：云边多模态世界大脑（`Gemini 4`）闭环实测踩坑

### 战例 #6：`gemini-4-hydrogen` 默认高思考耗尽 `max_output_tokens`，吐出 `status: "incomplete"`
- **现场报错**：首次打通 Gemini 4 REST API（`POST /v1beta/interactions`），每轮实耗时 **`6910.8 ms ~ 7558.2 ms`**、消耗 **`4392 ~ 4398` tokens**，但响应体 `status="incomplete"` 且 **缺少 `steps` 列表**，客户端本地全部触发 `Fail-Closed halt`。
- **根因定位**：查官方 Gemini Docs MCP 确认 `gemini-4-hydrogen` / `gemini-4-neon` 在 Interactions API 上默认 **`thinking_level="high"`**；我们最初配的 `max_output_tokens=1024` 全被模型内部链式思考（Thinking）吞掉，还没来得及输出 `model_output` JSON 就因达上限截断。
- **解法**：在 [pc_gemini_world_brain.py](file:///d:/Projects/omni-edge-infra/experiments/m2_world_brain/pc_gemini_world_brain.py#L148-L163) 显式设置 `generation_config: {"thinking_level": "low", "max_output_tokens": 4096}`（同时遵守 Gemini 4 规范不传已废弃的 `temperature`/`top_p`/`top_k`），并在 `extract_interaction_text()` 兼容 `outputs` 并打印 `status/keys` 方便定位。

### 战例 #7：云端 VLM 真机 9.5 秒尾延迟与 50% 读超时——实锤“异步事件触发 + 端侧保底”架构必要性
- **现场真实跑批数据**（账本 [world_brain_20261215_222359.jsonl](file:///d:/Projects/omni-edge-infra/experiments/m2_world_brain/logs/world_brain_20261215_222359.jsonl)）：
  - **Cycle 2（成功）**：耗时 **`9304.8 ms` / `4142` tokens**，识别出 `手掌@mid_center:0.15m, 人员躯干@bot_center:0.15m` → 输出 `CRITICAL / halt`；
  - **Cycle 5（成功）**：耗时 **`9638.0 ms` / `4800` tokens**，识别出 `人员手臂@bot_left:0.17m, 人员躯干@bot_center:0.27m` → 输出 `CRITICAL / halt`；
  - **Cycle 1 / 3 / 4（超时）**：代理链路出现 `The read operation timed out`（30s），与此同时 **Cycle 3 本地 2D ZCBF 已在毫秒级测出逼近速度 `+0.105 m/s` 并主动投影出后退躲避指令 `vx=-0.37444 m/s, wz=-0.18967 rad/s`**！
- **解法与系统论点**：新增 **`--trigger-delta-m`**（仅当最近障碍扇区切换或最小深度变化超过阈值才调云端），其余时间全部由本地 [LocalSafetyShield](file:///d:/Projects/omni-edge-infra/edge-ros2/omni_gateway/safety_shield.py) 与 `2D ZCBF` 毫秒级把关。
- **A/B 实测对比：`gemini-4-hydrogen` (2帧) vs `gemini-3.5-flash-lite + 事件触发` (1帧)**（账本 [world_brain_20261215_223728.jsonl](file:///d:/Projects/omni-edge-infra/experiments/m2_world_brain/logs/world_brain_20261215_223728.jsonl)）：
  - `gemini-4-hydrogen` (`thinking=low`, 2帧)：耗时 **`9304.8 ~ 9638.0 ms`**，Token **`4142 ~ 4800`**，50% 轮次读超时；
  - `gemini-3.5-flash-lite` (`thinking=minimal`, 1帧, `--trigger-delta-m 0.20`)：
    - Cycle 1（首次冷启动+代理建立）：**`21009.5 ms`** / **`1795 tokens`**，准确给出 `backup (vx=-0.15)`（`ZCBF` 同步算出 `vx=-0.16418`）；
    - Cycle 2（扇区从 `top_left → bot_left` 切换触发）：**`6844.7 ms`** / **`1802 tokens`**（Token 省 **~60%**，给出 `backup -0.2 m/s`）；
    - Cycle 3 / Cycle 4（障碍保持在 `bot_left`，距变动 `< 0.20m`）：事件过滤命中，云端耗时与 Token **`0.0 ms / 0`**（本地保持 `9.64 Hz` 深度监控与护栏裁决）。
- **核心工程洞察**：哪怕切到 `3.5-flash-lite + minimal`，跨代理公网链路仍有 **`6.8s ~ 21s`** 的随机长尾延迟；所以真正省钱省延迟的本质不是“换小一点的云端模型”，而是 **`--trigger-delta-m` 事件触发稀疏调用（静态场景 0 消耗）+ 端侧护栏本地兜底**。
- **面试话术**：“我们做过真机端云 A/B 实测：旗舰多帧 `9.3~9.6s / ~4500 tokens`，轻量单帧经代理也还要 `6.8s`（首连长尾 `21s`）且 `1800 tokens`；加入扇区/深度事件触发后静态帧直接降为 **`0ms / 0 tokens`** 复用语义缓存，所有安全风险由端侧 `LocalSafetyShield` 与 `2D ZCBF` 在 1ms 内闭环吸收。”

### 战例 #8：AI Studio `Free Tier 20 RPD` 与消费端 Google AI Ultra 订阅完全隔离
- **现场报错**：Cycle 6 触发 `HTTPError 429: Rate limit exceeded for model gemini-4-hydrogen (limit: 20 requests per day on Free Tier)`。
- **根因与解法**：网页端/IDE 端的 Google AI Ultra 会员配额**不继承**给 AI Studio Developer API Key；若按 3 秒定频轮询，2 分钟就把旗舰模型一天 20 次的免费配额打光。
  - **工程解法**：① `--trigger-delta-m` 事件触发节流（静态场景跳过云端请求）；② 收紧重试逻辑仅针对 `HTTP 503`，不对每日配额耗尽的 `429` 无效重试；③ 高频测试切 `--model gemini-3.5-flash-lite --thinking-level minimal --burst 1`。

### 战例 #9：本地代理（`127.0.0.1:7897`）误劫持板卡局域网 `192.168.128.10`
- **现场背景**：Windows 上位机访问 Gemini API 必须走本地代理 `127.0.0.1:7897`，而 RDK X5 在直连局域网 `192.168.128.10:8090`；如果直接走系统全局代理或单一 HTTP 客户端，局域网请求会被代理工具拦截超时。
- **解法**：在 [pc_gemini_world_brain.py](file:///d:/Projects/omni-edge-infra/experiments/m2_world_brain/pc_gemini_world_brain.py#L614-L620) 内置硬隔离双客户端——`lan_opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))` 强制直连板卡，`cloud_opener` 才自动探测环境变量或 `127.0.0.1:7897`。

### 战例 #10：双目飞点噪点、全盲区不续命与 1D vs 2D 安全护栏联合实战
- **真机实测与边界设计**：
  - 双目视觉面对纯白墙/强反光边缘偶发 1~2 颗 `0.16m` 飞点，如果直接对像素取 `min()` 会引发频繁幽灵急刹；[parse_depth_grid()](file:///d:/Projects/omni-edge-infra/experiments/m2_world_brain/depth_grid_core.py#L51-L61) 对每个扇区要求有效像素占比 `>= 5%` 且取 **`p10`（10% 分位数）**，过滤单点飞噪又保留突出物体前缘；
  - 当贴脸 `<0.15m` 或全帧无效（`min_dist_m is None`）时，[update_depth()](file:///d:/Projects/omni-edge-infra/experiments/m2_world_brain/depth_grid_core.py#L240-L256) **故意不调用 `self._shield.update_observation()` 续命**，让 `LocalSafetyShield` 在 500ms 后自动触发 `PERCEPTION_STALE` 全轴锁零；
  - 当手伸到镜头前 `0.189m @ top_left`、Mock 激进探针强行下发 `approach 0.6 m/s` 时，RDK X5 本地护栏实测直接返回 **`[VETOED] (0, 0) ['OBSTACLE_STOP_FORWARD']`**，同时 2D ZCBF 计算出绕行方案 `vx=0.16981 m/s, wz=-0.16365 rad/s`（向较空旷的右侧转向绕开）。

---

## 第三篇：GPU 训练、剪枝与端侧部署工具链（`Colab L4 + PyTorch 2.9`）

### 战例 #11：L4 上只开 `BF16` 反而比 `FP32` 更慢（`80.81 → 94.34 ms/step`）
- **现场真实 Profiling 数据**（Colab `NVIDIA L4 23.7GB`，详见 [docs/study/world-model-edge-compression-handbook.md](../study/world-model-edge-compression-handbook.md)）：
  - `FP32_Baseline`：**`80.81 ms/step`** | Peak VRAM: **`4521.8 MB`**
  - `BF16_FusedAdam`：**`94.34 ms/step`**（**慢了 16.7%**）| Peak VRAM: **`1786.2 MB`**
  - `BF16_Compiled`（叠加 `torch.compile`）：**`57.59 ms/step`**（最快）| Peak VRAM: **`1169.5 MB`**（**显存暴降 74%**）
- **根因**：对轻量端侧世界模型（~438K 参数 Encoder + 小 Dynamics），算子很小、处于 **Kernel Launch / Memory-bandwidth bound**；单纯加 `BF16` autocast 与 dtype 转换引入了大量小算子发射开销，反超计算收益；叠上 `torch.compile` 做 Triton 算子融合把十几个小 kernel 焊成几个大 kernel 后，才同时把延迟和显存双双打下来。

### 战例 #12：PyTorch 2.9 默认 ONNX Exporter 缺 `onnxscript` 崩溃
- **现场报错**：`torch.onnx.export(...)` 抛出 `ModuleNotFoundError: No module named 'onnxscript'`。
- **根因与解法**：PyTorch 2.9 起把默认 ONNX 导出切成了依赖 `onnxscript` 的 `torch.export` Dynamo 路径；而面向地瓜 RDK X5 `OpenExplorer / hb_mapper` 部署本来就需要旧版 **静态图 TorchScript 路径 + `opset_version=11` + `dynamo=False`**（不支持动态控制流），显式传 `dynamo=False` 既免装多余包又匹配车端 BPU 编译器要求。

### 战例 #13：50% 结构化剪枝后 `dyn_loss` 反降（`0.0934 → 0.0826`）与 JEPA 防坍塌观测
- **现场实测数据**：
  - Full Student：Encoder **`438,240`** 参数，`dyn_loss = 0.0934`，`Latent Std = 1.041`
  - 50% 通道剪枝微调后：Encoder **`122,448`** 参数（压缩比 **`27.9%` / 砍掉 72.1%**），`dyn_loss` 反降至 **`0.0826`**，`Latent Std = 1.036`（未坍塌，远离 0）
- **面试注意点**：“剪枝微调后 loss 更低不是因为剪枝‘增强了表达’，而是先经过 25 epoch 预热 + 再做 18 epoch 微调收敛（总有效步数更长，且在简单环境里小通道有正则化防过拟合效果）；同时用 `z.detach()` 把诊断用 Decoder 的梯度完全隔断，确保视觉重建像素误差不污染 JEPA 潜空间。”

---

## 第四篇：跨端联调、并发锁与宿主实时性踩坑

### 战例 #14：Windows PowerShell 调 `ssh.exe` 的“三连坑”
1. **双引号内管道 `|` 拆包**：在 Windows 下执行 `ssh user@host "grep -E \"a|b\""` 会被 `ssh.exe` 截断成远端执行 `bash: b: 未找到命令` → 改用 `grep -e a -e b` 或 `scp` 脚本上板运行；
2. **`pkill -f` 自杀**：在 `ssh host "bash -lc 'pkill -f my_script; ...'"` 中，`bash -lc` 自己的命令行里就包含 `my_script` 字符串，结果把自己当前 SSH 会话连锅杀掉 → 改用 `killall -9 <精确二进制名>` 或 PID 文件/首字母中括号 `[m]y_script`；
3. **PowerShell 抢先展开 `$(...)`**：`ssh host "bash -lc '... $(cat /tmp/x.pid) ...'"` 中，`$(...)` 被本地 PowerShell 提前执行，报错 `D:\tmp\x.pid 不存在` → 远端命令全部用单引号包裹或写 `.sh` 文件传过去跑。

### 战例 #15：Linux 非实时/带载下的尾延迟排障 + Windows 宿主定时器抖动实证
- **Windows 宿主实证**：运行全仓只读门禁 `python -B tools/check_all.py` 时，Mock 100Hz 闭环偶尔触发 1 次 `drop_count 3 exceeded 2% threshold`（重试恢复 `drop=0, p99=10.728ms`），直观展示通用 OS 后台抢占与用户态 `sleep` 在无实时调度器保证下的尾延迟不可控。
- **RDK X5 Linux 真机实证（见 [case-01-rdkx5-rt-scheduling.md](../profiling/case-01-rdkx5-rt-scheduling.md)）**：
  - 在 `Linux 6.1.83 SMP PREEMPT`（厂商 BSP 裁剪关闭了 `ftrace`）8 核 `stress-ng` 压测下，用 `cyclictest + perf stat + /proc/<pid>/task/*/status` 组合破案：
    - `cpuset` 独占 `Core 6-7` + `SCHED_FIFO 80` + `mlockall` 把最大唤醒尾延迟从 **`3098 μs` 压到 `48 μs`（64.5 倍）**；
    - 抓出“只绑控制线程却漏绑收包 `rx` 线程”导致的跨核 `g_state_mtx` 互斥锁争抢与核迁移（`cpu-migrations=13`），将 `rx` 迁回隔离核后 `max_ctrl_jitter_us` 从 **`302 μs → 75 μs`（4 倍收敛）**。

### 战例 #16：ROS 2 传感回调与 HTTP 服务线程的锁粒度设计
- **工程防崩点**：在 [rdkx5_stereo_bridge.py](file:///d:/Projects/omni-edge-infra/experiments/m2_world_brain/rdkx5_stereo_bridge.py#L66-L150) 中：
  - `on_depth()` **绝不**在 `with self._lock:` 里执行 `parse_depth_grid()`，而是锁外解析、锁内仅替换不可变对象引用并追加定长队列；
  - 叠加 `depth_interval_ms=90`（~10Hz 限频），防止 `15.56Hz` 深度回调和上位机 `/snapshot` HTTP 拉取互相锁死，把 A55 CPU 额外开销压在极低水平，不抢 `bpu0` 与 `hobot_stereonet` 主线。

### 战例 #17：BPU 多线程假并行陷阱与 `25fps → 10fps` 降帧温控实测
- **现场压测数据**（RDK X5 `hrt_model_exec perf`，原始报告 [2026-12-15-rdkx5-bpu-isolation-report.txt](file:///d:/Projects/omni-edge-infra/experiments/m2_bpu_profile/2026-12-15-rdkx5-bpu-isolation-report.txt)）：
  - `DStereoV2.5_int16.bin`：`thread=1` 平均 **`62.45 ms` / `16.01 FPS`**；开到 `thread=4` 时吞吐只微涨到 **`16.16 FPS`（+0.9%）**，单次队列等待延迟却暴涨近 4 倍（**`242.88 ms`**）；
  - `DStereoV2.4_int8.bin`：`thread=1` 达到 **`45.69 ms` / `21.88 FPS`**，比 INT16 吞吐高 **36.7%**、延迟低 **26.8%**；
  - 从 `25fps` 切换到 `10fps` 后，实测 **`bpu0 ratio` 从 `93%~100%` 降到 `57%`**，裸板 `DDR/BPU/CPU` 温度从 **`73.1 / 72.9 / 71.9°C`**（峰值曾达 `77.9°C`）降至 **`59.4 / 58.8 / 57.9°C`**（立降 **~14°C**，释放 ~43% BPU 余量）。
- **面试话术**：“单核 BPU 上给重模型盲目开多线程（`thread=4`）不会提高真机 FPS，只会让帧在硬件队列里排队导致端到端延迟暴涨 4 倍；正确的工程手段是换 INT8 量化模型 + 单线程流水线 + 控制输入帧率留足算力与热余量。”

### 战例 #18：Bash `set -eo pipefail` 遇到 `head -n 22` 的 `SIGPIPE` 静默崩溃 + 三域并发 `262μs` 隔离验证
- **脚本冷坑**：压测脚本首版写了 `set -eo pipefail`，执行 `sudo hrut_somstatus | head -n 22` 时，`head` 读完 22 行立即关闭管道，内核向 `hrut_somstatus` 发 `SIGPIPE`（退出码 `141`），`pipefail` 直接判定命令失败并让整个自动化脚本中途退出。去掉 `pipefail` 改用 `set -e`（或先读全输出）后稳定跑通。
- **并发隔离硬实证**：在 BPU `93%` 满载 + `Core 0-1` 同步执行 20MB `oflag=sync` 黑匣子写盘（实测耗时 **`15,137 ms`**）+ `Core 2-5` 四核 `stress-ng` 满载下，`Core 6` 上的 `cyclictest (prio=80, 15,000 次)` 最大唤醒尾延迟仍被锁在 **`262 μs`**（`Avg=23 μs, Min=7 μs`）；随后 `SIGKILL` 击杀全部视觉节点，`:8090` 安全网关存活且 `+700ms` 内自动从 `OBSTACLE_STOP_FORWARD` 切换为 `PERCEPTION_STALE` 全轴锁零。

---

## 第五篇：跨核物理 `1M / 5Mbps CAN-FD`、`cgroup v2 OOM` 与双 BPU 并发踩坑（`STM32H723 + RDK X5`）

### 战例 #19：`TCAN4550` 20MHz 时钟域陷阱与 `bench_ipc` 拍频误差 vs `drain_rx()` 零丢帧
- **现场现象**：拉起 `RDK X5` `can0` 时，按标准 40MHz CAN 控制器手册配 `sample-point 0.875` 无法得到干净分频；`ip -details link show can0` 查出板载 `TCAN4550` 真实时钟只有 **`clock 20000000`（20 MHz）**，`bitrate 1000000 sample-point 0.850`（20 TQ）+ `dbitrate 5000000 dsample-point 0.750`（4 TQ）才是精确匹配。
- **更隐蔽的软件假丢帧坑**：接通 `STM32H723` 后物理总线 **`berr-counter tx 0 rx 0`、STM32 `tx_drop` 零增长**，但 `bench_ipc.py` 仍汇报 `drop_count = 34~45 / 300` (`rtt_p50 = 6.768 ms`, `rtt_p99 = 10.737 ms`)。根因是 `bench_ipc.py` 未排空 SocketCAN 旧缓冲帧且在 `rtt > 10ms` 跨拍时严格用单帧序号判丢；改用每拍 `drain_rx()` 排空接收队的 [canfd_vision_bridge.py](file:///d:/Projects/omni-edge-infra/experiments/m1_m2_full_loop/canfd_vision_bridge.py) 跑 1000 帧实测 **`frames_sent=1000, tlm_rx_count=1004, crc_errors=0, last_echo_cmd_seq=999`**（真零丢包）。

### 战例 #20：`timeout 1.5 sudo cat /dev/ttyACM0` 引发 8 分钟 `EPERM` 死锁
- **现场事故**：为抓取 `STM32H723` `/dev/ttyACM0` 日志在 SSH 里执行 `timeout 1.5 sudo cat /dev/ttyACM0`，结果整条会话永久挂死直到 8 分钟超强清理。
- **根因与铁律**：`timeout` 以普通用户 `sunrise` 启动，`sudo` 提权成 `root (uid=0)` 进程后，1.5s 到期时普通用户 `timeout` 向 `root` 子进程发送 `SIGTERM` 被内核以 `EPERM` 拒绝！**永久修复铁律**：`sudo` 永远放在 `timeout` 外面——**`sudo timeout -k 1 1.5 cat /dev/ttyACM0`**。

### 战例 #21：`systemd-run --scope` 真实 `cgroup v2 OOM Killer` 实证与 Policy X/Y 分级熔断
- **三域同步压测（[2026-12-16-cgroup-oom-isolation-live.txt](file:///d:/Projects/omni-edge-infra/experiments/m1_m2_full_loop/logs/2026-12-16-cgroup-oom-isolation-live.txt)）**：
  - `Core 2-5`（`MemoryMax=256M, MemorySwapMax=0`）分配到 `240MB` 被内核 OOM 精准强杀（`exit_code=137`, `dmesg: Memory cgroup out of memory: Killed process 14774 (python3) anon-rss:261480kB`）；
  - `Core 0-1` 同步完成 `20MB fsync`（`1306.7 ms`）；
  - `Core 6-7`（`SCHED_FIFO 70`）`100Hz 5Mbps CAN-FD` 桥接零故障存活 1000 帧，抖动 `p50=12.93μs / p99=774.03μs / max=937.75μs`；
  - 紧接着在 [2026-12-16-policy-xy-live.txt](file:///d:/Projects/omni-edge-infra/experiments/m1_m2_full_loop/logs/2026-12-16-policy-xy-live.txt) 实测 **Policy X**（击杀 `:8090` 视觉，网关保持心跳、M7 退回 `fsm=1` 不误拉红灯）与 **Policy Y**（`SIGSTOP` 冻结网关，M7 200ms 看门狗硬切 `SAFE_STOP` `fsm=4 veto=0x0001`，`ops_blackbox_sidecar` 原子落盘 `570 pre + 109 post = 679` 帧）。

### 战例 #22：`hobot_codec` 禁止 `nv12 -> nv12` 坑与单 BPU 并发算力实测（`v2.4_int8 + YOLOv12n` vs `DOSOD`）
- **现场坑点**：打通双 BPU 并发时，`dnn_node_example` (`YOLOv12n`) 仅消费 `/hbmem_img`（`hbm_img_msgs/HbmMsg1080P`），而 `hobot_stereonet` 发布标准 `sensor_msgs/Image (nv12)`；直接用 `hobot_codec_decode` 转格式报错 `nv12 cannot be encoded to nv12`、`HobotVdec: Invalid in_format: nv12`。
- **硬件 JPU 零 CPU 绕行方案**：串联 `hobot_codec_encode (nv12 -> jpeg)` + `hobot_codec_decode (jpeg -> shared_mem nv12 /hbmem_img)` 仅耗时几毫秒硬件 JPU 即打通，实测 **`DStereoV2.4_int8 (9.980 Hz)` + `YOLOv12n (9.863 Hz, infer=22.0ms)`** 并发仅占 **`bpu0=60%`**、温度 **`46.5~47.5°C`**（而 44MB 开放词汇 `DOSOD` 会直接把 `bpu0` 吃满至 `100%`）。
- **为何抛弃离散动作原语（`approach/backup/halt`）**：离散原语只能由大模型充当慢速开关，无法平滑转向追踪或吸收动态障碍速度；在双 BPU 释放出连续 10Hz 深度+语义 3D 坐标后，端侧必须上行连续轨迹空间 `MPPI Action Chunk + 2D 动态 ZCBF QP`。

---

## 第六篇：通用受肉 v0.2、安全铁笼、C++ RTC 与在线 Koopman-MPC 踩坑与风险台账（2026-12-20）

### 战例 #23：黑匣子 `fp.flush()` 不等于物理落盘、预检点抢槽位与 `GW-P0-1` 写盘线程崩溃死锁
- **现场隐患与修复**（[blackbox_recorder.py](file:///d:/Projects/omni-edge-infra/ops-agent/ops_agent/blackbox_recorder.py)）：
  1. **`fp.flush()` 只到 Page Cache，突然断电直接丢光**：原版写完临时文件只做了 `flush()` + `os.replace()`，未调 `os.fsync()`（文件数据+元数据）及 POSIX 目录 `fsync`，也未在故障触发瞬间先刷一份 `pre` 快照，导致理论断电丢失窗口高达 **~40s**（30s `pre` + 10s `post`）。**解法**：默认开启 `fsync=True` + POSIX `_fsync_dir` + 异常时清理残余 `.tmp` 文件，并新增 `checkpoint_pre_on_trigger=True`，在触发 `t=0` 瞬间先原子落盘 `pre` 窗口，把最坏死亡窗口压到 **~0.05s**。代价是每次触发多 1 次顺序写盘，且不防 `t=0` 前的硬断电。
  2. **`max_pending_dumps=1` 下 `pre_checkpoint` 挤占 `final` 槽位**：队列上限为 1 时，若 `pre` 快照仍在写盘，随后的 `final` 全量快照会被误丢弃。修复为按类型区分/不抢占最终提交语义，并由单测覆盖。
  3. **`GW-P0-1` 写盘线程崩溃后永久失聪**：重构为 `deque + Condition` 异常隔离写盘线程，捕获 I/O 异常后恢复线程/状态而不拖垮采集循环。
  4. **CRLF 噪声 diff**：本地工作区该文件曾被写成 CRLF（而 `HEAD` blob 是纯 LF、`core.autocrlf=false`），一度把 `git diff --stat` 膨胀到 **749 行**；归一化回纯 LF 后回归 **213 行**干净增量。

### 战例 #24：Windows MinGW GCC 7.3 两大跨平台隐坑（`-mms-bitfields` 与缺 C++20 `<span>`）
- **踩坑现场**：
  1. **打包结构体 `_Static_assert` 全线炸裂**（[test_body_adapter_cage.py](file:///d:/Projects/omni-edge-infra/tests/test_body_adapter_cage.py)）：用 `gcc -std=c11 -Wall -Wextra -Werror` 编译 `omni_proto.h` 时，8 个 `_Static_assert` 全报 `size mismatch`。**根因**：Windows MinGW GCC 默认启用 `-mms-bitfields`，会按 MSVC 规则对齐而忽略 `__attribute__((packed))` 的位域压缩语义。**解法**：在 `win32` 测试编译参数中显式加 `-mno-ms-bitfields` 后，8 条静态断言与 C11 四函数安全铁笼测试全部零警告通过。
  2. **缺 C++20 `<span>`**：宿主机 MinGW GCC 7.3.0 不支持 `<span/>`，导致 [omni_proto_v2.hpp](file:///d:/Projects/omni-edge-infra/edge-ros2/cpp_gateway/include/omni_proto_v2.hpp) 无法在 Windows 本地做基准编译。**解法**：修改 [gen_protocol.py](file:///d:/Projects/omni-edge-infra/tools/gen_protocol.py) 的 `render_cpp_header()`，改用 `(const std::uint8_t*, std::size_t)` 与 `std::array<std::uint8_t, FRAME_SIZE>` 接口，实现 **C++17 / C++20 双兼容**。
- **工程教训**：跨平台零依赖单测一旦引入 C/C++ 编译门禁，必须把 ABI 编译选项（`-mno-ms-bitfields`）与标准库特性下限（C++17 vs C++20）显式固化在构建脚本和门禁测试里。

### 战例 #25：`RTC` 冻结前缀时长大于新块周期（`200ms > 100ms`）导致融合窗饥饿
- **现象**：[test_cpp_gateway_and_rtc.py](file:///d:/Projects/omni-edge-infra/tests/test_cpp_gateway_and_rtc.py) 断言 `RTC` 启用后 `max_step_delta < 1700.0` 失败（`1700.0 not less than 1700.0`）。
- **根因**：Action Chunk 每 `100ms` 到达一次，但 `freeze_until_ms` 每次被推迟 `+200ms`，导致调度器永远处于冻结期、进不了软掩码融合窗口（soft-mask blend window），直到 `max_chunk_age_ms=500` 超时被迫硬切！
- **解法**：在 [rtc_ndof_scheduler.hpp](file:///d:/Projects/omni-edge-infra/edge-ros2/cpp_gateway/include/rtc_ndof_scheduler.hpp)、[rt_gateway_bench.cpp](file:///d:/Projects/omni-edge-infra/edge-ros2/cpp_gateway/src/rt_gateway_bench.cpp) 与 [bench_py_vs_cpp.py](file:///d:/Projects/omni-edge-infra/harness/bench_py_vs_cpp.py) 中同步收敛节奏为 `chunk_every=40` 拍（`400ms`）、`prefix_horizon_d=1`（`100ms`）、`blend_tau_ms=60.0ms`、`max_chunk_age_ms=800ms`。
- **实测结果**（Py 与 C++ 完全对齐）：`RTC OFF` `max_step_delta=1700.0, max_accel=1.70e7, max_jerk=3.40e9` vs `RTC ON` `max_step_delta=321.0, max_accel=3.21e6, max_jerk=5.84e8`（**Jerk 降低 `5.82×`**）。

### 战例 #26：Windows `15.6 ms` 定时器粒度导致 `tick_jitter` 失真——区分纯计算耗时与 OS 调度抖动
- **实测边界**（本机 Windows Loopback，`200` 帧 @ `100Hz`）：
  - **纯 CPU 计算耗时（`compute_us`，可信对比）**：
    - Python 3.12：`p50=282.6 μs`, `p95=415.0 μs`, `p99=505.7 μs`, `max=707.6 μs`（`gc_collections=0, crc_errors=0`）
    - C++17 `-O2`：**`p50=3.8 μs`（快 `74.4×`）, `p95=8.1 μs`（快 `51.2×`）, `p99=39.5 μs`（快 `12.8×`）, `max=69.5 μs`（快 `10.2×`）**（`crc_errors=0`）
  - **定时唤醒抖动（`tick_jitter`，不可用于结论）**：MinGW `sleep_until` 受限于 Windows 默认 `15.6 ms` 系统时钟粒度，打出了 `p99=14416.0 μs`。
- **面试纪律**：绝不能拿 Windows 跑出来的 `tick_jitter` 冒充实时性指标；真实的 `tick_jitter`、`page_faults` 与 `SCHED_FIFO 70 + mlockall` 表现，必须留待 P2.2 在 RDK X5 Linux 上用 [build_rdkx5.sh](file:///d:/Projects/omni-edge-infra/edge-ros2/cpp_gateway/build_rdkx5.sh) + `clock_nanosleep` 实测出数（`N=10,000`）。

### 战例 #27：`Recursive Koopman-MPC` 经典 RLS 协方差发散与外力接触污染动力学
- **现场翻车**：[koopman_mpc.py](file:///d:/Projects/omni-edge-infra/experiments/m3_tentacle_koopman/koopman_mpc.py) 首版用经典 `P` 矩阵递推最小二乘（`λ=0.94, cov=10*I`），在 30 步秩亏激励下出现 **Covariance Windup**，直接发散炸出 `overall_rmse=118.83 mm` 与 `safe_reason="NON_FINITE_ROLLOUT"`。同时，`Local 3×3 Broyden` 初版初始 Jacobian 偏小 `3.3×`（`0.004` vs 物理 `0.013 m/mm`），`r_abs/r_du` 相对米制代价项 `S_u^T Q S_u` 也大了 `20×`。
- **解法**：
  1. 用**指数遗忘正则化 Gram/Cross 正规方程**（`G = λG + φφᵀ`, `(G + reg·I)Θ = H + reg·Θ_prior`, `λ=0.90, reg=0.04`）彻底替代经典 `P` 矩阵 RLS；
  2. 将 self-babbling 改为双频激励，并调准 `r_abs=0.0008, r_du=0.0015`；
  3. 视觉遮挡或外力接触时显式置 `skip_update=True` 冻结参数更新，避免把外力碰撞学进“自由空间动力学”；
  4. 校准 Broyden 初始 `jac=0.010`。
- **三路消融实测**（[run_ablation.py](file:///d:/Projects/omni-edge-infra/experiments/m3_tentacle_koopman/run_ablation.py)，`200` 步 = `20s @ 10Hz`，`k=80` 挂 `40g` 载荷，`k=130..144` 遮挡 `1.5s`，`k=150..159` `tendon 1` `+380 pm` 接触）：
  - `Analytic PCC`：overall `31.98 mm` | nominal `24.97 mm` | post-payload `35.91 mm` | occlusion `27.32 mm` | solve `0.002 / 0.005 ms`
  - `Local 3×3 Broyden`：overall `43.55 mm` | nominal `29.93 mm` | post-payload `50.64 mm` | occlusion `28.85 mm` | solve `0.019 / 0.040 ms`（**诚实归因**：无记忆局部差分在滞后 + 噪声 + 偏置下反而放大误差，差于 `PCC`）
  - **`Recursive Koopman-MPC`**：overall **`18.89 mm`** | nominal **`9.57 mm`** | post-payload **`23.10 mm`** | occlusion **`18.66 mm`** | solve `1.048 / 1.366 ms`（500 拍零 `NaN`；三路接触检出均为 `9/0/tendon 1`；`world_model_precheck`: `safe_feasible=True ("OK")`, `unsafe_feasible=False ("TENDON_PULL_LIMIT")`）。

### 战例 #28：待真机点火高风险预警台账（P0 采购 / P2.2 / P3 红灯清单）
> 以下为尚未插板实测、但在下单或接线阶段一旦踩错就会烧硬件/白返工的高风险点，按优先级列账：

1. **舵机电压选型红灯**：`Feetech STS3215` 必须买 **`12V / 30kg·cm`** 版，**严禁买 `7.4V / 19kg` 版**（插上 12V 电源当场冒烟烧毁）。
2. **堵转电流与供电红灯**：单颗 `STS3215` 堵转电流约 **`2.7 A`**，4 颗最坏 **`10.8 A`**；必须配 **`12V 6A–10A`**（`5.5×2.1mm`）独立稳压电源，**严禁使用 USB 供电**。
3. **微雪 `Bus Servo Adapter (A)` 跳线与反直觉接线红灯**：
   - 输入 `9–12.6V`；跳线 **`B` = USB 模式**（插 PC/RDK X5 配舵机 ID `1–4`、`1Mbps` 8N1）；跳线 **`A` = UART 模式**（接 `STM32H723` 3.3V USART）；
   - 官方 Wiki 标注为**直连（`TX→TX`, `RX→RX`）+ 必接共地 `GND`**，而非传统交叉；**到货务必先核对 PCB 丝印与原理图再上电**。
4. **触觉传感器选型红灯**：`FSR402` 买带 **`LM358` 信号转换模块版**（约￥8–12/个），别买裸膜（约￥3/片，需自己焊分压电路，违背不卷电路红线）。可选末端 IMU：`MPU6050 GY-521`（约￥6）。
5. **MCU 引脚与固件待合流清单**：
   - `NUCLEO-H723ZG` 的 `FDCAN1` 占 `PD0/PD1`、`USART3` VCP 占 `PD8/PD9`，`1Mbps` 半双工舵机总线需另选空闲 Zio `USART`（如 `USART2`/`USART6`），确保单拍通信周期 `< 2.0 ms`（塞进 `10 ms` 100Hz 控制拍）；
   - M 核 `MCUboot` 双区回滚分支 `feat/m1-2-mcuboot-dcache`（`3285439`）待合流实刷验证；`protocol v0.2.0` 待接入 `firmware-zephyr/src/main.c`；**A 核暂不上 OS 级双 RootFS**。
6. **真机物理参数重标定预警**：触手物理样机到货后，必须在真实线绳摩擦、回程间隙与载荷下重新标定自由空间载荷基线系数及 Koopman-MPC 的 `r_abs` / `r_du` 正则权重（仿真参数不可直接照搬上真机）。

### 战例 #29：RDK X5 真机 P2.2 实测新增踩坑（`usb0` 假死、`-Werror` 与 `schedutil` 延迟倒挂）
- **实测报告**：[case-04-rdkx5-python-vs-cpp20-rtc-bench.md](../profiling/case-04-rdkx5-python-vs-cpp20-rtc-bench.md) / [2026-12-20-rdkx5-py-vs-cpp20-live.txt](file:///d:/Projects/omni-edge-infra/experiments/m2_cpp_bench/logs/2026-12-20-rdkx5-py-vs-cpp20-live.txt)
- **本轮真实发生的 4 个现场细节**：
  1. **`USB RNDIS (usb0)` 假死但不重启**：插板后第一次 SSH 成功（`up 8 min`），9 秒后 `ping` 100% 丢包且 Windows `arp -a` 无记录，但 Windows 侧网卡仍显示 `Up 426 Mbps`、板子电源灯常亮；**重新拔插 USB-C 数据线即恢复**（`uptime` 连续证明板子未断电重启）。
  2. **跨平台编译与管道退出码吞没**：`rt_gateway_bench.cpp` 改用 Linux `clock_gettime(CLOCK_MONOTONIC)` 后，残留的 `start_steady` 在 Linux `g++ 11.2.0 -Wall -Wextra -Werror` 下触发 `unused-but-set-variable`；更隐蔽的是外层 `ssh "... bash run.sh | tee log.txt"` 因 `tee` 返回 `0` 掩盖了编译失败退出码。改用 `#ifdef __linux__ / #else` 隔离变量，并用 `bash ... > log 2>&1; rc=$?; cat log; exit $rc` 保留真实退出码。
  3. **`500Hz` 下 `RTC` 周期与频率耦合**：首版 `i % 40 == 0` 在 `500Hz` 时变成每 `80ms` 发一次新块，会重新触发 `战例 #25` 的冻结窗饥饿；已改为 `chunk_every = round(0.4 * rate_hz)`。
  4. **`schedutil` 导致空载比满载慢**：`C++20` `compute_us p50` 在空载 `100Hz` 为 `15.17 μs`，在 4 核 `stress-ng` 拉满 `1500 MHz` 的 `500Hz` 下反降至 **`3.54 μs`**（`p99=6.62 μs`, `hot_minor=0`）；同时证实 `G3` 无 `SCHED_FIFO` 同核 CFS 下哪怕 `C++20` 也会出现 **`7561.34 μs`** 尾延迟尖峰。

### 战例 #30：GS130W 冷启动右眼 `falied wake (-217)`、双 BPU 真实 DDR 争抢翻倍与 A55 纯 Python `Koopman-MPC` 天花板
- **实测报告**：[case-05-rdkx5-sys1-fullstack-vision-koopman-rt.md](../profiling/case-05-rdkx5-sys1-fullstack-vision-koopman-rt.md) / [2026-12-20-rdkx5-sys1-fullstack-live.txt](file:///d:/Projects/omni-edge-infra/experiments/m2_cpp_bench/logs/2026-12-20-rdkx5-sys1-fullstack-live.txt)
- **本轮真实抓到的 4 个现场现象**：
  1. **首次拉起 `hobot_stereonet` 假成功陷阱**：脚本退出码为 `0`，但 `bpu0=0%`、`depth_frames=0`；查 `dmesg` 定位 `sensor0 (i2c4@0x32)` 正常，而 `sensor1 (i2c6@0x33)` 冷启动报 `camera_init_result cmd: falied wake`（`create_and_run_vflow ret -217`）。给启动函数加“检测 `publish result` + 遇 `-217` 自动重试 1 次”后立刻锁稳出流（`428` 深度帧 / `407` YOLO 帧）。
  2. **真实双 BPU + JPU 对 DDR 带宽争抢**：同在 `Core 6 SCHED_FIFO 70 + mlockall` 下，叠加真实双 BPU（`bpu0=61%~68%`）后，`C++20` `500Hz compute p99` 从 `6.62 → 13.29 μs`（**`2.0×`**），`can0 compute max` 从 `98.00 → 190.29 μs`（**`1.94×`**），但仍仅占周期 `0.66%` / `1.9%`、`hot_minor=0`、`ERROR-ACTIVE (tx 0 rx 0)`。
  3. **A55 上纯 Python 规划/控制天花板实测**：`:8091 MPPI+ZCBF` 耗时 `33.5~40.3 ms`（极限 `~25~30 Hz`），`Recursive Koopman-MPC` 耗时 **`10.05 / 10.41 ms`**（比 x86 慢 **`9.6×`**，刚好顶死 `100Hz`）；真机未要求 `≥100Hz` 前暂不重写，触红线再下沉 C++20 静态矩阵。
  4. **Windows `ssh.exe` 管道 `|` 与 `dnn_node_example` 假负耗时**：再次验证远程 `grep` 必须用 `-e` 而非 `\|`；同时注意 `YOLOv12n` `recvedimg` 打印负耗时是官方把单调时钟与墙钟相减的显示 bug，应只看 `preprocess=3.0 ms + infer=22.0 ms`。
