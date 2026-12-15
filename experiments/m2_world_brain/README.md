# M2 端云世界大脑闭环 SOP（RDK X5 3D 立体深度雷达 ↔ Windows PC Gemini 4）

> 目标：在 CAN-FD 线材尚未到货前，先打通 **“真机真实 3D 视觉深度感知 + 云端旗舰物理推理（Gemini 4）+ 本地确定性安全护栏（LocalSafetyShield + 2D ZCBF）”** 端云全栈闭环。

## 1. 整体架构与数据流

```text
[GS130W 双目相机] ──MIPI──► [RDK X5 BPU: DStereoV2.5_int16 (15.56Hz)]
                                     │ ROS 2 (/StereoNetNode/stereonet_depth + /image_jpeg)
                                     ▼
                    [rdkx5_stereo_bridge.py (:8090)]
                      ├─ ~10Hz 提取 3x3 米制深度栅格 (p10 抗噪) + 逼近速度
                      ├─ GET /snapshot ─► 连续 2 帧图像 + 精确米制深度
                      └─ POST /action  ◄─ LocalSafetyShield + 2D ZCBF 零延迟终裁
                                     ▲
                                     │ LAN 直连 (绕过本地代理)
                                     ▼
                    [Windows PC: pc_gemini_world_brain.py]
                      └─ 走本地代理调用 Gemini 4 Interactions API (`v1beta/interactions`)
```

## 2. 全量操作指令记录（100% 可复现）

### 2.1 前置条件：确认 RDK X5 双目流已点亮

参考 [docs/modules/rdkx5-gs130w-stereonet-bringup-sop.md](../../docs/modules/rdkx5-gs130w-stereonet-bringup-sop.md)。若板子重启过，先启动底层双目管线（`v2.5_int16` 默认 25fps，若需降到 ~55°C 低功耗可加 `mipi_image_framerate:=10.0`）：

```bash
ssh sunrise@192.168.128.10
source /opt/tros/humble/setup.bash
nohup ros2 launch hobot_stereonet stereonet_model_web_visual_component.launch.py \
  stereonet_model_file_path:=/opt/tros/humble/share/hobot_stereonet/config/DStereoV2.5_int16.bin \
  mipi_rotation:=90.0 mipi_lpwm_enable:=True \
  mipi_image_width:=640 mipi_image_height:=352 mipi_image_framerate:=25.0 \
  mipi_channel:=0 mipi_channel2:=2 > /tmp/stereonet.log 2>&1 < /dev/null &
```

### 2.2 同步代码并启动 RDK X5 端侧桥接服务（端口 `8090`）

从 Windows 仓库根目录同步本实验模块、冻结安全护栏和 2D ZCBF 模块到板端：

```powershell
scp -o BatchMode=yes -r experiments/m2_world_brain sunrise@192.168.128.10:~/omni-edge-infra/experiments/
scp -o BatchMode=yes model-lab/tools/cbf_safety_filter.py sunrise@192.168.128.10:~/omni-edge-infra/model-lab/tools/
```

在 RDK X5 后台拉起 `rdkx5_stereo_bridge.py`：

```bash
ssh sunrise@192.168.128.10 "bash -lc 'source /opt/tros/humble/setup.bash; nohup python3 ~/omni-edge-infra/experiments/m2_world_brain/rdkx5_stereo_bridge.py --host 0.0.0.0 --port 8090 > /tmp/stereo_bridge.log 2>&1 < /dev/null &'"
```

检查健康状态与实时日志：

```bash
ssh sunrise@192.168.128.10 "curl -s http://127.0.0.1:8090/health; echo ''; tail -n 15 /tmp/stereo_bridge.log"
```

停止端侧桥接服务：

```bash
ssh sunrise@192.168.128.10 "pkill -f rdkx5_stereo_bridge.py"
```

### 2.3 Windows 上位机启动 Gemini 4 世界大脑

#### A. 无 Key 先测真机视觉 + 深度 + 护栏闭环（`--mock-brain`）

```powershell
# 智能避障Mock验证：
python -B experiments/m2_world_brain/pc_gemini_world_brain.py --mock-brain --cycles 3

# 对抗演练（故意持续提议高速前冲，把手伸到镜头 <0.35m 前验证本地 VETOED 拦停）：
python -B experiments/m2_world_brain/pc_gemini_world_brain.py --mock-brain --mock-aggressive --cycles 5
```

#### B. 接入 Gemini 4 旗舰多模态大脑真跑

在 Windows PowerShell 中注入环境变量（**切勿把 Key 写入代码或发进聊天窗口**）：

```powershell
$env:GEMINI_API_KEY="你的_Google_AI_Studio_API_Key"

# 默认主力：gemini-4-hydrogen（内置 thinking_level=low + max_output_tokens=4096 + 遇 503 自动回退 gemini-4-neon）
python -B experiments/m2_world_brain/pc_gemini_world_brain.py --model gemini-4-hydrogen --interval 3.0

# 省配额事件触发模式（推荐！换用高配额轻量模型 + 距离变化 >= 0.20m 才调用云端）：
python -B experiments/m2_world_brain/pc_gemini_world_brain.py --model gemini-3.5-flash-lite --thinking-level minimal --burst 1 --trigger-delta-m 0.20 --interval 2.0

# 进阶冲刺旗舰：直接指定 gemini-4-neon 或 gemini-4-carbon
python -B experiments/m2_world_brain/pc_gemini_world_brain.py --model gemini-4-neon --interval 4.0

# 如需调高思考深度或超时上限：
python -B experiments/m2_world_brain/pc_gemini_world_brain.py --model gemini-4-neon --thinking-level medium --timeout 45
```

按 `Ctrl+C` 即可优雅停止；每轮结果均以 JSONL 落盘到 `experiments/m2_world_brain/logs/`。

---

## 3. 架构设计权衡（Design Trade-offs）

1. **上位机客户端纯标准库 REST (`urllib` + `POST /v1beta/interactions`) vs 安装 `google-genai` SDK**
   - **选择**：纯 Python 3.12 标准库 REST 实现。
   - **理由**：遵守本仓纯标准库依赖克制原则；Windows 本地 Python 零 `pip install` 开箱即跑，可与 `check_all.py` 和单元测试无缝协同，并直接内置“局域网绕过代理 + 外网走代理”的双 `Opener` 隔离。
   - **付出代价**：若未来要切 `models/genie-4` WebRTC 双向实时流或托管 Agent 文件工具，手写 WebSocket/SSE 状态机会偏繁琐。
   - **推翻条件**：进入 M3 多轮长会话状态管理、WebRTC 实时流或 Tool-Calling 编排时，在独立虚拟环境中引入 `google-genai >= 3.8.0`。

2. **Gemini 4 代理调用放在 Windows PC vs 放在 RDK X5 板端**
   - **选择**：Windows PC 负责调云端 Gemini 4，RDK X5 专注双目推理 + 10Hz 本地安全护栏。
   - **理由**：RDK X5 当前裸板 BPU 满载约 `67°C`，且国内板卡直连 `googleapis.com` 需要额外维护 Clash/Mihomo 透明代理；放 PC 可零折腾复用本机 `127.0.0.1:7897` 代理，并清晰演示 **Domain C（云端慢脑 1~3s）与 Domain B（端侧快盾 <1ms/100Hz）异步解耦**。
   - **付出代价**：PC 与 RDK X5 之间新增一跳局域网 Wi-Fi/网线往返（约 3~15ms，相对云端 1s 级延迟可忽略）。
   - **推翻条件**：整车脱离 PC 户外独立脱网移动测试时，再在 RDK X5 上容器化部署 `edge-brain` 代理网关并降级为端侧轻量化 VLM/Mini-VLA。

3. **直接复用 `/image_jpeg` 硬件编码流 vs 订阅原始图像再用 OpenCV 重编码**
   - **选择**：直接复用 `hobot_stereonet` 已通过硬件 `HobotVenc` 编码好的 `/image_jpeg`。
   - **理由**：在 `bpu0 = 100%` 的约束下，避免在 Cortex-A55 上做额外图像解码+JPEG 软件重压缩，CPU 额外占用压在 `<3%`；且拼图下半部分自带立体视差热力图，恰好同时给 Gemini 提供深度纹理直觉。
   - **付出代价**：640×704 拼接图会消耗稍多云端视觉 Token，且底部热力图不是纯 RGB 自然照片。
   - **推翻条件**：若后续关闭 `stereonet_model_web_visual` 可视化节点以节省 BPU/内存时，再改为直采左目 rectified 图像硬编码 JPEG。

4. **3×3 扇区距离使用有效像素 `p10`（10% 分位数）vs 原始最小值 `min()`**
   - **选择**：每个扇区取满足 `[0.15m, 8.0m]` 且有效占比 `>= 5%` 的 10% 分位数 `p10`。
   - **理由**：双目立体匹配在反光边沿/纯白墙面偶发 1~2 颗 0.16m 飞点噪点，直接取 `min()` 会导致护栏频繁误急刹；`p10` 既过滤孤立飞点，又保住真实物体凸出前缘；有效占比 `<5%` 判定为盲区停止刷新时间戳，触发 `LocalSafetyShield` 500ms Fail-Closed 锁零。
   - **付出代价**：极细物体（如仅占扇区面积 `<5%` 的细电线）会被滤除。
   - **推翻条件**：实车遇到细杆/电线漏检时，改用连通域过滤替代纯面积比例阈值，或配合底盘超声/ToF 补盲。

---

## 4. 真机实测踩坑与排障复盘（Pitfalls & Postmortem）

> 以下是本次端云闭环从 0 到 1 上板过程中真实踩过并已定位解决的 6 个工程坑，留档供复现与面试复盘。

### 坑 #1：Gemini 4 返回 `status: "incomplete"` 且 `Missing 'steps' list`
- **现象**：首次跑通 `gemini-4-hydrogen` 时，消耗 `4398` tokens、耗时约 `6.9~7.5s`，返回体缺少 `steps` 导致本地触发 Fail-Closed 降级 `halt`。
- **根因**：`gemini-4-hydrogen` / `gemini-4-neon` 在 Interactions API 上默认 `thinking_level="high"`。初版 `generation_config.max_output_tokens=1024` 全被模型内部 Thinking 消耗完，还没产出 `model_output` 就提前截断为 `incomplete`。
- **解法**：在 `build_gemini_request_payload()` 显式设 `thinking_level="low"`（低延迟机器人闭环推荐）并将 `max_output_tokens` 提到 `4096`；同时在 `extract_interaction_text()` 兼容 `outputs` 并打印 `status/keys` 方便诊断。

### 坑 #2：`gemini-4-hydrogen` 偶发 `HTTP 503` 高负载与 `read timed out`
- **现象**：连续轮询第 3 轮出现 `HTTPError 503: experiencing high demand`，第 4 轮在代理链路超时（30s）。
- **根因**：高峰期单一热点模型偶发拥塞或限流抖动。
- **解法**：`call_gemini_world_brain()` 增加 `429/503` 退避重试，并在 `main()` 默认配置 `--fallback-model gemini-4-neon`；同时任意超时/503 一律走 `_fail_closed_decision()` 输出 `halt(0, 0)`，确保机器人安全不失控。

### 坑 #3：`/StereoNetNode/stereonet_depth` 的实际编码是 `mono16` 而非 `16UC1`/`32FC1`
- **现象**：不同 ROS 2 深度节点常见编码为 `16UC1`（mm）或 `32FC1`（m），若盲猜直接解析必报错或数值全错。
- **根因**：实测 `ros2 topic echo --once --no-arr /StereoNetNode/stereonet_depth` 显示地平线 `hobot_stereonet` 发布 `encoding: mono16`、`width: 640`、`height: 352`、`step: 1280`、`is_bigendian: 0`。
- **解法**：上板编码前先实查真实消息头；`parse_depth_grid()` 同时支持 `mono16`/`16UC1`/`32FC1` 与端序翻转。

### 坑 #4：Windows PowerShell 调 `ssh.exe` 的引号与 `$(...)` 提前展开坑
- **现象**：① 在 `ssh "..."` 的双引号内使用 `|`（例如 `grep -E "a|b"` 或 `pkill -f`）会被 Windows `ssh.exe` 截断拆包；② 在 PowerShell 双引号 `"bash -lc '... $(cat /tmp/x.pid) ...'"` 中，`$(...)` 会被本地 PowerShell 抢先求值报 `D:\tmp\x.pid 不存在`；③ `pkill -f` 可能连带杀掉当前 `bash -lc` SSH 会话自身。
- **解法**：复杂多步逻辑直接写 `.py`/`.sh` 脚本后 `scp` 上板执行，不用长串内嵌管道命令；需要清理远端进程时显式转义或只匹配唯一进程模式。

### 坑 #5：RDK X5 裸板长期满载运行 `DStereoV2.5_int16` 升温明显
- **现象**：刚点亮时板温约 `67°C`，连续跑数十分钟后 `sudo hrut_somstatus` 实测达 `DDR 77.9°C / BPU 77.6°C / CPU 76.5°C`（`bpu0 ratio=98%`）。
- **解法**：确保风扇正常转动；若长期挂机调联，可将 [rdkx5-gs130w-stereonet-bringup-sop.md](../../docs/modules/rdkx5-gs130w-stereonet-bringup-sop.md) 中的 `mipi_image_framerate:=25.0` 降至 `10.0` 以显著降热。

### 坑 #6：本地科学上网代理拦截局域网 `192.168.128.10`
- **现象**：Windows 开启 `127.0.0.1:7897` 代理后，若用同一个默认 HTTP 客户端既连板子又连 Gemini，局域网请求可能被代理转发失败或超时。
- **解法**：在 `pc_gemini_world_brain.py` 中硬隔离两个 `urllib.request.OpenerDirector`——`lan_opener` 使用 `ProxyHandler({})` 强制直连 RDK X5，`cloud_opener` 才自动挂接 `HTTPS_PROXY` 或 `127.0.0.1:7897`。

### 坑 #7：AI Studio API Key 免费层仅 20 次/天（与 Google AI Ultra 订阅不互通）
- **现象**：Cycle 2/5 已成功拿到 Gemini 4 对手掌/躯干的精确物理推演（`手掌@mid_center:0.15m`，`人员手臂@bot_left:0.17m`，`halt`），但第 6 轮即报 `HTTP 429: limit: 20 requests per day on Free Tier`。
- **根因**：AI Studio Developer API Key 配额按 Google Cloud Billing 计费层级算，不继承网页版/IDE 版 Google AI Ultra 会员权益；如果每隔 3 秒无差别轮询旗舰模型，2 分钟就打光每日 20 次免费额度。
- **解法**：① 调试与事件触发改用配额更高的 `--model gemini-3.5-flash-lite --thinking-level minimal --burst 1 --trigger-delta-m 0.20`；② 若要高频跑 `gemini-4-*`，需在 AI Studio 绑定 Cloud Billing（Tier 1）。

### 坑 #8：固定周期轮询云端 VLM 的 9.5s 尾延迟与代理读超时实证
- **现象**：`22:23:59` 实测中，Cycle 2/5 端到端往返耗时 **`9304.8ms`（4142 tokens）** 与 **`9638.0ms`（4800 tokens）**，Cycle 1/3/4 则在代理链路发生 30s 读超时；与此同时，Cycle 3/5 中本地 2D ZCBF 已在一瞬间给出 `vx=-0.374m/s` 后退躲避与 `min_h=-0.075` 不可行报警。
- **系统级结论（关键收获）**：这组真机数据直接证明了 **“端云异步分层架构”的绝对必要性**——云端大世界模型哪怕成功一次也要 9 秒、还有 50% 概率超时或 429；绝不能把底盘控制死等在云端上，必须由端侧（`LocalSafetyShield` + `2D ZCBF` + 即将接入的 `STM32H7` M7）承担毫秒级物理保底与事件触发调度。
