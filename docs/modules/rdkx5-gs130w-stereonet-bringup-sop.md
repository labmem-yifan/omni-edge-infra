# `RDK X5` + `GS130W` 双目与 `hobot_stereonet` BPU 深度可复刻操作与排障 SOP

> **归属里程碑**：`M2` 前置硬件点亮（[case-03-m2-bpu-isolation-plan.md](../profiling/case-03-m2-bpu-isolation-plan.md)）  
> **实操日期**：`2026-12-15`  
> **适用对象**：从零接通 `D-Robotics RDK X5 (8GB)` 与 `RDK Stereo Camera GS130W`（`SC132GS` 双目全局快门）并拉起 BPU 实时立体深度的全部真实指令、现场排障根因与复刻检查表。

---

## 一、物理接线规范与防错红线

1. **严禁带电插拔**：操作任意 MIPI 排线前必须彻底拔掉 `RDK X5` `5V/5A` 电源并等待 `5~10s`；平放板卡时底部严禁垫防静电袋或散落金属螺丝。
2. **板载接口映射表与排线两头方向（型号 `UCO-C067-22PIN-ZJB-0`）**：
   - 两根排线完全同型，不区分左右线；每根线 **`CAM`** 端接 `GS130W`，**`RDK_X5`** 端接 `RDK X5`；
   - **RDK X5 物理丝印 → I2C 总线硬映射（排障必查）**：
     - **`CAM1`**（靠近网口侧）=`mipi_host0` → **`i2c-6`**（`341d0000.i2c`，`GPIO 353`）→ 实测扫出 **`0x33` + `0x50`（EEPROM）**；
     - **`CAM2`**（远离网口侧）=`mipi_host2` → **`i2c-4`**（`340f0000.i2c`，`GPIO 351`）→ 实测扫出 **`0x32`**。
3. **金手指（触点）朝向**：
   - **`GS130W` 相机板端**：掀开白座子下方黑色小翻盖（约 90°），按地瓜官方《RDK 双目摄像头用户手册（GS130W）》要求，将排线 **`CAM` 白字与金属触点面朝上（背离黑色 PCB 板）** 水平插到底（插入深度约 `3mm` 属正常），再压平黑翻盖扣紧。
   - **散热框提醒**：若安装排线后原装黑色金属散热框架边缘顶压 FPC 排线，调试阶段**不要强塞回金属壳**，裸板平置于绝缘桌面散热即可（`44~47°C` 远低于 `80°C` 节流线）。

---

## 二、远程登录与板端环境基线体检（真实执行指令）

### 1. 免密 SSH 连板
```powershell
ssh -o BatchMode=yes -o ConnectTimeout=8 sunrise@192.168.128.10
```

### 2. SoC 温度、BPU 频率、I2C 总线映射与 TROS 安装体检
```bash
# 查看温度与 BPU/CPU/DDR 频率（2026-12-15 空载实测：DDR 45.0C, BPU 44.0C, CPU 44.0C, bpu0=1000MHz, ddr=4266MHz）
hrut_somstatus | head -n 25

# 查看 I2C 控制器与物理总线编号映射（实测：i2c-4 -> 340f0000.i2c, i2c-6 -> 341d0000.i2c）
ls -l /sys/bus/i2c/devices/

# 确认已安装的双目 BPU 深度、MIPI 与 Websocket 启动文件
source /opt/tros/humble/setup.bash
ls /opt/tros/humble/share/hobot_stereonet/launch/
ls /opt/tros/humble/share/mipi_cam/launch/
ls /opt/tros/humble/share/websocket/launch/
```

*(若新刷系统缺少上述包，使用以下指令补装：)*
```bash
sudo apt update && sudo apt install -y tros-humble-mipi-cam tros-humble-hobot-stereonet tros-humble-websocket
```

---

## 三、2026-12-15 现场真实排障实录（全部命令与改动留痕）

### 排障 #1：`spdlog::spdlog_ex` `/userdata/.roslog` 无写权限（已永久修复）
- **复现指令**：
  ```bash
  source /opt/tros/humble/setup.bash
  ros2 launch hobot_stereonet stereonet_model_web_visual_v2.5_int16.launch.py
  ```
- **实测报错**：`stereonet_model_node`、`mipi_cam`、`hobot_codec_republish`、`websocket` 四个节点全部以 `exit code -6` 崩溃：
  ```text
  terminate called after throwing an instance of 'spdlog::spdlog_ex'
    what():  Failed opening file /userdata/.roslog/mipi_cam_5856_1797341407737.log for writing: Permission denied
  ```
- **根因定位**：`/opt/tros/humble/share/hobot_stereonet/launch/stereonet_model_web_visual.launch.py` 第 28 行硬编码了 `os.environ['ROS_LOG_DIR'] = '/userdata/.roslog'`，而 `sunrise` 用户对该路径无创建/写入权限。
- **已在 `RDK X5` 上落盘执行的修复命令（永久生效）**：
  ```bash
  sudo mkdir -p /userdata/.roslog
  sudo chown -R sunrise:sunrise /userdata/.roslog
  ```
- **修复后验真结果**：
  - `StereoNetNode` 成功加载 BPU 模型 **`/opt/tros/humble/share/hobot_stereonet/config/DStereoV2.5_int16.bin`**（模型名 `DStereo_V2.5_cu128_640_352_192`，`640x352 NV12` 输入，`BPU Platform Version 1.3.6`，`DNN Runtime 1.24.5`）；
  - 17 个 ROS 2 Topic 成功注册（含 `/StereoNetNode/stereonet_depth`、`/StereoNetNode/stereonet_pointcloud2`、`/StereoNetNode/stereonet_visual`、`/image_combine_raw`）；
  - 内置 `nginx` 成功监听 `0.0.0.0:8000`（注：`nginx` 控制台有 `./logs/error.log` 告警但不影响 `8000` 端口监听）。

### 排障 #2：`mipi_cam` 初始化失败定位（2026-12-15 实测演进：`i2c-6` 已通，`i2c-4` 待复检）
- **现场排查指令**：
  ```bash
  # 查看两路相机 I2C 总线实际挂接地址（比对 i2c-4 与 i2c-6）
  sudo i2cdetect -y -r 4
  sudo i2cdetect -y -r 6

  # 查看最新一条 mipi_cam 详细日志与内核相机日志
  ls -t /userdata/.roslog/mipi_cam_*.log | head -n 1 | xargs tail -n 60
  dmesg | grep -i -e i2c -e mipi -e sc132 -e cam | tail -n 20
  ```
- **实测演变证据**：
  1. **首次插反时**：`dmesg` 两路同时报 `i2c_designware 341d0000.i2c: controller timed out` 与 `340f0000.i2c: controller timed out`。
  2. **21:39 翻正排线重测后（重大进展）**：`i2c-6`（`341d0000.i2c`）**已成功扫出 `0x33`（SC132GS 传感器）与 `0x50`（GS130W 标定 EEPROM）**！但 **`i2c-4`（`340f0000.i2c`）仍全为 `--`**，因此 `mipi_cam` 双目节点报 `[mipi_cam]: [init]->cap capture init failture.` 退出。
- **根因判定**：通往 `i2c-6` 的那一根排线（相机端+主板端）已完全插对且硬件正常；另一根通往 `i2c-4` 的排线存在单边金手指朝向不一致、未插到底或卡扣未压紧。
- **上次清理指令**：在排查前曾执行 `sudo killall nginx 2>/dev/null || true` 清理 `8000` 端口占用。

### 排障 #3（关键破案）：必须传 `mipi_rotation:=90.0` + component 版 + `mipi_channel:=0/2`
- **现象 1**：直接跑非 component 的 `stereonet_model_web_visual_v2.5_int16.launch.py` 时，虽然 `mipi_cam` 启动并读出双目图像，但 `StereoNetNode` 持续报错 `Haven't received any camera info from topic /image_combine_raw/right/camera_info`，且打印 `fx=0, fy=0, baseline=nan`！
  - **现场取证**：用 `ros2 topic echo --once /image_combine_raw/right/camera_info` 查出出厂 `EEPROM` 参数矩阵默认旋转 90°（`P[0]=0, P[1]=880.1, P[7]=70394.7`），而普通 launch 未向 `mipi_cam` 传递旋转参数，导致 `fx/fy=0, baseline=nan`。
  - **解决**：参照 `/opt/tros/humble/share/hobot_stereonet/script/evb/run_live.sh`，改用支持参数透传的 **`stereonet_model_web_visual_component.launch.py`**，并传入 **`mipi_rotation:=90.0 mipi_lpwm_enable:=True mipi_image_width:=640 mipi_image_height:=352 mipi_image_framerate:=25.0`**；立刻正确解出内参 `fx=248.91, fy=161.06, baseline=0.079985 m, HFOV=104.245°, VFOV=95.0755°`。
- **现象 2**：紧接着日志提示 `top is not left image, please swap the mipi cables, or set the mipi_channel and mipi_channel2 parameters.`。
  - **解决（免拆机零物理改动）**：加上 **`mipi_channel:=0 mipi_channel2:=2`** 对调软通道后报错完全消失！

---

## 四、已验证一键启动与验活清单（自行复刻 100% 照抄即可）

### 1. 启动前清理残留进程（避免 `8000` 端口冲突或容器残余占用）
```bash
sudo killall -9 stereonet_model_node mipi_cam hobot_codec_republish websocket component_container component_container_mt component_container_isolated nginx 2>/dev/null || true
```

### 2. 前台调试启动（完整已验证参数，`Ctrl+C` 退出）
```bash
source /opt/tros/humble/setup.bash
ros2 launch hobot_stereonet stereonet_model_web_visual_component.launch.py \
  stereonet_model_file_path:=/opt/tros/humble/share/hobot_stereonet/config/DStereoV2.5_int16.bin \
  mipi_rotation:=90.0 mipi_lpwm_enable:=True \
  mipi_image_width:=640 mipi_image_height:=352 mipi_image_framerate:=25.0 \
  mipi_channel:=0 mipi_channel2:=2
```

*(后台守护运行版本：)*
```bash
source /opt/tros/humble/setup.bash
nohup ros2 launch hobot_stereonet stereonet_model_web_visual_component.launch.py \
  stereonet_model_file_path:=/opt/tros/humble/share/hobot_stereonet/config/DStereoV2.5_int16.bin \
  mipi_rotation:=90.0 mipi_lpwm_enable:=True \
  mipi_image_width:=640 mipi_image_height:=352 mipi_image_framerate:=25.0 \
  mipi_channel:=0 mipi_channel2:=2 > /tmp/stereonet.log 2>&1 < /dev/null &
```

### 3. 验活 4 件套与实测结果记录（2026-12-15 21:56 实测）
```bash
source /opt/tros/humble/setup.bash
tail -n 35 /tmp/stereonet.log
timeout 6 ros2 topic hz /StereoNetNode/stereonet_depth
ss -tlnp | grep 8000
hrut_somstatus | head -n 25
```

- 浏览器访问：**`http://192.168.128.10:8000`**

| 验证项目 | 预期判据 | 2026-12-15 真机实测结果 |
| :--- | :--- | :---: |
| **`i2c-4` / `i2c-6` 探测** | 两路传感器与标定芯片均在线 | **`i2c-4: 0x32` (`CAM2`) / `i2c-6: 0x33 + 0x50` (`CAM1`)** |
| **内参 / 基线 / 视场角** | 水平基线与焦距合法 | **`fx=248.91, fy=161.06, baseline=0.079985m, HFOV=104.245°, VFOV=95.0755°`** |
| **`/StereoNetNode/stereonet_depth` 帧率** | 稳定实时出帧 | **`15.557 Hz` (`min 0.063s / max 0.066s / std dev 0.79ms`)** |
| **`hrut_somstatus` BPU 占用与温升** | `bpu0 ratio > 0`，温度可控 | **`bpu0: 1000 MHz, ratio=100%`；裸板 `DDR 67.0°C / BPU 66.8°C / CPU 65.7°C`** |
| **8000 端口 Web 实时深度图** | 零 `top is not left` 报错，`0.0.0.0:8000` 监听正常 | **已就绪 (`nginx` LISTEN `0.0.0.0:8000`)** |

> **散热提醒**：当前无风扇/无金属外框裸板满载 `DStereoV2.5_int16`（BPU 100%）稳态温度约 `67°C`（仍低于 `80°C` 节流线 `13°C`）；若长期挂机压测或叠加上层容器，建议将官方小风扇装回（只避开排线夹缝或加塑料增高柱即可），或在 `M2` 压测时切 `v2.4_int8` 降热。

---

## 五、设计权衡（Design Trade-offs）

1. **修复 `/userdata/.roslog` 目录属主 vs 每次 `sudo` 跑 ROS 2**：
   - **备选方案**：直接 `sudo -E ros2 launch ...` 强制用 root 权限写 `/userdata/.roslog`。
   - **为何选给 `/userdata/.roslog` 赋 `sunrise` 属主**：用普通用户跑 `ROS 2` 能保证后续与 Docker 非特权容器、`/tmp` 共享及普通用户 Python 桥接脚本保持同一 UID，避免生成大量 root 属主日志和 FastDDS 共享内存锁文件污染，导致后续非 root 节点订阅失败。
   - **付出代价**：需要在目标机执行一次带 `sudo` 的目录初始化命令。
   - **推翻条件**：若后续整体迁入独立只读根目录或全容器化部署，则应直接在启动 `compose` 中通过挂载卷或覆盖 `ROS_LOG_DIR=/tmp/roslog` 替代宿主机 `/userdata/.roslog`。
2. **首选 `v2.5_int16` (`DStereoV2.5_int16.bin`) vs `v2.4_int8`**：
   - **备选方案**：`stereonet_model_web_visual_v2.4_int8.launch.py`（8-bit 量化帧率更高）。
   - **选择原因**：当前优先打通“真实物理距离喂给世界模型与 2D CBF 安全护栏”，`int16` 在室内近场物体边缘与平滑度上显著少噪点，降低误刹车概率。
   - **付出代价**：BPU 单帧耗时和功耗略高于 `int8` 模型。
   - **推翻条件**：若后续 `M2` 实测满载情况下 `v2.5_int16` 帧率低于 `15Hz` 控制门限或挤占其它 BPU 自训模型算力时，立即切换至 `stereonet_model_web_visual_v2.4_int8.launch.py`。
