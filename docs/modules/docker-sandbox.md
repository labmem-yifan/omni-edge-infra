# Docker 沙盒与虚拟 CAN 环境模块（`docker/`）

> **对应文件**：
> - 虚拟 CAN 初始化脚本：[setup_vcan.sh](file:///D:/Projects/omni-edge-infra/docker/setup_vcan.sh)（11 行）
> - Zephyr 仿真镜像构建：[Dockerfile.zephyr](file:///D:/Projects/omni-edge-infra/docker/Dockerfile.zephyr)（8 行）
> - ROS 2 + Harness 镜像构建：[Dockerfile.ros2](file:///D:/Projects/omni-edge-infra/docker/Dockerfile.ros2)（16 行）
> - 双容器编排文件：[docker-compose.sandbox.yml](file:///D:/Projects/omni-edge-infra/docker/docker-compose.sandbox.yml)（20 行）

---

## 一、模块定位与现状

本模块用于支撑 **Mode B（Linux `vcan0` + Zephyr `native_sim` + ROS 2 Humble 容器化联调）**。目前 4 个配置文件已按骨架写好，因为你的 Windows 本机尚未安装 WSL2 与 Docker Desktop，**该模块目前尚未在真实 Docker 环境中实际构建运行**，属于“配置就绪待激活”状态。

---

## 二、逐文件拆解

### 1. [setup_vcan.sh](file:///D:/Projects/omni-edge-infra/docker/setup_vcan.sh)：Linux 虚拟 CAN-FD 网卡脚本
- 运行 `sudo modprobe vcan` 加载 Linux 内核虚拟 CAN 驱动；
- 若 `vcan0` 不存在则 `ip link add dev vcan0 type vcan`；
- **关键参数 `sudo ip link set dev vcan0 mtu 72`**：传统 CAN 2.0 网卡 MTU 为 `16`（8B 头 + 8B 数据），**只有设为 `72`（8B 头 + 64B 数据）Linux SocketCAN 才允许收发 CAN-FD 帧**；
- 拉起网卡并打印详情。

### 2. [Dockerfile.zephyr](file:///D:/Projects/omni-edge-infra/docker/Dockerfile.zephyr)：M 核仿真容器
- 基于官方镜像 `ghcr.io/zephyrproject-rtos/zephyr-build:latest`，将 `firmware-zephyr/` 拷入 `/workspace/firmware-zephyr`。
- **注意现状**：当前 `CMD` 仅打印提示信息并 `tail -f /dev/null` 挂起待命；容器镜像内尚未预拉 Zephyr 源码树（`west init` / `west update` 体积较大且依赖网络），进入 Mode B 联调时需在容器内手动执行注释中的 `west init -l /workspace/firmware-zephyr && west update && west build -b native_sim /workspace/firmware-zephyr` 后再启动生成的 `zephyr.exe` 仿真进程。

### 3. [Dockerfile.ros2](file:///D:/Projects/omni-edge-infra/docker/Dockerfile.ros2)：A 核 ROS 2 + Harness 容器
- 基于 `ros:humble-ros-base`；
- 安装 `python3-pip`、`can-utils`（提供 `candump` / `cansend` 抓包工具）和 `iproute2`；
- 拷贝 `edge-ros2/`、`harness/`、`docs/`、`tools/`，设置 `PYTHONPATH=/workspace/edge-ros2`；
- 默认执行 `python3 harness/bench_ipc.py --transport socketcan --iface vcan0`。

### 4. [docker-compose.sandbox.yml](file:///D:/Projects/omni-edge-infra/docker/docker-compose.sandbox.yml)：双容器协同编排
- 定义 `zephyr-sim` 与 `ros2-harness` 两个服务；
- 均使用 **`network_mode: host`**：使两个容器直接共享宿主机网络命名空间里的 `vcan0` SocketCAN 接口；
- 为 `zephyr-sim` 添加 `cap_add: [NET_ADMIN]` 权限以允许操作底层网络/CAN 设备；
- `ros2-harness` 通过 `depends_on: [zephyr-sim]` 启动后自动向 `vcan0` 发送 300 帧 100Hz 压测流。

---

## 三、设计权衡（Design Trade-offs）

### Trade-off 1：`network_mode: host` 共享宿主机 `vcan0` vs Bridge 网络 + TCP/UDP CAN 隧道
- **备选方案**：Docker 默认 bridge 网络，容器内通过 `cannelloni` / `socketcand` 把 CAN 帧封进 UDP/TCP 跨容器转发。
- **为何选 `network_mode: host`**：两边的程序直接通过标准 Linux `SocketCAN` 接口名 `vcan0` 收发帧，**代码路径与未来 RDK X5 实机操作 `can0` 100% 一致**，没有任何用户态隧道引入的额外延迟与配置噪音。
- **付出代价**：① 容器间暂时放弃了网络命名空间隔离（在 P0 沙盒中可接受，到 P2/P3 真机端需配合防火墙或 IPC 边界治理）；② 强依赖宿主机/WSL2 内核必须加载 `vcan` 模块，一旦 WSL2 默认内核缺该模块就会卡住启动。
- **何时推翻**：如果本机 WSL2 确认无 `vcan` 模块且不想重编 WSL2 内核，可作为备选在 Compose 中切换为“特权容器内自建网络或用户态虚拟总线桥”。

### Trade-off 2：轻量构建镜像（容器内按需 `west update`）vs 把完整 Zephyr SDK + 源码树打包进镜像
- **备选方案**：写一个大 Dockerfile 在 `docker build` 时就把几 GB 的 Zephyr 源码树全部拉死在镜像层里。
- **为何选轻量镜像**：避免第一次 `docker compose up --build` 就因为跨国拉取数 GB Zephyr 仓库超时失败，保持仓库构建脚本干净可控。
- **付出代价**：目前尚未做到“一条 `docker compose up` 全自动编完并跑出 `native_sim`”，首次启用 Mode B 时需要按 `Dockerfile.zephyr` 注释在容器内初始化 `west` 工作树（建议后续配合持久化 Docker Volume 缓存 `/workspace/zephyrproject`，避免重复下载）。

### Trade-off 3：拆分 `zephyr-sim` 与 `ros2-harness` 双容器 vs 全部塞进单容器
- **备选方案**：用一个既装 ROS 2 又装 Zephyr SDK 的超级容器跑完 Mode B。
- **为何拆双容器**：从第一天起就把 **Domain A（M 核固件环境）** 与 **Domain B（A 核 ROS 2/Python 环境）** 的工具链、依赖库和运行生命周期彻底隔离，防止未来在 RDK X5 上因为工具链版本冲突污染运行环境。
- **付出代价**：多了一层 Compose 编排与进程启动就绪顺序管理（例如当前 `depends_on` 只管启动先后，不代表 `zephyr-sim` 已编译并就绪监听 `vcan0`，后续需要加健康检查）。

---

## 四、后续启用 Mode B 的前置条件与已知坑位

1. **前置条件**：在 Windows 安装 **WSL2（Ubuntu 22.04）** 与 **Docker Desktop**（开启 WSL 2 engine 与 Ubuntu 集成）。
2. **WSL2 内核 `vcan` 模块坑位预警**：Windows 默认自带的 WSL2 Linux 内核有时默认未开启 `CONFIG_CAN_VCAN` 模块（执行 `sudo modprobe vcan` 会报 `Module vcan not found`）。若届时遇到该情况，常见解法有两种：一是按微软官方指南编译开启 `CONFIG_CAN` + `CONFIG_CAN_VCAN` 的定制 WSL2 内核，二是在支持 `vcan` 的 Linux 虚拟机/容器内核中运行。
3. **当前容器未配置 `cgroups` 绑核/限内存**：`cpuset` 与 `--memory=3g` 等三容器硬隔离参数属于 P2/P3 真机与 RDK X5 阶段工作，当前 P0 沙盒 Compose 文件保持最简。
