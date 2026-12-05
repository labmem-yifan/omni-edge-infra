# `omni-edge-infra` — P0 沙盒工程骨架

面向端-边异构机器人（**M-core Zephyr RTOS ↔ A-core Linux / ROS 2 + NPU**）的软件定义与 AI-Native 基础设施工程。

## 目录结构

```text
omni-edge-infra/
├── docs/
│   ├── adr/                      # 架构决策记录 (ADR)
│   └── contracts/protocol.json   # 唯一真理源 CAN-FD 协议契约
├── tools/gen_protocol.py         # 双端 C / Python 协议代码生成器
├── firmware-zephyr/              # M-core 固件 (Zephyr RTOS + Zbus + MCUboot 配置)
├── edge-ros2/                    # A-core 网关与双端编解码包
├── docker/                       # 沙盒容器定义 (vcan0 + Zephyr native_sim + ROS 2)
├── harness/                      # AI-Native 压测与 SLO 评测脚手架
└── tests/                        # P0 零依赖本地单元测试
```

## 快速起步

### Mode A：本地纯 Python P0 沙盒验证（无需 Docker / 硬件，立即运行）

```bash
python tools/gen_protocol.py
python -m unittest discover -s tests -v
python harness/bench_ipc.py --transport mock --frames 200 --rate-hz 100
```

### Mode B：完整 Linux Docker 沙盒（需先安装 WSL2 + Docker Desktop）

1. 在 WSL2 Ubuntu 中加载虚拟 CAN 模块：
   ```bash
   sudo bash docker/setup_vcan.sh
   ```
2. 启动双核仿真容器：
   ```bash
   docker compose -f docker/docker-compose.sandbox.yml up --build
   ```
3. 在 Harness 容器内对真实 `vcan0` 跑 100Hz RTT 与 200ms 看门狗测试：
   ```bash
   python harness/bench_ipc.py --transport socketcan --iface vcan0 --frames 500 --rate-hz 100
   ```
