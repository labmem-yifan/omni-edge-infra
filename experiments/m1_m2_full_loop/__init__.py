"""M1+M2 全链路真机闭环桥接与旁路黑匣子实验包（纯 Python 标准库，兼容 Python 3.10+）。

包含组件：
  - canfd_vision_bridge: 100Hz RTGatewayCore + SocketCAN CAN-FD + :8090 后台视觉轮询桥接；
  - ops_blackbox_sidecar: 隔离于 Container 3 的旁路黑匣子监听与 SAFE_STOP 原子落盘器；
  - setup_can0_rdkx5.sh / run_policy_xy_demo.sh: RDK X5 CAN-FD 配置与 Policy X/Y 实机演练脚本。
"""
