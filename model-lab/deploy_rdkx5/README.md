# RDK X5 (`Sunrise 5 / bayes-e`) OpenExplorer 编译与上机体检指南

> **最重要硬件防错提醒**：
> - **`RDK X5` 必须指定 `march: bayes-e`**，产物后缀为 **`.bin`**（板端用 `hbm_runtime` / `hbDNN` 加载）；
> - **切勿错选 `nash-e`**（属于 RDK S100 / 征程系列）或生成 `.hbm`；切勿使用老版 RDK X3 的 `bernoulli2`。

---

## 一、x86 主机 OpenExplorer Docker 离线体检 4 步流（无需板子即可先查！）

```bash
# 1. 图简化（折叠多余常量与静态形状节点）
onnxsim track4_tiny_actor_static.onnx track4_tiny_actor_sim.onnx

# 2. 算子兼容性检查（确认全部落入 BPU bayes-e 白名单，无致命 CPU 回退）
hb_mapper checker --model-type onnx --march bayes-e --model track4_tiny_actor_sim.onnx

# 3. INT8 量化与编译生成 .bin 模型
hb_mapper makertbin --model-type onnx --config tiny_actor_bayese.yaml

# 4. 离线性能与带宽评估（查看预估 FPS、单帧延迟、DDR 读写量与算子切分图）
hb_perf out_tiny_actor_bayese/track4_tiny_actor_bayese.bin
```

---

## 二、板端 `RDK X5` (`AI-Perception` 容器) 推理模板

将生成的 `*.bin` 拷入 `RDK X5` 的 `/userdata/omni_models/` 后，即可在 `AI-Perception` 容器内按以下最小方式加载：

```python
import numpy as np
from hbm_runtime import HB_HBMRuntime  # D-Robotics RDK X5 板端官方轻量 Python 推理接口

rt = HB_HBMRuntime("/userdata/omni_models/track4_tiny_actor_bayese.bin")
model_name = rt.model_names[0]
print("Inputs:", rt.input_names[model_name], "Outputs:", rt.output_names[model_name])

# 输入需与 yaml 的 input_type_rt / input_shape 严格对齐
dummy_img = np.zeros((1, 3, 112, 112), dtype=np.uint8)
outputs = rt.run({rt.input_names[model_name][0]: dummy_img})
action = next(iter(outputs.values()))  # -> [vx, wz]，随后送入 RT-Gateway LocalSafetyShield 裁剪！
```

---

## 三、`hb_mapper` 常见报错速查与反查策略

| 常见现象 | 根因 | 解决策略 |
| :--- | :--- | :--- |
| **`checker` 提示某算子 Fallback 到 CPU** | 使用了 `GRU`、动态 `Reshape` 或非标准 `Opset` 算子 | 回到 PyTorch 改用纯 `Conv2d/Linear/ReLU`，导出时固定 `opset_version=11, dynamo=False` |
| **端到端延迟远高于 `hb_perf` BPU 预估** | 中间夹了 CPU 算子导致频繁 **BPU → DDR → CPU → DDR → BPU** 拷贝 | 检查 `checker` 输出的分段图，把夹在中间的激活/归一化换成 BPU 原生等价算子 |
| **INT8 量化后连续动作 `(vx, wz)` 抖动大** | 纯 PTQ 未对齐连续回归尾部分布或使用了无边界激活（如 `GELU`） | 在 Track 3 中开启 STE QDQ 或切换地瓜官方 `horizon_plugin_pytorch` QAT 微调 10~20% 轮次 |
