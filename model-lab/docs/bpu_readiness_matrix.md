# 端侧模型 BPU / TensorRT 可部署性静态评估矩阵

> 由 `model-lab/tools/bpu_readiness_analyzer.py` 基于各赛道网络结构自动计算生成。
> **约束基线**：`RDK X5` (`Sunrise 5 BPU bayes-e`, 10 TOPS INT8, `AI-Perception` 容器上限 `3072 MB`, 目标 `>= 15 Hz`)；`Orin Nano Super` (`33 TOPS dense INT8`, `102 GB/s`)。

| 赛道 | 模型及变体 | 参数量 | MACs | INT8权重(MB) | 预估容器RAM(MB) | `bayes-e` 原生算子率 | RDK X5 预估(ms / Hz) | Orin Nano Super 预估(ms / Hz) | 通过3GB & 15Hz门禁 |
| :--- | :--- | ---: | ---: | ---: | ---: | ---: | :---: | :---: | :---: |
| Track 1 (JEPA) | Fast-LeWM Spatial (Full) | 2,209,128 | 48,541,440 | 2.107 | 227.3 | 100% | 0.89ms / 1129.6Hz | 0.38ms / 2634.8Hz | PASS |
| Track 1 (JEPA) | Fast-LeWM Spatial (Pruned 50%) | 1,009,368 | 13,432,704 | 0.963 | 203.5 | 100% | 0.76ms / 1315.4Hz | 0.36ms / 2748.5Hz | PASS |
| Track 2 (Flow WM) | Shortcut Flow UNet (16-Step) | 1,619,971 | 5,738,070,016 | 1.545 | 265.1 | 77% | 26.99ms / 37.1Hz | 6.59ms / 151.7Hz | PASS |
| Track 2 (Flow WM) | Shortcut Flow UNet (1-Step Pruned) | 406,531 | 93,331,456 | 0.388 | 241.8 | 77% | 1.47ms / 678.1Hz | 0.37ms / 2731.0Hz | PASS |
| Track 3 (LeRobot) | Edge ACT + FLARE (Pruned 50% QAT) | 538,402 | 31,101,312 | 0.513 | 223.3 | 94% | 0.99ms / 1012.0Hz | 0.36ms / 2769.6Hz | PASS |
| Track 3 (LeRobot) | SmolVLA-450M Reference | 427,739,456 | 283,283,394,560 | 407.924 | 2264.9 | 43% | 680.72ms / 1.5Hz | 52.55ms / 19.0Hz | WARN/OVER |
| Track 4 (Dreamer->Actor) | Dreamer-Distilled Tiny Edge Actor | 64,978 | 10,663,616 | 0.062 | 151.7 | 100% | 0.69ms / 1456.8Hz | 0.35ms / 2820.3Hz | PASS |
| Track 5 (Ego RGB-D+CBF) | Ego RGB-D Policy (4ch Pruned) | 74,796 | 3,086,336 | 0.071 | 180.6 | 100% | 0.67ms / 1501.3Hz | 0.35ms / 2840.8Hz | PASS |

## 编译器风险与算子告警明细

- **Shortcut Flow UNet (16-Step)**: ConvTranspose2d 在部分 BPU 版本可能拆分为填充+Conv，建议检查 hb_perf
- **Shortcut Flow UNet (1-Step Pruned)**: ConvTranspose2d 在部分 BPU 版本可能拆分为填充+Conv，建议检查 hb_perf
- **Edge ACT + FLARE (Pruned 50% QAT)**: MultiHeadAttention 需固定序列长度，避免动态 Shape 触发 CPU 回退
- **SmolVLA-450M Reference**: LayerNorm 会展开为 ReduceMean+Sub+Pow+Div，注意静态化对齐；MultiHeadAttention 需固定序列长度，避免动态 Shape 触发 CPU 回退；GELU 存在 INT8 激活长尾异常值风险，建议做 QAT 校准或换 ReLU/SiLU；RDK X5 预估帧率 1.5 Hz 低于 15 Hz 端侧控制目标
