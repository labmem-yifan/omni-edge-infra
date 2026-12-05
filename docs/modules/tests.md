# P0 零依赖单元测试与验收门禁模块（`tests/`）

> **对应文件**：[test_p0_sandbox.py](file:///D:/Projects/omni-edge-infra/tests/test_p0_sandbox.py)（74 行，纯 Python 3.12 `unittest` 标准库）

---

## 一、模块定位

本模块是工程防崩铁律的**自动化回归守门员**：在每次修改 `protocol.json`、`gen_protocol.py` 或 `bench_ipc.py` 后，无需连接开发板或 Docker，1 秒内验证协议一致性、帧长上限、CRC 篡改拦截和通信/看门狗 SLO。

---

## 二、4 个测试用例逐条解析

文件内的 `P0SandboxTests` 类包含 4 个测试方法：

1. **`test_protocol_files_in_sync`**（第 28–33 行）
   - 读取 `docs/contracts/protocol.json`，在内存中调用 `gen_protocol.render_c_header()` 和 `render_python_codec()`；
   - 逐字符比对磁盘上现有的 `firmware-zephyr/include/omni_proto.h` 和 `edge-ros2/omni_gateway/proto.py`；
   - **防崩作用**：只要有人绕过生成器手改了 C 或 Python 协议文件（或改了 JSON 忘记运行 `gen_protocol.py`），测试立刻红灯报错。
2. **`test_frame_sizes_within_can_fd_mtu`**（第 35–37 行）
   - 断言 `CmdMotionHb`、`TlmChassisFast`、`TlmPowerHealth`、`SysMgmtReq` 的 `FRAME_SIZE <= CAN_MTU_BYTES (64)`。
3. **`test_roundtrip_and_crc_tamper_detection`**（第 39–57 行）
   - 构造包含负数速度（`vx_mm_s=-350`, `wz_mrad_s=120`）以及 `FsmState.ACTIVE` / `ExecMode.VLA` 的 `CmdMotionHb` 数据包，验证 `pack()` → `unpack()` 有符号整数与枚举往返无损；
   - 将打包后第 5 个字节（`corrupted[4] ^= 0xFF`）故意翻转篡改，断言 `CmdMotionHb.unpack()` 必须抛出 `ValueError`（验证 CRC16 校验生效）。
4. **`test_mock_harness_rtt_and_watchdog_slo`**（第 59–70 行）
   - 启动 `MockMCoreSimulator`，调用 `run_benchmark(sim, "mock", frames=50, rate_hz=100)`；
   - 断言 `report.slo_passed`、`report.watchdog_tripped`、`report.fault_cleared` 均为 `True`，且 `watchdog_trip_ms >= 180.0`（防止看门狗过早误触发）。

---

## 三、设计权衡（Design Trade-offs）

### Trade-off 1：纯 Python 标准库 `unittest` vs `pytest`
- **备选方案**：直接采用社区最流行的 `pytest`。
- **为何选 `unittest`**：坚守 P0 阶段**“零第三方依赖，装好 Python 3.12 即可直接运行”**原则，避免新手或新环境连测试都跑不起来还要先折腾虚拟环境和 `pip`。
- **付出代价**：失败 Diff 提示不如 `pytest` 直观，也缺少 `pytest` 参数化（`@pytest.mark.parametrize`）和简洁 Fixture 语法。
- **何时推翻**：进入 P2/P4 引入 FastAPI、MCAP 等外部 Python 包创建独立虚拟环境（`venv`）后，可按需切到 `pytest` 提升测试表达力（原有 `unittest.TestCase` 用例也可被 `pytest` 无缝兼容运行）。

### Trade-off 2：单测内重渲染全文比对（`test_protocol_files_in_sync`）vs 仅靠人工约定或 CI 覆盖生成
- **备选方案**：不写同步测试，只要求开发者改完 `protocol.json` 后记得运行 `gen_protocol.py`。
- **为何写进单元测试**：把 `AGENTS.md` 中的“禁止手改生成文件”铁律变成**机器自动拦截的红灯门禁**——只要手改了 `omni_proto.h` 或 `proto.py`（甚至只是换行符不对），1 秒内测试就会报错。
- **付出代价**：以后如果修改了 `tools/gen_protocol.py` 自身的注释或缩进排版，必须同步重新运行生成并提交双端生成文件。

### Trade-off 3：单测中的 Mock 集成只跑 50 帧（~1 秒完成）vs 跑上千帧长稳压测
- **备选方案**：在单元测试里直接跑 `frames=1000` 甚至长时间循环测试稳定性。
- **为何限制为 50 帧**：单测的核心价值是**毫秒/秒级快速反馈**（当前 4 个用例总计约 `1s` 跑完），让你每次小改动后都愿意顺手跑一遍，同时能完整覆盖“100Hz 建链 → 200ms 停跳触发 → `CLEAR_FAULT` 恢复”全周期；长稳抖动和极限压测交给独立触发的 `harness/bench_ipc.py` 命令承担。
- **付出代价**：50 帧短测无法暴露内存慢泄漏或长达数分钟的罕见尾部延迟尖峰。

---

## 四、运行方式与当前测试覆盖缺口

### 运行命令
```powershell
python -B -m unittest discover -s tests -v
```
*(说明：`-B` 禁止生成 `__pycache__` 字节码文件，保持仓库目录整洁。)*

### 当前已知覆盖缺口（待后续补齐）
- `test_frame_sizes_within_can_fd_mtu` 目前只列了 4 个帧类，尚未把第 5 个帧类 `SysMgmtRsp` 加入元组；
- 当前未覆盖 `firmware-zephyr/src/main.c` 的实际 C 编译检查与 `native_sim` 集成测试（需等 Mode B 启用后再纳入 CI/沙盒流程）。
