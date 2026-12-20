"""P1.2 Body Adapter 4 函数安全铁笼测试：静态禁令门禁 + 真实 GCC C11 编译执行测试。"""

from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(ROOT / "tools"))

import check_all  # noqa: E402

_C11_TEST_DRIVER = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "body_adapter.h"

extern void omni_tentacle_sim_reset(void);
extern void omni_tentacle_sim_inject_faults(uint16_t load_pm, int16_t temp_dc, int apply_rc, int read_rc);
extern bool omni_tentacle_sim_torque_enabled(void);
extern uint32_t omni_tentacle_sim_estop_count(void);
extern uint32_t omni_tentacle_sim_apply_count(void);
extern omni_body_adapter_ops_t omni_tentacle_sim_ops(void);

static int bad_init_dof(omni_body_manifest_t *out)
{
    memset(out, 0, sizeof(*out));
    out->dof_count = 17U;
    return 0;
}

static int bad_init_range(omni_body_manifest_t *out)
{
    memset(out, 0, sizeof(*out));
    out->dof_count = 2U;
    out->cmd_min[0] = 500;
    out->cmd_max[0] = 100;
    out->max_delta_per_tick[0] = 50;
    out->cmd_min[1] = 0;
    out->cmd_max[1] = 100;
    out->max_delta_per_tick[1] = 50;
    return 0;
}

static int dummy_apply(const int16_t safe_vec[], uint8_t dof)
{
    (void)safe_vec;
    (void)dof;
    return 0;
}

static int dummy_read(omni_body_state_t *s, uint8_t dof)
{
    (void)dof;
    memset(s, 0, sizeof(*s));
    return 0;
}

static void dummy_estop(void) {}

int main(void)
{
    /* 1. 版本区间 + 同次版本 wire_hash C11 边界校验 */
    assert(omni_proto_version_compatible(OMNI_PROTO_MAJOR, OMNI_PROTO_MINOR, OMNI_PROTO_MIN_COMPAT_MINOR, OMNI_PROTO_WIRE_HASH));
    assert(omni_proto_version_compatible(OMNI_PROTO_MAJOR, 1U, 1U, 0xDEADBEEFU));
    assert(!omni_proto_version_compatible((uint8_t)(OMNI_PROTO_MAJOR + 1U), OMNI_PROTO_MINOR, OMNI_PROTO_MIN_COMPAT_MINOR, OMNI_PROTO_WIRE_HASH));
    assert(!omni_proto_version_compatible(OMNI_PROTO_MAJOR, 0U, 0U, OMNI_PROTO_WIRE_HASH));
    assert(!omni_proto_version_compatible(OMNI_PROTO_MAJOR, OMNI_PROTO_MINOR, OMNI_PROTO_MIN_COMPAT_MINOR, OMNI_PROTO_WIRE_HASH ^ 1U));

    /* 2. 非法 BodyManifest 必须在 init 阶段直接拒绝 */
    omni_safety_cage_t cage;
    omni_body_adapter_ops_t bad_ops = {
        .body_init = bad_init_dof,
        .body_apply_cmd = dummy_apply,
        .body_read_state = dummy_read,
        .body_emergency_stop = dummy_estop,
    };
    assert(omni_cage_init(&cage, &bad_ops) < 0);
    bad_ops.body_init = bad_init_range;
    assert(omni_cage_init(&cage, &bad_ops) < 0);

    /* 3. 合法 4-DOF 触手：上下限裁剪 + 单拍限速 + 尾通道归零 */
    omni_tentacle_sim_reset();
    omni_body_adapter_ops_t sim_ops = omni_tentacle_sim_ops();
    assert(omni_cage_init(&cage, &sim_ops) == 0);

    int16_t raw[OMNI_MAX_DOF] = {0};
    int16_t safe[OMNI_MAX_DOF] = {0};
    omni_body_state_t state;
    raw[0] = 9999;   /* 越上界 -> 裁剪 4095，限速 2048 + 120 = 2168 */
    raw[1] = -500;   /* 越下界 -> 裁剪 0，限速 2048 - 120 = 1928 */
    raw[2] = 2048;
    raw[3] = 2100;
    raw[7] = 1234;   /* 越界尾通道必须清零 */

    uint16_t veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 4U, safe, &state);
    assert(veto == 0U);
    assert(safe[0] == 2168);
    assert(safe[1] == 1928);
    assert(safe[2] == 2048);
    assert(safe[3] == 2100);
    for (size_t i = 4U; i < OMNI_MAX_DOF; ++i) {
        assert(safe[i] == 0);
    }
    assert(omni_tentacle_sim_torque_enabled());
    assert(omni_tentacle_sim_apply_count() == 1U);

    /* 4. 全部 6 类故障/异常路径：旁路 ESTOP + 软卸力 + 锁存直到显式清除 */
    /* 4a. 未完成版本握手 */
    veto = omni_cage_step(&cage, false, true, OMNI_FSM_STATE_ACTIVE, raw, 4U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_VERSION_MISMATCH) != 0U);
    assert(!omni_tentacle_sim_torque_enabled());
    omni_cage_clear_latched_veto(&cage);

    /* 4b. DOF 不匹配 */
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 6U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_DOF_MISMATCH) != 0U);
    omni_cage_clear_latched_veto(&cage);

    /* 4c. 看门狗超时 */
    veto = omni_cage_step(&cage, true, false, OMNI_FSM_STATE_ACTIVE, raw, 4U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT) != 0U);
    omni_cage_clear_latched_veto(&cage);

    /* 4d. 触手拉绳过载 */
    omni_tentacle_sim_inject_faults(900U, 320, 0, 0);
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 4U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_TENDON_OVERLOAD) != 0U);
    assert((state.event_flags & OMNI_EVENT_FLAG_CONTACT_DETECTED) != 0U);
    /* 锁存检验：即使负载恢复正常，不清锁存也必须拒绝输出并持续停机 */
    omni_tentacle_sim_inject_faults(100U, 320, 0, 0);
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 4U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_TENDON_OVERLOAD) != 0U);
    assert(omni_tentacle_sim_apply_count() == 1U);
    omni_cage_clear_latched_veto(&cage);

    /* 4e. 舵机过温 */
    omni_tentacle_sim_inject_faults(100U, 680, 0, 0);
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 4U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_SERVO_OVERTEMP) != 0U);
    omni_cage_clear_latched_veto(&cage);

    /* 4f. body_apply_cmd 硬件返回错误 */
    omni_tentacle_sim_inject_faults(100U, 320, -5, 0);
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 4U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_ESTOP_HW) != 0U);
    assert(!omni_tentacle_sim_torque_enabled());
    assert(safe[0] == 0 && safe[1] == 0);
    assert(omni_tentacle_sim_estop_count() >= 6U);

    puts("C11_SAFETY_CAGE_OK");
    return 0;
}
"""


class BodyAdapterSafetyCageTests(unittest.TestCase):
    def test_static_gate_passes_repo_and_blocks_all_forbidden_patterns(self) -> None:
        ok, msg = check_all.check_body_adapter_safety_cage(ROOT)
        self.assertTrue(ok, msg)

        cases = [
            ("dynamic_alloc", "void *p = malloc(16);"),
            ("unbounded_block", "k_sleep(K_FOREVER);"),
            ("blocking_can_send", "can_send(dev, &frame, K_NO_WAIT, NULL, NULL);"),
            ("thread_or_irq_create", "K_THREAD_DEFINE(t, 512, fn, NULL, NULL, NULL, 1, 0, 0);"),
            ("direct_flash_write", "flash_write(dev, 0, buf, 16);"),
        ]
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            # 注释中提及危险符号不得误报
            (tmp_dir / "comment_only.c").write_text(
                "/* 禁止 malloc(16) 与 K_FOREVER */\n// can_send(d, &f, K_NO_WAIT, NULL, NULL);\nint ok(void) { return 0; }\n",
                encoding="utf-8",
            )
            ok_comment, msg_comment = check_all.check_body_adapter_safety_cage(tmp_dir, adapter_dir=tmp_dir)
            self.assertTrue(ok_comment, msg_comment)

            for rule_name, snippet in cases:
                bad_dir = tmp_dir / rule_name
                bad_dir.mkdir()
                (bad_dir / "bad_adapter.c").write_text(f"void f(void) {{\n    {snippet}\n}}\n", encoding="utf-8")
                passed, detail = check_all.check_body_adapter_safety_cage(bad_dir, adapter_dir=bad_dir)
                self.assertFalse(passed, f"{rule_name} should be blocked")
                self.assertIn(rule_name, detail)
                self.assertIn(":2", detail)

    def test_c11_safety_cage_compiles_and_enforces_all_vetoes(self) -> None:
        gcc = shutil.which("gcc")
        if gcc is None:
            self.skipTest("gcc not available on PATH")

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            driver_c = tmp_dir / "test_cage.c"
            exe_path = tmp_dir / ("test_cage.exe" if sys.platform == "win32" else "test_cage")
            driver_c.write_text(_C11_TEST_DRIVER, encoding="utf-8", newline="\n")

            compile_cmd = [
                gcc,
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                # Windows MinGW GCC 默认启用 -mms-bitfields 会导致 __attribute__((packed)) 失效，需关闭以对齐 ARM/Linux ABI
                *(["-mno-ms-bitfields"] if sys.platform == "win32" else []),
                "-I",
                str(ROOT / "firmware-zephyr" / "include"),
                str(ROOT / "firmware-zephyr" / "src" / "body_safety_cage.c"),
                str(ROOT / "firmware-zephyr" / "src" / "adapters" / "body_adapter_tentacle_sim.c"),
                str(driver_c),
                "-o",
                str(exe_path),
            ]
            comp = subprocess.run(compile_cmd, capture_output=True, text=True, check=False)
            self.assertEqual(comp.returncode, 0, f"GCC failed:\n{comp.stderr}\n{comp.stdout}")

            run = subprocess.run([str(exe_path)], capture_output=True, text=True, check=False)
            self.assertEqual(run.returncode, 0, f"C11 test failed:\n{run.stderr}\n{run.stdout}")
            self.assertIn("C11_SAFETY_CAGE_OK", run.stdout)


if __name__ == "__main__":
    unittest.main()
