"""STS3215 / ST3215 协议、3-DOF 物理适配器（GCC C11 真编译）与拆箱配 ID 工具单元测试。"""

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
import sts3215_tool  # noqa: E402

_C11_STS3215_DRIVER = r"""
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "body_adapter.h"
#include "body_adapter_sts3215.h"
#include "sts3215_proto.h"

typedef struct {
    uint16_t pos[3];
    uint16_t load_pm[3];
    uint8_t volt_raw[3];
    uint8_t temp_c[3];
    uint16_t curr_raw[3];
    uint8_t err_byte[3];
    uint8_t mode_reg[3];
    bool inject_echo;
    bool inject_bad_cksum;
    bool inject_timeout;
    int inject_transient_bad_once;
    bool inject_imu_fail;
    int relax_count;
    int arm_count;
    int sync_write_count;
    uint16_t last_goal[3];
    uint8_t last_sync_frame[32];
    size_t last_sync_len;
} mock_bus_t;

static void write_u16_le(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFU);
    dst[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static int mock_tx_only(void *ctx, const uint8_t *tx, size_t tx_len, uint32_t timeout_ms)
{
    (void)timeout_ms;
    mock_bus_t *b = (mock_bus_t *)ctx;
    if (tx_len < 6U || tx[0] != 0xFFU || tx[1] != 0xFFU) {
        return -1;
    }
    const uint8_t cksum = sts3215_checksum(&tx[2], tx_len - 3U);
    assert(tx[tx_len - 1U] == cksum);

    if (tx[2] == STS3215_BROADCAST_ID && tx[4] == STS3215_INSTR_WRITE && tx_len == 8U) {
        if (tx[5] == STS3215_REG_TORQUE_ENABLE && tx[6] == 0U) {
            b->relax_count++;
        } else if (tx[5] == STS3215_REG_TORQUE_ENABLE && tx[6] == 1U) {
            b->arm_count++;
        }
        return 0;
    }
    if (tx[2] == STS3215_BROADCAST_ID && tx[4] == STS3215_INSTR_SYNC_WRITE) {
        assert(tx[5] == STS3215_REG_GOAL_POS);
        assert(tx[6] == STS3215_SYNC_WRITE_ENTRY_BYTES);
        assert(tx_len <= sizeof(b->last_sync_frame));
        memcpy(b->last_sync_frame, tx, tx_len);
        b->last_sync_len = tx_len;
        b->sync_write_count++;
        for (size_t i = 0U; i < 3U; ++i) {
            const size_t base = 7U + i * 7U;
            assert(tx[base] == (uint8_t)(i + 1U));
            b->last_goal[i] = (uint16_t)((uint16_t)tx[base + 1U] | ((uint16_t)tx[base + 2U] << 8U));
            b->pos[i] = b->last_goal[i];
        }
        return 0;
    }
    return -2;
}

static int mock_tx_rx(
    void *ctx,
    const uint8_t *tx,
    size_t tx_len,
    uint8_t *rx,
    size_t rx_cap,
    size_t *rx_len,
    uint32_t timeout_ms)
{
    (void)timeout_ms;
    mock_bus_t *b = (mock_bus_t *)ctx;
    if (b->inject_timeout) {
        *rx_len = 0U;
        return -1;
    }
    assert(tx_len == 8U && tx[4] == STS3215_INSTR_READ);
    const uint8_t sid = tx[2];
    assert(sid >= 1U && sid <= 3U);
    const size_t idx = (size_t)(sid - 1U);

    if (tx[5] == STS3215_REG_MODE && tx[6] == 1U) {
        size_t off = 0U;
        if (b->inject_echo) {
            memcpy(rx, tx, tx_len);
            off = tx_len;
        }
        rx[off + 0U] = 0xFFU;
        rx[off + 1U] = 0xFFU;
        rx[off + 2U] = sid;
        rx[off + 3U] = 3U;
        rx[off + 4U] = 0U;
        rx[off + 5U] = b->mode_reg[idx];
        rx[off + 6U] = sts3215_checksum(&rx[off + 2U], 4U);
        *rx_len = off + 7U;
        return 0;
    }

    assert(tx[5] == STS3215_TLM_START_ADDR && tx[6] == STS3215_TLM_LEN);

    size_t off = 0U;
    if (b->inject_echo) {
        assert(rx_cap >= tx_len);
        memcpy(rx, tx, tx_len);
        off = tx_len;
    }

    uint8_t params[STS3215_TLM_LEN];
    memset(params, 0, sizeof(params));
    write_u16_le(&params[0], b->pos[idx]);
    write_u16_le(&params[4], (uint16_t)(b->load_pm[idx] | (1U << 10U)));
    params[6] = b->volt_raw[idx];
    params[7] = b->temp_c[idx];
    write_u16_le(&params[13], b->curr_raw[idx]);

    const size_t rsp_len = 6U + STS3215_TLM_LEN;
    assert(off + rsp_len <= rx_cap);
    rx[off + 0U] = 0xFFU;
    rx[off + 1U] = 0xFFU;
    rx[off + 2U] = sid;
    rx[off + 3U] = (uint8_t)(2U + STS3215_TLM_LEN);
    rx[off + 4U] = b->err_byte[idx];
    memcpy(&rx[off + 5U], params, STS3215_TLM_LEN);
    uint8_t cksum = sts3215_checksum(&rx[off + 2U], 3U + STS3215_TLM_LEN);
    if (b->inject_bad_cksum) {
        cksum ^= 0x5AU;
    } else if (b->inject_transient_bad_once > 0) {
        b->inject_transient_bad_once--;
        cksum ^= 0x33U;
    }
    rx[off + rsp_len - 1U] = cksum;
    *rx_len = off + rsp_len;
    return 0;
}

static int mock_imu_read(void *ctx, int16_t accel_mg[3], int16_t gyro_mdps[3])
{
    mock_bus_t *b = (mock_bus_t *)ctx;
    if (b->inject_imu_fail) {
        return -5;
    }
    accel_mg[0] = 10;
    accel_mg[1] = -20;
    accel_mg[2] = 998;
    gyro_mdps[0] = 100;
    gyro_mdps[1] = -50;
    gyro_mdps[2] = 25;
    return 0;
}

static void reset_mock(mock_bus_t *b)
{
    memset(b, 0, sizeof(*b));
    b->pos[0] = 1900U;
    b->pos[1] = 2048U;
    b->pos[2] = 2200U;
    for (size_t i = 0U; i < 3U; ++i) {
        b->load_pm[i] = 120U;
        b->volt_raw[i] = 120U; /* 12.0V */
        b->temp_c[i] = 32U;    /* 32.0C */
        b->curr_raw[i] = 20U;  /* 130 mA */
    }
    b->inject_echo = true;
}

int main(void)
{
    mock_bus_t bus;
    sts3215_bus_ops_t io = {
        .uart_tx_rx = mock_tx_rx,
        .uart_tx_only = mock_tx_only,
        .imu_read = mock_imu_read,
    };
    sts3215_adapter_cfg_t cfg = sts3215_adapter_default_cfg();
    omni_safety_cage_t cage;
    omni_body_adapter_ops_t ops = omni_sts3215_adapter_ops();

    /* 1. 正常 3-DOF 初始化：半双工 TX 回显跳过 + 相对零位窗口 + IMU 正常 */
    reset_mock(&bus);
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) == 0);
    assert(cage.manifest.embodiment_id == OMNI_EMBODIMENT_TYPE_TENDON_TENTACLE_3DOF);
    assert(cage.manifest.dof_count == 3U);
    assert(cage.manifest.cmd_min[0] == 1650 && cage.manifest.cmd_max[0] == 2150);
    assert(cage.manifest.cmd_min[1] == 1798 && cage.manifest.cmd_max[1] == 2298);
    assert(cage.manifest.cmd_min[2] == 1950 && cage.manifest.cmd_max[2] == 2450);

    int16_t zeros[OMNI_STS3215_DOF] = {0};
    assert(omni_sts3215_adapter_get_zero_pos(zeros) == 0);
    assert(zeros[0] == 1900 && zeros[1] == 2048 && zeros[2] == 2200);

    /* 2. 越界指令裁剪 + 单拍限速（10 ticks/拍 匹配 move_speed_tps） + SYNC_WRITE 字节校验 */
    int16_t raw[OMNI_MAX_DOF] = {9999, -500, 2200};
    int16_t safe[OMNI_MAX_DOF] = {0};
    omni_body_state_t state;
    uint16_t veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 3U, safe, &state);
    assert(veto == 0U);
    assert(safe[0] == 1910 && safe[1] == 2038 && safe[2] == 2200);
    assert(bus.arm_count == 1 && bus.sync_write_count == 1);
    assert(bus.last_goal[0] == 1910U && bus.last_goal[1] == 2038U && bus.last_goal[2] == 2200U);
    assert(state.bus_mv == 12000U);
    assert(state.total_curr_ma == 390U);
    assert(state.sensor_mask == (OMNI_SENSOR_MASK_ACTUATORS_3DOF | OMNI_SENSOR_MASK_IMU_OK));
    assert(state.imu_accel_mg[2] == 998);

    /* 3. IMU 掉线优雅降级 + 1 次瞬态 EMI 坏校验重试成功不触发急停 */
    bus.inject_imu_fail = true;
    bus.inject_transient_bad_once = 1;
    int prev_relax = bus.relax_count;
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 3U, safe, &state);
    assert(veto == 0U);
    assert(bus.relax_count == prev_relax);
    assert((state.sensor_mask & OMNI_SENSOR_MASK_ACTUATORS_3DOF) == OMNI_SENSOR_MASK_ACTUATORS_3DOF);
    assert((state.sensor_mask & OMNI_SENSOR_MASK_IMU_OK) == 0U);
    assert(safe[0] == 1920 && safe[1] == 2028 && safe[2] == 2200);
    bus.inject_imu_fail = false;

    /* 3b. 卸力后被外力拽出窗口再上力：必须从实测位置按 10 ticks/拍 平滑拉回 */
    omni_cage_clear_latched_veto(&cage);
    bus.pos[0] = 2250U;
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 3U, safe, &state);
    assert(veto == 0U);
    assert(safe[0] == 2240);

    /* 3c. 轮式模式 (Reg 33 != 0) 必须在上电 init 拒绝 */
    reset_mock(&bus);
    bus.mode_reg[1] = 1U;
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) < 0);

    /* 4. 0/4095 接缝禁区：init 必须拒绝上电使能 */
    reset_mock(&bus);
    bus.pos[0] = 30U;
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) < 0);
    bus.pos[0] = 4070U;
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) < 0);

    /* 5. 校验和损坏与通信超时：触发 ESTOP_HW 并连续广播两次 Torque=0 软卸力 */
    reset_mock(&bus);
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) == 0);
    bus.inject_bad_cksum = true;
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 3U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_ESTOP_HW) != 0U);
    assert(bus.relax_count == 2);

    reset_mock(&bus);
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) == 0);
    bus.inject_timeout = true;
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 3U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_ESTOP_HW) != 0U);
    assert(bus.relax_count == 2);

    /* 6. 拉绳过载（>700）与舵机过温（>600）：锁存否决 + 软卸力 */
    reset_mock(&bus);
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) == 0);
    bus.load_pm[1] = 750U;
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 3U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_TENDON_OVERLOAD) != 0U);
    assert((state.event_flags & OMNI_EVENT_FLAG_CONTACT_DETECTED) != 0U);
    assert(bus.relax_count == 2);

    reset_mock(&bus);
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) == 0);
    bus.temp_c[2] = 62U;
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 3U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_SERVO_OVERTEMP) != 0U);
    assert(bus.relax_count == 2);

    /* 7. 欠压 (<9.5V) 与总过流 (>4.5A) 必须锁存并软卸力 */
    reset_mock(&bus);
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) == 0);
    bus.volt_raw[0] = 90U;
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 3U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_UNDERVOLTAGE) != 0U);
    assert(bus.relax_count == 2);

    reset_mock(&bus);
    assert(omni_sts3215_adapter_configure(&cfg, &io, &bus) == 0);
    assert(omni_cage_init(&cage, &ops) == 0);
    bus.curr_raw[0] = 300U; bus.curr_raw[1] = 300U; bus.curr_raw[2] = 300U; /* 5850 mA */
    veto = omni_cage_step(&cage, true, true, OMNI_FSM_STATE_ACTIVE, raw, 3U, safe, &state);
    assert((veto & OMNI_SAFETY_VETO_OVERCURRENT) != 0U);
    assert(bus.relax_count == 2);

    puts("C11_STS3215_ADAPTER_OK");
    return 0;
}
"""


class Sts3215AdapterAndToolTests(unittest.TestCase):
    def test_static_safety_cage_and_stdlib_gates(self) -> None:
        ok_cage, msg_cage = check_all.check_body_adapter_safety_cage(ROOT)
        self.assertTrue(ok_cage, msg_cage)
        ok_std, msg_std = check_all.check_core_stdlib_only(ROOT)
        self.assertTrue(ok_std, msg_std)

    def test_c11_sts3215_protocol_and_adapter_in_gcc(self) -> None:
        gcc = shutil.which("gcc")
        if not gcc:
            self.skipTest("gcc not installed on host")
        exe_name = "test_sts3215.exe" if sys.platform.startswith("win") else "test_sts3215"
        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            driver = tmp_dir / "driver.c"
            driver.write_text(_C11_STS3215_DRIVER, encoding="utf-8")
            exe = tmp_dir / exe_name
            compile_cmd = [
                gcc,
                "-std=c11",
                "-Wall",
                "-Wextra",
                "-Werror",
                # Windows MinGW GCC 默认启用 -mms-bitfields 会导致 __attribute__((packed)) 失效，需关闭以对齐 ARM/Linux ABI
                *(["-mno-ms-bitfields"] if sys.platform == "win32" else []),
                f"-I{ROOT / 'firmware-zephyr' / 'include'}",
                str(ROOT / "firmware-zephyr" / "src" / "body_safety_cage.c"),
                str(ROOT / "firmware-zephyr" / "src" / "sts3215_proto.c"),
                str(ROOT / "firmware-zephyr" / "src" / "adapters" / "body_adapter_sts3215.c"),
                str(driver),
                "-o",
                str(exe),
            ]
            res_cc = subprocess.run(compile_cmd, capture_output=True, text=True, check=False)
            self.assertEqual(res_cc.returncode, 0, f"GCC failed:\n{res_cc.stdout}\n{res_cc.stderr}")
            res_run = subprocess.run([str(exe)], capture_output=True, text=True, check=False)
            self.assertEqual(res_run.returncode, 0, f"Run failed:\n{res_run.stdout}\n{res_run.stderr}")
            self.assertIn("C11_STS3215_ADAPTER_OK", res_run.stdout)

    def test_tool_happy_paths_scan_setid_center_status_relax(self) -> None:
        bus = sts3215_tool.InMemoryMockBus(initial_ids=(1,), echo_tx=True)
        self.assertEqual(sts3215_tool.scan_servos(bus, max_id=10), [1])

        # set-id 必须走 LOCK=0 -> ID -> LOCK=1 并通过新 ID 校验
        sts3215_tool.safe_set_id(bus, from_id=1, to_id=2, max_id=10)
        self.assertEqual(bus.eprom_unlock_events, 1)
        self.assertEqual(bus.id_change_blocked, 0)
        self.assertEqual(sts3215_tool.scan_servos(bus, max_id=10), [2])
        self.assertEqual(bus.servos[2].eprom_locked, 1)

        # 偏移后 center 应温和归中至 2048
        bus.servos[2].pos = 2190
        rows = sts3215_tool.center_servos(bus, [2], speed=400)
        self.assertEqual(rows[0].pos_ticks, 2048)

        # relax 应连续广播两次 Torque=0
        sts3215_tool.relax_all(bus)
        self.assertEqual(bus.relax_broadcasts, 2)
        self.assertEqual(bus.servos[2].torque_en, 0)

    def test_tool_negative_paths_and_safety_guards(self) -> None:
        # 1. 多颗舵机同时在线 -> set-id 强制拒绝
        bus_multi = sts3215_tool.InMemoryMockBus(initial_ids=(1, 3))
        with self.assertRaises(RuntimeError):
            sts3215_tool.safe_set_id(bus_multi, from_id=1, to_id=2, max_id=10)
        self.assertEqual(sorted(bus_multi.servos.keys()), [1, 3])

        # 2. from_id 不匹配 -> set-id 强制拒绝
        bus_one = sts3215_tool.InMemoryMockBus(initial_ids=(1,))
        with self.assertRaises(RuntimeError):
            sts3215_tool.safe_set_id(bus_one, from_id=2, to_id=3, max_id=10)

        # 3. nudge |delta| > 200 -> 拒绝
        with self.assertRaises(ValueError):
            sts3215_tool.safe_nudge(bus_one, 1, 250)

        # 4. nudge 接近 0/4095 接缝 -> 拒绝
        bus_one.servos[1].pos = 100
        with self.assertRaises(ValueError):
            sts3215_tool.safe_nudge(bus_one, 1, -60)
        bus_one.servos[1].pos = 4000
        with self.assertRaises(ValueError):
            sts3215_tool.safe_nudge(bus_one, 1, 60)

        # 5. 校验和损坏 & 超时 -> read_telemetry 抛 TimeoutError
        bus_bad = sts3215_tool.InMemoryMockBus(initial_ids=(1,), corrupt_checksum=True)
        with self.assertRaises(TimeoutError):
            sts3215_tool.read_telemetry(bus_bad, 1)

        bus_drop = sts3215_tool.InMemoryMockBus(initial_ids=(1,), drop_response=True)
        with self.assertRaises(TimeoutError):
            sts3215_tool.read_telemetry(bus_drop, 1)

        # 6. EPROM 未解锁直接写 ID 应被锁挡住
        bus_locked = sts3215_tool.InMemoryMockBus(initial_ids=(1,))
        bus_locked.tx_only(sts3215_tool.encode_write_u8(1, sts3215_tool.REG_ID, 5))
        self.assertEqual(bus_locked.id_change_blocked, 1)
        self.assertIn(1, bus_locked.servos)

        # 7. speed=0（满速暴冲）与超速必须被 center_servos / safe_nudge 硬拦截
        for bad_speed in (0, -10, 2000):
            with self.assertRaises(ValueError):
                sts3215_tool.center_servos(bus_locked, [1], speed=bad_speed)
            with self.assertRaises(ValueError):
                sts3215_tool.safe_nudge(bus_locked, 1, 20, speed=bad_speed)

        # 8. center_servos 必须逐 ID 上力，严禁对 BROADCAST_ID (0xFE) 上力
        bus_two = sts3215_tool.InMemoryMockBus(initial_ids=(1, 2))
        sts3215_tool.center_servos(bus_two, [1], speed=400)
        self.assertEqual(bus_two.servos[1].torque_en, 1)
        self.assertEqual(bus_two.servos[2].torque_en, 0)


if __name__ == "__main__":
    unittest.main()
