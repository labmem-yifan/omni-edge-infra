"""M-core v0.2.0 单写者状态机跨语言真实线格式联调测试（宿主 GCC C11 ↔ Python omni_gateway）。"""

from __future__ import annotations

import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
for _sub in (ROOT / "edge-ros2", ROOT / "tools"):
    if str(_sub) not in sys.path:
        sys.path.insert(0, str(_sub))

from omni_gateway.frame_sync import BodyManifestRsp, DualFrameSynchronizer, ManifestHandshakeReq  # noqa: E402
from omni_gateway.proto import (  # noqa: E402
    CmdActuatorVec,
    CtrlSpace,
    EmbodimentType,
    EventFlag,
    ExecMode,
    FsmState,
    MgmtMsgType,
    PROTO_WIRE_HASH,
    SafetyVeto,
    SysMgmtReq,
    SysMgmtRsp,
    TlmActuatorFast,
    TlmSensorSync,
)

# 宿主 C11 测试驱动：从 stdin 读取命令行（HEX 帧），执行真实 mcore_fsm + 3-DOF STS3215 适配器，输出 HEX 响应帧
_C11_REPL_DRIVER = r"""
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "body_adapter.h"
#include "body_adapter_sts3215.h"
#include "mcore_fsm.h"
#include "sts3215_proto.h"

typedef struct {
    uint16_t pos[3];
    uint16_t load_pm[3];
    uint8_t volt_raw[3];
    uint8_t temp_c[3];
    uint16_t curr_raw[3];
    bool imu_fail;
    int relax_cnt;
} sim_bus_t;

static sim_bus_t g_bus;

static void wr16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static int bus_tx_only(void *ctx, const uint8_t *tx, size_t tx_len, uint32_t timeout_ms)
{
    (void)timeout_ms;
    sim_bus_t *b = (sim_bus_t *)ctx;
    if (tx_len == 8U && tx[2] == STS3215_BROADCAST_ID && tx[4] == STS3215_INSTR_WRITE &&
        tx[5] == STS3215_REG_TORQUE_ENABLE && tx[6] == 0U) {
        b->relax_cnt++;
    } else if (tx_len >= 7U && tx[2] == STS3215_BROADCAST_ID && tx[4] == STS3215_INSTR_SYNC_WRITE) {
        for (size_t i = 0U; i < 3U; ++i) {
            const size_t base = 7U + i * 7U;
            b->pos[i] = (uint16_t)((uint16_t)tx[base + 1U] | ((uint16_t)tx[base + 2U] << 8U));
        }
    }
    return 0;
}

static int bus_tx_rx(
    void *ctx, const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_cap, size_t *rx_len, uint32_t timeout_ms)
{
    (void)timeout_ms;
    sim_bus_t *b = (sim_bus_t *)ctx;
    if (tx_len < 8U || rx_cap < 64U) {
        return -1;
    }
    const uint8_t sid = tx[2];
    const size_t idx = (size_t)(sid - 1U);
    if (tx[5] == STS3215_REG_MODE && tx[6] == 1U) {
        rx[0] = 0xFFU; rx[1] = 0xFFU; rx[2] = sid; rx[3] = 3U; rx[4] = 0U; rx[5] = 0U;
        rx[6] = sts3215_checksum(&rx[2], 4U);
        *rx_len = 7U;
        return 0;
    }
    uint8_t params[STS3215_TLM_LEN] = {0};
    wr16(&params[0], b->pos[idx]);
    wr16(&params[4], b->load_pm[idx]);
    params[6] = b->volt_raw[idx];
    params[7] = b->temp_c[idx];
    wr16(&params[13], b->curr_raw[idx]);

    rx[0] = 0xFFU;
    rx[1] = 0xFFU;
    rx[2] = sid;
    rx[3] = (uint8_t)(2U + STS3215_TLM_LEN);
    rx[4] = 0U;
    memcpy(&rx[5], params, STS3215_TLM_LEN);
    rx[5 + STS3215_TLM_LEN] = sts3215_checksum(&rx[2], 3U + STS3215_TLM_LEN);
    *rx_len = 6U + STS3215_TLM_LEN;
    return 0;
}

static int bus_imu(void *ctx, int16_t accel_mg[3], int16_t gyro_mdps[3])
{
    sim_bus_t *b = (sim_bus_t *)ctx;
    if (b->imu_fail) {
        return -1;
    }
    accel_mg[0] = 12; accel_mg[1] = -8; accel_mg[2] = 1001;
    gyro_mdps[0] = 0; gyro_mdps[1] = 15; gyro_mdps[2] = -10;
    return 0;
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static size_t decode_hex(const char *s, uint8_t *out, size_t max_len)
{
    size_t n = strlen(s) / 2U;
    if (n > max_len) n = max_len;
    for (size_t i = 0U; i < n; ++i) {
        out[i] = (uint8_t)((hex_nibble(s[i * 2U]) << 4) | hex_nibble(s[i * 2U + 1U]));
    }
    return n;
}

static void print_hex(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    for (size_t i = 0U; i < len; ++i) {
        printf("%02x", p[i]);
    }
}

int main(void)
{
    memset(&g_bus, 0, sizeof(g_bus));
    g_bus.pos[0] = 2000U; g_bus.pos[1] = 2048U; g_bus.pos[2] = 2100U;
    for (size_t i = 0U; i < 3U; ++i) {
        g_bus.load_pm[i] = 120U;
        g_bus.volt_raw[i] = 120U;
        g_bus.temp_c[i] = 31U;
        g_bus.curr_raw[i] = 18U;
    }

    sts3215_bus_ops_t io = {.uart_tx_rx = bus_tx_rx, .uart_tx_only = bus_tx_only, .imu_read = bus_imu};
    sts3215_adapter_cfg_t cfg = sts3215_adapter_default_cfg();
    if (omni_sts3215_adapter_configure(&cfg, &io, &g_bus) != 0) return 1;
    omni_body_adapter_ops_t ops = omni_sts3215_adapter_ops();

    mcore_fsm_t fsm;
    mcore_inbox_t inbox;
    memset(&inbox, 0, sizeof(inbox));
    if (mcore_fsm_init(&fsm, &ops) != 0) return 2;

    char line[512];
    while (fgets(line, sizeof(line), stdin) != NULL) {
        if (strncmp(line, "RX ", 3) == 0) {
            unsigned int cid = 0U;
            long now_ms = 0;
            char hex[256] = {0};
            if (sscanf(line + 3, "%x %ld %255s", &cid, &now_ms, hex) == 3) {
                uint8_t raw[128] = {0};
                size_t rlen = decode_hex(hex, raw, sizeof(raw));
                uint32_t bad_crc = 0U;
                int rc = mcore_fsm_ingest_can_rx(&inbox, cid, raw, rlen, (int64_t)now_ms, &bad_crc);
                printf("RXRC %d %u\n", rc, bad_crc);
            }
        } else if (strncmp(line, "STEP ", 5) == 0) {
            long now_ms = 0;
            sscanf(line + 5, "%ld", &now_ms);
            mcore_tick_output_t out;
            mcore_fsm_step(&fsm, &inbox, (int64_t)now_ms, false, &out);
            printf("ACT "); print_hex(&out.tlm_act, sizeof(out.tlm_act)); printf("\n");
            printf("SEN "); print_hex(&out.tlm_sen, sizeof(out.tlm_sen)); printf("\n");
            if (out.has_mgmt_rsp) {
                printf("RSP "); print_hex(&out.mgmt_rsp, sizeof(out.mgmt_rsp)); printf("\n");
            }
            printf("META %d\n", g_bus.relax_cnt);
        } else if (strncmp(line, "LOAD ", 5) == 0) {
            unsigned int v = 0U;
            sscanf(line + 5, "%u", &v);
            g_bus.load_pm[0] = (uint16_t)v;
            printf("OK\n");
        } else if (strncmp(line, "IMU ", 4) == 0) {
            int fail = 0;
            sscanf(line + 4, "%d", &fail);
            g_bus.imu_fail = (fail != 0);
            printf("OK\n");
        }
        fflush(stdout);
    }
    return 0;
}
"""


class McoreFsmV02CrossLangTests(unittest.TestCase):
    def _compile_driver(self, tmp_dir: Path) -> Path:
        gcc = shutil.which("gcc")
        if not gcc:
            self.skipTest("gcc not installed on host")
        driver_c = tmp_dir / "fsm_driver.c"
        driver_c.write_text(_C11_REPL_DRIVER, encoding="utf-8")
        exe = tmp_dir / ("fsm_driver.exe" if sys.platform == "win32" else "fsm_driver")
        cmd = [
            gcc,
            "-std=c11",
            "-Wall",
            "-Wextra",
            "-Werror",
            *(["-mno-ms-bitfields"] if sys.platform == "win32" else []),
            f"-I{ROOT / 'firmware-zephyr' / 'include'}",
            str(ROOT / "firmware-zephyr" / "src" / "body_safety_cage.c"),
            str(ROOT / "firmware-zephyr" / "src" / "sts3215_proto.c"),
            str(ROOT / "firmware-zephyr" / "src" / "adapters" / "body_adapter_sts3215.c"),
            str(ROOT / "firmware-zephyr" / "src" / "mcore_fsm.c"),
            str(driver_c),
            "-o",
            str(exe),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        self.assertEqual(res.returncode, 0, f"GCC failed:\n{res.stderr}\n{res.stdout}")
        return exe

    def _run_session(self, exe: Path, script_lines: list[str]) -> list[str]:
        res = subprocess.run(
            [str(exe)],
            input="\n".join(script_lines) + "\n",
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(res.returncode, 0, f"Driver failed:\n{res.stderr}\n{res.stdout}")
        return [line.strip() for line in res.stdout.splitlines() if line.strip()]

    def test_cross_lang_handshake_watchdog_sync_clear_fault_and_imu_degrade(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            exe = self._compile_driver(Path(tmp))
            sync = DualFrameSynchronizer(max_skew_ms=15, max_pending=16)

            def _mk_cmd(seq: int, req_state: int, pos0: int = 2010) -> str:
                vec = [pos0, 2048, 2100] + [0] * 13
                pkt = CmdActuatorVec(
                    seq_id=seq,
                    a_ts_ms=seq * 10,
                    embodiment_id=int(EmbodimentType.TENDON_TENTACLE_3DOF),
                    ctrl_space=int(CtrlSpace.POSITION_TICKS),
                    dof_count=3,
                    req_state=req_state,
                    exec_mode=int(ExecMode.SCRIPT),
                    flags=0,
                    cmd_vec=vec,
                    chunk_id=1,
                )
                return pkt.pack().hex()

            hs_ok = ManifestHandshakeReq(
                expected_embodiment_id=int(EmbodimentType.TENDON_TENTACLE_3DOF),
                expected_dof_count=3,
            ).to_mgmt_frame(seq_id=10).pack().hex()

            hs_bad_dof = ManifestHandshakeReq(
                expected_embodiment_id=int(EmbodimentType.TENDON_TENTACLE_3DOF),
                expected_dof_count=6,
            ).to_mgmt_frame(seq_id=11).pack().hex()

            hs_bad_hash = ManifestHandshakeReq(
                expected_embodiment_id=int(EmbodimentType.TENDON_TENTACLE_3DOF),
                expected_dof_count=3,
                wire_hash=PROTO_WIRE_HASH ^ 1,
            ).to_mgmt_frame(seq_id=12).pack().hex()

            bad_crc_cmd = bytearray(bytes.fromhex(_mk_cmd(1, int(FsmState.ACTIVE))))
            bad_crc_cmd[-1] ^= 0xFF

            clear_req = SysMgmtReq(
                msg_type=int(MgmtMsgType.CLEAR_FAULT),
                payload_len=0,
                seq_id=20,
                arg_u32=0,
                payload=b"\x00" * 48,
            ).pack().hex()

            clear_req2 = SysMgmtReq(
                msg_type=int(MgmtMsgType.CLEAR_FAULT),
                payload_len=0,
                seq_id=21,
                arg_u32=0,
                payload=b"\x00" * 48,
            ).pack().hex()

            clear_req3 = SysMgmtReq(
                msg_type=int(MgmtMsgType.CLEAR_FAULT),
                payload_len=0,
                seq_id=22,
                arg_u32=0,
                payload=b"\x00" * 48,
            ).pack().hex()

            clear_req4 = SysMgmtReq(
                msg_type=int(MgmtMsgType.CLEAR_FAULT),
                payload_len=0,
                seq_id=23,
                arg_u32=0,
                payload=b"\x00" * 48,
            ).pack().hex()

            script = [
                # Step -1: 未握手 IDLE_LOCKED 仍须上报真实零位与电压，且不每拍刷卸力
                "STEP 0",
                "STEP 10",
                # Step 0: 未握手试图进 ACTIVE -> VERSION_MISMATCH 拒启
                f"RX 111 0 {_mk_cmd(1, int(FsmState.ACTIVE))}",
                "STEP 12",
                # Step 1: 坏 CRC 不喂狗
                f"RX 111 5 {bad_crc_cmd.hex()}",
                # Step 2: 错误 DOF 握手 -> accepted=0, DOF_MISMATCH
                f"RX 301 10 {hs_bad_dof}",
                "STEP 14",
                # Step 3: 错误 wire_hash 握手 -> accepted=0, VERSION_MISMATCH
                f"RX 301 15 {hs_bad_hash}",
                "STEP 16",
                # Step 4: 合法握手 -> accepted=1（Python BodyManifestRsp 逐字节解包核验）
                f"RX 301 20 {hs_ok}",
                "STEP 20",
                # Step 5: 清除之前误握手产生的锁存故障 -> IDLE_LOCKED（status=0）
                f"RX 301 25 {clear_req}",
                "STEP 25",
                # Step 6: 新 seq_id=2 ACTIVE 正常进入并驱舵机 + 0x211/0x212 同拍对齐
                f"RX 111 26 {_mk_cmd(2, int(FsmState.ACTIVE), 2020)}",
                "STEP 30",
                # Step 7: IMU 瞬断 -> 保持 ACTIVE，0x212 IMU_OK 清零
                "IMU 1",
                f"RX 111 35 {_mk_cmd(3, int(FsmState.ACTIVE), 2020)}",
                "STEP 35",
                "IMU 0",
                # Step 8: 过载 750‰ 触发锁存 -> 带病 CLEAR_FAULT 必须失败(status=1)
                "LOAD 750",
                f"RX 111 40 {_mk_cmd(4, int(FsmState.ACTIVE), 2020)}",
                "STEP 40",
                f"RX 301 45 {clear_req2}",
                "STEP 45",
                # Step 9: 负载恢复后 CLEAR_FAULT 成功并安全停在 IDLE_LOCKED
                "LOAD 120",
                f"RX 301 50 {clear_req3}",
                "STEP 50",
                # Step 10: FW-P0-1 首帧 uptime==0 到达，沉默至 201ms 必触发看门狗超时
                f"RX 111 0 {_mk_cmd(5, int(FsmState.ACTIVE), 2020)}",
                "STEP 0",
                "STEP 201",
                # Step 11: 心跳仍超时时 CLEAR_FAULT 必须驳回(status=1)，收到新心跳后再清才成功且 10ms 后稳住
                f"RX 301 205 {clear_req4}",
                "STEP 205",
                f"RX 111 210 {_mk_cmd(6, int(FsmState.IDLE_LOCKED), 2020)}",
                f"RX 301 210 {clear_req4}",
                "STEP 210",
                "STEP 220",
            ]

            lines = self._run_session(exe, script)
            acts = [TlmActuatorFast.unpack(bytes.fromhex(l[4:])) for l in lines if l.startswith("ACT ")]
            sens = [TlmSensorSync.unpack(bytes.fromhex(l[4:])) for l in lines if l.startswith("SEN ")]
            rsps = [SysMgmtRsp.unpack(bytes.fromhex(l[4:])) for l in lines if l.startswith("RSP ")]
            rxrcs = [l for l in lines if l.startswith("RXRC ")]
            metas = [int(l.split()[1]) for l in lines if l.startswith("META ")]

            # 验证坏 CRC 被拦截且 bad_crc=1
            self.assertIn("RXRC -2 1", rxrcs)

            # -1: 未握手 IDLE_LOCKED 上报真实零位与电压，且第 2 拍不重复刷卸力
            self.assertEqual(acts[0].fsm_state, int(FsmState.IDLE_LOCKED))
            self.assertEqual(acts[0].pos_vec[:3], (2000, 2048, 2100))
            self.assertEqual(sens[0].bus_mv, 12000)
            self.assertEqual(metas[0], metas[1])

            # Offset = +2 (2 idle steps prepended)
            # 2: 未握手试图 ACTIVE -> VERSION_MISMATCH + SAFE_STOP
            self.assertEqual(acts[2].fsm_state, int(FsmState.SAFE_STOP))
            self.assertTrue(acts[2].fault_bits & int(SafetyVeto.VERSION_MISMATCH))

            # 错误 DOF 握手应答
            m_bad_dof = BodyManifestRsp.from_payload(rsps[0].payload)
            self.assertEqual(rsps[0].status, 1)
            self.assertEqual(m_bad_dof.accepted, 0)
            self.assertTrue(m_bad_dof.reject_veto_bits & int(SafetyVeto.DOF_MISMATCH))

            # 错误 wire_hash 握手应答
            m_bad_hash = BodyManifestRsp.from_payload(rsps[1].payload)
            self.assertEqual(m_bad_hash.accepted, 0)
            self.assertTrue(m_bad_hash.reject_veto_bits & int(SafetyVeto.VERSION_MISMATCH))

            # 合法握手 -> Python 逐字节解码验证
            m_ok = BodyManifestRsp.from_payload(rsps[2].payload)
            self.assertEqual(rsps[2].status, 0)
            self.assertEqual(m_ok.accepted, 1)
            self.assertEqual(m_ok.embodiment_id, int(EmbodimentType.TENDON_TENTACLE_3DOF))
            self.assertEqual(m_ok.dof_count, 3)
            self.assertEqual(m_ok.cmd_min, 1750)
            self.assertEqual(m_ok.cmd_max, 2350)

            # CLEAR_FAULT 成功后处于 IDLE_LOCKED
            self.assertEqual(rsps[3].status, 0)
            self.assertEqual(acts[6].fsm_state, int(FsmState.IDLE_LOCKED))

            # 正常 ACTIVE + 0x211/0x212 送入 DualFrameSynchronizer 成功对齐
            self.assertEqual(acts[7].fsm_state, int(FsmState.ACTIVE))
            self.assertTrue(acts[7].event_flags & int(EventFlag.HANDSHAKE_OK))
            self.assertTrue(acts[7].event_flags & int(EventFlag.IMU_VALID))
            self.assertIsNone(sync.ingest_actuator(acts[7], rx_a_ms=30))
            synced = sync.ingest_sensor(sens[7], rx_a_ms=31)
            self.assertIsNotNone(synced)
            assert synced is not None
            self.assertEqual(synced.seq_id, acts[7].seq_id)
            self.assertEqual(synced.sensor.bus_mv, 12000)

            # IMU 瞬断优雅降级（主执行器继续 ACTIVE）
            self.assertEqual(acts[8].fsm_state, int(FsmState.ACTIVE))
            self.assertEqual(acts[8].fault_bits, 0)
            self.assertFalse(acts[8].event_flags & int(EventFlag.IMU_VALID))
            self.assertFalse(sens[8].sensor_mask & (1 << 4))
            self.assertEqual(sens[8].sensor_mask & 0x0007, 0x0007)

            # 过载锁存 + 带病 CLEAR_FAULT 被驳回(status=1)
            self.assertTrue(acts[9].fault_bits & int(SafetyVeto.TENDON_OVERLOAD))
            self.assertEqual(rsps[4].status, 1)
            self.assertTrue(rsps[4].arg_u32 & int(SafetyVeto.TENDON_OVERLOAD))

            # 负载恢复后 CLEAR_FAULT 成功并保持 IDLE_LOCKED
            self.assertEqual(rsps[5].status, 0)
            self.assertEqual(acts[11].fsm_state, int(FsmState.IDLE_LOCKED))

            # FW-P0-1 首帧 uptime==0 -> 201ms 必触发看门狗超时
            self.assertEqual(acts[12].fsm_state, int(FsmState.ACTIVE))
            self.assertEqual(acts[13].fsm_state, int(FsmState.SAFE_STOP))
            self.assertTrue(acts[13].fault_bits & int(SafetyVeto.HEARTBEAT_TIMEOUT))
            # 心跳仍超时时 CLEAR_FAULT 必被驳回(status=1)；新心跳到来后再清才成功且 10ms 后稳在 IDLE_LOCKED
            self.assertEqual(rsps[6].status, 1)
            self.assertTrue(rsps[6].arg_u32 & int(SafetyVeto.HEARTBEAT_TIMEOUT))
            self.assertEqual(rsps[7].status, 0)
            self.assertEqual(acts[15].fsm_state, int(FsmState.IDLE_LOCKED))
            self.assertEqual(acts[16].fsm_state, int(FsmState.IDLE_LOCKED))


if __name__ == "__main__":
    unittest.main()
