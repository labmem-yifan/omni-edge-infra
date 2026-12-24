/*
 * M-core 纯 C11 单写者状态机与 v0.2.0 协议引擎实现。
 */
#include "mcore_fsm.h"

#include <string.h>

static uint32_t rd_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0]) |
           ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) |
           ((uint32_t)p[3] << 24U);
}

static void wr_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static void wr_i16_le(uint8_t *p, int16_t v)
{
    wr_u16_le(p, (uint16_t)v);
}

static void wr_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

int mcore_decode_manifest_req(const uint8_t payload[48], uint8_t payload_len, omni_manifest_req_t *out)
{
    if (payload == NULL || out == NULL || payload_len < OMNI_MANIFEST_REQ_BYTES) {
        return -1;
    }
    memset(out, 0, sizeof(*out));
    out->proto_major = payload[0];
    out->proto_minor = payload[1];
    out->min_compat_minor = payload[2];
    out->expected_embodiment_id = payload[3];
    out->wire_hash = rd_u32_le(&payload[4]);
    out->expected_dof_count = payload[8];
    return 0;
}

void mcore_encode_manifest_rsp(
    const omni_body_manifest_t *manifest,
    bool accepted,
    uint16_t reject_veto_bits,
    uint8_t out_payload[48])
{
    memset(out_payload, 0, 48U);
    if (manifest == NULL) {
        return;
    }

    int16_t cmd_min_sum = 0;
    int16_t cmd_max_sum = 0;
    if (manifest->dof_count > 0U) {
        cmd_min_sum = manifest->cmd_min[0];
        cmd_max_sum = manifest->cmd_max[0];
        for (uint8_t i = 1U; i < manifest->dof_count && i < OMNI_MAX_DOF; ++i) {
            if (manifest->cmd_min[i] < cmd_min_sum) {
                cmd_min_sum = manifest->cmd_min[i];
            }
            if (manifest->cmd_max[i] > cmd_max_sum) {
                cmd_max_sum = manifest->cmd_max[i];
            }
        }
    }

    /* 逐字节对齐 Python frame_sync.py: _RSP_FMT = "<BBBBIBBhhHhBH" (21 bytes) */
    out_payload[0] = (uint8_t)OMNI_PROTO_MAJOR;
    out_payload[1] = (uint8_t)OMNI_PROTO_MINOR;
    out_payload[2] = (uint8_t)OMNI_PROTO_MIN_COMPAT_MINOR;
    out_payload[3] = manifest->embodiment_id;
    wr_u32_le(&out_payload[4], (uint32_t)OMNI_PROTO_WIRE_HASH);
    out_payload[8] = manifest->dof_count;
    out_payload[9] = manifest->ctrl_space;
    wr_i16_le(&out_payload[10], cmd_min_sum);
    wr_i16_le(&out_payload[12], cmd_max_sum);
    wr_u16_le(&out_payload[14], manifest->max_load_pm);
    wr_i16_le(&out_payload[16], manifest->max_temp_dc);
    out_payload[18] = accepted ? 1U : 0U;
    wr_u16_le(&out_payload[19], reject_veto_bits);
}

int mcore_fsm_init(mcore_fsm_t *fsm, const omni_body_adapter_ops_t *ops)
{
    if (fsm == NULL || ops == NULL) {
        return -1;
    }
    memset(fsm, 0, sizeof(*fsm));
    fsm->fsm_state = (uint8_t)OMNI_FSM_STATE_IDLE_LOCKED;
    return omni_cage_init(&fsm->cage, ops);
}

int mcore_fsm_ingest_can_rx(
    mcore_inbox_t *inbox,
    uint32_t can_id,
    const uint8_t *data,
    size_t data_len,
    int64_t now_ms,
    uint32_t *bad_crc_counter)
{
    if (inbox == NULL || data == NULL) {
        return -1;
    }

    if (can_id == OMNI_CAN_ID_CMD_ACTUATOR_VEC && data_len >= sizeof(omni_cmd_actuator_vec_t)) {
        omni_cmd_actuator_vec_t pkt;
        memcpy(&pkt, data, sizeof(pkt));
        const uint16_t exp_crc = omni_crc16_ccitt((const uint8_t *)&pkt, sizeof(pkt) - sizeof(uint16_t));
        if (pkt.crc16 != exp_crc) {
            if (bad_crc_counter != NULL) {
                (*bad_crc_counter)++;
            }
            return -2;
        }
        inbox->hb_seen = true;
        inbox->last_hb_ms = now_ms;
        inbox->last_cmd_seq = pkt.seq_id;
        inbox->v2_active = true;
        inbox->req_state = pkt.req_state;
        inbox->exec_mode = pkt.exec_mode;
        inbox->cmd_embodiment_id = pkt.embodiment_id;
        inbox->cmd_ctrl_space = pkt.ctrl_space;
        inbox->cmd_dof_count = pkt.dof_count;
        memcpy(inbox->cmd_vec, pkt.cmd_vec, sizeof(inbox->cmd_vec));
        return 0;
    }

    if (can_id == OMNI_CAN_ID_CMD_MOTION_HB && data_len >= sizeof(omni_cmd_motion_hb_t)) {
        omni_cmd_motion_hb_t pkt;
        memcpy(&pkt, data, sizeof(pkt));
        const uint16_t exp_crc = omni_crc16_ccitt((const uint8_t *)&pkt, sizeof(pkt) - sizeof(uint16_t));
        if (pkt.crc16 != exp_crc) {
            if (bad_crc_counter != NULL) {
                (*bad_crc_counter)++;
            }
            return -2;
        }
        inbox->hb_seen = true;
        inbox->last_hb_ms = now_ms;
        inbox->last_cmd_seq = pkt.seq_id;
        inbox->req_state = pkt.req_state;
        inbox->exec_mode = pkt.exec_mode;
        inbox->vx_mm_s = pkt.vx_mm_s;
        inbox->wz_mrad_s = pkt.wz_mrad_s;
        return 0;
    }

    if (can_id == OMNI_CAN_ID_SYS_MGMT_REQ && data_len >= sizeof(omni_sys_mgmt_req_t)) {
        omni_sys_mgmt_req_t req;
        memcpy(&req, data, sizeof(req));
        const uint16_t exp_crc = omni_crc16_ccitt((const uint8_t *)&req, sizeof(req) - sizeof(uint16_t));
        if (req.crc16 != exp_crc) {
            if (bad_crc_counter != NULL) {
                (*bad_crc_counter)++;
            }
            return -2;
        }
        if (req.msg_type == OMNI_MGMT_MSG_TYPE_MANIFEST_HANDSHAKE_REQ) {
            omni_manifest_req_t parsed;
            if (mcore_decode_manifest_req(req.payload, req.payload_len, &parsed) != 0) {
                return -3;
            }
            inbox->handshake_req = parsed;
            inbox->handshake_mgmt_seq_id = req.seq_id;
            inbox->handshake_req_seq++;
            return 0;
        }
        if (req.msg_type == OMNI_MGMT_MSG_TYPE_CLEAR_FAULT) {
            inbox->clear_fault_mgmt_seq_id = req.seq_id;
            inbox->clear_fault_req_seq++;
            return 0;
        }
        return -4;
    }

    return -5;
}

static void handle_manifest_handshake(
    mcore_fsm_t *fsm,
    const mcore_inbox_t *inbox,
    omni_sys_mgmt_rsp_t *out_rsp)
{
    const omni_manifest_req_t *req = &inbox->handshake_req;
    const omni_body_manifest_t *m = &fsm->cage.manifest;
    uint16_t reject = 0U;

    if (!omni_proto_version_compatible(
            req->proto_major, req->proto_minor, req->min_compat_minor, req->wire_hash)) {
        reject |= (uint16_t)OMNI_SAFETY_VETO_VERSION_MISMATCH;
    }
    if ((req->expected_embodiment_id != 0U && req->expected_embodiment_id != m->embodiment_id) ||
        (req->expected_dof_count != 0U && req->expected_dof_count != m->dof_count)) {
        reject |= (uint16_t)OMNI_SAFETY_VETO_DOF_MISMATCH;
    }

    const bool accepted = (reject == 0U);
    fsm->handshake_ok = accepted;
    if (!accepted) {
        fsm->veto_mask |= reject;
        fsm->fsm_state = (uint8_t)OMNI_FSM_STATE_SAFE_STOP;
    }

    memset(out_rsp, 0, sizeof(*out_rsp));
    out_rsp->msg_type = (uint8_t)OMNI_MGMT_MSG_TYPE_MANIFEST_HANDSHAKE_RSP;
    out_rsp->status = accepted ? 0U : 1U;
    out_rsp->seq_id = inbox->handshake_mgmt_seq_id;
    out_rsp->arg_u32 = (uint32_t)OMNI_PROTO_WIRE_HASH;
    mcore_encode_manifest_rsp(m, accepted, reject, out_rsp->payload);
    out_rsp->crc16 = omni_crc16_ccitt((const uint8_t *)out_rsp, sizeof(*out_rsp) - sizeof(uint16_t));
}

void mcore_fsm_step(
    mcore_fsm_t *fsm,
    const mcore_inbox_t *inbox,
    int64_t now_ms,
    bool emit_legacy_v1,
    mcore_tick_output_t *out)
{
    if (fsm == NULL || inbox == NULL || out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    bool clearing_this_tick = false;
    uint16_t clear_seq_id = 0U;

    /* 1. 优先消费管理事务请求（每拍最多 emit 1 帧 0x302，未消费的留待下一拍，绝不丢应答） */
    if (inbox->handshake_req_seq != fsm->last_handled_handshake_seq) {
        fsm->last_handled_handshake_seq = inbox->handshake_req_seq;
        handle_manifest_handshake(fsm, inbox, &out->mgmt_rsp);
        out->has_mgmt_rsp = true;
    } else if (inbox->clear_fault_req_seq != fsm->last_handled_clear_fault_seq) {
        fsm->last_handled_clear_fault_seq = inbox->clear_fault_req_seq;
        clear_seq_id = inbox->clear_fault_mgmt_seq_id;
        clearing_this_tick = true;

        /* 仅清除软件锁存；若物理故障仍在，本拍后续 omni_cage_step() 会立刻重新锁存 */
        omni_cage_clear_latched_veto(&fsm->cage);
        fsm->veto_mask = 0U;
        fsm->clear_active_hold = true;
        fsm->clear_hold_cmd_seq = inbox->last_cmd_seq;
        fsm->fsm_state = (uint8_t)OMNI_FSM_STATE_IDLE_LOCKED;
    }

    /* 2. 看门狗裁决（根治 FW-P0-1：显式 hb_seen；CLEAR_FAULT 不再强行跳过过期心跳检查） */
    bool watchdog_ok = true;
    if (inbox->hb_seen && (now_ms - inbox->last_hb_ms) > (int64_t)OMNI_WATCHDOG_TIMEOUT_MS) {
        watchdog_ok = false;
    }

    /* 3. 计算本拍期望状态（CLEAR_FAULT 后必须等上位机发新 seq_id 才允许再次进 ACTIVE） */
    if (fsm->clear_active_hold && inbox->last_cmd_seq != fsm->clear_hold_cmd_seq) {
        fsm->clear_active_hold = false;
    }
    uint8_t desired_fsm = (uint8_t)OMNI_FSM_STATE_IDLE_LOCKED;
    if (!clearing_this_tick && !fsm->clear_active_hold && inbox->req_state == (uint8_t)OMNI_FSM_STATE_ACTIVE) {
        desired_fsm = (uint8_t)OMNI_FSM_STATE_ACTIVE;
    }

    int16_t cmd_vec[OMNI_MAX_DOF] = {0};
    uint8_t cmd_dof = fsm->cage.manifest.dof_count;
    uint16_t extra_veto = 0U;
    if (desired_fsm == (uint8_t)OMNI_FSM_STATE_ACTIVE) {
        if (inbox->v2_active) {
            if (inbox->cmd_embodiment_id != fsm->cage.manifest.embodiment_id ||
                inbox->cmd_ctrl_space != fsm->cage.manifest.ctrl_space) {
                extra_veto |= (uint16_t)OMNI_SAFETY_VETO_DOF_MISMATCH;
                desired_fsm = (uint8_t)OMNI_FSM_STATE_SAFE_STOP;
            } else {
                memcpy(cmd_vec, inbox->cmd_vec, sizeof(cmd_vec));
                cmd_dof = inbox->cmd_dof_count;
            }
        } else if (fsm->cage.manifest.embodiment_id != (uint8_t)OMNI_EMBODIMENT_TYPE_DIFF_CHASSIS_2DOF) {
            /* 非差速底盘本体严禁被旧版 0x101（全零位置）误驱进入 ACTIVE */
            extra_veto |= (uint16_t)OMNI_SAFETY_VETO_DOF_MISMATCH;
            desired_fsm = (uint8_t)OMNI_FSM_STATE_SAFE_STOP;
        }
    }

    int16_t safe_vec[OMNI_MAX_DOF] = {0};
    omni_body_state_t body_state;
    memset(&body_state, 0, sizeof(body_state));
    uint16_t veto = 0U;

    /* 未握手且仍处 IDLE_LOCKED 时：照常读取真实零位/电压/温度遥测，卸力仅开机与 1Hz 补发，杜绝 200Hz 刷爆串口 */
    if (!fsm->handshake_ok && desired_fsm != (uint8_t)OMNI_FSM_STATE_ACTIVE && !clearing_this_tick) {
        veto = (uint16_t)(fsm->veto_mask | extra_veto);
        if (!watchdog_ok) {
            veto |= (uint16_t)OMNI_SAFETY_VETO_HEARTBEAT_TIMEOUT;
        }
        if (fsm->cage.ops.body_read_state != NULL &&
            fsm->cage.ops.body_read_state(&body_state, fsm->cage.manifest.dof_count) != 0) {
            veto |= (uint16_t)OMNI_SAFETY_VETO_ESTOP_HW;
        }
        if (!fsm->boot_relax_sent || (fsm->idle_relax_div % 100U) == 0U) {
            if (fsm->cage.ops.body_emergency_stop != NULL) {
                fsm->cage.ops.body_emergency_stop();
            }
            fsm->boot_relax_sent = true;
        }
        fsm->idle_relax_div++;
        fsm->veto_mask = veto;
        fsm->fsm_state = (veto != 0U) ? (uint8_t)OMNI_FSM_STATE_SAFE_STOP : (uint8_t)OMNI_FSM_STATE_IDLE_LOCKED;
    } else {
        veto = omni_cage_step(
            &fsm->cage,
            fsm->handshake_ok,
            watchdog_ok,
            desired_fsm,
            cmd_vec,
            cmd_dof,
            safe_vec,
            &body_state);
        veto |= extra_veto;
        fsm->cage.latched_veto_bits |= extra_veto;
        fsm->veto_mask = veto;
        if (veto != 0U) {
            fsm->fsm_state = (uint8_t)OMNI_FSM_STATE_SAFE_STOP;
        } else {
            fsm->fsm_state = desired_fsm;
        }
    }

    /* 4. 回填 CLEAR_FAULT 应答（必须基于本拍真实硬件复检后的 veto，杜绝带病清障） */
    if (clearing_this_tick) {
        memset(&out->mgmt_rsp, 0, sizeof(out->mgmt_rsp));
        out->mgmt_rsp.msg_type = (uint8_t)OMNI_MGMT_MSG_TYPE_CLEAR_FAULT;
        out->mgmt_rsp.status = (veto == 0U) ? 0U : 1U;
        out->mgmt_rsp.seq_id = clear_seq_id;
        out->mgmt_rsp.arg_u32 = (uint32_t)veto;
        out->mgmt_rsp.crc16 = omni_crc16_ccitt(
            (const uint8_t *)&out->mgmt_rsp, sizeof(out->mgmt_rsp) - sizeof(uint16_t));
        out->has_mgmt_rsp = true;
    }

    /* 5. 组装同拍同 seq_id / m_ts_ms 的 0x211 + 0x212 遥测对 */
    fsm->tx_seq++;
    const uint16_t seq_id = fsm->tx_seq;
    const uint32_t ts_ms = (uint32_t)now_ms;

    out->emit_v2_tlm = true;
    out->tlm_act.seq_id = seq_id;
    out->tlm_act.m_ts_ms = ts_ms;
    out->tlm_act.echo_cmd_seq = inbox->last_cmd_seq;
    out->tlm_act.embodiment_id = fsm->cage.manifest.embodiment_id;
    out->tlm_act.dof_count = fsm->cage.manifest.dof_count;
    out->tlm_act.fsm_state = fsm->fsm_state;
    out->tlm_act.event_flags = body_state.event_flags;
    if (fsm->handshake_ok) {
        out->tlm_act.event_flags |= (uint8_t)OMNI_EVENT_FLAG_HANDSHAKE_OK;
    }
    if ((body_state.sensor_mask & OMNI_SENSOR_MASK_IMU_OK) != 0U) {
        out->tlm_act.event_flags |= (uint8_t)OMNI_EVENT_FLAG_IMU_VALID;
    }
    out->tlm_act.fault_bits = fsm->veto_mask;
    memcpy(out->tlm_act.pos_vec, body_state.pos_vec, sizeof(out->tlm_act.pos_vec));
    out->tlm_act.max_load_pm = body_state.max_load_pm;
    out->tlm_act.crc16 = omni_crc16_ccitt(
        (const uint8_t *)&out->tlm_act, sizeof(out->tlm_act) - sizeof(uint16_t));

    out->tlm_sen.seq_id = seq_id;
    out->tlm_sen.m_ts_ms = ts_ms;
    memcpy(out->tlm_sen.tactile_mv, body_state.tactile_mv, sizeof(out->tlm_sen.tactile_mv));
    memcpy(out->tlm_sen.imu_accel_mg, body_state.imu_accel_mg, sizeof(out->tlm_sen.imu_accel_mg));
    memcpy(out->tlm_sen.imu_gyro_mdps, body_state.imu_gyro_mdps, sizeof(out->tlm_sen.imu_gyro_mdps));
    out->tlm_sen.bus_mv = body_state.bus_mv;
    out->tlm_sen.total_curr_ma = body_state.total_curr_ma;
    out->tlm_sen.max_temp_dc = body_state.max_temp_dc;
    out->tlm_sen.sensor_mask = body_state.sensor_mask;
    out->tlm_sen.crc16 = omni_crc16_ccitt(
        (const uint8_t *)&out->tlm_sen, sizeof(out->tlm_sen) - sizeof(uint16_t));

    if (emit_legacy_v1) {
        out->emit_legacy_v1 = true;
        out->tlm_v1.seq_id = seq_id;
        out->tlm_v1.m_ts_ms = ts_ms;
        out->tlm_v1.echo_cmd_seq = inbox->last_cmd_seq;
        out->tlm_v1.vx_act_mm_s = (fsm->fsm_state == (uint8_t)OMNI_FSM_STATE_ACTIVE) ? inbox->vx_mm_s : 0;
        out->tlm_v1.wz_act_mrad_s = (fsm->fsm_state == (uint8_t)OMNI_FSM_STATE_ACTIVE) ? inbox->wz_mrad_s : 0;
        out->tlm_v1.fsm_state = fsm->fsm_state;
        out->tlm_v1.fault_bits = fsm->veto_mask;
        out->tlm_v1.crc16 = omni_crc16_ccitt(
            (const uint8_t *)&out->tlm_v1, sizeof(out->tlm_v1) - sizeof(uint16_t));
    }
}
