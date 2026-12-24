/*
 * M-core 纯 C11 单写者状态机与 v0.2.0 协议引擎（零 Zephyr 依赖，可在宿主 GCC 与 STM32 共同编译）。
 *
 * SOA 解耦约束：
 *   - 本模块只依赖 omni_proto.h 与 body_adapter.h，不碰 Zbus / CAN 驱动 / UART / GPIO；
 *   - 单写者铁律：仅 mcore_fsm_step() 有权修改 fsm_state、veto_mask、handshake_ok 与安全铁笼；
 *   - bus_tid 只向只读/覆盖式收件箱 mcore_inbox_t 写入最新已验签命令与递增请求序号，根治双写者 Lost Update。
 */
#ifndef OMNI_MCORE_FSM_H_
#define OMNI_MCORE_FSM_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "body_adapter.h"
#include "omni_proto.h"

#define OMNI_MANIFEST_REQ_BYTES 9U
#define OMNI_MANIFEST_RSP_BYTES 21U

typedef struct {
    uint8_t proto_major;
    uint8_t proto_minor;
    uint8_t min_compat_minor;
    uint8_t expected_embodiment_id;
    uint32_t wire_hash;
    uint8_t expected_dof_count;
} omni_manifest_req_t;

/* 由接收线程（bus_tid）单向填充的命令收件箱快照（严禁在此携带安全裁决字段） */
typedef struct {
    bool hb_seen;                  /* 显式首帧到达标记（根治 FW-P0-1：禁止用 last_hb_ms > 0 判断） */
    int64_t last_hb_ms;            /* 最近一次通过 CRC16 验签的 0x101/0x111 到达时刻 (ms) */
    uint16_t last_cmd_seq;
    bool v2_active;
    uint8_t req_state;
    uint8_t exec_mode;
    uint8_t cmd_embodiment_id;
    uint8_t cmd_ctrl_space;
    uint8_t cmd_dof_count;
    int16_t cmd_vec[OMNI_MAX_DOF];
    int16_t vx_mm_s;
    int16_t wz_mrad_s;

    /* 事务请求采用单调序号而非裸 bool，避免控制线程漏读或双线程覆写 */
    uint32_t handshake_req_seq;
    uint16_t handshake_mgmt_seq_id;
    omni_manifest_req_t handshake_req;

    uint32_t clear_fault_req_seq;
    uint16_t clear_fault_mgmt_seq_id;
} mcore_inbox_t;

typedef struct {
    omni_safety_cage_t cage;
    uint8_t fsm_state;
    uint16_t veto_mask;
    bool handshake_ok;
    uint16_t tx_seq;
    bool clear_active_hold; /* CLEAR_FAULT 后强制保持 IDLE_LOCKED，直到收到新的显式请求 */
    uint16_t clear_hold_cmd_seq;
    uint32_t last_handled_handshake_seq;
    uint32_t last_handled_clear_fault_seq;
    uint32_t bad_crc_drops;
    uint32_t idle_relax_div;
    bool boot_relax_sent;
} mcore_fsm_t;

typedef struct {
    bool emit_v2_tlm;
    omni_tlm_actuator_fast_t tlm_act; /* 0x211（与 0x212 共享 seq_id 与 m_ts_ms） */
    omni_tlm_sensor_sync_t tlm_sen;   /* 0x212 */

    bool emit_legacy_v1;
    omni_tlm_chassis_fast_t tlm_v1;   /* 0x201（兼容旧 v0.1 监控工具） */

    bool has_mgmt_rsp;
    omni_sys_mgmt_rsp_t mgmt_rsp;     /* 0x302 */
} mcore_tick_output_t;

/* 初始化单写者 FSM 并初始化底层 Body Adapter 安全铁笼；返回 0 成功，负值拒绝上电。 */
int mcore_fsm_init(mcore_fsm_t *fsm, const omni_body_adapter_ops_t *ops);

/*
 * 解码一帧已过硬件过滤的 CAN-FD RX 帧并更新收件箱（可由 bus_tid 调用）。
 * 返回 0 表示已接收并验签；负值表示忽略（CRC 错误/未知 ID/长度不足），绝不喂狗。
 */
int mcore_fsm_ingest_can_rx(
    mcore_inbox_t *inbox,
    uint32_t can_id,
    const uint8_t *data,
    size_t data_len,
    int64_t now_ms,
    uint32_t *bad_crc_counter);

/*
 * 单写者 100Hz 周期步进（前置条件：仅由最高优先级 ctrl_tid 调用）。
 * emit_legacy_v1=true 时额外产出 0x201 兼容帧。
 */
void mcore_fsm_step(
    mcore_fsm_t *fsm,
    const mcore_inbox_t *inbox,
    int64_t now_ms,
    bool emit_legacy_v1,
    mcore_tick_output_t *out);

/* 显式小端编解码辅助（避免结构体填充差异，保证与 Python frame_sync.py 逐字节一致） */
int mcore_decode_manifest_req(const uint8_t payload[48], uint8_t payload_len, omni_manifest_req_t *out);
void mcore_encode_manifest_rsp(
    const omni_body_manifest_t *manifest,
    bool accepted,
    uint16_t reject_veto_bits,
    uint8_t out_payload[48]);

#endif /* OMNI_MCORE_FSM_H_ */
