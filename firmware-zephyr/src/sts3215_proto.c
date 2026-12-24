/*
 * 飞特 STS3215 / ST3215 串行总线舵机纯 C11 协议编解码器实现。
 */
#include "sts3215_proto.h"

#include <string.h>

static uint16_t read_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static bool is_valid_unicast_id(uint8_t id)
{
    return id <= 253U;
}

uint8_t sts3215_checksum(const uint8_t *body, size_t len)
{
    uint32_t sum = 0U;
    if (body == NULL) {
        return 0xFFU;
    }
    for (size_t i = 0U; i < len; ++i) {
        sum += body[i];
    }
    return (uint8_t)((~sum) & 0xFFU);
}

int sts3215_encode_ping(uint8_t id, uint8_t *buf, size_t cap)
{
    const size_t total = 6U;
    if (buf == NULL || cap < total || !is_valid_unicast_id(id)) {
        return -1;
    }
    buf[0] = STS3215_HEADER_BYTE;
    buf[1] = STS3215_HEADER_BYTE;
    buf[2] = id;
    buf[3] = 2U; /* Instr + Checksum */
    buf[4] = STS3215_INSTR_PING;
    buf[5] = sts3215_checksum(&buf[2], 3U);
    return (int)total;
}

int sts3215_encode_write_u8(uint8_t id, uint8_t reg, uint8_t val, uint8_t *buf, size_t cap)
{
    const size_t total = 8U;
    if (buf == NULL || cap < total || (!is_valid_unicast_id(id) && id != STS3215_BROADCAST_ID)) {
        return -1;
    }
    buf[0] = STS3215_HEADER_BYTE;
    buf[1] = STS3215_HEADER_BYTE;
    buf[2] = id;
    buf[3] = 4U; /* Instr + Reg + Val + Checksum */
    buf[4] = STS3215_INSTR_WRITE;
    buf[5] = reg;
    buf[6] = val;
    buf[7] = sts3215_checksum(&buf[2], 5U);
    return (int)total;
}

int sts3215_encode_read(uint8_t id, uint8_t start_reg, uint8_t read_len, uint8_t *buf, size_t cap)
{
    const size_t total = 8U;
    if (buf == NULL || cap < total || !is_valid_unicast_id(id) || read_len == 0U) {
        return -1;
    }
    buf[0] = STS3215_HEADER_BYTE;
    buf[1] = STS3215_HEADER_BYTE;
    buf[2] = id;
    buf[3] = 4U; /* Instr + StartReg + ReadLen + Checksum */
    buf[4] = STS3215_INSTR_READ;
    buf[5] = start_reg;
    buf[6] = read_len;
    buf[7] = sts3215_checksum(&buf[2], 5U);
    return (int)total;
}

int sts3215_encode_sync_write_pos(
    const uint8_t ids[],
    const uint16_t pos[],
    const uint16_t speed[],
    uint8_t count,
    uint8_t *buf,
    size_t cap)
{
    if (ids == NULL || pos == NULL || buf == NULL || count == 0U) {
        return -1;
    }
    const size_t body_len = 4U + (size_t)count * (1U + STS3215_SYNC_WRITE_ENTRY_BYTES);
    if (body_len > 255U) {
        return -1;
    }
    const size_t total = 4U + body_len; /* Header(2) + ID(1) + Len(1) + body_len */
    if (cap < total) {
        return -2;
    }

    buf[0] = STS3215_HEADER_BYTE;
    buf[1] = STS3215_HEADER_BYTE;
    buf[2] = STS3215_BROADCAST_ID;
    buf[3] = (uint8_t)body_len;
    buf[4] = STS3215_INSTR_SYNC_WRITE;
    buf[5] = STS3215_REG_GOAL_POS;
    buf[6] = STS3215_SYNC_WRITE_ENTRY_BYTES;

    size_t idx = 7U;
    for (uint8_t i = 0U; i < count; ++i) {
        if (!is_valid_unicast_id(ids[i])) {
            return -1;
        }
        const uint16_t clamped_pos = (pos[i] > STS3215_POS_MAX_TICKS) ? STS3215_POS_MAX_TICKS : pos[i];
        const uint16_t spd = (speed != NULL) ? speed[i] : 0U;
        buf[idx++] = ids[i];
        buf[idx++] = (uint8_t)(clamped_pos & 0xFFU);
        buf[idx++] = (uint8_t)((clamped_pos >> 8U) & 0xFFU);
        buf[idx++] = 0U; /* Goal Time = 0（按 Goal Speed 执行） */
        buf[idx++] = 0U;
        buf[idx++] = (uint8_t)(spd & 0xFFU);
        buf[idx++] = (uint8_t)((spd >> 8U) & 0xFFU);
    }

    buf[idx] = sts3215_checksum(&buf[2], idx - 2U);
    return (int)total;
}

int sts3215_encode_sync_read(
    const uint8_t ids[],
    uint8_t count,
    uint8_t start_reg,
    uint8_t read_len,
    uint8_t *buf,
    size_t cap)
{
    if (ids == NULL || buf == NULL || count == 0U || read_len == 0U) {
        return -1;
    }
    const size_t body_len = 4U + (size_t)count;
    if (body_len > 255U) {
        return -1;
    }
    const size_t total = 4U + body_len;
    if (cap < total) {
        return -2;
    }

    buf[0] = STS3215_HEADER_BYTE;
    buf[1] = STS3215_HEADER_BYTE;
    buf[2] = STS3215_BROADCAST_ID;
    buf[3] = (uint8_t)body_len;
    buf[4] = STS3215_INSTR_SYNC_READ;
    buf[5] = start_reg;
    buf[6] = read_len;

    size_t idx = 7U;
    for (uint8_t i = 0U; i < count; ++i) {
        if (!is_valid_unicast_id(ids[i])) {
            return -1;
        }
        buf[idx++] = ids[i];
    }

    buf[idx] = sts3215_checksum(&buf[2], idx - 2U);
    return (int)total;
}

int sts3215_parse_status_frame(
    const uint8_t *buf,
    size_t len,
    uint8_t expected_id,
    uint8_t *out_err,
    uint8_t *out_params,
    size_t max_params,
    size_t *out_param_len,
    size_t *out_consumed)
{
    if (buf == NULL || out_err == NULL || out_param_len == NULL) {
        return -1;
    }
    if (len < 6U) {
        return -2;
    }

    for (size_t start = 0U; start + 6U <= len; ++start) {
        if (buf[start] != STS3215_HEADER_BYTE || buf[start + 1U] != STS3215_HEADER_BYTE) {
            continue;
        }
        if (buf[start + 2U] != expected_id) {
            continue;
        }
        const uint8_t frame_len = buf[start + 3U];
        if (frame_len < 2U) {
            continue;
        }
        const size_t total = 4U + (size_t)frame_len;
        if (start + total > len) {
            continue;
        }
        const uint8_t expected_cksum = sts3215_checksum(&buf[start + 2U], total - 3U);
        if (buf[start + total - 1U] != expected_cksum) {
            continue;
        }

        const size_t param_len = (size_t)frame_len - 2U;
        if (param_len > max_params || (param_len > 0U && out_params == NULL)) {
            if (out_consumed != NULL) {
                *out_consumed = start + total;
            }
            return -3;
        }
        *out_err = buf[start + 4U];
        if (param_len > 0U) {
            memcpy(out_params, &buf[start + 5U], param_len);
        }
        *out_param_len = param_len;
        if (out_consumed != NULL) {
            *out_consumed = start + total;
        }
        return 0;
    }

    return -2;
}

int sts3215_decode_telemetry(const uint8_t params[STS3215_TLM_LEN], sts3215_telemetry_t *out)
{
    if (params == NULL || out == NULL) {
        return -1;
    }
    memset(out, 0, sizeof(*out));
    out->pos_ticks = (uint16_t)(read_u16_le(&params[0]) & 0x0FFFU);
    const uint16_t load_raw = read_u16_le(&params[4]);
    const uint16_t load_mag = (uint16_t)(load_raw & 0x03FFU);
    out->load_pm = (load_mag > 1000U) ? 1000U : load_mag;
    out->load_dir = (uint8_t)((load_raw >> 10U) & 0x01U);
    out->bus_mv = (uint16_t)((uint16_t)params[6] * 100U);
    out->temp_dc = (int16_t)((int16_t)params[7] * 10);
    /* STS3215 电流寄存器分辨率约为 6.5 mA/step -> (raw * 13) / 2 */
    const uint32_t curr_raw = read_u16_le(&params[13]);
    const uint32_t curr_ma = (curr_raw * 13U) / 2U;
    out->curr_ma = (curr_ma > 65535U) ? 65535U : (uint16_t)curr_ma;
    return 0;
}
