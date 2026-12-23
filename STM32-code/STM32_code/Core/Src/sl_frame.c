/**
 * sl_frame.c —— 内部帧编解码实现
 *
 * @module 纯字节层模块（不碰 HAL），主机单测 test_sl_frame（59 项）直测。
 *   link_app.c 在 1 ms 主循环里调用；所有协议常量的唯一真源 = A1。
 *
 * 逐条对照 ESP32-code/elder-fall-node/main/stm32_link.c 移植，
 * 保证两条 MCU 的字节序列完全可互操作（含错帧回吐重扫行为）。
 */
#include "sl_frame.h"

#include <string.h>

/** 发送 SEQ：从 1 起自增，0 保留给 ACK（对端 ACK 帧硬写 SEQ=0）。*/
static uint16_t s_next_seq = 1u;

/* ------------------------------------------------------------------ */
/* 基础工具                                                           */
/* ------------------------------------------------------------------ */

/** @brief 小端写 16 位（载荷字段序列化；p 为 NULL 时静默忽略）。 */
void sl_put_u16_le(uint8_t *p, uint16_t v)
{
    if (p == NULL) {
        return;
    }
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

/** @brief 小端写 32 位（TICK / 毫秒时间戳字段）。 */
void sl_put_u32_le(uint8_t *p, uint32_t v)
{
    if (p == NULL) {
        return;
    }
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/** @brief 小端写 IEEE754 float（全工程唯一合法的浮点写点：0x01 高度字段）。 */
void sl_put_f32_le(uint8_t *p, float v)
{
    uint32_t raw;
    memcpy(&raw, &v, sizeof(raw));
    sl_put_u32_le(p, raw);
}

/** @brief 小端读 16 位（p 为 NULL 返回 0）。 */
uint16_t sl_get_u16_le(const uint8_t *p)
{
    if (p == NULL) {
        return 0u;
    }
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

/** @brief 小端读 32 位（p 为 NULL 返回 0）。 */
uint32_t sl_get_u32_le(const uint8_t *p)
{
    if (p == NULL) {
        return 0u;
    }
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
}

/** @brief 小端读 IEEE754 float（0x01 高度字段；读出后立即乘 1000 转毫米）。 */
float sl_get_f32_le(const uint8_t *p)
{
    uint32_t raw = sl_get_u32_le(p);
    float v;
    memcpy(&v, &raw, sizeof(v));
    return v;
}

/** @brief 续算 CRC16/MODBUS（多项式 0xA001、位反转实现）；
 *         分段喂算可避免复制整帧到临时缓冲。 */
uint16_t sl_crc16_continue(uint16_t crc, const uint8_t *buf, uint16_t len)
{
    if (buf == NULL) {
        return crc;
    }
    for (uint16_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)buf[i];
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            if ((crc & 1u) != 0u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

/** @brief 单段 CRC16/MODBUS（初值 0xFFFF）。 */
uint16_t sl_crc16_modbus(const uint8_t *buf, uint16_t len)
{
    return sl_crc16_continue(0xFFFFu, buf, len);
}

/* ------------------------------------------------------------------ */
/* 编码                                                               */
/* ------------------------------------------------------------------ */

/** @brief 指定 SEQ 编码一整帧（重发场景用；常规发送走 sl_encode 自动取 SEQ）。
 *  @return 帧总字节数；0=参数非法或缓冲不够。 */
size_t sl_encode_ex(uint8_t *out, size_t out_cap, uint16_t seq, uint8_t cmd,
                    const void *data, uint16_t len, uint32_t tick)
{
    if (out == NULL) {
        return 0u;
    }
    if (len > SL_MAX_DATA) {
        return 0u;
    }
    if (out_cap < (size_t)(SL_HEADER_LEN + len + 2u)) {
        return 0u;
    }

    out[0] = 0xEBu;
    out[1] = 0x90u;
    out[2] = SL_VERSION;
    out[3] = (uint8_t)((seq >> 8) & 0xFFu); /* SEQ 大端 */
    out[4] = (uint8_t)(seq & 0xFFu);
    out[5] = cmd;
    out[6] = (uint8_t)((len >> 8) & 0xFFu); /* LEN 大端 */
    out[7] = (uint8_t)(len & 0xFFu);
    sl_put_u32_le(&out[8], tick); /* TICK 小端 */

    if ((len > 0u) && (data != NULL)) {
        memcpy(&out[SL_HEADER_LEN], data, (size_t)len);
    }

    /* 分段喂 CRC，避免在栈上再开一个 268 B 的临时缓冲 */
    uint16_t crc = sl_crc16_continue(sl_crc16_modbus(out, SL_HEADER_LEN),
                                     &out[SL_HEADER_LEN], len);
    sl_put_u16_le(&out[SL_HEADER_LEN + len], crc);

    return (size_t)(SL_HEADER_LEN + len + 2u);
}

/** @brief 自动取 SEQ 编码一帧（SEQ 从 1 自增、跳过 0——0 保留给 ACK）。 */
size_t sl_encode(uint8_t *out, size_t out_cap, uint8_t cmd, const void *data,
                 uint16_t len, uint32_t tick)
{
    uint16_t seq = s_next_seq++;
    if (s_next_seq == 0u) {
        s_next_seq = 1u; /* 0 留给 ACK，不参与自增 */
    }
    return sl_encode_ex(out, out_cap, seq, cmd, data, len, tick);
}

/* ------------------------------------------------------------------ */
/* 解码                                                               */
/* ------------------------------------------------------------------ */

static void soft_reset(sl_dec_t *d)
{
    d->state = SL_ST_HEAD1;
    d->idx = 0u;
    d->len = 0u;
    d->data_len = 0u;
    d->in_frame = false;
    /* 注意：replay 缓冲不动 —— 回吐时正要用它 */
}

/** @brief 复位解码器到找头态（回吐缓冲 replay 不清，见 soft_reset 内注释）。 */
void sl_dec_init(sl_dec_t *d)
{
    if (d == NULL) {
        return;
    }
    memset(d, 0, sizeof(*d));
    d->state = SL_ST_HEAD1;
}

/**
 * 把 buf 里 n 个字节塞进回吐缓冲并复位状态机。
 *
 * 如果当前还有未处理的回吐字节（replay_pos < replay_len，说明正在 drain 里），
 * 先把剩余部分挪到头部再追加，保证「回吐中再回吐」不丢字节。
 */
static void replay_begin(sl_dec_t *d, const uint8_t *buf, uint16_t n)
{
    if (n > SL_REPLAY_MAX) {
        n = SL_REPLAY_MAX;
    }

    if (d->replay_pos < d->replay_len) {
        uint16_t remain = (uint16_t)(d->replay_len - d->replay_pos);
        if (remain > SL_REPLAY_MAX) {
            remain = SL_REPLAY_MAX;
        }
        memmove(d->replay, &d->replay[d->replay_pos], (size_t)remain);
        d->replay_len = remain;
        d->replay_pos = 0u;
    } else {
        d->replay_len = 0u;
        d->replay_pos = 0u;
    }

    if ((uint16_t)(d->replay_len + n) > SL_REPLAY_MAX) {
        n = (uint16_t)(SL_REPLAY_MAX - d->replay_len);
    }
    if (n > 0u) {
        memcpy(&d->replay[d->replay_len], buf, (size_t)n);
        d->replay_len = (uint16_t)(d->replay_len + n);
    }

    soft_reset(d);
}

/**
 * @brief  逐字节喂给解码状态机（主循环里每收一字节调一次）。
 * @param  fr      成帧时的输出槽（仅在返回 SL_BYTE_FRAME 时有效）。
 * @return SL_BYTE_MORE=继续喂；SL_BYTE_FRAME=fr 已填好一帧；
 *         SL_BYTE_ERROR=本字节导致帧错（调用方应立即 sl_dec_drain 回吐重扫）。
 * @note    回吐三细节（§3.4，双端一致）：VER 错回吐「0x90+坏字节」；
 *          LEN 非法不回吐（避免把垃圾再扫一遍）；CRC 错只回吐
 *          DATA+CRC（头已验合法，真帧头多半藏在 DATA 里）。*/
int sl_dec_feed(sl_dec_t *d, uint8_t byte, uint32_t now_ms, sl_frame_t *fr)
{
    if ((d == NULL) || (fr == NULL)) {
        return SL_BYTE_MORE;
    }

    switch (d->state) {
    case SL_ST_HEAD1:
        if (byte == 0xEBu) {
            d->hdr[0] = byte;
            d->state = SL_ST_HEAD2;
            d->in_frame = true;
            d->frame_start_ms = now_ms;
        }
        break;

    case SL_ST_HEAD2:
        if (byte == 0x90u) {
            d->hdr[1] = byte;
            d->state = SL_ST_VERSION;
        } else if (byte == 0xEBu) {
            /* EB EB：前一个是假头，当前这个才是头，留在 HEAD2 */
            d->hdr[0] = byte;
        } else {
            soft_reset(d);
        }
        break;

    case SL_ST_VERSION:
        if (byte == SL_VERSION) {
            d->hdr[2] = byte;
            d->state = SL_ST_SEQ_H;
        } else {
            d->frames_err++;
            d->ver_err++;
            /* 回吐 0x90 与坏字节：0x90 会被当 HEAD1 忽略，坏字节重新找头 */
            uint8_t tail[2];
            tail[0] = 0x90u;
            tail[1] = byte;
            replay_begin(d, tail, 2u);
            return SL_BYTE_ERROR;
        }
        break;

    case SL_ST_SEQ_H:
        d->hdr[3] = byte;
        d->state = SL_ST_SEQ_L;
        break;

    case SL_ST_SEQ_L:
        d->hdr[4] = byte;
        d->state = SL_ST_CMD;
        break;

    case SL_ST_CMD:
        d->hdr[5] = byte;
        d->state = SL_ST_LEN_H;
        break;

    case SL_ST_LEN_H:
        d->hdr[6] = byte;
        d->state = SL_ST_LEN_L;
        break;

    case SL_ST_LEN_L: {
        d->hdr[7] = byte;
        d->len = (uint16_t)(((uint16_t)d->hdr[6] << 8) | (uint16_t)d->hdr[7]);
        if (d->len > SL_MAX_DATA) {
            /* LEN 非法：整帧作废，不回吐（否则会把垃圾再扫一遍） */
            d->frames_err++;
            d->len_err++;
            soft_reset(d);
            return SL_BYTE_ERROR;
        }
        d->idx = 8u;
        d->data_len = 0u;
        d->state = SL_ST_TICK;
        break;
    }

    case SL_ST_TICK:
        d->hdr[d->idx] = byte;
        d->idx++;
        if (d->idx >= SL_HEADER_LEN) {
            /* 头部收完必须把 idx 归零：CRC 状态用 idx 区分高低字节，
             * 若留着 12，LEN=0 的帧（0x11 取消、ACK）会把 CRC 低字节
             * 当成高字节，整帧必被误判为校验失败。
             * 对端 sl_feed 在 TICK 分支里显式 dec->idx = 0u，此处与之对齐。 */
            d->idx = 0u;
            d->state = (d->len == 0u) ? SL_ST_CRC : SL_ST_DATA;
        }
        break;

    case SL_ST_DATA:
        d->data[d->data_len] = byte;
        d->data_len++;
        if (d->data_len >= d->len) {
            d->state = SL_ST_CRC;
            d->idx = 0u;
        }
        break;

    case SL_ST_CRC: {
        /* CRC 两个字节小端：先低后高 */
        if (d->idx == 0u) {
            d->crc_calc = (uint16_t)byte; /* 暂存低字节 */
            d->idx = 1u;
            break;
        }
        uint16_t got = (uint16_t)(d->crc_calc | ((uint16_t)byte << 8));

        uint16_t calc = sl_crc16_modbus(d->hdr, SL_HEADER_LEN);
        calc = sl_crc16_continue(calc, d->data, d->len);

        if (calc != got) {
            d->frames_err++;
            d->crc_err++;
            /* 关键：只回吐 DATA + CRC，不回吐头 12 字节。
             * 头已经确认过 0xEB90/VER/LEN 合法，问题多半是「假帧头」，
             * 真帧的起点就藏在 DATA 里。 */
            if (d->len > 0u) {
                memcpy(d->replay, d->data, (size_t)d->len);
            }
            sl_put_u16_le(&d->replay[d->len], got);
            replay_begin(d, d->replay, (uint16_t)(d->len + 2u));
            return SL_BYTE_ERROR;
        }

        /* 先存局部再 soft_reset，否则字段被清掉 */
        fr->seq = (uint16_t)(((uint16_t)d->hdr[3] << 8) | (uint16_t)d->hdr[4]);
        fr->cmd = d->hdr[5];
        fr->len = d->len;
        fr->tick = sl_get_u32_le(&d->hdr[8]);
        fr->data = (d->len > 0u) ? d->data : NULL;

        d->frames_ok++;
        soft_reset(d);
        return SL_BYTE_FRAME;
    }

    default:
        soft_reset(d);
        break;
    }

    return SL_BYTE_MORE;
}

/** @brief 把回吐缓冲里剩余字节重喂解码器；返回 1 表示又解出一帧（fr 由
 *         调用方传入——注意 drain 里再 feed 出错可能再次 replay_begin，
 *         memmove 而非 memcpy 正是为这种「回吐中再回吐」准备的）。 */
int sl_dec_drain(sl_dec_t *d, uint32_t now_ms, sl_frame_t *fr)
{
    if ((d == NULL) || (fr == NULL)) {
        return 0;
    }
    while (d->replay_pos < d->replay_len) {
        uint8_t b = d->replay[d->replay_pos];
        d->replay_pos++;
        if (sl_dec_feed(d, b, now_ms, fr) == SL_BYTE_FRAME) {
            return 1;
        }
    }
    d->replay_len = 0u;
    d->replay_pos = 0u;
    return 0;
}

/** @brief 半包超时：收头后 SL_FRAME_TIMEOUT_MS 内没收完则丢弃整帧。
 *  @return true=本次发生超时丢弃（调用方计一次 rx_error）。*/
bool sl_dec_check_timeout(sl_dec_t *d, uint32_t now_ms)
{
    if ((d == NULL) || !d->in_frame) {
        return false;
    }
    if ((uint32_t)(now_ms - d->frame_start_ms) < SL_FRAME_TIMEOUT_MS) {
        return false;
    }
    d->timeout_drop++;
    d->frames_err++;
    soft_reset(d);
    return true;
}

/** @brief 命令字 → 名字（日志/OLED 显示用；未知命令返回 "UNKNOWN"）。 */
const char *sl_cmd_name(uint8_t cmd)
{
    switch (cmd) {
    case SL_CMD_RADAR_STATUS: return "RADAR_STATUS";
    case SL_CMD_PIR:          return "PIR";
    case SL_CMD_MQ:           return "MQ";
    case SL_CMD_VOICE:        return "VOICE";
    case SL_CMD_FALL:         return "FALL";
    case SL_CMD_CANCEL_ALARM: return "CANCEL_ALARM";
    case SL_CMD_ACK:          return "ACK";
    case SL_CMD_STAY:         return "STAY";
    case SL_CMD_ANNOUNCE:     return "ANNOUNCE";
    default:                  return "UNKNOWN";
    }
}
