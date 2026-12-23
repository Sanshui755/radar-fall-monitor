/**
 * 链路 B：STM32 <-> ESP32 节点内部帧（0xEB90）编解码实现
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §1–§3
 *
 * 线程/任务上下文：sl_feed / sl_replay_pump 只在 stm32_rx 接收任务里跑
 * （stm32_uart.c）；sl_encode* 由接收任务（0x12 确认）与主循环（0x01/0x11/0x14）
 * 两个上下文调用，s_next_seq 的读-改-写依赖「两处调用不会真并发」的节拍事实
 * （确认在接收任务即时发，转发在主循环 20 ms 节拍发），理论上有窄竞态，
 * 最坏后果只是两帧 SEQ 相同——均非需确认帧，对端不校验 ESP32 帧的 SEQ。
 * 本模块纯逻辑、不依赖 ESP-IDF，可在主机上单测（test/sl_test.c）。
 */
#include "stm32_link.h"

#include <string.h>

/** 发送方 SEQ 初值。0 也合法，但开机从 1 起更便于日志辨认。*/
static uint16_t s_next_seq = 1u;

uint16_t sl_crc16_continue(uint16_t crc, const uint8_t *buf, uint16_t len)
{
    if (buf == NULL) {
        return crc;
    }
    for (uint16_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (uint8_t b = 0; b < 8u; b++) {
            if ((crc & 0x0001u) != 0u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

uint16_t sl_crc16_modbus(const uint8_t *buf, uint16_t len)
{
    return sl_crc16_continue(0xFFFFu, buf, len);
}

void sl_decoder_init(sl_decoder_t *dec)
{
    if (dec == NULL) {
        return;
    }
    /* 全清零：调用方常用未初始化的栈变量直接 init，
     * 若这里先读后写会把垃圾值当统计数恢复回来。 */
    memset(dec, 0, sizeof(*dec));
    dec->state = SL_ST_HEAD1;
}

void sl_decoder_reset_state(sl_decoder_t *dec)
{
    if (dec == NULL) {
        return;
    }
    /* 只复位状态机与帧内缓存，保留统计计数（接收任务重同步时用这个） */
    dec->state = SL_ST_HEAD1;
    dec->idx = 0u;
    dec->len = 0u;
    dec->data_len = 0u;
    dec->in_frame = false;
    dec->replay_len = 0u;
    dec->replay_pos = 0u;
}

void sl_decoder_reset_stats(sl_decoder_t *dec)
{
    if (dec == NULL) {
        return;
    }
    dec->frames_ok = 0u;
    dec->frames_err = 0u;
    dec->crc_err = 0u;
    dec->len_err = 0u;
    dec->ver_err = 0u;
    dec->timeout_drop = 0u;
}

uint16_t sl_get_u16_le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

uint32_t sl_get_u32_le(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

float sl_get_f32_le(const uint8_t *p)
{
    uint32_t u = sl_get_u32_le(p);
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

void sl_put_u16_le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

void sl_put_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

void sl_put_f32_le(uint8_t *p, float v)
{
    uint32_t u;
    memcpy(&u, &v, sizeof(u));
    sl_put_u32_le(p, u);
}

void sl_encode_set_next_seq(uint16_t seq)
{
    s_next_seq = seq;
}

uint16_t sl_encode_next_seq(void)
{
    return s_next_seq;
}

size_t sl_encode_ex(uint8_t *out, size_t out_cap, uint16_t seq, uint8_t cmd,
                    const void *data, uint16_t len, uint32_t tick)
{
    if (out == NULL) {
        return 0u;
    }
    if (len > SL_MAX_DATA) {
        return 0u;
    }
    size_t total = (size_t)SL_HEADER_LEN + (size_t)len + 2u;
    if (out_cap < total) {
        return 0u;
    }

    out[0] = 0xEBu;
    out[1] = 0x90u;
    out[2] = SL_VERSION;
    out[3] = (uint8_t)((seq >> 8) & 0xFFu);   /* SEQ 大端 */
    out[4] = (uint8_t)(seq & 0xFFu);
    out[5] = cmd;
    out[6] = (uint8_t)((len >> 8) & 0xFFu);   /* LEN 大端 */
    out[7] = (uint8_t)(len & 0xFFu);
    sl_put_u32_le(&out[8], tick);             /* TICK 小端 */

    if (len > 0u && data != NULL) {
        memcpy(&out[SL_HEADER_LEN], data, len);
    } else if (len > 0u) {
        memset(&out[SL_HEADER_LEN], 0, len);
    }

    uint16_t crc = sl_crc16_modbus(out, (uint16_t)(SL_HEADER_LEN + len));
    sl_put_u16_le(&out[SL_HEADER_LEN + len], crc);
    return total;
}

size_t sl_encode(uint8_t *out, size_t out_cap, uint8_t cmd,
                 const void *data, uint16_t len, uint32_t tick)
{
    uint16_t seq = s_next_seq;
    size_t n = sl_encode_ex(out, out_cap, seq, cmd, data, len, tick);
    if (n > 0u) {
        s_next_seq = (uint16_t)(seq + 1u);
    }
    return n;
}

/**
 * 整个解码器的复位：状态机回 HEAD1，同时清掉帧内缓存。
 * 注意保留统计计数。
 */
static void soft_reset(sl_decoder_t *dec)
{
    /* 只复位状态机，不动 replay 缓冲（回吐时正要用它） */
    dec->state = SL_ST_HEAD1;
    dec->idx = 0u;
    dec->len = 0u;
    dec->data_len = 0u;
    dec->in_frame = false;
}

/**
 * 头校验失败后的重同步：回吐已消费的字节，让其中可能存在的
 * 0xEB 0x90 重新有机会成为帧头。
 *
 * 与雷达 TF 链路同一个教训（见 docs/通信协议_LD6002C_TF帧.md 附录 C）：
 * 「校验失败即丢弃整帧、从下一个帧头重新同步」会把紧随其后的真帧
 * 永久错位，因为假帧头已经吃掉了真帧的开头几个字节。
 */
void sl_replay_begin(sl_decoder_t *dec, const uint8_t *buf, size_t n)
{
    if (dec == NULL) {
        return;
    }
    if (buf == NULL || n == 0u) {
        soft_reset(dec);
        return;
    }
    if (n > SL_REPLAY_MAX) {
        n = SL_REPLAY_MAX;
    }

    if (dec->replay_pos < dec->replay_len) {
        /* 正在 pump 中又发生回吐：把未处理部分先挪到前面，再追加新字节。
         * 未处理部分 + 新字节可能超容量，此时丢掉最早的部分（它已经被扫过一遍）。 */
        size_t keep = (size_t)(dec->replay_len - dec->replay_pos);
        if (keep > SL_REPLAY_MAX) {
            keep = SL_REPLAY_MAX;
        }
        memmove(dec->replay, &dec->replay[dec->replay_pos], keep);
        if (keep + n > SL_REPLAY_MAX) {
            n = (SL_REPLAY_MAX > keep) ? (SL_REPLAY_MAX - keep) : 0u;
        }
        memmove(&dec->replay[keep], buf, n);
        dec->replay_len = (uint16_t)(keep + n);
        dec->replay_pos = 0u;
    } else {
        memmove(dec->replay, buf, n);
        dec->replay_len = (uint16_t)n;
        dec->replay_pos = 0u;
    }
    soft_reset(dec);
}

bool sl_replay_pending(const sl_decoder_t *dec)
{
    return (dec != NULL) && (dec->replay_pos < dec->replay_len);
}

size_t sl_replay_pump(sl_decoder_t *dec, uint32_t now_ms, sl_frame_t *out)
{
    if (dec == NULL) {
        return 0u;
    }
    size_t frames = 0u;
    /* 注意：pump 期间 dec->replay_pos 只增不减，且不会再有新的回吐插入，
     * 所以这里用独立游标局部推进，避免与 sl_feed 内部的回吐互相踩。 */
    while (dec->replay_pos < dec->replay_len) {
        uint8_t b = dec->replay[dec->replay_pos];
        dec->replay_pos++;
        sl_status_t st = SL_OK;
        if (sl_feed(dec, b, now_ms, out, &st) == SL_BYTE_FRAME) {
            frames++;
        }
    }
    dec->replay_len = 0u;
    dec->replay_pos = 0u;
    return frames;
}

sl_byte_result_t sl_feed(sl_decoder_t *dec, uint8_t byte, uint32_t now_ms,
                         sl_frame_t *out, sl_status_t *status)
{
    if (status != NULL) {
        *status = SL_OK;
    }
    if (dec == NULL) {
        if (status != NULL) {
            *status = SL_ERR_NULL;
        }
        return SL_BYTE_ERROR;
    }

    /* ---------------- HEAD1：找 0xEB ---------------- */
    if (dec->state == SL_ST_HEAD1) {
        if (byte == 0xEBu) {
            dec->hdr[0] = byte;
            dec->state = SL_ST_HEAD2;
            dec->in_frame = true;
            dec->frame_start_ms = now_ms;
            dec->idx = 0u;
        }
        return SL_BYTE_CONTINUE;
    }

    /* ---------------- HEAD2：找 0x90 ---------------- */
    if (dec->state == SL_ST_HEAD2) {
        if (byte == 0x90u) {
            dec->hdr[1] = byte;
            dec->idx = 0u;
            dec->state = SL_ST_VERSION;
            return SL_BYTE_CONTINUE;
        }
        if (byte == 0xEBu) {
            /* 0xEB 0xEB ... ：第二个 0xEB 可能就是真帧头，留在 HEAD2 等下一个字节。
             * 注意不能再走一次「本字节既是 HEAD1 又要看下一字节」——那就是这里。 */
            dec->hdr[0] = byte;
            dec->idx = 0u;
            dec->state = SL_ST_HEAD2;
            return SL_BYTE_CONTINUE;
        }
        soft_reset(dec);
        return SL_BYTE_CONTINUE;
    }

    /* ---------------- VERSION ---------------- */
    if (dec->state == SL_ST_VERSION) {
        /* 版本错：不整帧丢弃，而是把已收的 HEAD1/HEAD2 与本字节回吐重扫，
         * 避免假帧头吃掉后面真帧的开头。 */
        if (byte != SL_VERSION) {
            dec->frames_err++;
            dec->ver_err++;
            {
                const uint8_t tail[3] = { 0xEBu, 0x90u, byte };
                /* 只重扫最后两字节：0x90 与错误字节。头 0xEB 已确认不可能再当 SOF 之下的
                 * 有效头（否则本帧不会走到这里），少吐一字节能减少无谓重扫。 */
                sl_replay_begin(dec, &tail[1], 2u);
            }
            if (status != NULL) {
                *status = SL_ERR_VERSION;
            }
            return SL_BYTE_ERROR;
        }
        dec->hdr[2] = byte;
        dec->idx = 0u;
        dec->state = SL_ST_SEQ;
        return SL_BYTE_CONTINUE;
    }

    /* ---------------- SEQ（2 字节大端） ---------------- */
    if (dec->state == SL_ST_SEQ) {
        dec->hdr[3u + dec->idx] = byte;
        dec->idx++;
        if (dec->idx == 2u) {
            dec->seq = (uint16_t)(((uint16_t)dec->hdr[3] << 8) | (uint16_t)dec->hdr[4]);
            dec->idx = 0u;
            dec->state = SL_ST_CMD;
        }
        return SL_BYTE_CONTINUE;
    }

    /* ---------------- CMD ---------------- */
    if (dec->state == SL_ST_CMD) {
        dec->hdr[5] = byte;
        dec->cmd = byte;
        dec->idx = 0u;
        dec->state = SL_ST_LEN;
        return SL_BYTE_CONTINUE;
    }

    /* ---------------- LEN（2 字节大端） ---------------- */
    if (dec->state == SL_ST_LEN) {
        dec->hdr[6u + dec->idx] = byte;
        dec->idx++;
        if (dec->idx == 2u) {
            uint16_t len = (uint16_t)(((uint16_t)dec->hdr[6] << 8) | (uint16_t)dec->hdr[7]);
            dec->idx = 0u;
            if (len > SL_MAX_DATA) {
                /* LEN 越界：本帧作废。此时帧头已不可信，回吐 HEAD 两字节重扫风险更大，
                 * 直接从当前字节之后重新找 0xEB。 */
                dec->frames_err++;
                dec->len_err++;
                soft_reset(dec);
                if (status != NULL) {
                    *status = SL_ERR_TOO_LONG;
                }
                return SL_BYTE_ERROR;
            }
            dec->len = len;
            dec->state = SL_ST_TICK;
        }
        return SL_BYTE_CONTINUE;
    }

    /* ---------------- TICK（4 字节小端） ---------------- */
    if (dec->state == SL_ST_TICK) {
        dec->hdr[8u + dec->idx] = byte;
        dec->idx++;
        if (dec->idx == 4u) {
            dec->tick = sl_get_u32_le(&dec->hdr[8]);
            dec->idx = 0u;
            dec->data_len = 0u;
            dec->state = (dec->len == 0u) ? SL_ST_CRC : SL_ST_DATA;
        }
        return SL_BYTE_CONTINUE;
    }

    /* ---------------- DATA ---------------- */
    if (dec->state == SL_ST_DATA) {
        /* 下标保护理论上到不了：LEN 在收齐时已验证 ≤ SL_MAX_DATA。
         * 保留这一层判断是防御式编程——将来若有人放宽 LEN 校验，
         * 这里宁可丢字节也不允许越界写。 */
        if (dec->data_len < SL_MAX_DATA) {
            dec->data[dec->data_len] = byte;
        }
        dec->data_len++;
        if (dec->data_len >= dec->len) {
            dec->state = SL_ST_CRC;
            dec->idx = 0u;
        }
        return SL_BYTE_CONTINUE;
    }

    /* ---------------- CRC（2 字节小端） ---------------- */
    if (dec->state == SL_ST_CRC) {
        if (dec->idx == 0u) {
            dec->crc_calc = byte;                        /* CRC 低字节先到 */
        } else {
            dec->crc_calc = (uint16_t)(dec->crc_calc | ((uint16_t)byte << 8));
        }
        dec->idx++;
        if (dec->idx == 2u) {
            uint16_t got = dec->crc_calc;

            /* 头部 12 字节 + DATA 分两段喂同一个 CRC，避免在栈上开 270 字节缓冲
             * （本函数会因重同步回吐而递归调用，栈缓冲会迅速放大）。 */
            uint16_t calc = sl_crc16_modbus(dec->hdr, (uint16_t)SL_HEADER_LEN);
            if (dec->len > 0u) {
                calc = sl_crc16_continue(calc, dec->data, dec->len);
            }

            if (calc != got) {
                /* CRC 错：回吐已收的全部头部 + DATA + CRC 两字节，
                 * 让其中可能存在的真帧头重新被看见。 */
                dec->frames_err++;
                dec->crc_err++;
                {
                    /* 只回吐可能夹着真帧头的部分：DATA 与两个 CRC 字节。
                     * 头部 12 字节已断定不是有效帧（CRC 覆盖了它），不必重扫。 */
                    size_t n = 0u;
                    if (dec->len > 0u) {
                        memcpy(dec->replay, dec->data, dec->len);
                        n = dec->len;
                    }
                    sl_put_u16_le(&dec->replay[n], got);
                    n += 2u;
                    sl_replay_begin(dec, dec->replay, n);
                }
                if (status != NULL) {
                    *status = SL_ERR_CRC;
                }
                return SL_BYTE_ERROR;
            }

            /* 先把要返回的字段取出来：soft_reset 会清掉帧内状态 */
            uint16_t fseq = dec->seq;
            uint8_t fcmd = dec->cmd;
            uint16_t flen = dec->len;
            uint32_t ftick = dec->tick;

            if (out != NULL) {
                out->seq = fseq;
                out->cmd = fcmd;
                out->len = flen;
                out->tick = ftick;
                out->data = (flen > 0u) ? dec->data : NULL;
            }
            dec->frames_ok++;
            soft_reset(dec);
            return SL_BYTE_FRAME;
        }
        return SL_BYTE_CONTINUE;
    }

    soft_reset(dec);
    return SL_BYTE_CONTINUE;
}

bool sl_decoder_check_timeout(sl_decoder_t *dec, uint32_t now_ms)
{
    if (dec == NULL) {
        return false;
    }
    if (!dec->in_frame) {
        return false;
    }
    if ((uint32_t)(now_ms - dec->frame_start_ms) < SL_FRAME_TIMEOUT_MS) {
        return false;
    }
    dec->timeout_drop++;
    soft_reset(dec);
    return true;
}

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
