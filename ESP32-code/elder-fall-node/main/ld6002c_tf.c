#include "ld6002c_tf.h"

#include <string.h>
#include <stdio.h>

/* 下一个发送帧 ID。不能取 0x01XX：ID 高字节 0x01 会撞 SOF=0x01，
 * 万一上层把帧尾和下一帧头拼在一起，接收端可能从 ID 里重新同步。从 0x1000 起跳开这段。 */
static uint16_t s_next_tx_id = 0x1000;
static uint16_t s_last_tx_id = 0;

uint8_t tf_cksum(const uint8_t *buf, size_t len)
{
    uint8_t ck = 0;
    size_t i;

    if (buf == NULL) {
        return 0xFFu;
    }
    for (i = 0; i < len; i++) {
        ck = (uint8_t)(ck ^ buf[i]);
    }
    return (uint8_t)(ck ^ 0xFFu); /* 即 ~ck */
}

/* 帧里收到的校验字节应等于 ~(前面所有字节异或)。
 * ck 是「未取反」的异或累加值，取反后再比较。 */
static bool ck_ok(uint8_t ck, uint8_t got)
{
    uint8_t ref;
    ref = (uint8_t)(ck ^ 0xFFu);
    return ref == got;
}

void tf_decoder_init(tf_decoder_t *dec)
{
    if (dec == NULL) {
        return;
    }
    memset(dec, 0, sizeof(*dec));
    dec->state = TF_ST_SOF;
}

void tf_encode_set_next_id(uint16_t id)
{
    s_next_tx_id = id;
}

/* 这个字节能不能当帧 ID 的高字节：0x01 会与 SOF 混淆，禁止。 */
static bool is_usable_sof(uint8_t b)
{
    return b != 0x01u;
}

tf_byte_result_t tf_feed(tf_decoder_t *dec, uint8_t byte, tf_frame_t *out, tf_status_t *status)
{
    uint16_t fid;
    uint16_t ftype;
    uint16_t flen;

    if (status != NULL) {
        *status = TF_OK;
    }
    if (dec == NULL) {
        if (status != NULL) {
            *status = TF_ERR_NULL;
        }
        return TF_BYTE_ERROR;
    }

    if (dec->state == TF_ST_SOF) {
        /* 非 0x01 的字节直接丢弃；0x01 才开帧。 */
        if (byte == 0x01u) {
            dec->hdr[0] = byte;
            dec->ck = byte;
            dec->idx = 1;
            dec->state = TF_ST_ID;
        }
        return TF_BYTE_CONTINUE;
    }

    if (dec->state == TF_ST_ID) {
        dec->hdr[dec->idx] = byte;
        dec->ck = (uint8_t)(dec->ck ^ byte);
        dec->idx++;
        if (dec->idx == 3u) {
            dec->state = TF_ST_LEN;
        }
        return TF_BYTE_CONTINUE;
    }

    if (dec->state == TF_ST_LEN) {
        dec->hdr[dec->idx] = byte;
        dec->ck = (uint8_t)(dec->ck ^ byte);
        dec->idx++;
        if (dec->idx == 5u) {
            dec->len = (uint16_t)(((uint16_t)dec->hdr[3] << 8) | (uint16_t)dec->hdr[4]);
            /* LEN 越界在收齐 LEN 字段时就能判掉，不必等头校验 */
            if (dec->len > TF_MAX_LEN) {
                dec->frames_err++;
                tf_decoder_init(dec);
                if (status != NULL) {
                    *status = TF_ERR_TOO_LONG;
                }
                return TF_BYTE_ERROR;
            }
            dec->state = TF_ST_TYPE;
        }
        return TF_BYTE_CONTINUE;
    }

    if (dec->state == TF_ST_TYPE) {
        dec->hdr[dec->idx] = byte;
        dec->ck = (uint8_t)(dec->ck ^ byte);
        dec->idx++;
        if (dec->idx == 7u) {
            dec->type = (uint16_t)(((uint16_t)dec->hdr[5] << 8) | (uint16_t)dec->hdr[6]);
            dec->state = TF_ST_HEAD_CKSUM;
        }
        return TF_BYTE_CONTINUE;
    }

    if (dec->state == TF_ST_HEAD_CKSUM) {
        /* 关键早退点：头校验不过就丢弃并重同步，不进 DATA。
         * SOF=0x01 在 DATA 里频繁出现，早退能显著减少误锁。 */
        if (!ck_ok(dec->ck, byte)) {
            dec->frames_err++;
            if (status != NULL) {
                *status = TF_ERR_CKSUM;
            }
            /*
             * 重同步必须「回吐」而不是整体复位。已吃进 hdr[1..6] 的这 6 个字节里
             * 可能藏着真帧的 SOF：直接 init 会把它们连同后续字节之前的位置一起丢掉，
             * 真帧就再也对不齐了（实测垃圾串 01 FF 01 01 02 0A 01 会锁出一个 LEN=258
             * 的假帧，之后整段真帧全部错位）。
             * 这里把 hdr 缓存重新灌回状态机：每字节都先尝试当 SOF，能当就重新起帧。
             */
            {
                uint8_t replay[8];
                uint8_t n_replay = (uint8_t)(dec->idx - 1u); /* hdr[1..idx-1] 是已吃的正文 */
                uint8_t k;
                if (n_replay > 6u) {
                    n_replay = 6u;
                }
                for (k = 0; k < n_replay; k++) {
                    replay[k] = dec->hdr[k + 1u];
                }
                replay[n_replay] = byte; /* 触发失败的这一字节也可能是新帧的 SOF */
                n_replay = (uint8_t)(n_replay + 1u);

                tf_decoder_init(dec);
                for (k = 0; k < n_replay; k++) {
                    (void)tf_feed(dec, replay[k], out, status);
                }
                if (status != NULL) {
                    *status = TF_ERR_CKSUM; /* 回吐期间的帧完成不算数，仍报本次校验错 */
                }
                return TF_BYTE_ERROR;
            }
        }
        dec->hdr[7] = byte;

        /* LEN=0 帧没有 DATA 也没有独立的 DATA_CKSUM：整帧只有 8 字节，
         * 第 8 字节既是 HEAD_CKSUM 也是 DATA_CKSUM（DATA 为空时其异或为 0，
         * ~0 = 0xFF，与头校验同一个值）。此处必须当场收尾并返回 FRAME，
         * 否则外层为一帧只喂 8 个字节时永远走不到 DATA_CKSUM 分支。 */
        if (dec->len == 0u) {
            fid = (uint16_t)(((uint16_t)dec->hdr[1] << 8) | (uint16_t)dec->hdr[2]);
            ftype = dec->type;
            flen = 0u;
            if (out != NULL) {
                out->id = fid;
                out->type = ftype;
                out->len = flen;
                out->data = NULL;
            }
            dec->frames_ok++;
            dec->ck = 0;
            dec->idx = 0;
            dec->data_len = 0;
            dec->id = fid;
            dec->type = ftype;
            dec->len = flen;
            dec->state = TF_ST_SOF;
            return TF_BYTE_FRAME;
        }

        dec->ck = 0;
        dec->data_len = 0;
        dec->state = TF_ST_DATA;
        return TF_BYTE_CONTINUE;
    }

    if (dec->state == TF_ST_DATA) {
        dec->data[dec->data_len] = byte;
        dec->data_len++;
        dec->ck = (uint8_t)(dec->ck ^ byte);
        if (dec->data_len == dec->len) {
            dec->state = TF_ST_DATA_CKSUM;
        }
        return TF_BYTE_CONTINUE;
    }

    if (dec->state == TF_ST_DATA_CKSUM) {
        if (!ck_ok(dec->ck, byte)) {
            dec->frames_err++;
            tf_decoder_init(dec);
            if (status != NULL) {
                *status = TF_ERR_CKSUM;
            }
            return TF_BYTE_ERROR;
        }
        fid = (uint16_t)(((uint16_t)dec->hdr[1] << 8) | (uint16_t)dec->hdr[2]);
        ftype = dec->type;
        flen = dec->len;
        if (out != NULL) {
            out->id = fid;
            out->type = ftype;
            out->len = flen;
            out->data = (flen > 0u) ? dec->data : NULL;
        }
        /* 一帧结束：计数与上一帧元信息留在解码器里供上层读取，其余回到 SOF */
        dec->frames_ok++;
        dec->ck = 0;
        dec->idx = 0;
        dec->data_len = 0;
        dec->id = fid;
        dec->type = ftype;
        dec->len = flen;
        dec->state = TF_ST_SOF;
        return TF_BYTE_FRAME;
    }

    /* 状态非法：复位后按 SOF 处理 */
    tf_decoder_init(dec);
    return TF_BYTE_CONTINUE;
}

size_t tf_encode_ex(uint16_t id, uint16_t type, const uint8_t *body, uint16_t len,
                    uint8_t *out, size_t out_cap)
{
    size_t total;

    if (out == NULL) {
        return 0;
    }
    if (len > TF_MAX_LEN) {
        return 0;
    }
    if ((len > 0u) && (body == NULL)) {
        return 0;
    }
    total = ((size_t)TF_HEADER_LEN) + ((size_t)len) + ((len > 0u) ? 1u : 0u);
    if (out_cap < total) {
        return 0;
    }

    out[0] = 0x01u;
    out[1] = (uint8_t)(id >> 8);
    out[2] = (uint8_t)(id & 0xFFu);
    out[3] = (uint8_t)(len >> 8);
    out[4] = (uint8_t)(len & 0xFFu);
    out[5] = (uint8_t)(type >> 8);
    out[6] = (uint8_t)(type & 0xFFu);
    out[7] = tf_cksum(out, 7);

    if (len > 0u) {
        memcpy(&out[TF_HEADER_LEN], body, (size_t)len);
        out[(size_t)TF_HEADER_LEN + (size_t)len] = tf_cksum(body, (size_t)len);
    }
    return total;
}

size_t tf_encode(uint16_t type, const uint8_t *body, uint16_t len, uint8_t *out, size_t out_cap)
{
    uint16_t id = s_next_tx_id;
    size_t n;

    if ((!is_usable_sof((uint8_t)(id >> 8))) || (id == s_last_tx_id)) {
        id++;
        if ((!is_usable_sof((uint8_t)(id >> 8))) || (id == s_last_tx_id)) {
            id = 0x1000u;
        }
    }
    n = tf_encode_ex(id, type, body, len, out, out_cap);
    if (n > 0u) {
        s_next_tx_id = (uint16_t)(id + 1u);
        s_last_tx_id = id;
    }
    return n;
}

uint16_t tf_get_u16_le(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0]) | ((uint16_t)p[1] << 8));
}

uint32_t tf_get_u32_le(const uint8_t *p)
{
    return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

float tf_get_f32_le(const uint8_t *p)
{
    uint32_t bits = tf_get_u32_le(p);
    float f = 0.0f;
    memcpy(&f, &bits, sizeof(f));
    return f;
}

void tf_put_u32_le(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

void tf_put_f32_le(uint8_t *p, float v)
{
    uint32_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    tf_put_u32_le(p, bits);
}