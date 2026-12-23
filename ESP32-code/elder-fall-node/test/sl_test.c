/**
 * 链路 B（STM32 内部帧 0xEB90）编解码主机单测
 *
 * 期望值来源：用独立的 Python CRC16/MODBUS 实现算出整帧字节，
 * 不与被测实现共用算法，避免「实现错了测试跟着错」。
 * 另含 CRC16/MODBUS 标准向量 "123456789" -> 0x4B37。
 *
 * 编译：
 *   gcc -std=c11 -Wall -Wextra -Werror -O1 -o sl_test.exe test\sl_test.c main\stm32_link.c -I main -lm
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "stm32_link.h"

static unsigned g_pass;
static unsigned g_fail;

#define CHECK(cond, fmt, ...)                                                  \
    do {                                                                       \
        if (cond) {                                                            \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("  [FAIL] %s:%d  " fmt "\n", __FILE__, __LINE__,            \
                   ##__VA_ARGS__);                                             \
        }                                                                      \
    } while (0)

/* ---------------- hex 工具 ---------------- */

static size_t hex_to_bytes(const char *s, uint8_t *out, size_t cap)
{
    size_t n = 0;
    int hi = -1;
    for (const char *p = s; *p; p++) {
        char c = *p;
        int v;
        if (c >= '0' && c <= '9') {
            v = c - '0';
        } else if (c >= 'A' && c <= 'F') {
            v = c - 'A' + 10;
        } else if (c >= 'a' && c <= 'f') {
            v = c - 'a' + 10;
        } else {
            continue; /* 跳过空格、竖线等分隔符 */
        }
        if (hi < 0) {
            hi = v;
        } else {
            if (n < cap) {
                out[n] = (uint8_t)((hi << 4) | v);
            }
            n++;
            hi = -1;
        }
    }
    return (n > cap) ? cap : n;
}

/** 把整串喂进解码器，返回解出帧数；最后一帧存入 last（可为 NULL）。*/
static unsigned feed_hex(sl_decoder_t *dec, const char *hex, uint32_t now_ms,
                         sl_frame_t *last, unsigned *errs)
{
    uint8_t buf[SL_MAX_FRAME_LEN * 2u];
    size_t n = hex_to_bytes(hex, buf, sizeof(buf));
    unsigned frames = 0u;
    unsigned e = 0u;
    for (size_t i = 0; i < n; i++) {
        sl_frame_t fr;
        sl_status_t st = SL_OK;
        memset(&fr, 0, sizeof(fr));
        sl_byte_result_t r = sl_feed(dec, buf[i], now_ms, &fr, &st);
        if (r == SL_BYTE_FRAME) {
            frames++;
            if (last != NULL) {
                *last = fr;
            }
        } else if (r == SL_BYTE_ERROR) {
            e++;
        }

        /* 每次回吐后把待重扫字节跑完，模拟接收任务的真实循环 */
        while (sl_replay_pending(dec)) {
            sl_frame_t pfr;
            memset(&pfr, 0, sizeof(pfr));
            if (sl_replay_pump(dec, now_ms, &pfr) > 0u) {
                frames++;
                if (last != NULL) {
                    *last = pfr;
                }
            }
        }
    }
    if (errs != NULL) {
        *errs = e;
    }
    return frames;
}

/* ---------------- [1] CRC16/MODBUS 标准向量 ---------------- */

static void test_crc_std(void)
{
    printf("[1] CRC16/MODBUS 标准向量\n");
    const uint8_t v[] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    CHECK(sl_crc16_modbus(v, 9) == 0x4B37u, "123456789 -> 0x%04X 期望 0x4B37",
          sl_crc16_modbus(v, 9));
    const uint8_t one = 0x01;
    CHECK(sl_crc16_modbus(&one, 1) == 0x807Eu, "0x01 -> 0x%04X", sl_crc16_modbus(&one, 1));
    const uint8_t zero = 0x00;
    CHECK(sl_crc16_modbus(&zero, 1) == 0x40BFu, "0x00 -> 0x%04X", sl_crc16_modbus(&zero, 1));
    CHECK(sl_crc16_modbus(&one, 0) == 0xFFFFu, "空串 -> 0xFFFF");
    CHECK(sl_crc16_modbus(NULL, 5) == 0xFFFFu, "NULL 安全返回初值");
}

/* ---------------- [2] 用独立算出的整帧比对编码结果 ---------------- */

static void test_encode_matches_python(void)
{
    printf("[2] 编码结果与独立 Python 实现逐字节一致\n");

    uint8_t d[16];
    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n;

    /* case1: 0x01 雷达状态 present=1 is_fall=0 height=1.85 source=0 */
    d[0] = 1; d[1] = 0;
    sl_put_f32_le(&d[2], 1.85f);
    d[6] = 0;
    n = sl_encode_ex(out, sizeof(out), 0x1234u, SL_CMD_RADAR_STATUS, d, 7u, 1000000u);
    CHECK(n == 21u, "case1 长度 %u 期望 21", (unsigned)n);
    CHECK(memcmp(out, (const uint8_t[]){ 0xEB, 0x90, 0x01, 0x12, 0x34, 0x01, 0x00, 0x07 }, 8) == 0,
          "case1 头部");
    CHECK(out[19] == 0x61u && out[20] == 0xB0u, "case1 CRC 0xB061 小端应为 61 B0，实得 %02X %02X",
          out[19], out[20]);

    /* case2: 0x10 跌倒 stage=2 sev=2 t_radar=15000 t_local=16200 flags=1 */
    d[0] = 2; d[1] = 2;
    sl_put_u32_le(&d[2], 15000u);
    sl_put_u32_le(&d[6], 16200u);
    d[10] = 1;
    n = sl_encode_ex(out, sizeof(out), 0x0007u, SL_CMD_FALL, d, 11u, 0x1000u);
    CHECK(n == 25u, "case2 长度 %u 期望 25", (unsigned)n);
    CHECK(out[23] == 0x1Eu && out[24] == 0x13u, "case2 CRC 0x131E 小端应为 1E 13，实得 %02X %02X",
          out[23], out[24]);

    /* case3: 0x11 取消 LEN=0 -> 整帧 14 字节 */
    n = sl_encode_ex(out, sizeof(out), 0xFFFFu, SL_CMD_CANCEL_ALARM, NULL, 0u, 0u);
    CHECK(n == 14u, "case3 长度 %u 期望 14", (unsigned)n);
    {
        static const uint8_t expect[14] = { 0xEB, 0x90, 0x01, 0xFF, 0xFF, 0x11, 0x00, 0x00,
                                            0x00, 0x00, 0x00, 0x00, 0xA4, 0x11 };
        CHECK(memcmp(out, expect, 14) == 0, "case3 整帧逐字节（含 LEN=0 的 CRC 覆盖 12 字节）");
    }

    /* case4: 0x12 ack acked_seq=7 result=0 */
    d[0] = 0x00; d[1] = 0x07; d[2] = 0x00;
    n = sl_encode_ex(out, sizeof(out), 0x0008u, SL_CMD_ACK, d, 3u, 0x100u);
    CHECK(n == 17u, "case4 长度 %u 期望 17", (unsigned)n);
    CHECK(out[15] == 0xB0u && out[16] == 0x2Au, "case4 CRC 0x2AB0 小端应为 B0 2A，实得 %02X %02X",
          out[15], out[16]);

    /* case5: 0x13 久滞 stage=3 sev=2 stay=180 scene=1 */
    d[0] = 3; d[1] = 2;
    sl_put_u32_le(&d[2], 180u);
    d[6] = 1;
    n = sl_encode_ex(out, sizeof(out), 0x0042u, SL_CMD_STAY, d, 7u, 0x200u);
    CHECK(n == 21u, "case5 长度 %u 期望 21", (unsigned)n);
    CHECK(out[19] == 0x8Eu && out[20] == 0xB1u, "case5 CRC 0xB18E 小端应为 8E B1，实得 %02X %02X",
          out[19], out[20]);
}

/* ---------------- [3] 解码已知整帧 ---------------- */

static void test_decode_known(void)
{
    printf("[3] 解码独立算出的整帧并核对字段\n");

    sl_decoder_t dec;
    sl_decoder_init(&dec);

    /* case1 */
    sl_frame_t fr;
    unsigned errs = 0;
    unsigned n = feed_hex(&dec, "EB9001 1234 01 0007 40420F00 0100CDCCEC3F00 61B0", 0u, &fr, &errs);
    CHECK(n == 1u, "case1 解出 %u 帧期望 1", n);
    CHECK(errs == 0u, "case1 无错误");
    CHECK(fr.seq == 0x1234u, "case1 seq=0x%04X", fr.seq);
    CHECK(fr.cmd == SL_CMD_RADAR_STATUS, "case1 cmd=0x%02X", fr.cmd);
    CHECK(fr.len == 7u, "case1 len=%u", fr.len);
    CHECK(fr.tick == 1000000u, "case1 tick=%u", (unsigned)fr.tick);
    CHECK(fr.data != NULL && fr.data[0] == 1u, "case1 present=1");
    CHECK(fr.data != NULL && fr.data[1] == 0u, "case1 is_fall=0");
    CHECK(fr.data != NULL && fabsf(sl_get_f32_le(&fr.data[2]) - 1.85f) < 1e-5f,
          "case1 height=%.4f 期望 1.85", fr.data ? (double)sl_get_f32_le(&fr.data[2]) : -1.0);
    CHECK(fr.data != NULL && fr.data[6] == 0u, "case1 source=0");

    /* LEN=0 帧 */
    sl_decoder_init(&dec);
    n = feed_hex(&dec, "EB9001FFFF11 0000 00000000 A411", 0u, &fr, &errs);
    CHECK(n == 1u, "LEN=0 解出 %u 帧期望 1", n);
    CHECK(errs == 0u, "LEN=0 无错误");
    CHECK(fr.cmd == SL_CMD_CANCEL_ALARM && fr.len == 0u && fr.data == NULL,
          "LEN=0 字段 cmd=0x%02X len=%u data=%p", fr.cmd, fr.len, (const void *)fr.data);

    /* 背靠背两帧 */
    sl_decoder_init(&dec);
    n = feed_hex(&dec,
                 "EB9001000912000300010000000700B4D6"
                 "EB9001001204000100060000033477",
                 0u, &fr, &errs);
    CHECK(n == 2u, "背靠背解出 %u 帧期望 2", n);
    CHECK(errs == 0u, "背靠背无错误");
    CHECK(fr.cmd == SL_CMD_VOICE && fr.data != NULL && fr.data[0] == 3u,
          "第二帧应为 0x04 语音结果=3");
}

/* ---------------- [4] 坏 CRC 与重同步 ---------------- */

static void test_crc_error_resync(void)
{
    printf("[4] CRC 错后的重同步\n");

    sl_decoder_t dec;
    sl_decoder_init(&dec);

    /* 把 case4 的 CRC 改成错的，后面紧跟一条正确帧 */
    unsigned errs = 0;
    sl_frame_t fr;
    unsigned n = feed_hex(&dec,
                          "EB9001000912000300010000000700FFFF"
                          "EB9001001204000100060000033477",
                          0u, &fr, &errs);
    CHECK(n == 1u, "坏 CRC 后仍应解出后面那帧，实得 %u", n);
    CHECK(errs == 1u, "应报 1 次错误，实得 %u", errs);
    CHECK(dec.crc_err == 1u, "crc_err=%u 期望 1", (unsigned)dec.crc_err);
    CHECK(fr.cmd == SL_CMD_VOICE, "解出的应是第二帧 0x04，实得 0x%02X", fr.cmd);

    /* 单条坏 CRC：不解出帧 */
    sl_decoder_init(&dec);
    n = feed_hex(&dec, "EB9001000912000300010000000700FFFF", 0u, &fr, &errs);
    CHECK(n == 0u, "单独坏 CRC 不应解出帧，实得 %u", n);
    CHECK(errs == 1u, "单独坏 CRC 应报 1 次错误");
}

/* ---------------- [5] 非法 VERSION 与 LEN 越界 ---------------- */

static void test_invalid_fields(void)
{
    printf("[5] 非法 VERSION 与 LEN 越界\n");

    sl_decoder_t dec;
    sl_decoder_init(&dec);

    /* VERSION=0x02，后面跟正确帧 */
    unsigned errs = 0;
    sl_frame_t fr;
    unsigned n = feed_hex(&dec,
                          "EB9002 1234 01 0007 40420F00 0100CDCCEC3F00 61B0"
                          "EB9001001204000100060000033477",
                          0u, &fr, &errs);
    CHECK(n == 1u, "版本错后仍应解出后面那帧，实得 %u", n);
    CHECK(errs >= 1u, "版本错应报错误，实得 %u", errs);
    CHECK(dec.ver_err >= 1u, "ver_err=%u", (unsigned)dec.ver_err);

    /* LEN=0x0101 = 257 > 256 越界 */
    sl_decoder_init(&dec);
    n = feed_hex(&dec, "EB9001 0001 01 0101 00000000 AABB"
                       "EB9001001204000100060000033477",
                 0u, &fr, &errs);
    CHECK(n == 1u, "LEN 越界后仍应解出后面那帧，实得 %u", n);
    CHECK(dec.len_err >= 1u, "len_err=%u", (unsigned)dec.len_err);

    /* LEN 正好 256 合法 */
    sl_decoder_init(&dec);
    {
        uint8_t data[256];
        memset(data, 0x5A, sizeof(data));
        uint8_t buf[SL_MAX_FRAME_LEN];
        size_t len = sl_encode_ex(buf, sizeof(buf), 1u, 0x7F, data, 256u, 0u);
        CHECK(len == 270u, "LEN=256 整帧 %u 字节期望 270", (unsigned)len);
        n = 0;
        sl_frame_t got;
        for (size_t i = 0; i < len; i++) {
            sl_status_t st = SL_OK;
            if (sl_feed(&dec, buf[i], 0u, &got, &st) == SL_BYTE_FRAME) {
                n++;
            }
        }
        CHECK(n == 1u, "LEN=256 解出 %u 帧期望 1", n);
        CHECK(got.len == 256u && got.data != NULL && got.data[255] == 0x5A,
              "LEN=256 数据完整");
    }
}

/* ---------------- [6] 100 ms 整帧超时 ---------------- */

static void test_frame_timeout(void)
{
    printf("[6] 100 ms 整帧超时丢弃\n");

    sl_decoder_t dec;
    sl_decoder_init(&dec);

    /* 喂半帧（只到 CMD） */
    const uint8_t head[] = { 0xEB, 0x90, 0x01, 0x00, 0x07, 0x10 };
    for (size_t i = 0; i < sizeof(head); i++) {
        sl_status_t st = SL_OK;
        (void)sl_feed(&dec, head[i], 0u, NULL, &st);
    }
    CHECK(dec.in_frame, "喂了半帧应处于收帧中");
    CHECK(!sl_decoder_check_timeout(&dec, 50u), "50 ms 不该超时");
    CHECK(dec.in_frame, "50 ms 仍在收帧中");
    CHECK(sl_decoder_check_timeout(&dec, 100u), "100 ms 应超时");
    CHECK(!dec.in_frame && dec.state == SL_ST_HEAD1, "超时后回到 HEAD1");
    CHECK(dec.timeout_drop == 1u, "timeout_drop=1");

    /* 超时后完整帧仍可解出 */
    sl_decoder_init(&dec);
    sl_frame_t fr;
    unsigned errs = 0;
    unsigned n = feed_hex(&dec, "EB9001001204000100060000033477", 0u, &fr, &errs);
    CHECK(n == 1u && errs == 0u, "超时复位后仍能正常解帧");
}

/* ---------------- [7] 垃圾字节与半截 0xEB ---------------- */

static void test_garbage(void)
{
    printf("[7] 垃圾字节中被假帧头污染后的恢复\n");

    sl_decoder_t dec;
    sl_decoder_init(&dec);

    /* 垃圾里含 0xEB 但后面不是 0x90；也有连续 0xEB 0xEB 0x90 的情况 */
    unsigned errs = 0;
    sl_frame_t fr;
    unsigned n = feed_hex(&dec,
                          "00EB12EBEB9001000912000300010000000900B0B6",
                          0u, &fr, &errs);
    CHECK(n == 1u, "含 0xEB 噪声后应解出 1 帧，实得 %u", n);
    CHECK(fr.seq == 9u && fr.cmd == SL_CMD_ACK, "解出的应是 seq=9 的 ACK");

    /* 纯垃圾无帧 */
    sl_decoder_init(&dec);
    n = feed_hex(&dec, "00 11 22 33 44 55 66 77 EB 00 EB 12", 0u, &fr, &errs);
    CHECK(n == 0u, "纯垃圾不应解出帧，实得 %u", n);
}

/* ---------------- [8] SEQ 递增与回绕 ---------------- */

static void test_seq(void)
{
    printf("[8] 发送 SEQ 递增与回绕\n");

    uint8_t out[SL_MAX_FRAME_LEN];
    sl_encode_set_next_seq(65534u);
    size_t n = sl_encode(out, sizeof(out), SL_CMD_PIR, NULL, 0u, 0u);
    CHECK(n == 14u, "编码成功");
    CHECK(out[3] == 0xFFu && out[4] == 0xFEu, "SEQ 65534 大端应为 FF FE");
    CHECK(sl_encode_next_seq() == 65535u, "下一 SEQ 65535");

    (void)sl_encode(out, sizeof(out), SL_CMD_PIR, NULL, 0u, 0u);
    CHECK(out[3] == 0xFFu && out[4] == 0xFFu, "SEQ 65535 大端应为 FF FF");
    (void)sl_encode(out, sizeof(out), SL_CMD_PIR, NULL, 0u, 0u);
    CHECK(out[3] == 0x00u && out[4] == 0x00u, "SEQ 应回绕到 0");
    CHECK(sl_encode_next_seq() == 1u, "回绕后下一 SEQ 为 1");

    sl_encode_set_next_seq(1u);
}

/* ---------------- [9] 编码→解码闭环 ---------------- */

static void test_roundtrip(void)
{
    printf("[9] 编解码闭环与边界\n");

    uint8_t out[SL_MAX_FRAME_LEN];
    uint8_t payload[SL_MAX_DATA];
    for (size_t i = 0; i < sizeof(payload); i++) {
        payload[i] = (uint8_t)(i * 7u + 3u);
    }

    for (uint16_t len = 0; len <= SL_MAX_DATA; len += 17u) {
        size_t n = sl_encode_ex(out, sizeof(out), (uint16_t)(len + 100u), 0x42, payload, len, len * 3u);
        if (len > SL_MAX_DATA) {
            break;
        }
        CHECK(n == (size_t)SL_HEADER_LEN + len + 2u, "len=%u 整帧长度", (unsigned)len);

        sl_decoder_t dec;
        sl_decoder_init(&dec);
        sl_frame_t fr;
        memset(&fr, 0, sizeof(fr));
        unsigned frames = 0u;
        for (size_t i = 0; i < n; i++) {
            sl_status_t st = SL_OK;
            if (sl_feed(&dec, out[i], 0u, &fr, &st) == SL_BYTE_FRAME) {
                frames++;
            }
        }
        CHECK(frames == 1u, "len=%u 应解出 1 帧实得 %u", (unsigned)len, frames);
        CHECK(fr.len == len, "len=%u 回读长度 %u", (unsigned)len, fr.len);
        CHECK(fr.seq == (uint16_t)(len + 100u), "len=%u 回读 seq", (unsigned)len);
        if (len > 0u) {
            CHECK(fr.data != NULL && memcmp(fr.data, payload, len) == 0, "len=%u 数据一致", (unsigned)len);
        }
    }

    /* 空间不足 / LEN 越界必须拒绝编码 */
    CHECK(sl_encode_ex(out, 10u, 1u, 0x01, payload, 7u, 0u) == 0u, "缓冲不足应返回 0");
    CHECK(sl_encode_ex(out, sizeof(out), 1u, 0x01, payload, 257u, 0u) == 0u, "LEN=257 应拒绝");
    CHECK(sl_encode_ex(NULL, 100u, 1u, 0x01, payload, 7u, 0u) == 0u, "NULL 输出应返回 0");
    CHECK(sl_encode(out, sizeof(out), SL_CMD_PIR, NULL, 0u, 0u) > 0u, "LEN=0 且 data=NULL 合法");
}

/* ---------------- [10] 小端辅助与命令名 ---------------- */

static void test_helpers(void)
{
    printf("[10] 小端读写与命令名\n");

    uint8_t b[4];
    sl_put_u16_le(b, 0x1234u);
    CHECK(b[0] == 0x34u && b[1] == 0x12u, "u16 小端");
    CHECK(sl_get_u16_le(b) == 0x1234u, "u16 回读");

    sl_put_u32_le(b, 0xDEADBEEFu);
    CHECK(b[0] == 0xEFu && b[3] == 0xDEu, "u32 小端");
    CHECK(sl_get_u32_le(b) == 0xDEADBEEFu, "u32 回读");

    sl_put_f32_le(b, 2.2f);
    CHECK(fabsf(sl_get_f32_le(b) - 2.2f) < 1e-6f, "f32 往返");

    CHECK(strcmp(sl_cmd_name(SL_CMD_FALL), "FALL") == 0, "FALL 名称");
    CHECK(strcmp(sl_cmd_name(SL_CMD_STAY), "STAY") == 0, "STAY 名称");
    CHECK(strcmp(sl_cmd_name(0x99), "UNKNOWN") == 0, "未知命令名");

    /* 命令码与协议 §2 一致 */
    CHECK(SL_CMD_RADAR_STATUS == 0x01u && SL_CMD_PIR == 0x02u && SL_CMD_MQ == 0x03u &&
          SL_CMD_VOICE == 0x04u && SL_CMD_FALL == 0x10u && SL_CMD_CANCEL_ALARM == 0x11u &&
          SL_CMD_ACK == 0x12u && SL_CMD_STAY == 0x13u && SL_CMD_ANNOUNCE == 0x14u,
          "命令码与协议 §2 对齐");
    CHECK(SL_LEN_RADAR_STATUS == 7u && SL_LEN_PIR == 3u && SL_LEN_MQ == 4u &&
          SL_LEN_VOICE == 1u && SL_LEN_FALL == 11u && SL_LEN_ACK == 3u &&
          SL_LEN_STAY == 7u && SL_LEN_ANNOUNCE == 2u && SL_LEN_CANCEL_ALARM == 0u,
          "各命令负载长度与协议 §2 对齐");
    CHECK(SL_MAX_FRAME_LEN == 270u, "整帧上限 270 字节（12+256+2）");
}

/* ---------------- [11] 复位不清统计 ---------------- */

static void test_stats(void)
{
    printf("[11] 统计计数语义\n");

    /* init 必须全清零：调用方常用未初始化栈变量直接 init */
    sl_decoder_t dec;
    sl_decoder_init(&dec);
    CHECK(dec.frames_ok == 0u && dec.frames_err == 0u && dec.crc_err == 0u,
          "init 全清零统计");

    /* reset_state 只复位状态机，统计保留 */
    dec.frames_ok = 7u;
    dec.frames_err = 3u;
    dec.crc_err = 2u;
    dec.state = SL_ST_DATA;
    dec.in_frame = true;
    sl_decoder_reset_state(&dec);
    CHECK(dec.frames_ok == 7u && dec.frames_err == 3u && dec.crc_err == 2u,
          "reset_state 保留统计");
    CHECK(dec.state == SL_ST_HEAD1 && !dec.in_frame, "reset_state 复位状态机");

    /* reset_stats 只清统计，不动状态机 */
    dec.state = SL_ST_CMD;
    dec.in_frame = true;
    sl_decoder_reset_stats(&dec);
    CHECK(dec.frames_ok == 0u && dec.frames_err == 0u && dec.crc_err == 0u,
          "reset_stats 清空统计");
    CHECK(dec.state == SL_ST_CMD && dec.in_frame, "reset_stats 不动状态机");
}

int main(void)
{
    printf("=== 链路 B（STM32 内部帧 0xEB90）单测 ===\n");
    test_crc_std();
    test_encode_matches_python();
    test_decode_known();
    test_crc_error_resync();
    test_invalid_fields();
    test_frame_timeout();
    test_garbage();
    test_seq();
    test_roundtrip();
    test_helpers();
    test_stats();
    printf("=== 通过 %u 项，失败 %u 项 ===\n", g_pass, g_fail);
    return (g_fail == 0u) ? 0 : 1;
}
