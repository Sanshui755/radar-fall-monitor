/**
 * test_sl_frame.c —— sl_frame.c 的主机单元测试（MinGW gcc，不依赖硬件）
 *
 * 运行：powershell -ExecutionPolicy Bypass -File STM32-code/test/run_tests.ps1
 * 期望向量来自 ESP32 侧 ESP32-code/elder-fall-node/test/sl_test.c：
 * 两边必须算出同一组 CRC、同一串字节，否则对接一定失败。
 */
#include <stdio.h>
#include <string.h>

#include "sl_frame.h"

static int g_fail;
static int g_pass;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) {                                                            \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, msg);             \
        }                                                                      \
    } while (0)

#define CHECK_EQ_U16(a, b, msg)                                                \
    do {                                                                       \
        unsigned _a = (unsigned)(a), _b = (unsigned)(b);                       \
        if (_a == _b) {                                                        \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("  FAIL %s:%d  %s  got=0x%04X want=0x%04X\n", __FILE__,     \
                   __LINE__, msg, _a, _b);                                     \
        }                                                                      \
    } while (0)

static void test_crc(void)
{
    printf("[crc] CRC16/MODBUS 标准向量\n");
    CHECK_EQ_U16(sl_crc16_modbus((const uint8_t *)"123456789", 9), 0x4B37,
                 "check value 0x4B37");
    const uint8_t one = 0x01u;
    const uint8_t zero = 0x00u;
    CHECK_EQ_U16(sl_crc16_modbus(&one, 1), 0x807E, "single 0x01");
    CHECK_EQ_U16(sl_crc16_modbus(&zero, 1), 0x40BF, "single 0x00");
    CHECK_EQ_U16(sl_crc16_modbus(NULL, 0), 0xFFFF, "empty -> init");
    CHECK_EQ_U16(sl_crc16_continue(0xFFFF, NULL, 5), 0xFFFF, "NULL safe");
}

static void test_encode_case1(void)
{
    printf("[enc] case1 雷达状态帧（ESP32 sl_test.c case1）\n");
    uint8_t data[SL_LEN_RADAR_STATUS];
    data[0] = 1u; /* present */
    data[1] = 0u; /* is_fall */
    sl_put_f32_le(&data[2], 1.85f);
    data[6] = 0u; /* source */

    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n = sl_encode_ex(out, sizeof(out), 0x1234u, SL_CMD_RADAR_STATUS, data,
                            SL_LEN_RADAR_STATUS, 1000000u);
    CHECK(n == 21u, "frame len 21");
    const uint8_t head[8] = {0xEB, 0x90, 0x01, 0x12, 0x34, 0x01, 0x00, 0x07};
    CHECK(memcmp(out, head, 8) == 0, "header bytes");
    CHECK_EQ_U16(sl_get_u16_le(&out[19]), 0xB061u, "crc 0xB061");
    CHECK(out[19] == 0x61u && out[20] == 0xB0u, "crc bytes 61 B0");
}

static void test_encode_case3(void)
{
    printf("[enc] case3 取消帧 LEN=0\n");
    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n = sl_encode_ex(out, sizeof(out), 0xFFFFu, SL_CMD_CANCEL_ALARM, NULL, 0u, 0u);
    CHECK(n == 14u, "frame len 14");
    const uint8_t head[12] = {0xEB, 0x90, 0x01, 0xFF, 0xFF, 0x11,
                              0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    CHECK(memcmp(out, head, 12) == 0, "header bytes");
    CHECK_EQ_U16(sl_get_u16_le(&out[12]), sl_crc16_modbus(out, 12), "crc recompute");
}

static void test_roundtrip(void)
{
    printf("[dec] 编解码往返（逐字节喂入）\n");
    uint8_t data[SL_LEN_FALL];
    data[0] = SL_FALL_STAGE_LOCAL_ALARM;
    data[1] = 3u;
    sl_put_u32_le(&data[2], 1234u);
    sl_put_u32_le(&data[6], 5678u);
    data[10] = SL_FALL_FLAG_TX2;

    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n = sl_encode_ex(out, sizeof(out), 77u, SL_CMD_FALL, data, SL_LEN_FALL, 999u);
    CHECK(n == (size_t)(SL_HEADER_LEN + SL_LEN_FALL + 2u), "len");

    sl_dec_t d;
    sl_dec_init(&d);
    sl_frame_t fr;
    int got = 0;
    for (size_t i = 0; i < n; i++) {
        if (sl_dec_feed(&d, out[i], 10u, &fr) == SL_BYTE_FRAME) {
            got++;
            CHECK_EQ_U16(fr.seq, 77u, "seq");
            CHECK(fr.cmd == SL_CMD_FALL, "cmd");
            CHECK(fr.len == SL_LEN_FALL, "len");
            CHECK(fr.tick == 999u, "tick");
            CHECK(fr.data != NULL && fr.data[0] == SL_FALL_STAGE_LOCAL_ALARM, "data[0]");
            CHECK(fr.data[10] == SL_FALL_FLAG_TX2, "flags");
        }
    }
    CHECK(got == 1, "exactly one frame");
    CHECK(d.frames_ok == 1u && d.frames_err == 0u, "counters");
}

static void test_two_frames_glued(void)
{
    printf("[dec] 粘包：两帧连着喂入\n");
    uint8_t a[SL_MAX_FRAME_LEN], b[SL_MAX_FRAME_LEN];
    uint8_t d1[SL_LEN_PIR] = {1u, 0x10u, 0x00u};
    uint8_t d2[SL_LEN_VOICE] = {SL_VOICE_HELP};
    size_t na = sl_encode_ex(a, sizeof(a), 1u, SL_CMD_PIR, d1, SL_LEN_PIR, 0u);
    size_t nb = sl_encode_ex(b, sizeof(b), 2u, SL_CMD_VOICE, d2, SL_LEN_VOICE, 0u);

    sl_dec_t d;
    sl_dec_init(&d);
    sl_frame_t fr;
    int frames = 0;
    for (size_t i = 0; i < na; i++) {
        if (sl_dec_feed(&d, a[i], 0u, &fr) == SL_BYTE_FRAME) {
            frames++;
        }
    }
    for (size_t i = 0; i < nb; i++) {
        if (sl_dec_feed(&d, b[i], 0u, &fr) == SL_BYTE_FRAME) {
            frames++;
            CHECK(fr.cmd == SL_CMD_VOICE && fr.seq == 2u, "second frame");
        }
    }
    CHECK(frames == 2, "two frames");
}

/**
 * 假帧头回吐：外壳帧 CRC 故意打坏，DATA 里内嵌一整个合法帧。
 * 必须把 DATA 回吐后重扫出内嵌帧，而不是把真帧一起丢掉。
 */
static void test_replay_resync(void)
{
    printf("[dec] 错帧回吐重扫（DATA 内含整帧）\n");
    uint8_t inner[SL_MAX_FRAME_LEN];
    uint8_t idata[SL_LEN_PIR] = {1u, 0x20u, 0x00u};
    size_t ni = sl_encode_ex(inner, sizeof(inner), 5u, SL_CMD_PIR, idata, SL_LEN_PIR, 0u);

    uint8_t outer_data[64];
    memset(outer_data, 0xAA, sizeof(outer_data));
    memcpy(outer_data, inner, ni);

    uint8_t outer[SL_MAX_FRAME_LEN];
    size_t no = sl_encode_ex(outer, sizeof(outer), 9u, SL_CMD_MQ, outer_data,
                             (uint16_t)sizeof(outer_data), 0u);
    outer[no - 1] ^= 0xFFu; /* 打坏 CRC */

    sl_dec_t d;
    sl_dec_init(&d);
    sl_frame_t fr;
    int found = 0;
    for (size_t i = 0; i < no; i++) {
        int r = sl_dec_feed(&d, outer[i], 0u, &fr);
        if (r == SL_BYTE_FRAME) {
            found++;
        } else if (r == SL_BYTE_ERROR) {
            while (sl_dec_drain(&d, 0u, &fr) != 0) {
                found++;
                CHECK(fr.cmd == SL_CMD_PIR && fr.seq == 5u, "inner from drain");
            }
        }
    }
    while (sl_dec_drain(&d, 0u, &fr) != 0) {
        found++;
        CHECK(fr.cmd == SL_CMD_PIR && fr.seq == 5u, "inner from final drain");
    }
    CHECK(found == 1, "exactly one recovered frame");
    CHECK(d.crc_err >= 1u, "crc_err counted");
}

static void test_bad_len(void)
{
    printf("[dec] LEN > 256 直接丢弃\n");
    sl_dec_t d;
    sl_dec_init(&d);
    sl_frame_t fr;
    const uint8_t bad[] = {0xEB, 0x90, 0x01, 0x00, 0x01, 0x02, 0x01, 0x01}; /* LEN=257 */
    int last = SL_BYTE_MORE;
    for (size_t i = 0; i < sizeof(bad); i++) {
        last = sl_dec_feed(&d, bad[i], 0u, &fr);
    }
    CHECK(last == SL_BYTE_ERROR, "reports error");
    CHECK(d.len_err == 1u, "len_err");
    CHECK(d.state == SL_ST_HEAD1, "reset to head1");
}

static void test_version_error(void)
{
    printf("[dec] VERSION 错 -> 回吐 2 字节\n");
    sl_dec_t d;
    sl_dec_init(&d);
    sl_frame_t fr;
    (void)sl_dec_feed(&d, 0xEB, 0u, &fr);
    (void)sl_dec_feed(&d, 0x90, 0u, &fr);
    int r = sl_dec_feed(&d, 0x02, 0u, &fr);
    CHECK(r == SL_BYTE_ERROR, "error");
    CHECK(d.ver_err == 1u, "ver_err");
    CHECK(d.replay_len == 2u, "replay 2 bytes");
}

static void test_timeout(void)
{
    printf("[dec] 半包超时 100 ms\n");
    sl_dec_t d;
    sl_dec_init(&d);
    sl_frame_t fr;
    (void)sl_dec_feed(&d, 0xEB, 100u, &fr);
    (void)sl_dec_feed(&d, 0x90, 100u, &fr);
    CHECK(sl_dec_check_timeout(&d, 150u) == false, "not yet");
    CHECK(sl_dec_check_timeout(&d, 200u) == true, "timeout");
    CHECK(d.timeout_drop == 1u, "counted");
    CHECK(d.state == SL_ST_HEAD1, "reset");
}

static void test_max_len_frame(void)
{
    printf("[enc] LEN=256 边界（整帧 270 B）\n");
    uint8_t data[SL_MAX_DATA];
    memset(data, 0x00, sizeof(data));
    data[255] = 0x5Au;
    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n = sl_encode_ex(out, sizeof(out), 1u, SL_CMD_MQ, data, SL_MAX_DATA, 0u);
    CHECK(n == SL_MAX_FRAME_LEN, "270 bytes");

    sl_dec_t d;
    sl_dec_init(&d);
    sl_frame_t fr;
    int got = 0;
    for (size_t i = 0; i < n; i++) {
        if (sl_dec_feed(&d, out[i], 0u, &fr) == SL_BYTE_FRAME) {
            got++;
            CHECK(fr.len == SL_MAX_DATA && fr.data[255] == 0x5Au, "payload tail");
        }
    }
    CHECK(got == 1, "decoded");

    uint8_t small[10];
    CHECK(sl_encode_ex(small, sizeof(small), 1u, SL_CMD_MQ, data, SL_MAX_DATA, 0u) == 0u,
          "reject small out_cap");
}

static void test_auto_seq(void)
{
    printf("[enc] 自动 SEQ 从 1 起且递增\n");
    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n = sl_encode(out, sizeof(out), SL_CMD_ANNOUNCE, NULL, 0u, 0u);
    CHECK(n == 14u, "len");
    uint16_t seq1 = (uint16_t)(((uint16_t)out[3] << 8) | out[4]);
    (void)sl_encode(out, sizeof(out), SL_CMD_ANNOUNCE, NULL, 0u, 0u);
    uint16_t seq2 = (uint16_t)(((uint16_t)out[3] << 8) | out[4]);
    CHECK(seq2 == (uint16_t)(seq1 + 1u), "seq increments");
    CHECK(seq1 != 0u && seq2 != 0u, "never zero");
}

/**
 * LEN=0 帧必须能解码（回归用例）。
 *
 * 曾经的 bug：TICK 收完进入 CRC 状态时没有把 idx 归零，而 CRC 状态用 idx
 * 区分高低字节；于是 LEN=0 的帧（0x11 取消、0x12 确认）第一字节 CRC 被当成
 * 高字节，整帧永远校验失败。现象是「ESP32 说发了取消，STM32 一条都没收到」，
 * 而编码侧完全正常，光看代码看不出来 —— 这个用例就是那次漏掉的。
 */
static void test_zero_len_roundtrip(void)
{
    printf("[dec] LEN=0 帧解码（取消 0x11 / 确认 0x12）\n");

    uint8_t buf[SL_MAX_FRAME_LEN];
    sl_dec_t dec;
    sl_frame_t fr;

    const uint8_t cmds[2] = {SL_CMD_CANCEL_ALARM, SL_CMD_ACK};
    for (int c = 0; c < 2; c++) {
        size_t n = sl_encode_ex(buf, sizeof(buf), 0x0FFFu, cmds[c], NULL, 0u, 0u);
        CHECK_EQ_U16((uint16_t)n, 14u, "14 bytes");
        sl_dec_init(&dec);
        int got = 0;
        for (size_t i = 0; i < n; i++) {
            if (sl_dec_feed(&dec, buf[i], 0u, &fr) == SL_BYTE_FRAME) {
                got++;
                CHECK(fr.cmd == cmds[c], "cmd");
                CHECK_EQ_U16(fr.len, 0u, "len");
                CHECK(fr.data == NULL, "no data");
                CHECK_EQ_U16(fr.seq, 0x0FFFu, "seq");
            }
        }
        CHECK(got == 1, "one frame");
        CHECK(dec.frames_ok == 1u && dec.crc_err == 0u, "counters");
    }
}

static void test_unknown_cmd_name(void)
{
    printf("[misc] 命令码名称\n");
    CHECK(strcmp(sl_cmd_name(SL_CMD_FALL), "FALL") == 0, "FALL");
    CHECK(strcmp(sl_cmd_name(0x7Fu), "UNKNOWN") == 0, "unknown");
}

int main(void)
{
    printf("=== sl_frame host tests ===\n");
    test_crc();
    test_encode_case1();
    test_encode_case3();
    test_roundtrip();
    test_two_frames_glued();
    test_replay_resync();
    test_bad_len();
    test_version_error();
    test_timeout();
    test_max_len_frame();
    test_auto_seq();
    test_zero_len_roundtrip();
    test_unknown_cmd_name();
    printf("=== pass=%d fail=%d ===\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
