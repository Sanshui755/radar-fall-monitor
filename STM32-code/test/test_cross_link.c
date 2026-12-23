/**
 * test_cross_link.c - cross-check the STM32 codec against the ESP32 codec.
 *
 * Why this test exists: the two firmwares implement the SAME wire format in two
 * independent C files. Only a host test can prove they agree byte-for-byte
 * without a bench; on hardware a mismatch just looks like "no response", which
 * is nearly impossible to debug from logs.
 *
 * Method: STM32 sources are compiled normally. The ESP32 sources are compiled
 * with their public symbols renamed by -D (run_tests.ps1) and reached only
 * through esp_shim.h, because both headers define sl_frame_t / sl_encode /
 * SL_MAX_FRAME_LEN and cannot share a translation unit.
 *
 * Keep this file ASCII-only: it is compiled with -Wall -Wextra -Werror.
 */

#include <stdio.h>
#include <string.h>

#include "sl_frame.h"
#include "link_pending.h"
#include "esp_shim.h"

static int g_pass;
static int g_fail;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (cond) {                                                            \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);           \
        }                                                                      \
    } while (0)

#define CHECK_EQ(actual, want)                                                 \
    do {                                                                       \
        long a_ = (long)(actual);                                              \
        long w_ = (long)(want);                                                \
        if (a_ == w_) {                                                        \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("FAIL %s:%d  %s got=%ld want=%ld\n", __FILE__, __LINE__, \
                   #actual, a_, w_);                                          \
        }                                                                      \
    } while (0)

/** Build a 0x10 FALL frame with the STM32 encoder. */
static size_t stm32_fall(uint8_t *buf, size_t cap, uint16_t seq, uint8_t stage,
                         uint32_t t_radar, uint32_t t_local, uint8_t flags)
{
    uint8_t d[SL_LEN_FALL];
    d[0] = stage;
    d[1] = 3u;
    sl_put_u32_le(&d[2], t_radar);
    sl_put_u32_le(&d[6], t_local);
    d[10] = flags;
    return sl_encode_ex(buf, cap, seq, SL_CMD_FALL, d, SL_LEN_FALL, 1234u);
}

/* 1) CRC16/MODBUS: both implementations must agree on arbitrary input. */
static void case_crc_agrees(void)
{
    static const uint8_t v1[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    static const uint8_t v2[] = {0x00, 0xFF, 0xEB, 0x90, 0x5A, 0x01};
    static const uint8_t v3[] = {0x7F};

    CHECK_EQ(esp_shim_crc16(v1, (uint16_t)sizeof(v1)), sl_crc16_modbus(v1, (uint16_t)sizeof(v1)));
    CHECK_EQ(sl_crc16_modbus(v1, (uint16_t)sizeof(v1)), 0x4B37u);
    CHECK_EQ(esp_shim_crc16(v2, (uint16_t)sizeof(v2)), sl_crc16_modbus(v2, (uint16_t)sizeof(v2)));
    CHECK_EQ(esp_shim_crc16(v3, (uint16_t)sizeof(v3)), sl_crc16_modbus(v3, (uint16_t)sizeof(v3)));
}

/* 2) Encoder output is identical on both sides for the same inputs. */
static void case_encode_identical(void)
{
    uint8_t a[SL_MAX_FRAME_LEN];
    uint8_t b[SL_MAX_FRAME_LEN];
    uint8_t d[SL_LEN_STAY];

    d[0] = SL_STAY_STAGE_WARNING;
    d[1] = 2u;
    sl_put_u32_le(&d[2], 900u);
    d[6] = SL_SCENE_BATH;

    size_t na = sl_encode_ex(a, sizeof(a), 0x0042u, SL_CMD_STAY, d, SL_LEN_STAY, 77u);
    size_t nb = esp_shim_encode(b, sizeof(b), 0x0042u, SL_CMD_STAY, d, SL_LEN_STAY, 77u);

    CHECK_EQ(na, nb);
    CHECK(na > 0u);
    CHECK(memcmp(a, b, na) == 0);
    CHECK_EQ(a[0], 0xEBu);
    CHECK_EQ(a[1], 0x90u);
    CHECK_EQ(a[2], SL_VERSION);
    CHECK_EQ(a[3], 0x00u);   /* SEQ high: 0x0042 */
    CHECK_EQ(a[4], 0x42u);
    CHECK_EQ(a[5], SL_CMD_STAY);
    CHECK_EQ(a[6], 0x00u);   /* LEN high */
    CHECK_EQ(a[7], SL_LEN_STAY);
}

/* 3) What STM32 sends, ESP32 decodes to the same field values. */
static void case_stm32_to_esp32_decode(void)
{
    uint8_t buf[SL_MAX_FRAME_LEN];
    size_t n = stm32_fall(buf, sizeof(buf), 0x1234u, SL_FALL_STAGE_LOCAL_ALARM,
                          111111u, 222222u, SL_FALL_FLAG_TX2);
    CHECK(n > 0u);

    esp_shim_reset();
    esp_shim_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    int consumed = esp_shim_feed_all(buf, n, &fr);

    CHECK_EQ(consumed, (long)n);
    CHECK_EQ(fr.seq, 0x1234u);
    CHECK_EQ(fr.cmd, SL_CMD_FALL);
    CHECK_EQ(fr.len, SL_LEN_FALL);
    CHECK_EQ(fr.tick, 1234u);
    CHECK_EQ(fr.data_len, SL_LEN_FALL);
    CHECK_EQ(fr.data[0], SL_FALL_STAGE_LOCAL_ALARM);
    CHECK_EQ(fr.data[1], 3u);
    CHECK_EQ(sl_get_u32_le(&fr.data[2]), 111111u);
    CHECK_EQ(sl_get_u32_le(&fr.data[6]), 222222u);
    CHECK_EQ(fr.data[10], SL_FALL_FLAG_TX2);
}

/* 4) ESP32 replies with 0x12: SEQ field 0, acked seq little endian, result 0. */
static void case_ack_roundtrip(void)
{
    uint8_t buf[SL_MAX_FRAME_LEN];
    size_t n = stm32_fall(buf, sizeof(buf), 0x0ABC0u, SL_FALL_STAGE_LOCAL_ALARM, 1u, 2u, 0u);
    CHECK(n > 0u);

    esp_shim_reset();
    int kind = -1;
    int dup = -1;
    uint8_t tx[SL_MAX_FRAME_LEN];
    size_t tx_len = 0u;
    int has_tx = esp_shim_app_on_frame(buf, n, &kind, &dup, tx, sizeof(tx), &tx_len);

    CHECK_EQ(has_tx, 1);
    CHECK_EQ(kind, 5);   /* SL_EV_FALL */
    CHECK_EQ(dup, 0);
    CHECK_EQ(tx_len, 14u + SL_LEN_ACK);

    sl_dec_t dec;
    sl_dec_init(&dec);
    sl_frame_t ack;
    memset(&ack, 0, sizeof(ack));
    int got = 0;
    for (size_t i = 0; i < tx_len; i++) {
        if (sl_dec_feed(&dec, tx[i], 1000u, &ack) == SL_BYTE_FRAME) {
            got = 1;
            break;
        }
    }
    CHECK_EQ(got, 1);
    CHECK_EQ(ack.cmd, SL_CMD_ACK);
    CHECK_EQ(ack.len, SL_LEN_ACK);
    CHECK_EQ(ack.seq, 0u);   /* ESP32 hard-codes SEQ 0 for ACKs */
    CHECK_EQ(sl_get_u16_le(&ack.data[0]), 0x0ABC0u);
    CHECK_EQ(ack.data[2], SL_ACK_RESULT_OK);
}

/* 5) Same SEQ + CMD resent: ESP32 marks dup but still ACKs (STM32 must not lose it). */
static void case_retransmit_is_dup(void)
{
    uint8_t buf[SL_MAX_FRAME_LEN];
    size_t n = stm32_fall(buf, sizeof(buf), 77u, SL_FALL_STAGE_CANDIDATE, 5u, 6u, 0u);
    CHECK(n > 0u);

    esp_shim_reset();
    int kind = 0;
    int dup = 0;
    uint8_t tx[SL_MAX_FRAME_LEN];
    size_t tx_len = 0u;

    CHECK_EQ(esp_shim_app_on_frame(buf, n, &kind, &dup, tx, sizeof(tx), &tx_len), 1);
    CHECK_EQ(dup, 0);
    CHECK(tx_len > 0u);

    CHECK_EQ(esp_shim_app_on_frame(buf, n, &kind, &dup, tx, sizeof(tx), &tx_len), 1);
    CHECK_EQ(dup, 1);
    CHECK_EQ(tx_len, 14u + SL_LEN_ACK);   /* still ACKed, otherwise STM32 retries forever */
}

/* 6) Unknown CMD: ESP32 answers result=2 so a version skew is visible in logs. */
static void case_unknown_cmd_ack(void)
{
    uint8_t buf[SL_MAX_FRAME_LEN];
    uint8_t d[1] = {0x11u};
    size_t n = sl_encode_ex(buf, sizeof(buf), 9u, 0x7Fu, d, 1u, 0u);
    CHECK(n > 0u);

    esp_shim_reset();
    int kind = -1;
    int dup = -1;
    uint8_t tx[SL_MAX_FRAME_LEN];
    size_t tx_len = 0u;
    CHECK_EQ(esp_shim_app_on_frame(buf, n, &kind, &dup, tx, sizeof(tx), &tx_len), 1);
    CHECK_EQ(kind, 0);   /* SL_EV_NONE: nothing to publish */

    sl_dec_t dec;
    sl_dec_init(&dec);
    sl_frame_t ack;
    memset(&ack, 0, sizeof(ack));
    int got = 0;
    for (size_t i = 0; i < tx_len; i++) {
        if (sl_dec_feed(&dec, tx[i], 1000u, &ack) == SL_BYTE_FRAME) {
            got = 1;
            break;
        }
    }
    CHECK_EQ(got, 1);
    CHECK_EQ(ack.cmd, SL_CMD_ACK);
    CHECK_EQ(sl_get_u16_le(&ack.data[0]), 9u);
    CHECK_EQ(ack.data[2], SL_ACK_RESULT_UNKNOWN_CMD);
}

/* 7) ESP32 radar-status frame (0x01) must be readable by the STM32 decoder. */
static void case_radar_status_to_stm32(void)
{
    uint8_t buf[SL_MAX_FRAME_LEN];
    size_t n = 0u;
    esp_shim_reset();
    CHECK_EQ(esp_shim_send_radar_status(buf, sizeof(buf), &n, 1, 1, 1.85f, 0u), 1);
    CHECK_EQ(n, 14u + SL_LEN_RADAR_STATUS);

    sl_dec_t dec;
    sl_dec_init(&dec);
    sl_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    int got = 0;
    for (size_t i = 0; i < n; i++) {
        if (sl_dec_feed(&dec, buf[i], 1000u, &fr) == SL_BYTE_FRAME) {
            got = 1;
            break;
        }
    }
    CHECK_EQ(got, 1);
    CHECK_EQ(fr.cmd, SL_CMD_RADAR_STATUS);
    CHECK_EQ(fr.len, SL_LEN_RADAR_STATUS);
    CHECK_EQ(fr.data[0], 1u);   /* present */
    CHECK_EQ(fr.data[1], 1u);   /* is_fall */
    float h = sl_get_f32_le(&fr.data[2]);
    CHECK(h > 1.849f && h < 1.851f);
    CHECK_EQ(fr.data[6], 0u);   /* source = UART */
}

/* 8) ESP32 0x11 cancel (LEN=0) decodes on STM32 as a real frame, not an error. */
static void case_cancel_zero_len(void)
{
    uint8_t buf[SL_MAX_FRAME_LEN];
    size_t n = 0u;
    esp_shim_reset();
    /* Reuse the shim encoder with LEN=0: same bytes the ESP32 cancel builds. */
    n = esp_shim_encode(buf, sizeof(buf), 0x55u, SL_CMD_CANCEL_ALARM, NULL, 0u, 0u);
    CHECK_EQ(n, 14u);

    sl_dec_t dec;
    sl_dec_init(&dec);
    sl_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    int got = 0;
    for (size_t i = 0; i < n; i++) {
        if (sl_dec_feed(&dec, buf[i], 1000u, &fr) == SL_BYTE_FRAME) {
            got = 1;
            break;
        }
    }
    CHECK_EQ(got, 1);
    CHECK_EQ(fr.cmd, SL_CMD_CANCEL_ALARM);
    CHECK_EQ(fr.len, 0u);
    CHECK(fr.data == NULL);
}

/* 9) Symmetric: a zero-length frame built by STM32 must decode on the ESP32 side. */
static void case_zero_len_both_directions(void)
{
    uint8_t buf[SL_MAX_FRAME_LEN];
    size_t n = sl_encode_ex(buf, sizeof(buf), 0x0F0Fu, SL_CMD_CANCEL_ALARM, NULL, 0u, 0u);
    CHECK_EQ(n, 14u);

    esp_shim_reset();
    esp_shim_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    CHECK_EQ(esp_shim_feed_all(buf, n, &fr), (long)n);
    CHECK_EQ(fr.cmd, SL_CMD_CANCEL_ALARM);
    CHECK_EQ(fr.len, 0u);
    CHECK_EQ(fr.seq, 0x0F0Fu);
}

/*
 * 10) ACK lost -> STM32 retransmits the SAME bytes -> ESP32 must mark dup.
 *
 * This is the whole point of "resend with the same SEQ". Without the dup flag
 * the cloud would get two fall events for one fall.
 */
static void case_lost_ack_no_double_report(void)
{
    lp_t lp;
    lp_init(&lp);

    uint8_t frame[SL_MAX_FRAME_LEN];
    size_t n = stm32_fall(frame, sizeof(frame), 0x0200u, SL_FALL_STAGE_LOCAL_ALARM, 10u, 20u, 0u);
    CHECK(n > 0u);
    CHECK(lp_push(&lp, frame, (uint16_t)n, 0x0200u, SL_CMD_FALL, 0u) >= 0);
    CHECK_EQ(lp_count(&lp), 1u);

    /* ESP32 receives it the first time: real event, ACK queued. */
    esp_shim_reset();
    int kind = -1;
    int dup = -1;
    uint8_t ack[SL_MAX_FRAME_LEN];
    size_t ack_len = 0u;
    CHECK_EQ(esp_shim_app_on_frame(frame, n, &kind, &dup, ack, sizeof(ack), &ack_len), 1);
    CHECK_EQ(kind, 5);   /* SL_EV_FALL -> publish */
    CHECK_EQ(dup, 0);
    CHECK(ack_len > 0u);

    /* The ACK is lost on the wire: the queue still holds the frame. */
    uint8_t resend[SL_MAX_FRAME_LEN];
    uint16_t resend_len = 0u;
    uint16_t resend_seq = 0u;
    CHECK_EQ(lp_due(&lp, 199u, 200u, 3u, resend, sizeof(resend), &resend_len, &resend_seq), (long)LP_DUE_NONE);
    CHECK_EQ(lp_due(&lp, 200u, 200u, 3u, resend, sizeof(resend), &resend_len, &resend_seq), (long)LP_DUE_RESEND);
    CHECK_EQ(resend_seq, 0x0200u);
    CHECK_EQ(resend_len, (long)n);
    CHECK(memcmp(resend, frame, n) == 0);   /* byte-identical, SEQ unchanged */

    /* ESP32 sees the retransmission: dup=1 so the upper layer must not publish. */
    CHECK_EQ(esp_shim_app_on_frame(resend, resend_len, &kind, &dup, ack, sizeof(ack), &ack_len), 1);
    CHECK_EQ(dup, 1);
    CHECK(ack_len > 0u);   /* still ACKed, otherwise STM32 retries until give-up */

    /* Second ACK arrives -> queue drained. */
    sl_dec_t dec;
    sl_dec_init(&dec);
    sl_frame_t af;
    memset(&af, 0, sizeof(af));
    int got = 0;
    for (size_t i = 0; i < ack_len; i++) {
        if (sl_dec_feed(&dec, ack[i], 1000u, &af) == SL_BYTE_FRAME) {
            got = 1;
            break;
        }
    }
    CHECK_EQ(got, 1);
    CHECK_EQ(af.cmd, SL_CMD_ACK);
    CHECK(lp_on_ack(&lp, sl_get_u16_le(&af.data[0]), SL_CMD_FALL));
    CHECK_EQ(lp_count(&lp), 0u);
}

/*
 * 11) Negative control: re-encoding with a NEW SEQ makes ESP32 treat it as a
 *     brand-new event. This is exactly the double-alarm bug, kept as a test so
 *     nobody "fixes" the retransmit path by re-encoding.
 */
static void case_new_seq_would_double_report(void)
{
    uint8_t first[SL_MAX_FRAME_LEN];
    uint8_t second[SL_MAX_FRAME_LEN];
    size_t n1 = stm32_fall(first, sizeof(first), 0x0300u, SL_FALL_STAGE_LOCAL_ALARM, 10u, 20u, 0u);
    size_t n2 = stm32_fall(second, sizeof(second), 0x0301u, SL_FALL_STAGE_LOCAL_ALARM, 10u, 20u, 0u);
    CHECK(n1 > 0u && n1 == n2);

    esp_shim_reset();
    int kind = -1;
    int dup = -1;
    uint8_t ack[SL_MAX_FRAME_LEN];
    size_t ack_len = 0u;
    CHECK_EQ(esp_shim_app_on_frame(first, n1, &kind, &dup, ack, sizeof(ack), &ack_len), 1);
    CHECK_EQ(dup, 0);
    CHECK_EQ(kind, 5);

    CHECK_EQ(esp_shim_app_on_frame(second, n2, &kind, &dup, ack, sizeof(ack), &ack_len), 1);
    CHECK_EQ(dup, 0);   /* NOT a dup -> would be published a second time */
    CHECK_EQ(kind, 5);
}

int main(void)
{
    case_crc_agrees();
    case_encode_identical();
    case_stm32_to_esp32_decode();
    case_ack_roundtrip();
    case_retransmit_is_dup();
    case_unknown_cmd_ack();
    case_radar_status_to_stm32();
    case_cancel_zero_len();
    case_zero_len_both_directions();
    case_lost_ack_no_double_report();
    case_new_seq_would_double_report();

    printf("test_cross_link: pass=%d fail=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}