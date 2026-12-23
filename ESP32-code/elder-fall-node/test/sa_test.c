/**
 * 链路 B 业务层（确认应答 / 去重 / 链路健康）主机单测
 *
 * 编译：
 *   gcc -std=c11 -Wall -Wextra -Werror -O1 -o sa_test.exe test\sa_test.c main\stm32_app.c main\stm32_link.c -I main -lm
 */
#include <stdio.h>
#include <string.h>

#include "stm32_app.h"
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

/** 造一帧并喂给业务层。*/
static bool feed(sl_app_t *app, uint8_t cmd, uint16_t seq, const uint8_t *data,
                 uint16_t len)
{
    sl_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    fr.seq = seq;
    fr.cmd = cmd;
    fr.len = len;
    fr.data = (len > 0u) ? data : NULL;

    sl_event_kind_t kind = SL_EV_NONE;
    bool dup = false;
    bool has_tx = sl_app_on_frame(app, &fr, 0u, &kind, &dup);
    (void)kind;
    (void)dup;
    return has_tx;
}

/* ---------------- [1] 只有 0x10/0x13 需要确认 ---------------- */

static void test_needs_ack(void)
{
    printf("[1] 需要确认的命令集合\n");
    CHECK(sl_cmd_needs_ack(SL_CMD_FALL), "0x10 跌倒需要确认");
    CHECK(sl_cmd_needs_ack(SL_CMD_STAY), "0x13 久滞需要确认");
    CHECK(!sl_cmd_needs_ack(SL_CMD_RADAR_STATUS), "0x01 雷达状态不需要确认");
    CHECK(!sl_cmd_needs_ack(SL_CMD_PIR), "0x02 PIR 不需要确认");
    CHECK(!sl_cmd_needs_ack(SL_CMD_MQ), "0x03 气体不需要确认");
    CHECK(!sl_cmd_needs_ack(SL_CMD_VOICE), "0x04 语音不需要确认");
    CHECK(!sl_cmd_needs_ack(SL_CMD_ACK), "0x12 确认本身不需要再确认");
}

/* ---------------- [2] 0x10 收到即回 0x12 ---------------- */

static void test_fall_ack(void)
{
    printf("[2] 收到 0x10 跌倒立即回 0x12 确认\n");

    sl_app_t app;
    sl_app_init(&app);

    /* stage=2 sev=2 t_radar=15000 t_local=16200 flags=1 */
    uint8_t d[11];
    d[0] = 2; d[1] = 2;
    sl_put_u32_le(&d[2], 15000u);
    sl_put_u32_le(&d[6], 16200u);
    d[10] = 1;

    bool has_tx = feed(&app, SL_CMD_FALL, 0x0007u, d, 11u);
    CHECK(has_tx, "0x10 应产生待发确认");

    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n = sl_app_take_tx(&app, out, sizeof(out));
    CHECK(n == 17u, "0x12 整帧 %u 字节期望 17", (unsigned)n);
    CHECK(out[5] == SL_CMD_ACK, "CMD 应为 0x12，实得 0x%02X", out[5]);
    CHECK(sl_get_u16_le(&out[12]) == 0x0007u, "acked_seq 应为 7，实得 %u",
          (unsigned)sl_get_u16_le(&out[12]));
    CHECK(out[14] == SL_ACK_RESULT_OK, "result 应为 0，实得 %u", out[14]);
    CHECK(app.ack_sent == 1u, "ack_sent=1");

    /* 取走后缓冲应清空 */
    CHECK(sl_app_take_tx(&app, out, sizeof(out)) == 0u, "取走后不再重复给");
}

/* ---------------- [3] 0x13 久滞同样回 0x12 ---------------- */

static void test_stay_ack(void)
{
    printf("[3] 收到 0x13 久滞同样回 0x12\n");

    sl_app_t app;
    sl_app_init(&app);

    uint8_t d[7];
    d[0] = 3; d[1] = 2;
    sl_put_u32_le(&d[2], 180u);
    d[6] = 1;

    CHECK(feed(&app, SL_CMD_STAY, 0x0042u, d, 7u), "0x13 应产生待发确认");
    uint8_t out[SL_MAX_FRAME_LEN];
    (void)sl_app_take_tx(&app, out, sizeof(out));
    CHECK(sl_get_u16_le(&out[12]) == 0x0042u, "acked_seq 应为 0x42");
}

/* ---------------- [4] 重发去重 ---------------- */

static void test_dup(void)
{
    printf("[4] STM32 重发同一帧应去重\n");

    sl_app_t app;
    sl_app_init(&app);

    uint8_t d[11];
    memset(d, 0, sizeof(d));
    d[0] = 2; d[1] = 2;

    sl_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    fr.seq = 0x0100u;
    fr.cmd = SL_CMD_FALL;
    fr.len = 11u;
    fr.data = d;

    sl_event_kind_t kind = SL_EV_NONE;
    bool dup = false;

    /* 第一次：不是重复，要上报 */
    bool tx = sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(tx, "首次应回确认");
    CHECK(!dup, "首次不该判重复");
    CHECK(kind == SL_EV_FALL, "首次事件类型应为 fall");
    uint8_t out[SL_MAX_FRAME_LEN];
    (void)sl_app_take_tx(&app, out, sizeof(out));

    /* 第二次同 SEQ 同 CMD：是重发，仍需回确认但不能重复上报 */
    kind = SL_EV_NONE;
    dup = false;
    tx = sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(tx, "重发也应回确认（否则 STM32 会一直重发）");
    CHECK(dup, "同 SEQ 同 CMD 应判重复");
    CHECK(app.ack_dup == 1u, "ack_dup=1，实得 %u", (unsigned)app.ack_dup);
    (void)sl_app_take_tx(&app, out, sizeof(out));

    /* 第三次：换了 SEQ，是新事件 */
    fr.seq = 0x0101u;
    kind = SL_EV_NONE;
    dup = false;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(!dup, "SEQ 变了不算重复");
    CHECK(kind == SL_EV_FALL, "新事件仍为 fall");

    /* 第四次：同 SEQ 但不同 CMD（先跌倒再久滞），也是新事件 */
    fr.seq = 0x0102u;
    fr.cmd = SL_CMD_STAY;
    fr.len = 7u;
    kind = SL_EV_NONE;
    dup = false;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(!dup && kind == SL_EV_STAY, "CMD 变了算新事件");
}

/* ---------------- [5] 传感器帧不需要确认 ---------------- */

static void test_sensor_no_ack(void)
{
    printf("[5] 传感器状态类帧不回确认\n");

    sl_app_t app;
    sl_app_init(&app);

    uint8_t d[7];
    d[0] = 1; d[1] = 0;
    sl_put_f32_le(&d[2], 1.85f);
    d[6] = 0;

    CHECK(!feed(&app, SL_CMD_RADAR_STATUS, 0x1234u, d, 7u), "0x01 不该产生确认");
    CHECK(!feed(&app, SL_CMD_PIR, 0x0009u, d, 3u), "0x02 不该产生确认");
    CHECK(!feed(&app, SL_CMD_MQ, 0x000Au, d, 4u), "0x03 不该产生确认");
    CHECK(!feed(&app, SL_CMD_VOICE, 0x0012u, d, 1u), "0x04 不该产生确认");
    CHECK(app.ack_sent == 0u, "ack_sent 应为 0，实得 %u", (unsigned)app.ack_sent);
}

/* ---------------- [6] 未知 CMD 回 result=2 ---------------- */

static void test_unknown_cmd(void)
{
    printf("[6] 未知 CMD 回 result=2\n");

    sl_app_t app;
    sl_app_init(&app);

    CHECK(feed(&app, 0x7Fu, 0x0055u, NULL, 0u), "未知 CMD 应回确认");
    uint8_t out[SL_MAX_FRAME_LEN];
    (void)sl_app_take_tx(&app, out, sizeof(out));
    CHECK(out[5] == SL_CMD_ACK, "回的是 0x12");
    CHECK(sl_get_u16_le(&out[12]) == 0x0055u, "acked_seq=0x55");
    CHECK(out[14] == SL_ACK_RESULT_UNKNOWN_CMD, "result 应为 2，实得 %u", out[14]);
}

/* ---------------- [7] 事件类型映射 ---------------- */

static void test_event_kinds(void)
{
    printf("[7] 命令到业务事件的映射\n");

    sl_app_t app;
    sl_app_init(&app);

    uint8_t d[11];
    memset(d, 0, sizeof(d));

    sl_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    fr.len = 11u;
    fr.data = d;
    sl_event_kind_t kind;
    bool dup;

    fr.cmd = SL_CMD_RADAR_STATUS; fr.seq = 1;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(kind == SL_EV_RADAR, "0x01 -> radar");

    fr.cmd = SL_CMD_PIR; fr.seq = 2;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(kind == SL_EV_PIR, "0x02 -> pir");

    fr.cmd = SL_CMD_MQ; fr.seq = 3;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(kind == SL_EV_MQ, "0x03 -> mq");

    fr.cmd = SL_CMD_VOICE; fr.seq = 4;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(kind == SL_EV_VOICE, "0x04 -> voice");

    fr.cmd = SL_CMD_ACK; fr.seq = 5;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(kind == SL_EV_ANNOUNCE_ACK, "0x12 -> ack");
    CHECK(app.rx_acks == 1u, "rx_acks=1");
}

/* ---------------- [8] 连续失败判链路断 ---------------- */

static void test_link_health(void)
{
    printf("[8] 连续 5 次失败判链路断\n");

    sl_app_t app;
    sl_app_init(&app);
    CHECK(!app.link_ok, "初始应为断链（还没收到帧）");

    /* 收到一帧 -> 链路通 */
    uint8_t d[7];
    memset(d, 0, sizeof(d));
    (void)feed(&app, SL_CMD_RADAR_STATUS, 1u, d, 7u);
    CHECK(app.link_ok, "收到帧后应判链路通");
    CHECK(app.consec_err == 0u, "consec_err 清零");

    /* 连续 4 次失败仍判通 */
    for (unsigned i = 0; i < 4u; i++) {
        sl_app_on_rx_error(&app);
    }
    CHECK(app.link_ok, "4 次失败仍判通，consec_err=%u", (unsigned)app.consec_err);

    /* 第 5 次失败 -> 断链 */
    sl_app_on_rx_error(&app);
    CHECK(!app.link_ok, "5 次失败应判断链");

    /* 再收到一帧 -> 恢复 */
    (void)feed(&app, SL_CMD_PIR, 2u, d, 3u);
    CHECK(app.link_ok, "收到帧后恢复链路");
    CHECK(app.consec_err == 0u, "consec_err 再次清零");
}

/* ---------------- [9] ESP32 主动发的帧 ---------------- */

static void test_esp32_outgoing(void)
{
    printf("[9] ESP32 主动发的取消与播报帧\n");

    sl_app_t app;
    sl_app_init(&app);

    /* 0x11 取消：LEN=0，整帧 14 字节 */
    CHECK(sl_app_send_cancel(&app), "应能构造 0x11");
    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n = sl_app_take_tx(&app, out, sizeof(out));
    CHECK(n == 14u, "0x11 整帧 %u 字节期望 14", (unsigned)n);
    CHECK(out[5] == SL_CMD_CANCEL_ALARM, "CMD=0x11");
    CHECK(out[6] == 0x00u && out[7] == 0x00u, "LEN=0");

    /* 0x14 播报：2 字节 */
    CHECK(sl_app_send_announce(&app, 1u, 30u), "应能构造 0x14");
    n = sl_app_take_tx(&app, out, sizeof(out));
    CHECK(n == 16u, "0x14 整帧 %u 字节期望 16", (unsigned)n);
    CHECK(out[5] == SL_CMD_ANNOUNCE, "CMD=0x14");
    /* LEN 是大端（§2.1），不能按小端读 */
    CHECK(out[6] == 0x00u && out[7] == 0x02u, "LEN 大端应为 00 02，实得 %02X %02X",
          out[6], out[7]);
    CHECK(out[12] == 1u && out[13] == 30u, "phrase=1 timeout=30");

    /* 产出的帧必须能被解码器解回 */
    sl_decoder_t dec;
    sl_decoder_init(&dec);
    sl_frame_t fr;
    sl_status_t st = SL_OK;
    unsigned frames = 0;
    for (size_t i = 0; i < n; i++) {
        if (sl_feed(&dec, out[i], 0u, &fr, &st) == SL_BYTE_FRAME) {
            frames++;
        }
    }
    CHECK(frames == 1u, "自产帧应能被解回，实得 %u 帧", frames);
    CHECK(fr.cmd == SL_CMD_ANNOUNCE && fr.len == 2u, "解回的应是 0x14 LEN=2");
}

/* ---------------- [10] 统计计数 ---------------- */

static void test_stats(void)
{
    printf("[10] 统计计数\n");

    sl_app_t app;
    sl_app_init(&app);

    uint8_t d[11];
    memset(d, 0, sizeof(d));

    /* 两条不同 SEQ 的跌倒 -> 2 次确认，0 次去重 */
    sl_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    fr.cmd = SL_CMD_FALL;
    fr.len = 11u;
    fr.data = d;

    fr.seq = 1u;
    (void)sl_app_on_frame(&app, &fr, 0u, NULL, NULL);
    fr.seq = 2u;
    (void)sl_app_on_frame(&app, &fr, 0u, NULL, NULL);
    CHECK(app.ack_sent == 2u, "ack_sent=2，实得 %u", (unsigned)app.ack_sent);
    CHECK(app.ack_dup == 0u, "ack_dup=0");

    /* 同一 SEQ 再来一次 -> 3 次确认，1 次去重 */
    fr.seq = 2u;
    (void)sl_app_on_frame(&app, &fr, 0u, NULL, NULL);
    CHECK(app.ack_sent == 3u, "ack_sent=3，实得 %u", (unsigned)app.ack_sent);
    CHECK(app.ack_dup == 1u, "ack_dup=1，实得 %u", (unsigned)app.ack_dup);

    /* 对端发来的 0x11 / 0x14 计入自己的统计 */
    fr.cmd = SL_CMD_CANCEL_ALARM; fr.len = 0u; fr.data = NULL; fr.seq = 3u;
    (void)sl_app_on_frame(&app, &fr, 0u, NULL, NULL);
    CHECK(app.cancels == 1u, "cancels=1");

    fr.cmd = SL_CMD_ANNOUNCE; fr.len = 2u; fr.seq = 4u;
    (void)sl_app_on_frame(&app, &fr, 0u, NULL, NULL);
    CHECK(app.announces == 1u, "announces=1");
}

/* ---------------- [11] 0x01 雷达状态转发（ESP32 -> STM32） ---------------- */

/**
 * 0x01 是 ESP32 唯一主动发给 STM32 的「数据帧」（0x11/0x14 是命令帧）。
 *
 * 目的：确认 A1 §2.2 的 7 字节负载 u8 present / u8 is_fall / f32 height_m / u8 source
 * 按小端 f32 落地，且 0x01 不走确认（丢一帧无妨，1 s 后自然补上），
 * 以及待发槽被占时不覆盖——覆盖会把接收任务刚排的 0x12 确认挤掉，
 * 而 STM32 只等 200 ms，那一下就会触发无谓重发。
 */
static void test_radar_status_out(void)
{
    printf("[11] 0x01 雷达状态转发\n");

    sl_app_t app;
    sl_app_init(&app);

    /* 1.94 m、有人、非跌倒、source=0(UART) */
    CHECK(sl_app_send_radar_status(&app, true, false, 1.94f, 0u),
          "应能构造 0x01");

    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n = sl_app_take_tx(&app, out, sizeof(out));
    CHECK(n == 21u, "0x01 整帧 %u 字节期望 21（14 头 + 7 负载）", (unsigned)n);
    CHECK(out[5] == SL_CMD_RADAR_STATUS, "CMD=0x01");
    /* LEN 大端：7 -> 00 07 */
    CHECK(out[6] == 0x00u && out[7] == 0x07u, "LEN 大端应为 00 07");
    CHECK(out[12] == 1u, "present=1");
    CHECK(out[13] == 0u, "is_fall=0");

    /* height 是 f32 小端（A1 §2.2），1.94f 的位模式是 0x3FF851EC */
    CHECK(out[14] == 0xECu && out[15] == 0x51u && out[16] == 0xF8u &&
          out[17] == 0x3Fu, "height_m 小端 f32 期望 EC 51 F8 3F，实得 %02X %02X %02X %02X",
          out[14], out[15], out[16], out[17]);
    CHECK(out[18] == 0u, "source=0(UART)");

    /* 自产帧必须能被本机解码器解回（编解码两端口径一致） */
    sl_decoder_t dec;
    sl_decoder_init(&dec);
    sl_frame_t fr;
    unsigned frames = 0u;
    for (size_t i = 0; i < n; i++) {
        if (sl_feed(&dec, out[i], 0u, &fr, NULL) == SL_BYTE_FRAME) {
            frames++;
        }
    }
    CHECK(frames == 1u, "自产 0x01 应能被解回，实得 %u 帧", frames);
    CHECK(fr.cmd == SL_CMD_RADAR_STATUS && fr.len == 7u, "解回的应是 0x01 LEN=7");
    CHECK(fr.data != NULL && fr.data[0] == 1u, "解回 present=1");

    /* 0x01 不走确认 */
    CHECK(!sl_cmd_needs_ack(SL_CMD_RADAR_STATUS), "0x01 不走确认");

    /* 待发槽被占时不能覆盖 */
    CHECK(sl_app_send_radar_status(&app, true, true, 0.5f, 1u), "槽空时应成功");
    CHECK(!sl_app_send_radar_status(&app, false, false, 0.0f, 0u),
          "槽被占时必须返回 false 而不是覆盖");
    n = sl_app_take_tx(&app, out, sizeof(out));
    CHECK(n == 21u && out[12] == 1u && out[13] == 1u,
          "被保留的应是第一条（present=1 is_fall=1）");
    CHECK(sl_app_send_radar_status(&app, false, false, 0.0f, 0u), "槽空后应能再发");
}
/* ---------------- [12] 4 槽去重表：交错重发与淘汰 ---------------- */

/**
 * 双端对查 2026-10-24 P2 的回归用例：STM32 待确认队列深度 4（LINK_PENDING_MAX），
 * 0x10 多 stage 与 0x13 可并发 pending。旧单键实现只记最后一组 (seq,cmd)，
 * seq5 重发晚于 seq6/seq7 到达时被误判为新事件（云端重复上报 + 分配新
 * event_id + alarm_level 回退旧 stage）。现为 4 槽环形表，两个场景都要过：
 *   a) 交错重发：seq5 在 seq6/seq7 已处理后重发到达，仍判 dup 且仍回确认；
 *   b) 表满淘汰：第 5 条新 key 记入时淘汰最旧的 seq1，seq1 再重发不算 dup
 *      （对端窗口同深 4，会靠重发上限与 alarm 兜底，不算漏判）。
 */
static void test_dedup_ring(void)
{
    printf("[12] 4 槽去重表：交错重发仍判 dup，表满淘汰最旧\n");

    sl_app_t app;
    sl_app_init(&app);

    uint8_t d[11];
    memset(d, 0, sizeof(d));
    d[0] = 2; d[1] = 2;   /* stage=2 sev=2 */

    sl_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    fr.cmd = SL_CMD_FALL;
    fr.len = 11u;
    fr.data = d;

    uint8_t out[SL_MAX_FRAME_LEN];
    sl_event_kind_t kind = SL_EV_NONE;
    bool dup = false;

    /* a) 交错重发：seq5 先到（丢 ACK），seq6/seq7 随后处理，seq5 再重发 */
    fr.seq = 5u;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(!dup, "seq5 首次应上报");
    (void)sl_app_take_tx(&app, out, sizeof(out));

    fr.seq = 6u;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(!dup, "seq6 首次应上报");
    (void)sl_app_take_tx(&app, out, sizeof(out));

    fr.cmd = SL_CMD_STAY;   /* seq7 换 0x13，模拟两类关键帧并发 pending */
    fr.len = 7u;
    fr.seq = 7u;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(!dup && kind == SL_EV_STAY, "seq7(0x13) 首次应上报");
    (void)sl_app_take_tx(&app, out, sizeof(out));

    /* seq5 的 0x10 重发此刻才到：旧实现会被 seq6/seq7 覆盖后误判为新事件 */
    fr.cmd = SL_CMD_FALL;
    fr.len = 11u;
    fr.seq = 5u;
    dup = false;
    bool tx = sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(tx, "seq5 重发仍要回确认（帮 STM32 停重发定时器）");
    CHECK(dup, "seq5 交错重发仍应判 dup");
    CHECK(kind == SL_EV_FALL, "事件类型仍为 fall");
    (void)sl_app_take_tx(&app, out, sizeof(out));

    /* 同理 seq6 晚到重发也要命中 */
    fr.seq = 6u;
    dup = false;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(dup, "seq6 晚到重发也应判 dup");
    (void)sl_app_take_tx(&app, out, sizeof(out));

    /* b) 表满淘汰：再记入 seq1..seq5 共 5 条新 key（此刻表里已有 5/6/7 三条，
     *    再入 8/9 后即满 4 条：5 已被 8 淘汰——按序：入 8 淘 5，入 9 淘 6） */
    fr.seq = 8u;
    dup = false;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(!dup, "seq8 首次应上报");
    fr.seq = 9u;
    dup = false;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(!dup, "seq9 首次应上报");
    CHECK(app.dedup_count == SL_DEDUP_SLOTS, "表应满 4 条，实得 %u",
          (unsigned)app.dedup_count);

    /* seq5 已被 seq8 淘汰：再重发不算 dup（新事件上报），这是设计内的窗口 */
    fr.seq = 5u;
    dup = false;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(!dup, "seq5 已被淘汰，重发按新事件处理（表深=对端窗口深）");

    /* 但最新的 seq9 仍在表内：重发必须命中 */
    fr.seq = 9u;
    dup = false;
    (void)sl_app_on_frame(&app, &fr, 0u, &kind, &dup);
    CHECK(dup, "seq9 仍在表内，重发应判 dup");
}

int main(void)
{
    printf("=== 链路 B 业务层（确认 / 去重 / 链路健康）单测 ===\n");
    test_needs_ack();
    test_fall_ack();
    test_stay_ack();
    test_dup();
    test_sensor_no_ack();
    test_unknown_cmd();
    test_event_kinds();
    test_link_health();
    test_esp32_outgoing();
    test_stats();
    test_radar_status_out();
    test_dedup_ring();
    printf("=== 通过 %u 项，失败 %u 项 ===\n", g_pass, g_fail);
    return (g_fail == 0u) ? 0 : 1;
}
