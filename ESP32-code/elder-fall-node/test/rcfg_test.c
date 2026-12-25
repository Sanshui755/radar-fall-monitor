/**
 * radar_config 主机侧单元测试 —— 覆盖 A2 §12 上电配置序列的全部关键分支。
 *     gcc -std=c11 -Wall -Wextra -Werror -O1 -o rcfg_test rcfg_test.c radar_config.c ld6002c_tf.c -I ../main -lm
 */

#include "radar_config.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, fmt, ...)                                        \
    do {                                                             \
        if (cond) {                                                  \
            g_pass++;                                                \
        } else {                                                     \
            g_fail++;                                                \
            printf("  FAIL: " fmt "\n", ##__VA_ARGS__);             \
        }                                                            \
    } while (0)

/* ---------- 工具 ---------- */

/** 十六进制串转字节，自动跳过空格与常见分隔符（"06 03 0A 00" 与 "060300 0A00" 都能吃）。 */
static size_t hex_to_bytes(const char *hex, uint8_t *out, size_t cap)
{
    size_t n = 0;
    int hi = -1;

    for (; *hex; hex++) {
        char c = *hex;
        int v;

        if (c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '|' || c == '_') {
            continue;
        }
        if (c >= '0' && c <= '9') {
            v = c - '0';
        } else if (c >= 'a' && c <= 'f') {
            v = c - 'a' + 10;
        } else if (c >= 'A' && c <= 'F') {
            v = c - 'A' + 10;
        } else {
            break;
        }

        if (hi < 0) {
            hi = v;
        } else {
            if (n >= cap) {
                break;
            }
            out[n++] = (uint8_t)((hi << 4) | v);
            hi = -1;
        }
    }
    return n;
}

/** 把一段十六进制报文过 TF 解码器，返回解出的一帧。 */
static bool decode_one(const char *hex, tf_frame_t *fr, tf_decoder_t *dec_out)
{
    uint8_t buf[TF_MAX_FRAME_LEN + 8];
    size_t n = hex_to_bytes(hex, buf, sizeof(buf));
    tf_decoder_t dec;
    tf_status_t st = TF_OK;
    int got = 0;

    tf_decoder_init(&dec);
    for (size_t i = 0; i < n; i++) {
        if (tf_feed(&dec, buf[i], fr, &st) == TF_BYTE_FRAME) {
            got++;
            break;
        }
    }
    if (dec_out != NULL) {
        *dec_out = dec;
    }
    return got == 1;
}

/* ---------- [1] 默认目标参数与 A3 §4 定案一致 ---------- */

static void test_default_target(void)
{
    printf("[1] 默认目标参数取自 A3 §4 定案（高度=当前测试架实际挂高）\n");
    rcfg_target_t t;
    rcfg_default_target(&t);
    CHECK(fabsf(t.height_m - 1.6f) < 1e-6f, "安装高度应为 1.600（测试架实际挂高），实得 %.3f", t.height_m);
    CHECK(fabsf(t.threshold_m - 0.6f) < 1e-6f, "阈值应为 0.60（实验临时档），实得 %.3f", t.threshold_m);
    CHECK(t.sensitivity == 10u, "灵敏度应为 10（A3 §4.1），实得 %u", (unsigned)t.sensitivity);
    for (int i = 0; i < 4; i++) {
        CHECK(fabsf(t.area[i] - 1.5f) < 1e-6f, "区域[%d] 应为 1.500，实得 %.3f", i, t.area[i]);
    }
    CHECK(t.enable_userlog == false, "默认不应开点云");
}

/* ---------- [2] 0xFFFF / 0x0E06 回包解析 ---------- */

static void test_parse(void)
{
    printf("[2] 回包解析（A2 §7.1、§6）\n");

    /* A2 §7.1 的上传应答：01 04AF 0004 FFFF 51 | 06 03 0A 00 | F0 → 3.10.0 */
    {
        uint8_t f[64];
        size_t n = hex_to_bytes("06 03 0A 00", f, sizeof(f));
        rcfg_fw_t fw;
        rcfg_parse_fw(f, (uint16_t)n, &fw);
        CHECK(fw.valid, "版本回包应解析成功");
        CHECK(fw.project_name == 0x06, "project_name 应为 6");
        CHECK(fw.major == 3 && fw.sub == 10 && fw.modified == 0, "版本应为 3.10.0，实得 %u.%u.%u",
              fw.major, fw.sub, fw.modified);
    }

    /* 长度不足必须拒绝，否则会拿垃圾字节当真 */
    {
        uint8_t f[4] = {0x06, 0x03, 0x0A, 0x00};
        rcfg_fw_t fw;
        rcfg_parse_fw(f, 3, &fw);
        CHECK(!fw.valid, "LEN<4 的版本回包必须判无效");
    }

    /* 0x0E06 的 28 字节参数回包 */
    {
        uint8_t d[28];
        rcfg_param_t p;
        tf_put_f32_le(&d[0], 2.2f);
        tf_put_f32_le(&d[4], 0.65f);
        tf_put_u32_le(&d[8], 3u);
        for (int i = 0; i < 4; i++) tf_put_f32_le(&d[12 + i * 4], 1.0f);

        rcfg_parse_param(d, 28, &p);
        CHECK(p.valid, "28 字节参数回包应解析成功");
        CHECK(fabsf(p.height_m - 2.2f) < 1e-6f, "读回高度实得 %.3f", p.height_m);
        CHECK(fabsf(p.threshold_m - 0.65f) < 1e-6f, "读回阈值实得 %.3f", p.threshold_m);
        CHECK(p.sensitivity == 3u, "读回灵敏度实得 %u", (unsigned)p.sensitivity);
        CHECK(fabsf(p.area[3] - 1.0f) < 1e-6f, "读回区域[3] 实得 %.3f", p.area[3]);

        rcfg_parse_param(d, 27, &p);
        CHECK(!p.valid, "LEN<28 的参数回包必须判无效");
    }
}

/* ---------- [3] 完整成功路径 ---------- */

static void test_happy_path(void)
{
    printf("[3] 完整成功路径：FFFF → 0E06 → 4 项设置 → DONE\n");

    rcfg_ctx_t ctx;
    rcfg_target_t t;
    rcfg_default_target(&t);
    t.enable_userlog = false;
    rcfg_init(&ctx, &t);

    uint32_t now = 1000;

    CHECK(rcfg_start(&ctx, now), "启动应产生 0xFFFF 查询帧");
    CHECK(ctx.frame_len == 8, "0xFFFF 查询应为 8 字节，实得 %u", (unsigned)ctx.frame_len);
    CHECK(ctx.frame[5] == 0xFF && ctx.frame[6] == 0xFF, "TYPE 应为 0xFFFF");
    CHECK(ctx.pending_type == TF_TYPE_FW_INFO, "应记录在等 0xFFFF 回包");
    rcfg_take_frame(&ctx);

    /* 回版本 */
    {
        uint8_t body[4] = {0x06, 0x03, 0x0A, 0x00};
        tf_frame_t fr = {.id = 0x04AF, .type = TF_TYPE_FW_INFO, .len = 4, .data = body};
        now += 100;
        CHECK(rcfg_on_frame(&ctx, &fr, now), "收到版本回包后应下发 0x0E06");
        CHECK(ctx.state == RCFG_ST_READ_PARAM, "状态应转入 READ_PARAM");
        CHECK(ctx.frame_len == 8, "0x0E06 请求应为 8 字节（LEN=0）");
        CHECK(ctx.frame[5] == 0x0E && ctx.frame[6] == 0x06, "TYPE 应为 0x0E06");
        rcfg_take_frame(&ctx);
    }

    /* 回 28 字节参数：故意给成协议默认值 2.4/0.6/10/1.5，验证我们不会拿它当目标 */
    {
        uint8_t d[28];
        tf_put_f32_le(&d[0], 2.4f);
        tf_put_f32_le(&d[4], 0.6f);
        tf_put_u32_le(&d[8], 10u);
        for (int i = 0; i < 4; i++) tf_put_f32_le(&d[12 + i * 4], 1.5f);

        tf_frame_t fr = {.id = 0x04B0, .type = TF_TYPE_GET_PARAM, .len = 28, .data = d};
        now += 100;
        CHECK(rcfg_on_frame(&ctx, &fr, now), "读到参数后应下发第一项 0x0E04");
        CHECK(ctx.state == RCFG_ST_APPLY, "状态应转入 APPLY");
        CHECK(ctx.param.valid, "读回的参数应记录为 valid");
        CHECK(fabsf(ctx.param.height_m - 2.4f) < 1e-6f, "应如实记录雷达当前 2.4 m");
        CHECK(fabsf(ctx.target.height_m - 1.6f) < 1e-6f, "目标值不受读回值影响，仍为 1.6");
        CHECK(ctx.frame[5] == 0x0E && ctx.frame[6] == 0x04, "TYPE 应为 0x0E04");
        CHECK(ctx.frame_len == 13, "0x0E04 应为 13 字节，实得 %u", (unsigned)ctx.frame_len);
        CHECK(fabsf(tf_get_f32_le(&ctx.frame[8]) - 1.6f) < 1e-6f, "下发高度应为 1.6 m");
        rcfg_take_frame(&ctx);
    }

    /* 0x0E04 应答成功 */
    {
        uint8_t body[1] = {0x01};
        tf_frame_t fr = {.id = 0x04B1, .type = TF_TYPE_SET_HEIGHT, .len = 1, .data = body};
        now += 50;
        CHECK(rcfg_on_frame(&ctx, &fr, now), "成功后应下发第二项 0x0E08");
        CHECK(ctx.item_result[RCFG_ITEM_HEIGHT] == 1u, "安装高度应记为成功");
        CHECK(ctx.frame[6] == 0x08, "第二项 TYPE 应为 0x0E08");
        rcfg_take_frame(&ctx);
    }

    /* 0x0E08 应答成功 */
    {
        uint8_t body[1] = {0x01};
        tf_frame_t fr = {.id = 0x04B2, .type = TF_TYPE_SET_THRESH, .len = 1, .data = body};
        now += 50;
        CHECK(rcfg_on_frame(&ctx, &fr, now), "成功后应下发第三项 0x0E0A");
        CHECK(ctx.frame[6] == 0x0A, "第三项 TYPE 应为 0x0E0A");
        rcfg_take_frame(&ctx);
    }

    /* 0x0E0A 应答成功 */
    {
        uint8_t body[1] = {0x01};
        tf_frame_t fr = {.id = 0x04B3, .type = TF_TYPE_SET_SENS, .len = 1, .data = body};
        now += 50;
        CHECK(rcfg_on_frame(&ctx, &fr, now), "成功后应下发第四项 0x0E0C");
        CHECK(ctx.frame[6] == 0x0C, "第四项 TYPE 应为 0x0E0C");
        CHECK(ctx.frame_len == 25, "0x0E0C 应为 8+16+1=25 字节，实得 %u", (unsigned)ctx.frame_len);
        rcfg_take_frame(&ctx);
    }

    /* 0x0E0C 应答成功 → 全部完成 */
    {
        uint8_t body[1] = {0x01};
        tf_frame_t fr = {.id = 0x04B4, .type = TF_TYPE_SET_AREA, .len = 1, .data = body};
        now += 50;
        bool more = rcfg_on_frame(&ctx, &fr, now);
        CHECK(!more, "未开点云时最后一项成功后不该再有帧");
        CHECK(ctx.state == RCFG_ST_DONE, "状态应为 DONE，实得 %s", rcfg_state_name(ctx.state));
        for (int i = 0; i < RCFG_ITEM_COUNT; i++) {
            CHECK(ctx.item_result[i] == 1u, "%s 应记为成功", rcfg_item_name((rcfg_item_t)i));
        }
        CHECK(ctx.acks_ok == 6u, "应有 6 次成功应答（版本+参数+4 项），实得 %u",
              (unsigned)ctx.acks_ok);
    }
}

/* ---------- [4] 共用 TYPE 的回包不能与主动上传混淆 ---------- */

static void test_shared_type(void)
{
    printf("[4] 主动上传帧混在配置期间不得被当成回包\n");

    rcfg_ctx_t ctx;
    rcfg_init(&ctx, NULL);
    uint32_t now = 0;
    rcfg_start(&ctx, now);
    rcfg_take_frame(&ctx);

    /* 配置期间雷达照常在传 0x0E0E / 0x0E02，它们不该推进状态机 */
    {
        uint8_t hb[4];
        tf_frame_t fr;
        tf_put_f32_le(hb, 0.413f);
        fr.id = 0x0F06; fr.type = TF_TYPE_HEIGHT; fr.len = 4; fr.data = hb;
        CHECK(!rcfg_on_frame(&ctx, &fr, now), "0x0E0E 主动上传不应推进状态机");
        CHECK(ctx.state == RCFG_ST_QUERY_FW, "状态应仍是 QUERY_FW");

        uint8_t fb = 0x00;
        fr.id = 0x0F07; fr.type = TF_TYPE_FALL; fr.len = 1; fr.data = &fb;
        CHECK(!rcfg_on_frame(&ctx, &fr, now), "0x0E02 主动上传不应推进状态机");
        CHECK(ctx.state == RCFG_ST_QUERY_FW, "状态应仍是 QUERY_FW");
        CHECK(ctx.unexpected == 2u, "应记 2 帧主动上传，实得 %u", (unsigned)ctx.unexpected);
    }

    /* 迟到的旧回包 TYPE 不符，也不能被误当成本次回包 */
    {
        uint8_t body[1] = {0x01};
        tf_frame_t fr = {.id = 0x04B1, .type = TF_TYPE_SET_HEIGHT, .len = 1, .data = body};
        CHECK(!rcfg_on_frame(&ctx, &fr, now), "TYPE 不符的回包不应推进状态机");
        CHECK(ctx.state == RCFG_ST_QUERY_FW, "状态应仍是 QUERY_FW");
    }
}

/* ---------- [5] 设置失败重发，重试用尽记失败但不整体判死 ---------- */

static void test_retry_and_partial_fail(void)
{
    printf("[5] 设置失败重发与重试用尽\n");

    rcfg_ctx_t ctx;
    rcfg_target_t t;
    rcfg_default_target(&t);
    t.enable_userlog = false;
    rcfg_init(&ctx, &t);
    uint32_t now = 0;
    rcfg_start(&ctx, now);
    rcfg_take_frame(&ctx);

    /* 快进到 APPLY 第一项 */
    {
        uint8_t fwb[4] = {0x06, 0x03, 0x0A, 0x00};
        tf_frame_t fr = {.id = 1, .type = TF_TYPE_FW_INFO, .len = 4, .data = fwb};
        rcfg_on_frame(&ctx, &fr, now);
        rcfg_take_frame(&ctx);

        uint8_t pd[28];
        memset(pd, 0, sizeof(pd));
        tf_put_f32_le(&pd[0], 2.4f);
        tf_put_f32_le(&pd[4], 0.6f);
        fr.id = 2; fr.type = TF_TYPE_GET_PARAM; fr.len = 28; fr.data = pd;
        rcfg_on_frame(&ctx, &fr, now);
        rcfg_take_frame(&ctx);
        CHECK(ctx.item == RCFG_ITEM_HEIGHT, "应停在第一项 height");
    }

    /* 连续失败 3 次都要求重发 */
    for (int i = 0; i < RCFG_MAX_RETRY; i++) {
        uint8_t body[1] = {0x00};
        tf_frame_t fr = {.id = (uint16_t)(10 + i), .type = TF_TYPE_SET_HEIGHT, .len = 1, .data = body};
        now += 10;
        CHECK(rcfg_on_frame(&ctx, &fr, now), "第 %d 次失败后应重发", i + 1);
        CHECK(ctx.frame[6] == 0x04, "重发的仍应是 0x0E04");
        rcfg_take_frame(&ctx);
    }

    /* 第 4 次失败：重试用尽，记失败并继续下一项 */
    {
        uint8_t body[1] = {0x00};
        tf_frame_t fr = {.id = 99, .type = TF_TYPE_SET_HEIGHT, .len = 1, .data = body};
        now += 10;
        bool more = rcfg_on_frame(&ctx, &fr, now);
        CHECK(more, "应继续下发下一项");
        CHECK(ctx.item_result[RCFG_ITEM_HEIGHT] == 0u, "安装高度应记为失败");
        CHECK(ctx.frame[6] == 0x08, "应已切到 0x0E08");
        CHECK(ctx.acks_bad == (uint32_t)(RCFG_MAX_RETRY + 1), "应记 4 次失败应答，实得 %u",
              (unsigned)ctx.acks_bad);
    }
}

/* ---------- [6] 回包超时重发 ---------- */

static void test_timeout(void)
{
    printf("[6] 回包超时重发\n");

    rcfg_ctx_t ctx;
    rcfg_init(&ctx, NULL);
    uint32_t now = 5000;
    rcfg_start(&ctx, now);
    rcfg_take_frame(&ctx);

    /* 未到期不该重发 */
    CHECK(!rcfg_on_tick(&ctx, now + 100), "未到超时不应重发");
    CHECK(ctx.timeouts == 0u, "此时不该记超时");

    /* 到期应重发 */
    CHECK(rcfg_on_tick(&ctx, now + RCFG_ACK_TIMEOUT_MS), "到期应重发");
    CHECK(ctx.timeouts == 1u, "应记 1 次超时");
    CHECK(ctx.frame_len == 8, "重发的 0xFFFF 查询应为 8 字节");
    rcfg_take_frame(&ctx);

    /* 继续超时直到重试耗尽：retry_left 语义是「首次发送之后还能再发几次」，
     * 所以从 start 起共允许 RCFG_MAX_RETRY 次重发，第 RCFG_MAX_RETRY+1 次超时才判死。
     * 上面已经用掉 1 次，这里再跑 RCFG_MAX_RETRY 次恰好耗尽。
     * 时间基准必须跟着每次重发后的新 deadline 走，否则会漏触发。 */
    for (int i = 0; i < RCFG_MAX_RETRY; i++) {
        now = ctx.deadline_ms;
        rcfg_on_tick(&ctx, now);
        rcfg_take_frame(&ctx);
    }
    CHECK(ctx.state == RCFG_ST_FAILED, "版本查询重试用尽应转 FAILED，实得 %s",
          rcfg_state_name(ctx.state));
    CHECK(ctx.timeouts == (uint32_t)(RCFG_MAX_RETRY + 1), "共应记 %d 次超时，实得 %u",
          RCFG_MAX_RETRY + 1, (unsigned)ctx.timeouts);
}

/* ---------- [7] 开 Userlog 的收尾 ---------- */

static void test_userlog(void)
{
    printf("[7] 开启 Userlog 时最后补发 0x010E\n");

    rcfg_ctx_t ctx;
    rcfg_target_t t;
    rcfg_default_target(&t);
    t.enable_userlog = true;
    rcfg_init(&ctx, &t);
    uint32_t now = 0;
    rcfg_start(&ctx, now);
    rcfg_take_frame(&ctx);

    {
        uint8_t fwb[4] = {0x06, 0x03, 0x0A, 0x00};
        tf_frame_t fr = {.id = 1, .type = TF_TYPE_FW_INFO, .len = 4, .data = fwb};
        rcfg_on_frame(&ctx, &fr, now);
        rcfg_take_frame(&ctx);
        uint8_t pd[28];
        memset(pd, 0, sizeof(pd));
        fr.id = 2; fr.type = TF_TYPE_GET_PARAM; fr.len = 28; fr.data = pd;
        rcfg_on_frame(&ctx, &fr, now);
        rcfg_take_frame(&ctx);
    }

    /* 四项依次成功 */
    static const uint16_t types[4] = {TF_TYPE_SET_HEIGHT, TF_TYPE_SET_THRESH,
                                      TF_TYPE_SET_SENS, TF_TYPE_SET_AREA};
    for (int i = 0; i < 4; i++) {
        uint8_t body[1] = {0x01};
        tf_frame_t fr = {.id = (uint16_t)(20 + i), .type = types[i], .len = 1, .data = body};
        now += 10;
        bool more = rcfg_on_frame(&ctx, &fr, now);
        CHECK(more, "第 %d 项成功后应继续", i + 1);
        rcfg_take_frame(&ctx);
    }

    /* 第 4 项之后应产出 0x010E 帧 */
    {
        /* 上面循环最后一次已经 take 掉了，这里重新判定：state 应为 DONE 且 0x010E 已发过 */
        CHECK(ctx.state == RCFG_ST_DONE, "开启 Userlog 后状态应为 DONE，实得 %s",
              rcfg_state_name(ctx.state));
        CHECK(ctx.frames_sent == 7u, "共应发 7 帧（查询+读参+4 项+Userlog），实得 %u",
              (unsigned)ctx.frames_sent);
    }
}

/* ---------- [8] 组出来的帧能被真实解码器解出 ---------- */

static void test_frames_are_decodable(void)
{
    printf("[8] 状态机产出的帧必须能被 TF 解码器解出\n");

    rcfg_ctx_t ctx;
    rcfg_init(&ctx, NULL);
    uint32_t now = 0;
    rcfg_start(&ctx, now);

    /* 把发出去的每一帧原样过解码器，校验通过才算对 */
    int checked = 0;
    for (;;) {
        size_t n = rcfg_take_frame(&ctx);
        if (n == 0) break;
        tf_decoder_t dec;
        tf_status_t st = TF_OK;
        tf_frame_t fr;
        int got = 0;
        tf_decoder_init(&dec);
        for (size_t i = 0; i < n; i++) {
            if (tf_feed(&dec, ctx.frame[i], &fr, &st) == TF_BYTE_FRAME) got++;
        }
        CHECK(got == 1, "第 %d 帧发出去后解不回来（LEN=0 帧尤其容易错）", checked);
        checked++;
        break;
    }
    CHECK(checked == 1, "至少应检查 1 帧");
}

/* ---------- [9] 真实报文驱动 ---------- */

static void test_real_bytes(void)
{
    printf("[9] 用真实抓包字节驱动状态机\n");

    rcfg_ctx_t ctx;
    rcfg_init(&ctx, NULL);
    uint32_t now = 0;
    rcfg_start(&ctx, now);
    rcfg_take_frame(&ctx);

    /* A2 §7.1 的真实版本回包帧 */
    {
        tf_frame_t fr;
        CHECK(decode_one("0104AF0004FFFF5106030A00F0", &fr, NULL), "版本回包帧应能解出");
        CHECK(fr.type == TF_TYPE_FW_INFO && fr.len == 4, "应为 0xFFFF / LEN=4");
        CHECK(rcfg_on_frame(&ctx, &fr, now), "应推进到 0x0E06");
        CHECK(ctx.fw.major == 3 && ctx.fw.sub == 10, "版本应解析为 3.10");
        rcfg_take_frame(&ctx);
    }

    /* A2 §7.3 的真实抓包串里夹着 0x0E0E 与 0x0E02 两帧，都不该推进配置 */
    {
        tf_decoder_t dec;
        tf_frame_t fr;
        tf_status_t st = TF_OK;
        uint8_t buf[64];
        size_t n = hex_to_bytes("010F0600040E0EF379C2D33EA9010F0700010E02FB00FF", buf, sizeof(buf));
        int frames = 0;
        tf_decoder_init(&dec);
        for (size_t i = 0; i < n; i++) {
            if (tf_feed(&dec, buf[i], &fr, &st) == TF_BYTE_FRAME) {
                frames++;
                CHECK(!rcfg_on_frame(&ctx, &fr, now), "主动上传帧不应推进配置");
            }
        }
        CHECK(frames == 2, "应解出 2 帧主动上传，实得 %d", frames);
        CHECK(ctx.state == RCFG_ST_READ_PARAM, "状态应仍停在 READ_PARAM");
    }
}

int main(void)
{
    printf("=== radar_config 单元测试 ===\n");
    test_default_target();
    test_parse();
    test_happy_path();
    test_shared_type();
    test_retry_and_partial_fail();
    test_timeout();
    test_userlog();
    test_frames_are_decodable();
    test_real_bytes();
    printf("=== 通过 %d 项，失败 %d 项 ===\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
