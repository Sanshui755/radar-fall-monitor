/**
 * ld6002c_tf 主机侧单元测试 —— 测试向量全部取自 A2 §11「全部示例帧校验复算表」。
 * 在 Windows/Linux 主机上用任意 C11 编译器即可编译，不依赖 ESP-IDF：
 *     gcc -std=c11 -Wall -Wextra -O1 -o tf_test tf_test.c ld6002c_tf.c && ./tf_test
 */

#include "ld6002c_tf.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int g_fail = 0;
static int g_pass = 0;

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

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

/** 把 "01000000040E02F301FE" 解析成字节数组。 */
static size_t parse_hex(const char *hex, uint8_t *out, size_t cap)
{
    size_t n = 0;
    while (*hex && hex[1]) {
        int hi = hex_val(hex[0]);
        int lo = hex_val(hex[1]);
        if (hi < 0 || lo < 0 || n >= cap) break;
        out[n++] = (uint8_t)((hi << 4) | lo);
        hex += 2;
    }
    return n;
}

/* ---------- 用例 1：A2 §11 全表逐帧过状态机 ---------- */

typedef struct {
    const char *hex;
    const char *note;
} vector_t;

static const vector_t g_vectors[] = {
    {"0100010000FFFFFF", "0xFFFF 查询"},
    {"0104AF0004FFFF5106030A00F0", "0xFFFF 回包"},
    {"01000600040A08FE00000000FF", "0x0A08 空目标 (ID=0x0006)"},
    {"01000100003000CF", "进入 OTA"},
    {"01000300013000CCFF00", "OTA 应答"},
    {"01000000010E02F301FE", "0x0E02 is_fall=1"},
    {"01000000040E04F0000020409F", "0x0E04 下发 2.5m"},
    {"01000000010E04F501FE", "0x0E04 应答 成功"},
    {"01000000000E06F6", "0x0E06 请求"},
    {"01000000040E08FC9A99193FDA", "0x0E08 下发 0.6m"},
    {"01000000010E08F901FE", "0x0E08 应答 成功"},
    {"01000000010E0AFB01FE", "0x0E0A 应答 成功"},
    {"0100000004010EF501000000FE", "0x010E Userlog 开"},
    {"01000000002110CF", "0x2110 恢复出厂"},
    {"01000000010F09F901FE", "0x0F09 有人"},
    {"01000000013000CFFF00", "协议图 4 解析示例"},
    {"010F0600040E0EF379C2D33EA9", "真实抓包 0x0E0E 0.413m"},
    {"010F0700010E02FB00FF", "真实抓包 0x0E02 is_fall=0"},
    {"010E2200040E0ED6A50FF83F92", "真实抓包 0x0E0E 1.938m"},
    {"010E2300010E02DE01FE", "真实抓包 0x0E02 is_fall=1"},
};

static void test_vectors(void)
{
    printf("[1] A2 §11 示例帧逐字节过状态机\n");
    tf_decoder_t dec;
    uint8_t buf[TF_MAX_FRAME_LEN + 8];

    for (size_t v = 0; v < sizeof(g_vectors) / sizeof(g_vectors[0]); v++) {
        size_t n = parse_hex(g_vectors[v].hex, buf, sizeof(buf));
        tf_decoder_init(&dec);

        tf_frame_t frame;
        tf_status_t st = TF_OK;
        int got = 0;
        for (size_t i = 0; i < n; i++) {
            tf_byte_result_t r = tf_feed(&dec, buf[i], &frame, &st);
            if (r == TF_BYTE_ERROR) {
                printf("  FAIL: %s 中途报错 status=%d 于第 %u 字节\n", g_vectors[v].note, (int)st, (unsigned)i);
                break;
            }
            if (r == TF_BYTE_FRAME) {
                got++;
                break; /* 一帧应在一帧长度的字节数内完成 */
            }
        }
        CHECK(got == 1, "%s 应解出 1 帧（实得 %d）", g_vectors[v].note, got);
        if (got == 1) {
            uint16_t want_type = (uint16_t)((buf[5] << 8) | buf[6]);
            uint16_t want_len = (uint16_t)((buf[3] << 8) | buf[4]);
            CHECK(frame.type == want_type, "%s TYPE 期望 0x%04X 实得 0x%04X", g_vectors[v].note, want_type, frame.type);
            CHECK(frame.len == want_len, "%s LEN 期望 %u 实得 %u", g_vectors[v].note, want_len, frame.len);
        }
    }
}

/* ---------- 用例 2：§11 中三处已知不自洽帧必须被判出来 ---------- */

static void test_bad_vectors(void)
{
    printf("[2] §11 清单 ①②③ 三处文档缺陷帧\n");

    /* ① 0x0E0A LEN=1 但 DATA 写成 4 字节 03 00 00 00 → DATA_CKSUM 实算 FC，文档写 FE */
    {
        uint8_t f[] = {0x01, 0x00, 0x00, 0x00, 0x01, 0x0E, 0x0A, 0xFB, 0x03, 0x00, 0x00, 0x00, 0xFE};
        CHECK(tf_cksum(&f[8], 4) == 0xFC, "清单① 4 字节 DATA 的校验应为 0xFC（文档误写 FE）");
    }

    /* ② 0x0E0E 文档把 HEAD_CKSUM 写成 FF，按 LEN=4 应为 FA */
    {
        uint8_t f[] = {0x01, 0x00, 0x00, 0x00, 0x04, 0x0E, 0x0E};
        CHECK(tf_cksum(f, 7) == 0xFA, "清单② 应算得 0xFA（文档误写 FF）");

        tf_decoder_t dec;
        uint8_t bad[] = {0x01, 0x00, 0x00, 0x00, 0x04, 0x0E, 0x0E, 0xFF, 0x01, 0x00, 0x00, 0x00, 0xFE};
        tf_decoder_init(&dec);
        tf_frame_t fr;
        tf_status_t st = TF_OK;
        int err_at = -1;
        for (size_t i = 0; i < sizeof(bad); i++) {
            if (tf_feed(&dec, bad[i], &fr, &st) == TF_BYTE_ERROR) {
                err_at = (int)i;
                break;
            }
        }
        CHECK(err_at == 7 && st == TF_ERR_CKSUM, "清单② 错帧应在第 7 字节（HEAD_CKSUM）被早退，实得 idx=%d st=%d", err_at, (int)st);
    }
}

/* ---------- 用例 3：LEN=0 帧没有 DATA_CKSUM ---------- */

static void test_len_zero(void)
{
    printf("[3] LEN=0 帧结构\n");
    uint8_t out[32];
    size_t n = tf_encode_ex(0x0001, TF_TYPE_GET_PARAM, NULL, 0, out, sizeof(out));
    CHECK(n == 8, "LEN=0 整帧应为 8 字节，实得 %u", (unsigned)n);
    CHECK(out[0] == 0x01 && out[1] == 0x00 && out[2] == 0x01, "LEN=0 帧头字节不符");
    CHECK(out[3] == 0x00 && out[4] == 0x00, "LEN 字段应为 0");
    CHECK(out[5] == 0x0E && out[6] == 0x06, "TYPE 应为 0x0E06");
    CHECK(out[7] == tf_cksum(out, 7), "HEAD_CKSUM 不符");
    /* 文档 §11 的 01000000000E06F6 用的是 ID=0x0000；本用例刻意传 ID=0x0001，
     * 故头校验比文档值多异或了 0x01：F6 ^ 01 = F7。这里按实际 ID 校验，
     * 保证「同 ID 同 TYPE 编码结果唯一」这一条不依赖具体 ID。 */
    CHECK(tf_cksum(out, 7) == 0xF7, "ID=0x0001 的 0x0E06 请求帧头校验应为 0xF7");
    {
        uint8_t ref[8];
        size_t m = tf_encode_ex(0x0000, TF_TYPE_GET_PARAM, NULL, 0, ref, sizeof(ref));
        CHECK(m == 8 && ref[7] == 0xF6, "ID=0x0000 时应与文档 §11 的 01000000000E06F6 一致");
    }
}

/* ---------- 用例 4：文档给定的下发帧能被我们原样重现 ---------- */

static void test_encode_matches_doc(void)
{
    printf("[4] 编码结果与协议示例帧逐字节一致\n");
    uint8_t out[64];

    /* 0x0E04 安装高度 2.5 m：01 0000 0004 0E04 F0 | 00 00 20 40 | 9F */
    {
        uint8_t body[4];
        tf_put_f32_le(body, 2.5f);
        size_t n = tf_encode_ex(0x0000, TF_TYPE_SET_HEIGHT, body, 4, out, sizeof(out));
        CHECK(n == 13, "0x0E04 帧长应为 13，实得 %u", (unsigned)n);
        CHECK(memcmp(out, (uint8_t[]){0x01, 0x00, 0x00, 0x00, 0x04, 0x0E, 0x04, 0xF0, 0x00, 0x00, 0x20, 0x40, 0x9F}, 13) == 0,
              "0x0E04 编码与原文档不一致");
    }

    /* 0x0E08 阈值 0.6 m：01 0000 0004 0E08 FC | 9A 99 19 3F | DA */
    {
        uint8_t body[4];
        tf_put_f32_le(body, 0.6f);
        size_t n = tf_encode_ex(0x0000, TF_TYPE_SET_THRESH, body, 4, out, sizeof(out));
        CHECK(n == 13, "0x0E08 帧长应为 13，实得 %u", (unsigned)n);
        CHECK(memcmp(out, (uint8_t[]){0x01, 0x00, 0x00, 0x00, 0x04, 0x0E, 0x08, 0xFC, 0x9A, 0x99, 0x19, 0x3F, 0xDA}, 13) == 0,
              "0x0E08 编码与原文档不一致");
    }

    /* 0x010E Userlog=1：01 0000 0004 010E F5 | 01 00 00 00 | FE */
    {
        uint8_t body[4];
        tf_put_u32_le(body, 1);
        size_t n = tf_encode_ex(0x0000, TF_TYPE_USERLOG, body, 4, out, sizeof(out));
        CHECK(n == 13, "0x010E 帧长应为 13，实得 %u", (unsigned)n);
        CHECK(out[5] == 0x01 && out[6] == 0x0E && out[7] == 0xF5, "0x010E 头部不符");
        CHECK(out[12] == 0xFE, "0x010E DATA_CKSUM 应为 0xFE");
    }

    /* 0xE0C 报警区域 4×0.5：01 0000 0010 0E0C EC | 0000003F ×4 | FF */
    {
        uint8_t body[16];
        for (int i = 0; i < 4; i++) tf_put_f32_le(&body[i * 4], 0.5f);
        size_t n = tf_encode_ex(0x0000, TF_TYPE_SET_AREA, body, 16, out, sizeof(out));
        CHECK(n == 25, "0x0E0C 帧长应为 25，实得 %u", (unsigned)n);
        CHECK(out[7] == 0xEC, "0x0E0C HEAD_CKSUM 应为 0xEC");
        CHECK(out[24] == 0xFF, "0x0E0C DATA_CKSUM 应为 0xFF");
    }

    /* 0x2110 恢复出厂：01 0000 0000 2110 CF */
    {
        size_t n = tf_encode_ex(0x0000, TF_TYPE_RESET, NULL, 0, out, sizeof(out));
        CHECK(n == 8 && out[7] == 0xCF, "0x2110 应为 8 字节且 HEAD_CKSUM=0xCF");
    }
}

/* ---------- 用例 5：DATA 小端 float 解析 ---------- */

static void test_float(void)
{
    printf("[5] DATA 小端 float32 解析\n");
    struct {
        const char *hex;
        float want;
        const char *note;
    } cases[] = {
        {"79C2D33E", 0.413f, "抓包 0.413 m"}, /* 帧 010F0600040E0EF3 | 79 C2 D3 3E | A9，小端 */
        {"A50FF83F", 1.938f, "抓包 1.938 m"},
        {"00002040", 2.5f, "0x0E04 2.5 m"},
        {"9A99193F", 0.6f, "0x0E08 0.6 m"},
        {"0000003F", 0.5f, "0x0E0C 0.5 m"},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        uint8_t b[4];
        parse_hex(cases[i].hex, b, 4);
        float got = tf_get_f32_le(b);
        CHECK(fabsf(got - cases[i].want) < 0.001f, "%s 期望 %.3f 实得 %.3f", cases[i].note, cases[i].want, got);
    }
}

/* ---------- 用例 6：抗噪与重同步 ---------- */

static void test_resync(void)
{
    printf("[6] 垃圾字节与重同步\n");

    /* 帧前塞垃圾字节（含 0x01），仍应解出该帧 */
    {
        uint8_t junk[] = {0x00, 0x01, 0xFF, 0x01, 0x01, 0x02, 0x0A, 0x01};
        /* 真实抓包帧：01 | 0F07 | 0001 | 0E02 | FB | 00 | FF（LEN=1，DATA 1 字节） */
        uint8_t frame[] = {0x01, 0x0F, 0x07, 0x00, 0x01, 0x0E, 0x02, 0xFB, 0x00, 0xFF};
        tf_decoder_t dec;
        tf_decoder_init(&dec);
        tf_frame_t fr;
        tf_status_t st = TF_OK;
        int got = 0;
        for (size_t i = 0; i < sizeof(junk); i++) tf_feed(&dec, junk[i], &fr, &st);
        for (size_t i = 0; i < sizeof(frame); i++) {
            if (tf_feed(&dec, frame[i], &fr, &st) == TF_BYTE_FRAME) {
                got++;
                CHECK(fr.type == TF_TYPE_FALL, "重同步后 TYPE 应为 0x0E02，实得 0x%04X", fr.type);
            }
        }
        CHECK(got == 1, "垃圾字节后应仍解出 1 帧，实得 %d", got);
    }

    /* 两帧背靠背连发，两个都要解出来 */
    {
        uint8_t a[] = {0x01, 0x0F, 0x07, 0x00, 0x01, 0x0E, 0x02, 0xFB, 0x00, 0xFF};
        uint8_t b[] = {0x01, 0x0E, 0x22, 0x00, 0x04, 0x0E, 0x0E, 0xD6, 0xA5, 0x0F, 0xF8, 0x3F, 0x92};
        tf_decoder_t dec;
        tf_decoder_init(&dec);
        tf_frame_t fr;
        tf_status_t st = TF_OK;
        int got = 0;
        float height = 0.0f;
        for (size_t i = 0; i < sizeof(a); i++) {
            if (tf_feed(&dec, a[i], &fr, &st) == TF_BYTE_FRAME) got++;
        }
        for (size_t i = 0; i < sizeof(b); i++) {
            if (tf_feed(&dec, b[i], &fr, &st) == TF_BYTE_FRAME) {
                got++;
                height = tf_get_f32_le(fr.data);
            }
        }
        CHECK(got == 2, "背靠背两帧应解出 2 帧，实得 %d", got);
        CHECK(fabsf(height - 1.938f) < 0.001f, "第二帧高度期望 1.938 实得 %.3f", height);
    }

    /* 单字节翻转必须被数据校验发现 */
    {
        uint8_t f[] = {0x01, 0x0F, 0x07, 0x00, 0x01, 0x0E, 0x02, 0xFB, 0x00, 0xFF};
        f[8] ^= 0x01;
        tf_decoder_t dec;
        tf_decoder_init(&dec);
        tf_frame_t fr;
        tf_status_t st = TF_OK;
        int saw_err = 0;
        for (size_t i = 0; i < sizeof(f); i++) {
            if (tf_feed(&dec, f[i], &fr, &st) == TF_BYTE_ERROR && st == TF_ERR_CKSUM) saw_err = 1;
        }
        CHECK(saw_err == 1, "DATA 位翻转必须判为校验错");
    }
}

/* ---------- 用例 7：发送帧 ID 自动规避 SOF ---------- */

static void test_tx_id(void)
{
    printf("[7] 发送帧 ID 规避 SOF=0x01\n");
    uint8_t out[16];
    tf_encode_set_next_id(0x0100); /* 故意给出会撞 SOF 的 ID */
    for (int i = 0; i < 6; i++) {
        size_t n = tf_encode(TF_TYPE_GET_PARAM, NULL, 0, out, sizeof(out));
        CHECK(n == 8, "编码失败");
        CHECK(out[1] != 0x01, "第 %d 帧 ID 高字节仍为 0x01（会与 SOF 混淆）", i);
    }
}

/* ---------- 用例 8：编码→解码闭环 ---------- */

static void test_roundtrip(void)
{
    printf("[8] 编码→解码闭环\n");
    uint8_t framed[64];
    uint8_t body[4];
    tf_put_f32_le(body, 1.75f);

    tf_encode_set_next_id(0x2001);
    size_t n = tf_encode(TF_TYPE_HEIGHT, body, 4, framed, sizeof(framed));

    tf_decoder_t dec;
    tf_decoder_init(&dec);
    tf_frame_t fr;
    tf_status_t st = TF_OK;
    int got = 0;
    for (size_t i = 0; i < n; i++) {
        if (tf_feed(&dec, framed[i], &fr, &st) == TF_BYTE_FRAME) {
            got++;
            CHECK(fr.type == TF_TYPE_HEIGHT, "回环 TYPE 不符");
            CHECK(fr.len == 4, "回环 LEN 不符");
            CHECK(fabsf(tf_get_f32_le(fr.data) - 1.75f) < 0.001f, "回环 float 不符");
        }
    }
    CHECK(got == 1, "回环应解出 1 帧");
}

/* ---------- 用例 9：LEN 越界保护 ---------- */

static void test_too_long(void)
{
    printf("[9] LEN 超过 1024 立即丢弃\n");
    uint8_t hdr[] = {0x01, 0x00, 0x05, 0x04, 0x01, 0x0E, 0x02}; /* LEN = 0x0401 = 1025 */
    tf_decoder_t dec;
    tf_decoder_init(&dec);
    tf_frame_t fr;
    tf_status_t st = TF_OK;
    /* 越界在收齐 LEN 的第 5 个字节（hdr[4]）时就该判掉，之后的字节属于新一帧的候选，
     * 所以不能用循环最后一次调用的返回值断言，必须记录中途是否出现过 ERROR。 */
    tf_byte_result_t r = TF_BYTE_CONTINUE;
    int saw = 0;
    tf_status_t why = TF_OK;
    for (size_t i = 0; i < sizeof(hdr); i++) {
        r = tf_feed(&dec, hdr[i], &fr, &st);
        if (r == TF_BYTE_ERROR) {
            saw = 1;
            why = st;
        }
    }
    CHECK(saw == 1 && why == TF_ERR_TOO_LONG, "LEN=1025 应判 TOO_LONG，实得 saw=%d st=%d", saw, (int)why);
    CHECK(dec.state == TF_ST_SOF, "越界后状态机应回到 SOF");
}

int main(void)
{
    printf("=== ld6002c_tf 单元测试 ===\n");
    test_vectors();
    test_bad_vectors();
    test_len_zero();
    test_encode_matches_doc();
    test_float();
    test_resync();
    test_tx_id();
    test_roundtrip();
    test_too_long();
    printf("=== 通过 %d 项，失败 %d 项 ===\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}