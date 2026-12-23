/**
 * 断网缓存单测（内存端口，不碰文件系统）
 *
 * 编译：
 *   gcc -std=c11 -Wall -Wextra -Werror -O1 -o cs_test.exe test\cs_test.c main\cache_store.c -I main -lm
 */
#include <stdio.h>
#include <string.h>

#include "cache_store.h"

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

/* ---------------- 内存存储端口 ---------------- */

#define MEM_CAP 262144u

typedef struct {
    uint8_t buf[MEM_CAP];
    uint32_t len;
    uint32_t reads;
    uint32_t writes;
    uint32_t truncates;
    /** 模拟掉电：只允许写入前 N 字节，之后 write 返回 false。*/
    uint32_t fail_write_after;
    bool fail_next_write;
} mem_store_t;

static uint32_t mem_read(void *ctx, uint32_t off, void *buf, uint32_t n)
{
    mem_store_t *m = (mem_store_t *)ctx;
    m->reads++;
    if (off >= m->len) {
        return 0u;
    }
    uint32_t avail = m->len - off;
    if (n > avail) {
        n = avail;
    }
    memcpy(buf, &m->buf[off], n);
    return n;
}

static bool mem_write(void *ctx, uint32_t off, const void *buf, uint32_t n)
{
    mem_store_t *m = (mem_store_t *)ctx;
    m->writes++;
    if (m->fail_next_write) {
        m->fail_next_write = false;
        return false;
    }
    if (m->fail_write_after > 0u && off + n > m->fail_write_after) {
        return false;
    }
    if (off + n > MEM_CAP) {
        return false;
    }
    memcpy(&m->buf[off], buf, n);
    if (off + n > m->len) {
        m->len = off + n;
    }
    return true;
}

static bool mem_truncate(void *ctx, uint32_t size)
{
    mem_store_t *m = (mem_store_t *)ctx;
    m->truncates++;
    if (size > m->len) {
        memset(&m->buf[m->len], 0, size - m->len);
    }
    m->len = size;
    return true;
}

static uint32_t mem_size(void *ctx)
{
    mem_store_t *m = (mem_store_t *)ctx;
    return m->len;
}

static cache_port_t make_port(mem_store_t *m)
{
    cache_port_t p;
    p.ctx = m;
    p.read = mem_read;
    p.write = mem_write;
    p.truncate = mem_truncate;
    p.size = mem_size;
    return p;
}

/** 造一条记录。*/
static void mk_rec(cache_rec_t *r, uint32_t id, const char *payload)
{
    memset(r, 0, sizeof(*r));
    r->topic = 0u;
    r->sensor = CACHE_SENSOR_MMWAVE;
    r->source = CACHE_SOURCE_STM32;
    r->severity = 3u;
    r->event_id_num = id;
    r->ts_epoch_ms = 1793859787512LL + (int64_t)id * 1000;
    r->stay_seconds = 0u;
    r->offline_replayed = true;
    r->payload_len = (uint16_t)strlen(payload);
    memcpy(r->payload, payload, r->payload_len);
}

/* ---------------- [1] 空文件打开 ---------------- */

static void test_empty_open(void)
{
    printf("[1] 空存储打开\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);

    CHECK(cache_open(&c, &p), "空文件应打开成功");
    CHECK(cache_count(&c) == 0u, "空文件条数为 0");
    CHECK(c.write_off == 0u, "写入位置为 0");
    CHECK(!cache_get(&c, 0, NULL), "get(NULL) 应失败");

    cache_rec_t r;
    CHECK(!cache_get(&c, 0u, &r), "空缓存 get(0) 应失败");
    CHECK(!cache_drop_oldest(&c), "空缓存不能丢");

    /* 参数校验 */
    CHECK(!cache_open(NULL, &p), "cache 为 NULL 返回 false");
    CHECK(!cache_open(&c, NULL), "port 为 NULL 返回 false");
}

/* ---------------- [2] 追加与读取 ---------------- */

static void test_append_get(void)
{
    printf("[2] 追加与按序读取\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    cache_rec_t r;
    mk_rec(&r, 1u, "{\"stage\":\"confirmed\"}");
    CHECK(cache_append(&c, &r), "追加第 1 条");
    mk_rec(&r, 2u, "{\"stage\":\"candidate\"}");
    CHECK(cache_append(&c, &r), "追加第 2 条");
    mk_rec(&r, 3u, "{\"stage\":\"cancelled\"}");
    CHECK(cache_append(&c, &r), "追加第 3 条");

    CHECK(cache_count(&c) == 3u, "3 条，实得 %u", cache_count(&c));

    cache_rec_t out;
    CHECK(cache_get(&c, 0u, &out) && out.event_id_num == 1u, "第 0 条是 id=1");
    CHECK(cache_get(&c, 1u, &out) && out.event_id_num == 2u, "第 1 条是 id=2");
    CHECK(cache_get(&c, 2u, &out) && out.event_id_num == 3u, "第 2 条是 id=3");
    CHECK(!cache_get(&c, 3u, &out), "越界应失败");

    /* payload 与元数据都要完整还原 */
    CHECK(cache_get(&c, 1u, &out), "读第 1 条");
    CHECK(out.payload_len == strlen("{\"stage\":\"candidate\"}"),
          "payload 长度一致");
    CHECK(memcmp(out.payload, "{\"stage\":\"candidate\"}", out.payload_len) == 0,
          "payload 内容一致");
    CHECK(out.severity == 3u, "severity 保留");
    CHECK(out.source == CACHE_SOURCE_STM32, "source 保留");
    CHECK(out.sensor == CACHE_SENSOR_MMWAVE, "sensor 保留");
    CHECK(out.offline_replayed, "offline_replayed 保留");
    CHECK(out.ts_epoch_ms == 1793859787512LL + 2000LL, "ts 保留");
}

/* ---------------- [3] 掉电后重开：索引重建 ---------------- */

static void test_reopen(void)
{
    printf("[3] 重开后索引重建（掉电保持）\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    for (uint32_t i = 1u; i <= 5u; i++) {
        cache_rec_t r;
        char pl[64];
        snprintf(pl, sizeof(pl), "{\"n\":%u}", (unsigned)i);
        mk_rec(&r, i, pl);
        CHECK(cache_append(&c, &r), "追加 id=%u", (unsigned)i);
    }
    uint32_t len_before = m.len;

    /* 模拟重启：新实例从同一存储重新扫描 */
    cache_t c2;
    CHECK(cache_open(&c2, &p), "重开成功");
    CHECK(cache_count(&c2) == 5u, "重开后仍 5 条，实得 %u", cache_count(&c2));
    CHECK(c2.write_off == len_before, "写入位置恢复");
    CHECK(m.truncates == 0u || m.len == len_before, "没有截断完整记录");

    cache_rec_t out;
    for (uint32_t i = 0u; i < 5u; i++) {
        CHECK(cache_get(&c2, i, &out) && out.event_id_num == i + 1u,
              "重开后第 %u 条是 id=%u", (unsigned)i, (unsigned)(i + 1u));
    }
}

/* ---------------- [4] 掉电写半条：截断尾巴 ---------------- */

static void test_partial_tail(void)
{
    printf("[4] 掉电写半条记录\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    cache_rec_t r;
    mk_rec(&r, 1u, "{\"a\":1}");
    CHECK(cache_append(&c, &r), "第 1 条完整");
    mk_rec(&r, 2u, "{\"a\":2}");
    CHECK(cache_append(&c, &r), "第 2 条完整");
    uint32_t good = m.len;

    /* 手工追加半条记录（只有头的前 10 字节） */
    uint8_t half[10];
    memset(half, 0xCA, sizeof(half));
    memcpy(&m.buf[m.len], half, sizeof(half));
    m.len += sizeof(half);

    cache_t c2;
    CHECK(cache_open(&c2, &p), "带半条记录也能打开");
    CHECK(cache_count(&c2) == 2u, "只认完整的两条，实得 %u", cache_count(&c2));
    CHECK(m.len == good, "半条记录被截掉，长度回到 %u，实得 %u",
          (unsigned)good, (unsigned)m.len);

    /* 截断后还能继续追加 */
    mk_rec(&r, 3u, "{\"a\":3}");
    CHECK(cache_append(&c2, &r), "截断后可继续追加");
    CHECK(cache_count(&c2) == 3u, "变成 3 条");
}

/* ---------------- [5] CRC 坏掉的记录 ---------------- */

static void test_corrupt_record(void)
{
    printf("[5] CRC 损坏的记录\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    cache_rec_t r;
    mk_rec(&r, 1u, "{\"x\":1}");
    CHECK(cache_append(&c, &r), "第 1 条");
    uint32_t off2 = m.len;
    mk_rec(&r, 2u, "{\"x\":2}");
    CHECK(cache_append(&c, &r), "第 2 条");

    /* 把第 2 条的 payload 改坏一个字节 */
    m.buf[off2 + CACHE_REC_HEADER] ^= 0xFFu;

    cache_t c2;
    CHECK(cache_open(&c2, &p), "打开");
    CHECK(cache_count(&c2) == 1u, "CRC 坏的那条被丢弃，实得 %u", cache_count(&c2));

    cache_rec_t out;
    CHECK(cache_get(&c2, 0u, &out) && out.event_id_num == 1u, "留下的是第 1 条");
}

/* ---------------- [6] 500 条上限与溢出 ---------------- */

static void test_overflow(void)
{
    printf("[6] 500 条上限与溢出丢弃最旧\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    for (uint32_t i = 1u; i <= CACHE_MAX_EVENTS; i++) {
        cache_rec_t r;
        mk_rec(&r, i, "{\"p\":1}");
        if (!cache_append(&c, &r)) {
            CHECK(false, "追加第 %u 条失败", (unsigned)i);
            return;
        }
    }
    CHECK(cache_count(&c) == CACHE_MAX_EVENTS, "满 500 条，实得 %u", cache_count(&c));
    CHECK(!cache_take_overflow(&c), "还没溢出，标志应为 false");

    /* 第 501 条：丢最旧（id=1），并置溢出标志 */
    cache_rec_t r;
    mk_rec(&r, 501u, "{\"p\":501}");
    CHECK(cache_append(&c, &r), "第 501 条写入成功");
    CHECK(cache_count(&c) == CACHE_MAX_EVENTS, "仍是 500 条，实得 %u", cache_count(&c));

    cache_rec_t out;
    CHECK(cache_get(&c, 0u, &out) && out.event_id_num == 2u,
          "最旧的变成 id=2（id=1 被丢），实得 %u", (unsigned)out.event_id_num);
    CHECK(cache_get(&c, CACHE_MAX_EVENTS - 1u, &out) && out.event_id_num == 501u,
          "最新的 id=501");

    CHECK(cache_take_overflow(&c), "溢出标志应为 true");
    CHECK(!cache_take_overflow(&c), "取一次后清零，避免每条 state 都报 true");

    /* 连续溢出多次，标志仍能被读到 */
    mk_rec(&r, 502u, "{\"p\":502}");
    CHECK(cache_append(&c, &r), "第 502 条");
    CHECK(cache_take_overflow(&c), "再次溢出后标志又为 true");
    CHECK(cache_get(&c, 0u, &out) && out.event_id_num == 3u, "最旧变 id=3");
}

/* ---------------- [7] 环形索引回绕 ---------------- */

static void test_wraparound(void)
{
    printf("[7] 环形索引回绕（head 越过数组末尾）\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    /* 写满 + 再多写 700 条，确保 head 绕回多次 */
    for (uint32_t i = 1u; i <= CACHE_MAX_EVENTS + 700u; i++) {
        cache_rec_t r;
        mk_rec(&r, i, "{\"w\":1}");
        if (!cache_append(&c, &r)) {
            CHECK(false, "追加 %u 失败", (unsigned)i);
            return;
        }
    }
    CHECK(cache_count(&c) == CACHE_MAX_EVENTS, "仍 500 条");

    cache_rec_t out;
    uint32_t total = CACHE_MAX_EVENTS + 700u;
    uint32_t oldest = total - CACHE_MAX_EVENTS + 1u;
    CHECK(cache_get(&c, 0u, &out) && out.event_id_num == oldest,
          "最旧应是 id=%u，实得 %u", (unsigned)oldest, (unsigned)out.event_id_num);
    CHECK(cache_get(&c, CACHE_MAX_EVENTS - 1u, &out) && out.event_id_num == total,
          "最新应是 id=%u", (unsigned)total);

    /* 中间抽检：索引顺序必须严格递增 */
    bool ordered = true;
    uint32_t prev = 0u;
    for (uint32_t i = 0u; i < CACHE_MAX_EVENTS; i++) {
        if (!cache_get(&c, i, &out)) {
            ordered = false;
            break;
        }
        if (i > 0u && out.event_id_num != prev + 1u) {
            ordered = false;
            break;
        }
        prev = out.event_id_num;
    }
    CHECK(ordered, "500 条按 event_id 严格递增（补传顺序的依据）");
}

/* ---------------- [8] 补传后压缩 ---------------- */

static void test_compact(void)
{
    printf("[8] 补传删除与日志压缩\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    /* 每条 payload 约 200 B，写 100 条 ≈ 22 KB */
    char pl[256];
    memset(pl, 'x', sizeof(pl));
    pl[0] = '{';
    pl[sizeof(pl) - 2u] = '}';
    pl[sizeof(pl) - 1u] = '\0';

    for (uint32_t i = 1u; i <= 100u; i++) {
        cache_rec_t r;
        mk_rec(&r, i, pl);
        CHECK(cache_append(&c, &r), "追加 %u", (unsigned)i);
    }
    uint32_t full_len = m.len;
    CHECK(cache_should_compact(&c) == false, "刚写完不该压缩（dropped=0）");

    /* 补传成功 60 条 */
    for (uint32_t i = 0u; i < 60u; i++) {
        CHECK(cache_drop_oldest(&c), "删除第 %u 条", (unsigned)(i + 1u));
    }
    CHECK(cache_count(&c) == 40u, "剩 40 条，实得 %u", cache_count(&c));
    CHECK(m.len == full_len, "删除只推进 head，文件未变（减少擦写）");
    CHECK(cache_should_compact(&c), "累计丢弃超过阈值，该压缩了");

    CHECK(cache_compact(&c), "压缩成功");
    CHECK(m.len < full_len, "压缩后文件变小：%u -> %u",
          (unsigned)full_len, (unsigned)m.len);
    CHECK(cache_count(&c) == 40u, "压缩不改变条数");

    cache_rec_t out;
    CHECK(cache_get(&c, 0u, &out) && out.event_id_num == 61u,
          "压缩后最旧是 id=61，实得 %u", (unsigned)out.event_id_num);
    CHECK(cache_get(&c, 39u, &out) && out.event_id_num == 100u, "最新 id=100");
    CHECK(!cache_should_compact(&c), "压缩后不该再压缩");

    /* 压缩后重开仍正确 */
    cache_t c2;
    CHECK(cache_open(&c2, &p), "压缩后重开");
    CHECK(cache_count(&c2) == 40u, "重开仍 40 条");
    CHECK(cache_get(&c2, 0u, &out) && out.event_id_num == 61u, "重开最旧 id=61");

    /* 全删后压缩应清空文件 */
    while (cache_count(&c2) > 0u) {
        (void)cache_drop_oldest(&c2);
    }
    CHECK(cache_compact(&c2), "全删后压缩");
    CHECK(m.len == 0u, "文件清空，实得 %u", (unsigned)m.len);
    CHECK(c2.write_off == 0u, "写入位置归零");
}

/* ---------------- [9] 写入失败 ---------------- */

static void test_write_failure(void)
{
    printf("[9] 写入失败与 Flash 满\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    cache_rec_t r;
    mk_rec(&r, 1u, "{\"f\":1}");
    CHECK(cache_append(&c, &r), "第 1 条成功");
    uint32_t before = c.write_off;
    uint32_t cnt = cache_count(&c);

    /* 模拟一次写失败：条数与写入位置都不能变 */
    m.fail_next_write = true;
    mk_rec(&r, 2u, "{\"f\":2}");
    CHECK(!cache_append(&c, &r), "写失败应返回 false");
    CHECK(c.write_off == before, "写入位置未前进");
    CHECK(cache_count(&c) == cnt, "条数未增加");

    /* 恢复后还能正常写 */
    mk_rec(&r, 3u, "{\"f\":3}");
    CHECK(cache_append(&c, &r), "恢复后可写");
    cache_rec_t out;
    CHECK(cache_get(&c, 1u, &out) && out.event_id_num == 3u, "第 1 条是 id=3");
}

/* ---------------- [10] 编码解码 ---------------- */

static void test_codec(void)
{
    printf("[10] 记录头编解码\n");

    cache_rec_t r;
    mk_rec(&r, 12345678u, "{\"z\":9}");

    uint8_t buf[CACHE_REC_HEADER];
    cache_encode_header(&r, buf);
    CHECK(buf[0] == 0xCAu && buf[1] == 0xFEu, "magic");
    CHECK(buf[2] == 0x01u, "version");

    cache_rec_t back;
    CHECK(cache_decode_header(buf, sizeof(buf), &back), "解码成功");
    CHECK(back.event_id_num == 12345678u, "event_id 往返一致");
    CHECK(back.ts_epoch_ms == r.ts_epoch_ms, "ts 往返一致（i64）");
    CHECK(back.topic == r.topic, "topic 往返一致");
    CHECK(back.severity == r.severity, "severity 往返一致");
    CHECK(back.offline_replayed == r.offline_replayed, "flag 往返一致");
    CHECK(back.payload_len == r.payload_len, "payload_len 往返一致");

    /* 负时间戳（1970 前）也要能往返 */
    cache_rec_t neg;
    memset(&neg, 0, sizeof(neg));
    neg.ts_epoch_ms = -1000LL;
    neg.payload_len = 0u;
    cache_encode_header(&neg, buf);
    CHECK(cache_decode_header(buf, sizeof(buf), &back), "负时间戳解码成功");
    CHECK(back.ts_epoch_ms == -1000LL, "负时间戳往返一致，实得 %ld",
          (long)back.ts_epoch_ms);

    /* 坏 magic / 坏 version / 过短 都要拒绝 */
    uint8_t bad[CACHE_REC_HEADER];
    memcpy(bad, buf, sizeof(bad));
    bad[0] = 0x00u;
    CHECK(!cache_decode_header(bad, sizeof(bad), &back), "坏 magic 拒绝");
    memcpy(bad, buf, sizeof(bad));
    bad[2] = 0x02u;
    CHECK(!cache_decode_header(bad, sizeof(bad), &back), "坏 version 拒绝");
    CHECK(!cache_decode_header(buf, 4u, &back), "长度不足拒绝");

    /* sensor/source 字符串 */
    CHECK(strcmp(cache_sensor_str(CACHE_SENSOR_MMWAVE), "mmwave") == 0, "mmwave");
    CHECK(strcmp(cache_sensor_str(CACHE_SENSOR_PIR), "pir") == 0, "pir");
    CHECK(strcmp(cache_sensor_str(CACHE_SENSOR_MQ2), "mq2") == 0, "mq2");
    CHECK(strcmp(cache_sensor_str(CACHE_SENSOR_MQ4), "mq4") == 0, "mq4");
    CHECK(strcmp(cache_sensor_str(CACHE_SENSOR_VOICE), "voice") == 0, "voice");
    CHECK(strcmp(cache_source_str(CACHE_SOURCE_STM32), "stm32") == 0, "stm32");
    CHECK(strcmp(cache_source_str(CACHE_SOURCE_ESP32), "esp32") == 0, "esp32");
}

/* ---------------- [11] 各种 payload 长度 ---------------- */

static void test_payload_sizes(void)
{
    printf("[11] payload 边界长度\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    /* 空 payload */
    cache_rec_t r;
    mk_rec(&r, 1u, "");
    CHECK(cache_append(&c, &r), "空 payload 可写");
    cache_rec_t out;
    CHECK(cache_get(&c, 0u, &out) && out.payload_len == 0u, "空 payload 往返");

    /* 最大 payload */
    char big[CACHE_MAX_PAYLOAD + 1];
    memset(big, 'A', CACHE_MAX_PAYLOAD);
    big[CACHE_MAX_PAYLOAD] = '\0';
    mk_rec(&r, 2u, big);
    CHECK(cache_append(&c, &r), "最大 payload 可写");
    CHECK(cache_get(&c, 1u, &out) && out.payload_len == CACHE_MAX_PAYLOAD,
          "最大 payload 往返，实得 %u", (unsigned)out.payload_len);

    /* 超长 payload 拒绝 */
    mk_rec(&r, 3u, "x");
    r.payload_len = CACHE_MAX_PAYLOAD + 1u;
    CHECK(!cache_append(&c, &r), "超长 payload 应拒绝");
    CHECK(cache_count(&c) == 2u, "拒绝后条数不变");
}

/* ---------------- [12] 中间记录损坏后的重同步 ---------------- */

static void test_mid_corruption(void)
{
    printf("[12] 中间记录损坏：后续记录必须救回\n");

    static mem_store_t m;
    memset(&m, 0, sizeof(m));
    cache_t c;
    cache_port_t p = make_port(&m);
    CHECK(cache_open(&c, &p), "打开");

    uint32_t offs[6];
    for (uint32_t i = 1u; i <= 6u; i++) {
        offs[i - 1u] = m.len;
        cache_rec_t r;
        char pl[32];
        snprintf(pl, sizeof(pl), "{\"i\":%u}", (unsigned)i);
        mk_rec(&r, i, pl);
        CHECK(cache_append(&c, &r), "追加 id=%u", (unsigned)i);
    }
    uint32_t len_full = m.len;

    /* 把第 3 条（下标 2）的 payload 改坏，模拟 Flash 位翻转 */
    m.buf[offs[2] + CACHE_REC_HEADER] ^= 0xFFu;

    cache_t c2;
    CHECK(cache_open(&c2, &p), "带损坏记录也能打开");
    /* 只剩 5 条：坏掉的那条丢，但第 4/5/6 条必须救回来 */
    CHECK(cache_count(&c2) == 5u, "救回 5 条，实得 %u", cache_count(&c2));

    cache_rec_t out;
    CHECK(cache_get(&c2, 0u, &out) && out.event_id_num == 1u, "第 1 条 id=1");
    CHECK(cache_get(&c2, 1u, &out) && out.event_id_num == 2u, "第 2 条 id=2");
    CHECK(cache_get(&c2, 2u, &out) && out.event_id_num == 4u,
          "第 3 条应是 id=4（id=3 损坏被丢），实得 %u", (unsigned)out.event_id_num);
    CHECK(cache_get(&c2, 3u, &out) && out.event_id_num == 5u, "第 4 条 id=5");
    CHECK(cache_get(&c2, 4u, &out) && out.event_id_num == 6u, "第 5 条 id=6");

    /* 打开时应把垃圾挤掉重写，文件必须变短 */
    CHECK(m.len < len_full, "垃圾被抹掉：%u -> %u",
          (unsigned)len_full, (unsigned)m.len);
    CHECK(c2.write_off == m.len, "写入位置与文件长度一致");

    /* 再次打开不应重复压缩，且内容不变 */
    uint32_t len_after = m.len;
    cache_t c3;
    CHECK(cache_open(&c3, &p), "再打开");
    CHECK(cache_count(&c3) == 5u, "再打开仍 5 条");
    CHECK(m.len == len_after, "再打开不再压缩");

    /* 修复后还能继续追加，且顺序正确 */
    cache_rec_t r;
    mk_rec(&r, 7u, "{\"i\":7}");
    CHECK(cache_append(&c3, &r), "修复后可追加");
    CHECK(cache_get(&c3, 5u, &out) && out.event_id_num == 7u, "新追加的是 id=7");
}

int main(void)
{
    printf("=== 断网事件缓存单测 ===\n");
    test_empty_open();
    test_append_get();
    test_reopen();
    test_partial_tail();
    test_corrupt_record();
    test_overflow();
    test_wraparound();
    test_compact();
    test_write_failure();
    test_codec();
    test_payload_sizes();
    test_mid_corruption();
    printf("=== 通过 %u 项，失败 %u 项 ===\n", g_pass, g_fail);
    return (g_fail == 0u) ? 0 : 1;
}
