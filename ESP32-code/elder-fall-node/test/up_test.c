/**
 * uplink 主机单测（链路 C 上行编排，§4 / §6）
 *
 * 重点覆盖验收文档点名的场景：
 *   断网 >10 min 期间攒下 ≥5 个事件，恢复后按 event_id 递增补传，
 *   offline_replayed=true，且补传成功后缓存被清空。
 */
#include <stdio.h>
#include <string.h>

#include "uplink.h"

static int g_pass = 0;
static int g_fail = 0;

#define CHECK(cond, fmt, ...)                                              \
    do {                                                                   \
        if (cond) {                                                        \
            g_pass++;                                                      \
        } else {                                                           \
            g_fail++;                                                      \
            printf("  FAIL %s:%d " fmt "\n", __FILE__, __LINE__,          \
                   ##__VA_ARGS__);                                         \
        }                                                                  \
    } while (0)

/* ------------------------------------------------------------------ */
/* mock 端口                                                          */
/* ------------------------------------------------------------------ */

#define MOCK_LOG_MAX 64

typedef struct {
    char topic[96];
    char payload[768];
    uint32_t len;
    bool retain;
} pub_rec_t;

typedef struct {
    bool online;
    bool time_ok;
    uint32_t now;
    pub_rec_t log[MOCK_LOG_MAX];
    uint32_t pubs;
    /* 让第 N 次发布失败（0 表示不注入故障） */
    uint32_t fail_at;
    uint32_t calls;
} mock_t;

static bool mock_publish(void *ctx, const char *topic, const char *payload,
                         uint32_t len, bool retain)
{
    mock_t *m = (mock_t *)ctx;
    m->calls++;
    if (m->fail_at != 0u && m->calls == m->fail_at) {
        return false;
    }
    if (m->pubs < MOCK_LOG_MAX) {
        pub_rec_t *r = &m->log[m->pubs];
        snprintf(r->topic, sizeof(r->topic), "%s", topic);
        memcpy(r->payload, payload, len);
        r->payload[len] = '\0';
        r->len = len;
        r->retain = retain;
    }
    m->pubs++;
    return true;
}

static bool mock_is_online(void *ctx) { return ((mock_t *)ctx)->online; }
static uint32_t mock_now_ms(void *ctx) { return ((mock_t *)ctx)->now; }
static bool mock_time_valid(void *ctx) { return ((mock_t *)ctx)->time_ok; }

/* 内存文件后端（复用 cache_store 的端口约定） */
typedef struct {
    uint8_t buf[64 * 1024];
    uint32_t len;
} memfile_t;

static uint32_t mf_read(void *ctx, uint32_t off, void *buf, uint32_t n)
{
    memfile_t *f = (memfile_t *)ctx;
    if (off >= f->len) {
        return 0u;
    }
    uint32_t avail = f->len - off;
    if (n > avail) {
        n = avail;
    }
    memcpy(buf, &f->buf[off], n);
    return n;
}

static bool mf_write(void *ctx, uint32_t off, const void *buf, uint32_t n)
{
    memfile_t *f = (memfile_t *)ctx;
    if (off + n > sizeof(f->buf)) {
        return false;
    }
    memcpy(&f->buf[off], buf, n);
    if (off + n > f->len) {
        f->len = off + n;
    }
    return true;
}

static bool mf_truncate(void *ctx, uint32_t size)
{
    memfile_t *f = (memfile_t *)ctx;
    if (size > sizeof(f->buf)) {
        return false;
    }
    f->len = size;
    return true;
}

static uint32_t mf_size(void *ctx) { return ((memfile_t *)ctx)->len; }

/* event_id 的内存持久化 */
static uint32_t g_saved_id;
static bool g_have_saved;

static bool eid_load(void *ctx, uint32_t *v)
{
    (void)ctx;
    if (!g_have_saved) {
        return false;
    }
    *v = g_saved_id;
    return true;
}

static bool eid_save(void *ctx, uint32_t v)
{
    (void)ctx;
    g_saved_id = v;
    g_have_saved = true;
    return true;
}

/* ------------------------------------------------------------------ */
/* 环境搭建                                                            */
/* ------------------------------------------------------------------ */

typedef struct {
    mock_t m;
    memfile_t f;
    cache_t cache;
    event_id_t eid;
    uplink_t up;
} env_t;

static void env_setup(env_t *e, bool online)
{
    memset(e, 0, sizeof(*e));
    e->m.online = online;
    e->m.time_ok = true;
    e->m.now = 1000u;

    cache_port_t cp;
    cp.ctx = &e->f;
    cp.read = mf_read;
    cp.write = mf_write;
    cp.truncate = mf_truncate;
    cp.size = mf_size;
    cache_open(&e->cache, &cp);

    event_id_port_t ep;
    ep.ctx = NULL;
    ep.load = eid_load;
    ep.save = eid_save;
    event_id_init(&e->eid, &ep);

    uplink_port_t up;
    up.ctx = &e->m;
    up.publish = mock_publish;
    up.is_online = mock_is_online;
    up.now_ms = mock_now_ms;
    up.time_valid = mock_time_valid;
    uplink_init(&e->up, &up, &e->eid, &e->cache);
}

/** 固定时刻，便于断言 timestamp */
#define T_2026 1793859787512LL

static void send_fall(env_t *e, const char *stage)
{
    app_fall_payload_t p;
    memset(&p, 0, sizeof(p));
    p.stage = stage;
    p.t_radar_ms = 1234u;
    p.t_local_ms = 5678u;
    p.tx2_confirmed = true;
    (void)uplink_event_fall(&e->up, &p, T_2026, 3u, CACHE_SOURCE_STM32);
}

/* ------------------------------------------------------------------ */
/* 用例                                                                */
/* ------------------------------------------------------------------ */

static void test_online_direct(void)
{
    printf("[1] 在线时直接发布，不进缓存\n");
    env_t e;
    env_setup(&e, true);

    send_fall(&e, "confirmed");

    CHECK(e.m.pubs == 1u, "应发布 1 次，实际 %u", e.m.pubs);
    CHECK(strcmp(e.m.log[0].topic, "elder/bath01/event/fall") == 0,
          "主题应为 elder/bath01/event/fall，实际 %s", e.m.log[0].topic);
    CHECK(strstr(e.m.log[0].payload, "\"stage\":\"confirmed\"") != NULL,
          "payload 应含 stage，实际 %s", e.m.log[0].payload);
    CHECK(strstr(e.m.log[0].payload, "\"offline_replayed\":false") != NULL,
          "在线发送 offline_replayed 应为 false，实际 %s", e.m.log[0].payload);
    CHECK(e.m.log[0].retain == false, "事件主题不能 Retain");
    CHECK(cache_count(&e.cache) == 0u, "在线成功不该入缓存");
    CHECK(e.up.stats.sent_live == 1u, "sent_live 应为 1");
    CHECK(e.up.stats.cached == 0u, "cached 应为 0");
}

static void test_offline_cache(void)
{
    printf("[2] 离线时入缓存，不发\n");
    env_t e;
    env_setup(&e, false);

    send_fall(&e, "candidate");

    CHECK(e.m.pubs == 0u, "离线不该发布，实际 %u", e.m.pubs);
    CHECK(cache_count(&e.cache) == 1u, "应缓存 1 条，实际 %u",
          (unsigned)cache_count(&e.cache));
    CHECK(e.up.stats.cached == 1u, "cached 应为 1");
    CHECK(e.up.stats.sent_live == 0u, "sent_live 应为 0");

    /* 缓存里存的必须是 payload JSON 对象原文 */
    cache_rec_t rec;
    CHECK(cache_get(&e.cache, 0u, &rec), "应能读回缓存");
    CHECK(rec.payload_len > 0u, "payload_len 应大于 0");
    CHECK(((char *)rec.payload)[0] == '{', "payload 应以 { 开头，实际 %c",
          ((char *)rec.payload)[0]);
    CHECK(strstr((char *)rec.payload, "\"stage\"") != NULL,
          "payload 应含 stage，实际 %s", (char *)rec.payload);
    CHECK(rec.sensor == CACHE_SENSOR_MMWAVE, "sensor 应为 mmwave");
    CHECK(rec.source == CACHE_SOURCE_STM32, "source 应为 stm32");
    CHECK(rec.ts_epoch_ms == T_2026, "时间戳应原样保留");
}

static void test_replay_after_offline(void)
{
    printf("[3] 断网攒 5 条后恢复：按 event_id 递增补传，offline_replayed=true\n");
    env_t e;
    env_setup(&e, false);

    /* 断网期间攒 5 条（模拟 >10 min 离线） */
    send_fall(&e, "candidate");
    send_fall(&e, "local_alarm");
    send_fall(&e, "confirmed");
    send_fall(&e, "cancelled");
    send_fall(&e, "confirmed");
    CHECK(cache_count(&e.cache) == 5u, "应缓存 5 条，实际 %u",
          (unsigned)cache_count(&e.cache));
    CHECK(e.m.pubs == 0u, "断网期间不该发布");

    /* 网络恢复 */
    e.m.online = true;
    uplink_on_connected(&e.up);

    /* 逐条推进补传 */
    uint32_t rounds = 0u;
    while (uplink_pump_replay(&e.up) && rounds < 20u) {
        rounds++;
    }

    CHECK(e.m.pubs == 5u, "补传应发 5 条，实际 %u", e.m.pubs);
    CHECK(cache_count(&e.cache) == 0u, "补传完缓存应清空，实际 %u",
          (unsigned)cache_count(&e.cache));
    CHECK(e.up.stats.replayed == 5u, "replayed 应为 5，实际 %u",
          (unsigned)e.up.stats.replayed);

    /* 全部补传都必须标 offline_replayed=true */
    bool all_replay = true;
    for (uint32_t i = 0; i < 5u; i++) {
        if (strstr(e.m.log[i].payload, "\"offline_replayed\":true") == NULL) {
            all_replay = false;
        }
    }
    CHECK(all_replay, "补传的 offline_replayed 必须全为 true");

    /* event_id 必须递增（解析 event_id 字段里的十进制部分） */
    uint32_t prev = 0u;
    bool mono = true;
    for (uint32_t i = 0; i < 5u; i++) {
        const char *p = strstr(e.m.log[i].payload, "\"event_id\":\"bath01-");
        CHECK(p != NULL, "第 %u 条应含 event_id", (unsigned)i);
        if (p == NULL) {
            continue;
        }
        p += strlen("\"event_id\":\"bath01-");
        uint32_t num = 0u;
        while (*p >= '0' && *p <= '9') {
            num = num * 10u + (uint32_t)(*p - '0');
            p++;
        }
        if (i > 0u && num <= prev) {
            mono = false;
        }
        prev = num;
    }
    CHECK(mono, "补传顺序必须按 event_id 递增");
}

static void test_publish_fail_to_cache(void)
{
    printf("[4] 在线发送失败 → 转缓存，不丢事件\n");
    env_t e;
    env_setup(&e, true);

    e.m.fail_at = 1u;   /* 第一次发布失败 */
    send_fall(&e, "confirmed");

    CHECK(e.m.pubs == 0u, "失败的发布不该计入 pubs，实际 %u", e.m.pubs);
    CHECK(cache_count(&e.cache) == 1u, "失败应转缓存，实际 %u",
          (unsigned)cache_count(&e.cache));
    CHECK(e.up.stats.publish_fail == 1u, "publish_fail 应为 1");
    CHECK(e.up.stats.sent_live == 0u, "sent_live 应为 0");
}

static void test_replay_fail_keeps_cache(void)
{
    printf("[5] 补传失败必须保留缓存（先删后发会永久丢事件）\n");
    env_t e;
    env_setup(&e, false);
    send_fall(&e, "confirmed");
    CHECK(cache_count(&e.cache) == 1u, "应有 1 条缓存");

    e.m.online = true;
    uplink_on_connected(&e.up);
    e.m.fail_at = 1u;   /* 补传这次发布失败 */

    bool progressed = uplink_pump_replay(&e.up);
    CHECK(progressed == false, "失败时不该报告有进展");
    CHECK(cache_count(&e.cache) == 1u, "失败必须保留缓存，实际 %u",
          (unsigned)cache_count(&e.cache));
    CHECK(e.up.stats.replay_fail == 1u, "replay_fail 应为 1");
    CHECK(e.up.stats.replayed == 0u, "replayed 应为 0");

    /* 恢复后再推进应成功 */
    e.m.fail_at = 0u;
    CHECK(uplink_pump_replay(&e.up) == true, "恢复后应能补传成功");
    CHECK(cache_count(&e.cache) == 0u, "成功后应清空");
}

static void test_mid_replay_disconnect(void)
{
    printf("[6] 补传中途断网：停止本轮并保留剩余缓存\n");
    env_t e;
    env_setup(&e, false);
    send_fall(&e, "a");
    send_fall(&e, "b");
    send_fall(&e, "c");

    e.m.online = true;
    uplink_on_connected(&e.up);
    CHECK(uplink_pump_replay(&e.up) == true, "第 1 条应成功");
    CHECK(cache_count(&e.cache) == 2u, "应剩 2 条");

    e.m.online = false;
    CHECK(uplink_pump_replay(&e.up) == false, "断网时不该推进");
    CHECK(cache_count(&e.cache) == 2u, "断网必须保留剩余 2 条，实际 %u",
          (unsigned)cache_count(&e.cache));

    /* 再次恢复能继续 */
    e.m.online = true;
    uplink_on_connected(&e.up);
    uint32_t rounds = 0u;
    while (uplink_pump_replay(&e.up) && rounds < 10u) {
        rounds++;
    }
    CHECK(cache_count(&e.cache) == 0u, "最终应清空");
    CHECK(e.m.pubs == 3u, "总共应发 3 条，实际 %u", e.m.pubs);
}

static void test_state_retain(void)
{
    printf("[7] state 必须 Retain，且失败不入缓存\n");
    env_t e;
    env_setup(&e, true);

    app_state_t st;
    memset(&st, 0, sizeof(st));
    st.device_id = "bath01";
    st.online = true;
    st.ts = "2026-11-05T14:23:07.512+08:00";
    st.radar_height_m = 1.94f;
    st.radar_link_ok = true;
    st.alarm_level = "none";
    st.fw_esp32 = "0.1.0";
    st.fw_stm32 = "0.1.0";

    CHECK(uplink_state(&e.up, &st) == true, "state 应发布成功");
    CHECK(e.m.pubs == 1u, "应发布 1 次");
    CHECK(strcmp(e.m.log[0].topic, "elder/bath01/state") == 0,
          "主题应为 elder/bath01/state，实际 %s", e.m.log[0].topic);
    CHECK(e.m.log[0].retain == true, "state 必须 Retain");
    CHECK(strstr(e.m.log[0].payload, "\"height_m\":1.94") != NULL,
          "高度应格式化成两位小数，实际 %s", e.m.log[0].payload);
    CHECK(e.up.stats.state_pubs == 1u, "state_pubs 应为 1");

    /* 失败不入缓存 */
    e.m.fail_at = 2u;
    CHECK(uplink_state(&e.up, &st) == false, "失败应返回 false");
    CHECK(cache_count(&e.cache) == 0u, "state 失败不该入缓存");
}

static void test_time_invalid_placeholder(void)
{
    printf("[8] 时间未校准时写占位串，绝不编造时间\n");
    env_t e;
    env_setup(&e, true);
    e.m.time_ok = false;

    send_fall(&e, "confirmed");

    CHECK(e.m.pubs == 1u, "应发布");
    CHECK(strstr(e.m.log[0].payload,
                 "\"timestamp\":\"1970-01-01T00:00:00.000Z\"") != NULL,
          "未校时应写占位串，实际 %s", e.m.log[0].payload);
}

static void test_time_valid_format(void)
{
    printf("[9] 已校准时 timestamp 为东八区 ISO 8601\n");
    env_t e;
    env_setup(&e, true);
    e.m.time_ok = true;

    send_fall(&e, "confirmed");

    CHECK(strstr(e.m.log[0].payload,
                 "\"timestamp\":\"2026-11-05T14:23:07.512+08:00\"") != NULL,
          "时间应格式化为东八区，实际 %s", e.m.log[0].payload);
}

static void test_overflow_flag(void)
{
    printf("[10] 缓存溢出标志可通过 uplink 取出\n");
    env_t e;
    env_setup(&e, false);

    /* 灌满 500 条再加一条，触发溢出 */
    for (uint32_t i = 0; i < CACHE_MAX_EVENTS + 1u; i++) {
        send_fall(&e, "confirmed");
    }
    CHECK(cache_count(&e.cache) == CACHE_MAX_EVENTS,
          "应保持 500 条，实际 %u", (unsigned)cache_count(&e.cache));
    CHECK(uplink_take_overflow(&e.up) == true, "应取到溢出标志");
    CHECK(uplink_take_overflow(&e.up) == false, "取过一次后应清除");
}

static void test_null_cache_degrade(void)
{
    printf("[11] 无缓存介质时降级：丢弃事件但不崩\n");
    env_t e;
    env_setup(&e, false);

    uplink_init(&e.up, &e.up.port, &e.eid, NULL);

    send_fall(&e, "confirmed");
    CHECK(cache_count(&e.cache) == 0u, "没挂缓存不该写入");
    CHECK(e.up.stats.cached == 0u, "cached 应为 0");
    CHECK(uplink_pump_replay(&e.up) == false, "无缓存时补传应安全返回 false");
    CHECK(uplink_take_overflow(&e.up) == false, "无缓存时溢出标志应安全返回 false");
}

static void test_stay_and_env_wrappers(void)
{
    printf("[12] stay / environment 便捷入口\n");
    env_t e;
    env_setup(&e, true);

    app_stay_payload_t sp;
    memset(&sp, 0, sizeof(sp));
    sp.stage = "no_response";
    sp.scene = "bath";
    sp.stay_seconds = 900u;
    CHECK(uplink_event_stay(&e.up, &sp, T_2026, 3u, CACHE_SOURCE_STM32) == true,
          "stay 应上报成功");
    CHECK(strcmp(e.m.log[0].topic, "elder/bath01/event/stay") == 0,
          "主题应为 event/stay，实际 %s", e.m.log[0].topic);
    CHECK(strstr(e.m.log[0].payload, "\"stay_seconds\":900") != NULL,
          "信封 stay_seconds 应为 900，实际 %s", e.m.log[0].payload);

    app_env_payload_t mp;
    memset(&mp, 0, sizeof(mp));
    mp.channel = "mq4";
    mp.raw_adc = 1234u;
    mp.over_threshold = true;
    CHECK(uplink_event_environment(&e.up, &mp, T_2026, 1u, CACHE_SOURCE_ESP32) == true,
          "environment 应上报成功");
    CHECK(strcmp(e.m.log[1].topic, "elder/bath01/event/environment") == 0,
          "主题应为 event/environment，实际 %s", e.m.log[1].topic);

    /* mq4 的 sensor 编码 */
    cache_rec_t rec;
    env_setup(&e, false);
    CHECK(uplink_event_environment(&e.up, &mp, T_2026, 1u, CACHE_SOURCE_ESP32) == true,
          "离线 environment 应入缓存");
    CHECK(cache_get(&e.cache, 0u, &rec), "应能读回");
    CHECK(rec.sensor == CACHE_SENSOR_MQ4, "channel=mq4 应编码为 MQ4，实际 %d",
          (int)rec.sensor);
}

static void test_null_args(void)
{
    printf("[13] 空指针安全\n");
    uplink_init(NULL, NULL, NULL, NULL);
    CHECK(uplink_event(NULL, NULL) == false, "空 uplink 应返回 false");
    CHECK(uplink_state(NULL, NULL) == false, "空 state 应返回 false");
    CHECK(uplink_pump_replay(NULL) == false, "空补传应返回 false");
    uplink_on_connected(NULL);
    uplink_on_ack(NULL);
    uplink_get_stats(NULL, NULL);
    CHECK(uplink_take_overflow(NULL) == false, "空溢出应返回 false");
    CHECK(uplink_event_fall(NULL, NULL, 0, 1, 0) == false, "空 fall 应返回 false");
}

int main(void)
{
    printf("=== 链路 C 上行编排（uplink）单测 ===\n");
    test_online_direct();
    test_offline_cache();
    test_replay_after_offline();
    test_publish_fail_to_cache();
    test_replay_fail_keeps_cache();
    test_mid_replay_disconnect();
    test_state_retain();
    test_time_invalid_placeholder();
    test_time_valid_format();
    test_overflow_flag();
    test_null_cache_degrade();
    test_stay_and_env_wrappers();
    test_null_args();
    printf("=== 通过 %d 项，失败 %d 项 ===\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
