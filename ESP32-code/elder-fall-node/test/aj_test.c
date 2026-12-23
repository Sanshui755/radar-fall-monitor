/**
 * 链路 C 纯逻辑单测：时间格式化 + JSON 载荷
 *
 * 编译：
 *   gcc -std=c11 -Wall -Wextra -Werror -O1 -o aj_test.exe test\aj_test.c main\app_time.c main\app_json.c main\stm32_app.c main\stm32_link.c -I main -lm
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app_json.h"
#include "app_time.h"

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

/** 在字符串里找子串。*/
static bool has(const char *hay, const char *needle)
{
    return strstr(hay, needle) != NULL;
}

/**
 * Structural JSON sanity: braces must balance and never go negative, counting
 * only braces outside string literals.
 *
 * Why this exists: the substring checks below happily accepted a payload that
 * ended with "}}}"  - every key was present and the buffer still started and
 * ended with a brace. MQTT ingest rejected the whole message as invalid JSON,
 * which is invisible to a substring test. The bug was a stray brace in
 * write_payload(), and this helper is the regression guard.
 */
static bool json_braces_ok(const char *s)
{
    if (s == NULL || s[0] != '{') {
        return false;
    }
    int depth = 0;
    bool in_str = false;
    bool esc = false;
    for (const char *p = s; *p != '\0'; p++) {
        if (in_str) {
            if (esc) {
                esc = false;
            } else if (*p == '\\') {
                esc = true;
            } else if (*p == '"') {
                in_str = false;
            }
            continue;
        }
        if (*p == '"') {
            in_str = true;
        } else if (*p == '{') {
            depth++;
        } else if (*p == '}') {
            depth--;
            if (depth < 0) {
                return false;
            }
        }
    }
    return depth == 0 && !in_str;
}

/* ---------------- [1] 时间格式化 ---------------- */

static void test_time(void)
{
    printf("[1] ISO 8601 时间格式化\n");

    char buf[APP_TIME_STR_MAX];

    /* 2026-11-05T14:23:07.512+08:00 对应 epoch 毫秒 1793859787512
     * （用独立 Python 的 datetime 反算，不是手推） */
    const long long kEpoch = 1793859787512LL;
    bool ok = app_time_iso8601(kEpoch, 480, buf, sizeof(buf));
    CHECK(ok, "格式化应成功");
    CHECK(strcmp(buf, "2026-11-05T14:23:07.512+08:00") == 0,
          "东八区，实得 %s", buf);

    /* UTC（偏移 0）应带 Z 后缀 */
    ok = app_time_iso8601(kEpoch, 0, buf, sizeof(buf));
    CHECK(ok, "UTC 格式化应成功");
    CHECK(strcmp(buf, "2026-11-05T06:23:07.512Z") == 0, "UTC，实得 %s", buf);

    /* 西五区 */
    ok = app_time_iso8601(kEpoch, -300, buf, sizeof(buf));
    CHECK(ok, "西五区格式化应成功");
    CHECK(strcmp(buf, "2026-11-05T01:23:07.512-05:00") == 0, "西五区，实得 %s", buf);

    /* 毫秒补零：7 ms 应写 .007 不是 .7 */
    ok = app_time_iso8601(kEpoch - 512LL + 7LL, 0, buf, sizeof(buf));
    CHECK(ok && strcmp(buf, "2026-11-05T06:23:07.007Z") == 0, "毫秒补零，实得 %s", buf);

    /* 跨年边界：2027-01-01T00:00:00Z = 1798761600000 */
    ok = app_time_iso8601(1798761600000LL, 0, buf, sizeof(buf));
    CHECK(ok && strcmp(buf, "2027-01-01T00:00:00.000Z") == 0, "跨年，实得 %s", buf);

    /* 闰日：2024-02-29T12:00:00Z = 1709208000000 */
    ok = app_time_iso8601(1709208000000LL, 0, buf, sizeof(buf));
    CHECK(ok && strcmp(buf, "2024-02-29T12:00:00.000Z") == 0, "闰日，实得 %s", buf);

    /* 非闰年的 3 月 1 日：2023-03-01T00:00:00Z = 1677628800000 */
    ok = app_time_iso8601(1677628800000LL, 0, buf, sizeof(buf));
    CHECK(ok && strcmp(buf, "2023-03-01T00:00:00.000Z") == 0, "非闰年 3/1，实得 %s", buf);

    /* 缓冲太小应失败而不是溢出 */
    CHECK(!app_time_iso8601(0, 0, buf, 5), "缓冲太小应返回 false");

    /* 时间可信判定 */
    CHECK(!app_time_is_valid(0), "epoch 0 不可信");
    CHECK(!app_time_is_valid(1000000000000LL), "2001 年不可信");
    CHECK(app_time_is_valid(kEpoch), "2026 可信");
    CHECK(app_time_is_valid(1577836800000LL), "恰好 2020-01-01 可信");
    CHECK(!app_time_is_valid(1577836799999LL), "2020-01-01 前一毫秒不可信");
}

/* ---------------- [2] event/fall 载荷 ---------------- */

static void test_fall_json(void)
{
    printf("[2] event/fall JSON\n");

    app_envelope_t env;
    memset(&env, 0, sizeof(env));
    env.device_id = "bath01";
    env.event_id_num = 1234u;
    env.source = "stm32";
    env.sensor_type = "mmwave";
    env.timestamp = "2026-11-05T14:23:07.512+08:00";
    env.severity = "L3";
    env.stay_seconds = 0u;
    env.offline_replayed = false;

    app_fall_payload_t p;
    p.stage = "confirmed";
    p.t_radar_ms = 15000u;
    p.t_local_ms = 16200u;
    p.tx2_confirmed = true;

    char buf[512];
    size_t n = app_json_event(buf, sizeof(buf), APP_TOPIC_FALL, &env, &p);
    CHECK(n > 0u, "应生成 JSON");

    CHECK(has(buf, "\"device_id\":\"bath01\""), "含 device_id");
    CHECK(has(buf, "\"event_id\":\"bath01-00001234\""),
          "event_id 应为 bath01-00001234（8 位补零），实得片段 %s", buf);
    CHECK(has(buf, "\"source\":\"stm32\""), "含 source");
    CHECK(has(buf, "\"sensor_type\":\"mmwave\""), "含 sensor_type");
    CHECK(has(buf, "\"severity\":\"L3\""), "含 severity");
    CHECK(has(buf, "\"offline_replayed\":false"), "布尔应为 false 不是 0");
    CHECK(has(buf, "\"stage\":\"confirmed\""), "含 stage");
    CHECK(has(buf, "\"t_radar_ms\":15000"), "含 t_radar_ms");
    CHECK(has(buf, "\"t_local_ms\":16200"), "含 t_local_ms");
    CHECK(has(buf, "\"tx2_confirmed\":true"), "含 tx2_confirmed");
    CHECK(buf[0] == '{' && buf[n - 1u] == '}', "首尾应是花括号");
    CHECK(strlen(buf) == n, "返回长度与 strlen 一致");
    /* 一个多余的 '}' 就能让后端 JSON.parse 整条失败，而所有子串断言仍然通过 */
    CHECK(json_braces_ok(buf), "信封花括号必须配平（实得 %s）", buf);
}

/* ---------------- [3] event/stay 载荷 ---------------- */

static void test_stay_json(void)
{
    printf("[3] event/stay JSON\n");

    app_envelope_t env;
    memset(&env, 0, sizeof(env));
    env.device_id = "bath01";
    env.event_id_num = 99u;
    env.source = "stm32";
    env.sensor_type = "mmwave";
    env.timestamp = "2026-11-05T14:23:07.512+08:00";
    env.severity = "L2";
    env.stay_seconds = 180u;   /* 久滞事件这个字段才有意义 */

    app_stay_payload_t p;
    p.stage = "no_response";
    p.scene = "bath";
    p.stay_seconds = 180u;

    char buf[512];
    size_t n = app_json_event(buf, sizeof(buf), APP_TOPIC_STAY, &env, &p);
    CHECK(n > 0u, "应生成 JSON");
    CHECK(has(buf, "\"event_id\":\"bath01-00000099\""), "event_id 补零到 8 位");
    CHECK(has(buf, "\"stay_seconds\":180"), "信封含 stay_seconds");
    CHECK(has(buf, "\"stage\":\"no_response\""), "含 stage");
    CHECK(has(buf, "\"scene\":\"bath\""), "含 scene");
}

/* ---------------- [4] help / activity / environment ---------------- */

static void test_other_topics(void)
{
    printf("[4] help / activity / environment JSON\n");

    app_envelope_t env;
    memset(&env, 0, sizeof(env));
    env.device_id = "bath01";
    env.event_id_num = 7u;
    env.source = "esp32";
    env.sensor_type = "voice";
    env.timestamp = "2026-11-05T14:23:07.512+08:00";
    env.severity = "L3";

    char buf[512];

    /* help：中文不能转义成 \u，后端按 UTF-8 读 */
    app_help_payload_t hp;
    hp.phrase = "救命";
    hp.cancelled = false;
    size_t n = app_json_event(buf, sizeof(buf), APP_TOPIC_HELP, &env, &hp);
    CHECK(n > 0u && has(buf, "\"phrase\":\"救命\""), "含中文 phrase");
    CHECK(has(buf, "\"cancelled\":false"), "含 cancelled");

    /* activity */
    env.sensor_type = "pir";
    env.severity = "L1";
    app_activity_payload_t ap;
    ap.active_ms = 2500u;
    ap.pir_active = true;
    n = app_json_event(buf, sizeof(buf), APP_TOPIC_ACTIVITY, &env, &ap);
    CHECK(n > 0u && has(buf, "\"active_ms\":2500"), "含 active_ms");
    CHECK(has(buf, "\"pir_active\":true"), "含 pir_active");

    /* environment */
    env.sensor_type = "mq2";
    env.severity = "L2";
    app_env_payload_t ep;
    ep.channel = "mq2";
    ep.raw_adc = 412u;
    ep.over_threshold = false;
    n = app_json_event(buf, sizeof(buf), APP_TOPIC_ENVIRONMENT, &env, &ep);
    CHECK(n > 0u && has(buf, "\"channel\":\"mq2\""), "含 channel");
    CHECK(has(buf, "\"raw_adc\":412"), "含 raw_adc");
    CHECK(has(buf, "\"over_threshold\":false"), "含 over_threshold");
}

/* ---------------- [5] state 消息 ---------------- */

static void test_state_json(void)
{
    printf("[5] state JSON（Retain 主题）\n");

    app_state_t st;
    memset(&st, 0, sizeof(st));
    st.device_id = "bath01";
    st.online = true;
    st.ts = "2026-11-05T14:23:07.512+08:00";
    st.radar_present = true;
    st.radar_height_m = 1.94f;
    st.radar_link_ok = true;
    st.pir_active = false;
    st.mq2_raw = 412u;
    st.mq2_over = false;
    st.mq4_raw = 388u;
    st.mq4_over = false;
    st.voice_ok = true;
    st.link_stm32 = true;
    st.alarm_level = "none";
    st.fw_esp32 = "0.1.0";
    st.fw_stm32 = "0.1.0";
    st.cache_overflow = false;

    char buf[768];
    size_t n = app_json_state(buf, sizeof(buf), &st);
    CHECK(n > 0u, "应生成 state JSON");
    CHECK(json_braces_ok(buf), "state 花括号必须配平（实得 %s）", buf);

    CHECK(has(buf, "\"device_id\":\"bath01\""), "含 device_id");
    CHECK(has(buf, "\"online\":true"), "含 online");
    CHECK(has(buf, "\"radar\":{\"present\":true"), "含 radar 对象");
    CHECK(has(buf, "\"height_m\":1.94"), "高度两位小数，实得片段 %s", buf);
    CHECK(has(buf, "\"link_ok\":true"), "radar.link_ok");
    CHECK(has(buf, "\"mq2\":{\"raw\":412,\"over\":false}"), "mq2 对象");
    CHECK(has(buf, "\"mq4\":{\"raw\":388,\"over\":false}"), "mq4 对象");
    CHECK(has(buf, "\"voice_ok\":true"), "含 voice_ok");
    CHECK(has(buf, "\"link_stm32\":true"), "含 link_stm32（诊断用）");
    CHECK(has(buf, "\"alarm_level\":\"none\""), "含 alarm_level");
    CHECK(has(buf, "\"fw\":{\"esp32\":\"0.1.0\",\"stm32\":\"0.1.0\"}"), "含 fw");
    CHECK(has(buf, "\"cache_overflow\":false"), "含缓存溢出标志");
    CHECK(buf[0] == '{' && buf[n - 1u] == '}', "首尾花括号");

    /* 缓存溢出时必须上报 true，否则丢事件没人知道 */
    st.cache_overflow = true;
    n = app_json_state(buf, sizeof(buf), &st);
    CHECK(n > 0u && has(buf, "\"cache_overflow\":true"), "溢出时标志应为 true");
    CHECK(json_braces_ok(buf), "state 花括号必须配平（实得 %s）", buf);

    /* 断链状态 */
    st.link_stm32 = false;
    st.cache_overflow = false;
    n = app_json_state(buf, sizeof(buf), &st);
    CHECK(n > 0u && has(buf, "\"link_stm32\":false"), "断链时 link_stm32=false");
}

/* ---------------- [6] LWT 载荷 ---------------- */

static void test_lwt_json(void)
{
    printf("[6] LWT 载荷\n");

    char buf[256];
    size_t n = app_json_lwt(buf, sizeof(buf), "bath01",
                            "2026-11-05T14:23:07.512+08:00");
    CHECK(n > 0u, "应生成 LWT JSON");
    CHECK(json_braces_ok(buf), "LWT 花括号必须配平（实得 %s）", buf);
    CHECK(has(buf, "\"device_id\":\"bath01\""), "含 device_id");
    CHECK(has(buf, "\"online\":false"), "LWT 的 online 必须为 false");
    CHECK(has(buf, "\"reason\":\"lwt\""), "含 reason=lwt");
    CHECK(has(buf, "\"ts\":"), "含 ts");
}

/* ---------------- [7] 主题拼装 ---------------- */

static void test_topics(void)
{
    printf("[7] MQTT 主题拼装\n");

    char buf[128];

    CHECK(strcmp(app_topic_suffix(APP_TOPIC_FALL), "event/fall") == 0, "fall 后缀");
    CHECK(strcmp(app_topic_suffix(APP_TOPIC_STAY), "event/stay") == 0, "stay 后缀");
    CHECK(strcmp(app_topic_suffix(APP_TOPIC_HELP), "event/help") == 0, "help 后缀");
    CHECK(strcmp(app_topic_suffix(APP_TOPIC_ACTIVITY), "event/activity") == 0, "activity 后缀");
    CHECK(strcmp(app_topic_suffix(APP_TOPIC_ENVIRONMENT), "event/environment") == 0,
          "environment 后缀");

    size_t n = app_topic_build(buf, sizeof(buf), "bath01", "event/fall");
    CHECK(n > 0u && strcmp(buf, "elder/bath01/event/fall") == 0,
          "拼出 elder/bath01/event/fall，实得 %s", buf);

    n = app_topic_build(buf, sizeof(buf), "bath01", "state");
    CHECK(n > 0u && strcmp(buf, "elder/bath01/state") == 0, "state 主题，实得 %s", buf);

    n = app_topic_build(buf, sizeof(buf), "bath01", "ack");
    CHECK(n > 0u && strcmp(buf, "elder/bath01/ack") == 0, "ack 主题，实得 %s", buf);

    /* 缓冲不足应失败 */
    CHECK(app_topic_build(buf, 8, "bath01", "state") == 0u, "缓冲不足返回 0");
}

/* ---------------- [8] 枚举映射 ---------------- */

static void test_enums(void)
{
    printf("[8] 枚举到字符串的映射\n");

    CHECK(strcmp(app_fall_stage_str(1), "candidate") == 0, "1 -> candidate");
    CHECK(strcmp(app_fall_stage_str(2), "local_alarm") == 0, "2 -> local_alarm");
    CHECK(strcmp(app_fall_stage_str(3), "confirmed") == 0, "3 -> confirmed");
    CHECK(strcmp(app_fall_stage_str(4), "cancelled") == 0, "4 -> cancelled");

    CHECK(strcmp(app_stay_stage_str(1), "watch") == 0, "1 -> watch");
    CHECK(strcmp(app_stay_stage_str(2), "warning") == 0, "2 -> warning");
    CHECK(strcmp(app_stay_stage_str(3), "no_response") == 0, "3 -> no_response");

    CHECK(strcmp(app_stay_scene_str(1), "bath") == 0, "1 -> bath");
    CHECK(strcmp(app_stay_scene_str(2), "bedroom") == 0, "2 -> bedroom");

    CHECK(strcmp(app_help_phrase_str(1), "救命") == 0, "1 -> 救命");
    CHECK(strcmp(app_help_phrase_str(2), "帮帮我") == 0, "2 -> 帮帮我");
    CHECK(strcmp(app_help_phrase_str(3), "我没事") == 0, "3 -> 我没事");

    CHECK(strcmp(app_severity_str(1), "L1") == 0, "1 -> L1");
    CHECK(strcmp(app_severity_str(2), "L2") == 0, "2 -> L2");
    CHECK(strcmp(app_severity_str(3), "L3") == 0, "3 -> L3");
}

/* ---------------- [9] 缓冲区不足与空指针 ---------------- */

static void test_robustness(void)
{
    printf("[9] 缓冲不足与空指针\n");

    app_envelope_t env;
    memset(&env, 0, sizeof(env));
    env.device_id = "bath01";
    env.event_id_num = 1u;
    env.source = "stm32";
    env.sensor_type = "mmwave";
    env.timestamp = "2026-11-05T14:23:07.512+08:00";
    env.severity = "L3";

    app_fall_payload_t p;
    p.stage = "confirmed";
    p.t_radar_ms = 1u;
    p.t_local_ms = 2u;
    p.tx2_confirmed = false;

    char small[16];
    CHECK(app_json_event(small, sizeof(small), APP_TOPIC_FALL, &env, &p) == 0u,
          "缓冲不足应返回 0 而不是截断");

    char buf[512];
    CHECK(app_json_event(buf, sizeof(buf), APP_TOPIC_FALL, NULL, &p) == 0u,
          "env 为 NULL 返回 0");
    CHECK(app_json_event(NULL, 512, APP_TOPIC_FALL, &env, &p) == 0u,
          "out 为 NULL 返回 0");

    app_envelope_t bad = env;
    bad.timestamp = NULL;
    CHECK(app_json_event(buf, sizeof(buf), APP_TOPIC_FALL, &bad, &p) == 0u,
          "timestamp 为 NULL 返回 0");

    CHECK(app_json_state(buf, sizeof(buf), NULL) == 0u, "state 为 NULL 返回 0");
    CHECK(app_json_lwt(buf, sizeof(buf), NULL, "x") == 0u, "device_id 为 NULL 返回 0");
}

int main(void)
{
    printf("=== 链路 C 纯逻辑（时间 + JSON）单测 ===\n");
    test_time();
    test_fall_json();
    test_stay_json();
    test_other_topics();
    test_state_json();
    test_lwt_json();
    test_topics();
    test_enums();
    test_robustness();
    printf("=== 通过 %u 项，失败 %u 项 ===\n", g_pass, g_fail);
    return (g_fail == 0u) ? 0 : 1;
}