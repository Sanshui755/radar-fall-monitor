/**
 * 链路 C 的 JSON 载荷构造实现（纯逻辑，见头文件说明）。
 *
 * 线程/任务上下文：只在主循环调用（uplink.c / main.c），无并发。
 * 枚举到字符串的映射对未知值一律落到首档（candidate/watch/bath/救命/L1）：
 * 宁可给后端一个语义偏低的合法值，也不产出 "unknown" 之类
 * 后端 schema 校验不认识的字符串导致整条事件被拒。
 */

#include "app_json.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

/** 把 bool 写成 true/false（不是 1/0，后端按 JSON 布尔解析）。*/
static const char *bstr(bool v)
{
    return v ? "true" : "false";
}

/**
 * 安全追加：返回写入后的长度，超容量则返回 cap（表示失败）。
 * 用 snprintf 保证不会溢出。
 */
static size_t append(char *out, size_t cap, size_t pos, const char *fmt, ...)
{
    if (pos >= cap) {
        return cap;
    }
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(out + pos, cap - pos, fmt, ap);
    va_end(ap);
    if (n < 0) {
        return cap;
    }
    size_t add = (size_t)n;
    if (add >= cap - pos) {
        return cap;   /* 截断：视为失败 */
    }
    return pos + add;
}

const char *app_fall_stage_str(uint8_t stage)
{
    switch (stage) {
    case 1: return "candidate";
    case 2: return "local_alarm";
    case 3: return "confirmed";
    case 4: return "cancelled";
    default: return "candidate";
    }
}

const char *app_stay_stage_str(uint8_t stage)
{
    switch (stage) {
    case 1: return "watch";
    case 2: return "warning";
    case 3: return "no_response";
    default: return "watch";
    }
}

const char *app_stay_scene_str(uint8_t scene)
{
    switch (scene) {
    case 1: return "bath";
    case 2: return "bedroom";
    default: return "bath";
    }
}

const char *app_help_phrase_str(uint8_t phrase)
{
    switch (phrase) {
    case 1: return "救命";
    case 2: return "帮帮我";
    case 3: return "我没事";
    default: return "救命";
    }
}

const char *app_severity_str(uint8_t severity)
{
    switch (severity) {
    case 1: return "L1";
    case 2: return "L2";
    case 3: return "L3";
    default: return "L1";
    }
}

const char *app_topic_suffix(app_event_topic_t topic)
{
    switch (topic) {
    case APP_TOPIC_FALL:        return "event/fall";
    case APP_TOPIC_STAY:        return "event/stay";
    case APP_TOPIC_HELP:        return "event/help";
    case APP_TOPIC_ACTIVITY:    return "event/activity";
    case APP_TOPIC_ENVIRONMENT: return "event/environment";
    default:                    return "event/activity";
    }
}

size_t app_topic_build(char *out, size_t cap, const char *device_id,
                       const char *suffix)
{
    if (out == NULL || device_id == NULL || suffix == NULL) {
        return 0u;
    }
    int n = snprintf(out, cap, "elder/%s/%s", device_id, suffix);
    if (n < 0 || (size_t)n >= cap) {
        return 0u;
    }
    return (size_t)n;
}

/**
 * payload 对象本身（形如 {"stage":"…"}），**不含** "payload": 键。
 *
 * 这样同一份产出既可作为信封的一个字段（app_json_event），
 * 也可原样存进缓存记录（cache_rec_t.payload），补传时再拼回信封。
 */
static size_t write_payload(char *out, size_t cap, size_t pos,
                            app_event_topic_t topic, const void *payload)
{
    pos = append(out, cap, pos, "{");
    if (pos >= cap) {
        return cap;
    }

    switch (topic) {
    case APP_TOPIC_FALL: {
        const app_fall_payload_t *p = (const app_fall_payload_t *)payload;
        pos = append(out, cap, pos,
                     "\"stage\":\"%s\",\"t_radar_ms\":%u,"
                     "\"t_local_ms\":%u,\"tx2_confirmed\":%s",
                     p->stage, (unsigned)p->t_radar_ms,
                     (unsigned)p->t_local_ms, bstr(p->tx2_confirmed));
        break;
    }
    case APP_TOPIC_STAY: {
        const app_stay_payload_t *p = (const app_stay_payload_t *)payload;
        pos = append(out, cap, pos,
                     "\"stage\":\"%s\",\"scene\":\"%s\","
                     "\"stay_seconds\":%u",
                     p->stage, p->scene, (unsigned)p->stay_seconds);
        break;
    }
    case APP_TOPIC_HELP: {
        const app_help_payload_t *p = (const app_help_payload_t *)payload;
        pos = append(out, cap, pos, "\"phrase\":\"%s\",\"cancelled\":%s",
                     p->phrase, bstr(p->cancelled));
        break;
    }
    case APP_TOPIC_ACTIVITY: {
        const app_activity_payload_t *p = (const app_activity_payload_t *)payload;
        pos = append(out, cap, pos, "\"active_ms\":%u,\"pir_active\":%s",
                     (unsigned)p->active_ms, bstr(p->pir_active));
        break;
    }
    case APP_TOPIC_ENVIRONMENT: {
        const app_env_payload_t *p = (const app_env_payload_t *)payload;
        pos = append(out, cap, pos,
                     "\"channel\":\"%s\",\"raw_adc\":%u,"
                     "\"over_threshold\":%s",
                     p->channel, (unsigned)p->raw_adc,
                     bstr(p->over_threshold));
        break;
    }
    default:
        return cap;
    }

    if (pos >= cap) {
        return cap;
    }
    /*
     * Only the payload object is closed here. The envelope's closing brace
     * belongs to the caller (app_json_event / app_json_event_raw), because
     * app_json_payload is also used to store the payload text in a cache
     * record, where no envelope exists at all. An extra brace here made every
     * event body end with "}}}" and MQTT ingest rejected it as invalid JSON.
     */
    return append(out, cap, pos, "}");
}

/** 信封前半段（到 payload 之前，末尾已带逗号）。失败返回 cap。*/
static size_t write_envelope_head(char *out, size_t cap,
                                  const app_envelope_t *env)
{
    size_t pos = 0u;
    pos = append(out, cap, pos, "{\"device_id\":\"%s\",", env->device_id);
    if (pos >= cap) {
        return cap;
    }

    /* event_id = {device_id}-{8 位十进制}（§5.1） */
    pos = append(out, cap, pos, "\"event_id\":\"%s-%08lu\",",
                 env->device_id, (unsigned long)env->event_id_num);
    if (pos >= cap) {
        return cap;
    }

    pos = append(out, cap, pos,
                 "\"source\":\"%s\",\"sensor_type\":\"%s\","
                 "\"timestamp\":\"%s\",\"severity\":\"%s\","
                 "\"stay_seconds\":%u,\"offline_replayed\":%s,",
                 env->source, env->sensor_type, env->timestamp, env->severity,
                 (unsigned)env->stay_seconds, bstr(env->offline_replayed));
    return pos;
}

size_t app_json_payload(char *out, size_t cap, app_event_topic_t topic,
                        const void *payload)
{
    if (out == NULL || cap == 0u || payload == NULL) {
        return 0u;
    }
    size_t pos = write_payload(out, cap, 0u, topic, payload);
    return (pos >= cap) ? 0u : pos;
}

size_t app_json_event_raw(char *out, size_t cap, const app_envelope_t *env,
                          const char *payload_json, size_t payload_len)
{
    if (out == NULL || env == NULL || env->device_id == NULL || cap == 0u) {
        return 0u;
    }
    if (env->source == NULL || env->sensor_type == NULL ||
        env->timestamp == NULL || env->severity == NULL) {
        return 0u;
    }
    if (payload_json == NULL || payload_len == 0u) {
        return 0u;
    }

    size_t pos = write_envelope_head(out, cap, env);
    if (pos >= cap) {
        return 0u;
    }
    pos = append(out, cap, pos, "\"payload\":%.*s}",
                 (int)payload_len, payload_json);
    return (pos >= cap) ? 0u : pos;
}

size_t app_json_event(char *out, size_t cap, app_event_topic_t topic,
                      const app_envelope_t *env, const void *payload)
{
    if (out == NULL || env == NULL || env->device_id == NULL || cap == 0u) {
        return 0u;
    }
    if (env->source == NULL || env->sensor_type == NULL ||
        env->timestamp == NULL || env->severity == NULL) {
        return 0u;
    }

    size_t pos = write_envelope_head(out, cap, env);
    if (pos >= cap) {
        return 0u;
    }

    pos = append(out, cap, pos, "\"payload\":");
    if (pos >= cap) {
        return 0u;
    }
    pos = write_payload(out, cap, pos, topic, payload);
    if (pos >= cap) {
        return 0u;
    }

    pos = append(out, cap, pos, "}");
    return (pos >= cap) ? 0u : pos;
}

size_t app_json_state(char *out, size_t cap, const app_state_t *st)
{
    if (out == NULL || st == NULL || st->device_id == NULL ||
        st->ts == NULL || st->alarm_level == NULL ||
        st->fw_esp32 == NULL || st->fw_stm32 == NULL || cap == 0u) {
        return 0u;
    }

    size_t pos = 0u;
    pos = append(out, cap, pos,
                 "{\"device_id\":\"%s\",\"online\":%s,\"ts\":\"%s\",",
                 st->device_id, bstr(st->online), st->ts);
    if (pos >= cap) {
        return 0u;
    }

    /* height 用 %.2f：传感器精度到厘米，多余的位是噪声 */
    pos = append(out, cap, pos,
                 "\"radar\":{\"present\":%s,\"height_m\":%.2f,"
                 "\"link_ok\":%s},",
                 bstr(st->radar_present), (double)st->radar_height_m,
                 bstr(st->radar_link_ok));
    if (pos >= cap) {
        return 0u;
    }

    pos = append(out, cap, pos, "\"pir_active\":%s,", bstr(st->pir_active));
    if (pos >= cap) {
        return 0u;
    }

    pos = append(out, cap, pos, "\"mq2\":{\"raw\":%u,\"over\":%s},",
                 (unsigned)st->mq2_raw, bstr(st->mq2_over));
    if (pos >= cap) {
        return 0u;
    }

    pos = append(out, cap, pos, "\"mq4\":{\"raw\":%u,\"over\":%s},",
                 (unsigned)st->mq4_raw, bstr(st->mq4_over));
    if (pos >= cap) {
        return 0u;
    }

    pos = append(out, cap, pos,
                 "\"voice_ok\":%s,\"link_stm32\":%s,\"alarm_level\":\"%s\","
                 "\"fw\":{\"esp32\":\"%s\",\"stm32\":\"%s\"},",
                 bstr(st->voice_ok), bstr(st->link_stm32), st->alarm_level,
                 st->fw_esp32, st->fw_stm32);
    if (pos >= cap) {
        return 0u;
    }

    /* §6：缓存溢出标志必须在 state 里上报，否则「事件悄悄丢了」没人知道 */
    pos = append(out, cap, pos, "\"cache_overflow\":%s}", bstr(st->cache_overflow));
    return (pos >= cap) ? 0u : pos;
}

size_t app_json_lwt(char *out, size_t cap, const char *device_id, const char *ts)
{
    if (out == NULL || device_id == NULL || ts == NULL || cap == 0u) {
        return 0u;
    }
    int n = snprintf(out, cap,
                     "{\"device_id\":\"%s\",\"online\":false,"
                     "\"reason\":\"lwt\",\"ts\":\"%s\"}",
                     device_id, ts);
    if (n < 0 || (size_t)n >= cap) {
        return 0u;
    }
    return (size_t)n;
}