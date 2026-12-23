/**
 * 上行编排实现
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §4 / §6
 *
 * 线程/任务上下文：全部在主循环调用（main.c），接收任务不触本模块——
 * Flash 写（cache_append）与 MQTT 发布都绝不能出现在 STM32 只等 200 ms
 * 的确认路径上（README §链路 C 行为约定「断网不阻塞传感器」）。
 * 补传限速也由调用方控制：main.c 以 REPLAY_INTERVAL_MS=200 ms 节拍调
 * uplink_pump_replay，一次最多推一条——不限速会是 50 条/秒的 QoS1 发布，
 * 瞬间塞满 Broker 的 inflight 窗口，反而拖慢补传（README 同节）。
 */
#include "uplink.h"

#include <stdio.h>
#include <string.h>

#include "app_time.h"

/*
 * 主机单测（gcc + MinGW）没有 ESP-IDF 的 esp_log.h 与 sdkconfig.h。
 * 本模块的其他依赖（app_json / cache_store / event_id / app_time）都是纯逻辑、
 * 不打日志，所以这里只在测试构建时把日志宏与配置项替换成等价物，
 * 固件构建路径完全不变。
 */
#ifdef UPLINK_HOST_TEST
#include <stdio.h>
#define ESP_LOGI(tag, fmt, ...) ((void)(tag), (void)printf("I " fmt "\n", ##__VA_ARGS__))
#define ESP_LOGW(tag, fmt, ...) ((void)(tag), (void)printf("W " fmt "\n", ##__VA_ARGS__))
#define ESP_LOGE(tag, fmt, ...) ((void)(tag), (void)printf("E " fmt "\n", ##__VA_ARGS__))
#ifndef CONFIG_ELDER_DEVICE_ID
#define CONFIG_ELDER_DEVICE_ID "bath01"
#endif
#ifndef CONFIG_ELDER_TZ_OFFSET_MIN
#define CONFIG_ELDER_TZ_OFFSET_MIN 480
#endif
#else
#include "esp_log.h"
#include "sdkconfig.h"
#endif

static const char *TAG = "uplink";

/** 事件时间戳缓冲 */
#define UPLINK_TS_MAX 40

/**
 * 把 cache_rec_t 拼成完整的 MQTT 载荷（信封 + payload）。
 *
 * @param replay true 表示这是补传，offline_replayed 必须写 true
 */
static bool build_event(uplink_t *u, const cache_rec_t *rec, bool replay,
                        char *out, unsigned cap, unsigned *len_out)
{
    app_envelope_t env;
    memset(&env, 0, sizeof(env));
    env.device_id = CONFIG_ELDER_DEVICE_ID;
    env.event_id_num = rec->event_id_num;
    env.source = cache_source_str(rec->source);
    env.sensor_type = cache_sensor_str(rec->sensor);
    env.severity = app_severity_str(rec->severity);
    env.stay_seconds = rec->stay_seconds;
    env.offline_replayed = replay;

    /* timestamp：优先用记录里的时刻；若系统时间未校准，
     * 用占位串而不是编造一个看起来合理的时间
     * （docs §6：无网时后端以接收时刻为准并保留设备原始 timestamp 供比对）。 */
    char ts[UPLINK_TS_MAX];
    int tz = CONFIG_ELDER_TZ_OFFSET_MIN;
    if (!u->port.time_valid(u->port.ctx) || !app_time_is_valid(rec->ts_epoch_ms)) {
        strncpy(ts, APP_TIME_INVALID_ISO, sizeof(ts) - 1u);
        ts[sizeof(ts) - 1u] = '\0';
    } else if (!app_time_iso8601(rec->ts_epoch_ms, tz, ts, sizeof(ts))) {
        strncpy(ts, APP_TIME_INVALID_ISO, sizeof(ts) - 1u);
        ts[sizeof(ts) - 1u] = '\0';
    }
    env.timestamp = ts;

    /* 关键：rec->payload 是**已经拼好的 JSON 对象文本**（cache_store 里存的就是它），
     * 不是 app_fall_payload_t 之类的结构体。若把它当结构体传给 app_json_event，
     * 会按结构体布局去读字符串字节，拼出垃圾字段。
     * 所以补传路径必须走 app_json_event_raw。 */
    if (rec->payload_len == 0u) {
        return false;
    }
    size_t n = app_json_event_raw(out, (size_t)cap, &env,
                                  (const char *)rec->payload,
                                  (size_t)rec->payload_len);
    if (n == 0u) {
        return false;
    }
    *len_out = (unsigned)n;
    return true;
}

/** 拼出 elder/{device_id}/{suffix} */
static bool build_topic(uplink_t *u, const char *suffix, char *out, unsigned cap)
{
    (void)u;
    return app_topic_build(out, (size_t)cap, CONFIG_ELDER_DEVICE_ID, suffix);
}

/** 真正发布一条事件。成功则推进缓存。*/
static bool publish_event(uplink_t *u, const cache_rec_t *rec, bool replay)
{
    unsigned len = 0u;
    if (!build_event(u, rec, replay, u->buf, sizeof(u->buf), &len)) {
        ESP_LOGW(TAG, "载荷拼装失败（topic=%u, id=%lu）",
                 (unsigned)rec->topic, (unsigned long)rec->event_id_num);
        return false;
    }
    char topic[96];
    const char *suffix = app_topic_suffix((app_event_topic_t)rec->topic);
    if (suffix == NULL || !build_topic(u, suffix, topic, sizeof(topic))) {
        return false;
    }
    /* 事件主题一律 QoS1 不 Retain（docs §4.2） */
    return u->port.publish(u->port.ctx, topic, u->buf, len, false);
}

/** 把结构化 payload 拼进 rec 再上报。所有便捷入口共用。*/
static bool event_with_payload(uplink_t *u, cache_rec_t *rec,
                               app_event_topic_t topic, const void *payload)
{
    size_t n = app_json_payload((char *)rec->payload, sizeof(rec->payload),
                                topic, payload);
    if (n == 0u) {
        ESP_LOGE(TAG, "payload 拼装失败（topic=%d）", (int)topic);
        return false;
    }
    rec->topic = (uint8_t)topic;
    rec->payload_len = (uint16_t)n;
    return uplink_event(u, rec);
}

bool uplink_event_fall(uplink_t *u, const app_fall_payload_t *p,
                       int64_t ts_epoch_ms, uint8_t severity, uint8_t source)
{
    if (u == NULL || p == NULL) {
        return false;
    }
    cache_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.sensor = CACHE_SENSOR_MMWAVE;
    rec.source = source;
    rec.severity = severity;
    rec.ts_epoch_ms = ts_epoch_ms;
    rec.stay_seconds = 0u;
    return event_with_payload(u, &rec, APP_TOPIC_FALL, p);
}

bool uplink_event_stay(uplink_t *u, const app_stay_payload_t *p,
                       int64_t ts_epoch_ms, uint8_t severity, uint8_t source)
{
    if (u == NULL || p == NULL) {
        return false;
    }
    cache_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.sensor = CACHE_SENSOR_MMWAVE;
    rec.source = source;
    rec.severity = severity;
    rec.ts_epoch_ms = ts_epoch_ms;
    rec.stay_seconds = p->stay_seconds;
    return event_with_payload(u, &rec, APP_TOPIC_STAY, p);
}

bool uplink_event_help(uplink_t *u, const app_help_payload_t *p,
                       int64_t ts_epoch_ms, uint8_t severity, uint8_t source)
{
    if (u == NULL || p == NULL) {
        return false;
    }
    cache_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.sensor = CACHE_SENSOR_VOICE;
    rec.source = source;
    rec.severity = severity;
    rec.ts_epoch_ms = ts_epoch_ms;
    return event_with_payload(u, &rec, APP_TOPIC_HELP, p);
}

bool uplink_event_activity(uplink_t *u, const app_activity_payload_t *p,
                           int64_t ts_epoch_ms, uint8_t severity, uint8_t source)
{
    if (u == NULL || p == NULL) {
        return false;
    }
    cache_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.sensor = CACHE_SENSOR_PIR;
    rec.source = source;
    rec.severity = severity;
    rec.ts_epoch_ms = ts_epoch_ms;
    return event_with_payload(u, &rec, APP_TOPIC_ACTIVITY, p);
}

bool uplink_event_environment(uplink_t *u, const app_env_payload_t *p,
                              int64_t ts_epoch_ms, uint8_t severity, uint8_t source)
{
    if (u == NULL || p == NULL) {
        return false;
    }
    cache_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    /* MQ-2 与 MQ-4 共用 event/environment，靠 channel 区分 */
    rec.sensor = (p->channel != NULL && p->channel[2] == '4')
                     ? CACHE_SENSOR_MQ4 : CACHE_SENSOR_MQ2;
    rec.source = source;
    rec.severity = severity;
    rec.ts_epoch_ms = ts_epoch_ms;
    return event_with_payload(u, &rec, APP_TOPIC_ENVIRONMENT, p);
}

void uplink_init(uplink_t *u, const uplink_port_t *port, event_id_t *eid, cache_t *cache)
{
    if (u == NULL) {
        return;
    }
    memset(u, 0, sizeof(*u));
    if (port != NULL) {
        u->port = *port;
    }
    u->eid = eid;
    u->cache = cache;
}

bool uplink_event(uplink_t *u, cache_rec_t *rec)
{
    if (u == NULL || rec == NULL) {
        return false;
    }

    /* event_id 只在这里分配一次。入缓存后补传复用同一个号，
     * 绝不在补传时重排（§6：按 event_id 递增补传）。 */
    if (u->eid == NULL) {
        return false;
    }
    rec->event_id_num = event_id_next(u->eid);

    /* 时间戳由调用方在采集时刻填入（rec->ts_epoch_ms）。
     * 本层绝不改写它——改写会抹掉「事件真正发生的时刻」，
     * 而 §6 要求补传时保留设备原始 timestamp 供后端比对。
     * 时间不可信由 build_event 用占位串表达。 */

    bool online = (u->port.is_online != NULL) && u->port.is_online(u->port.ctx);

    if (online) {
        if (publish_event(u, rec, false)) {
            u->stats.sent_live++;
            return true;
        }
        u->stats.publish_fail++;
        ESP_LOGW(TAG, "在线发送失败，转缓存（id=%lu）", (unsigned long)rec->event_id_num);
    }

    if (u->cache == NULL) {
        /* 降级：没有缓存介质，只能丢掉。统计里体现，state 里带 cache_overflow。 */
        ESP_LOGW(TAG, "无缓存介质，事件丢弃（id=%lu）", (unsigned long)rec->event_id_num);
        return false;
    }

    if (!cache_append(u->cache, rec)) {
        ESP_LOGE(TAG, "入缓存失败（id=%lu）", (unsigned long)rec->event_id_num);
        return false;
    }
    u->stats.cached++;
    return true;
}

bool uplink_state(uplink_t *u, const app_state_t *st)
{
    if (u == NULL || st == NULL) {
        return false;
    }
    size_t n = app_json_state(u->buf, sizeof(u->buf), st);
    if (n == 0u) {
        return false;
    }
    char topic[96];
    if (!build_topic(u, APP_TOPIC_SUFFIX_STATE, topic, sizeof(topic))) {
        return false;
    }
    /* state 必须 Retain：新订阅者要能立刻拿到当前状态（docs §4.2） */
    if (!u->port.publish(u->port.ctx, topic, u->buf, (uint32_t)n, true)) {
        return false;
    }
    u->stats.state_pubs++;
    return true;
}

void uplink_on_connected(uplink_t *u)
{
    if (u == NULL) {
        return;
    }
    u->replaying = (u->cache != NULL) && (cache_count(u->cache) > 0u);
    u->replay_ok_run = 0u;
    if (u->replaying) {
        ESP_LOGI(TAG, "开始补传 %u 条缓存事件", (unsigned)cache_count(u->cache));
    }
}

bool uplink_pump_replay(uplink_t *u)
{
    if (u == NULL || u->cache == NULL) {
        return false;
    }
    if (!u->replaying) {
        /* 空闲时若缓存非空（例如断网期间攒下的），自动进入补传 */
        if (cache_count(u->cache) == 0u) {
            return false;
        }
        u->replaying = true;
    }
    if (!u->port.is_online(u->port.ctx)) {
        /* 中途断网：停止本轮，保留缓存 */
        u->replaying = false;
        return false;
    }
    if (cache_count(u->cache) == 0u) {
        u->replaying = false;
        ESP_LOGI(TAG, "补传完成，共 %u 条", (unsigned)u->stats.replayed);
        return false;
    }

    /* 取最旧的一条（cache_get(0) 即 head 位置，天然按 event_id 递增） */
    cache_rec_t rec;
    if (!cache_get(u->cache, 0u, &rec)) {
        ESP_LOGE(TAG, "读取最旧缓存失败");
        u->replaying = false;
        return false;
    }

    if (!publish_event(u, &rec, true)) {
        u->stats.replay_fail++;
        u->replay_ok_run = 0u;
        /* 发送失败：不删缓存，等下一轮。连续失败要退避，避免刷屏。 */
        u->replaying = false;
        return false;
    }

    /* 只有发布成功后才删。顺序反了会在发送失败时永久丢事件。 */
    if (!cache_drop_oldest(u->cache)) {
        ESP_LOGE(TAG, "补传成功但删除缓存失败");
    }
    u->stats.replayed++;
    u->replay_ok_run++;

    if (cache_count(u->cache) == 0u) {
        u->replaying = false;
        ESP_LOGI(TAG, "补传完成，共 %u 条", (unsigned)u->stats.replayed);
    }
    return true;
}

void uplink_on_ack(uplink_t *u)
{
    if (u == NULL) {
        return;
    }
    u->stats.acks++;
}

void uplink_get_stats(const uplink_t *u, uplink_stats_t *out)
{
    if (u == NULL || out == NULL) {
        return;
    }
    *out = u->stats;
}

bool uplink_take_overflow(uplink_t *u)
{
    if (u == NULL || u->cache == NULL) {
        return false;
    }
    return cache_take_overflow(u->cache);
}
