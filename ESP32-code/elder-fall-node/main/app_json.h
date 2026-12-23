/**
 * 链路 C 的 JSON 载荷构造（纯逻辑，不依赖 MQTT/cJSON）
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §5
 *   §5.1 事件信封（主题 1-5 共用）
 *   §5.2 状态消息（主题 6）
 *
 * 为什么手写 JSON 而不用 cJSON：
 *   1. 字段固定、结构扁平，手写可控且零分配（不依赖堆，失败路径简单）
 *   2. 便于主机单测：输出是确定的字节串，可逐字段断言
 *   3. 避免 cJSON 的数字格式化把 1.94 打成 1.9400000001
 */
#ifndef APP_JSON_H
#define APP_JSON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32_app.h"

/** 事件主题（§4 的 1-5 条）。*/
typedef enum {
    APP_TOPIC_FALL = 0,
    APP_TOPIC_STAY,
    APP_TOPIC_HELP,
    APP_TOPIC_ACTIVITY,
    APP_TOPIC_ENVIRONMENT,
} app_event_topic_t;

/** 事件信封（§5.1）。*/
typedef struct {
    const char *device_id;
    uint32_t event_id_num;      /**< 8 位十进制序号，与 device_id 拼成 event_id */
    const char *source;         /**< "stm32" / "esp32" */
    const char *sensor_type;    /**< mmwave / pir / mq2 / mq4 / voice */
    const char *timestamp;      /**< ISO 8601 带时区；不可信时传 APP_TIME_INVALID_ISO */
    const char *severity;       /**< L1 / L2 / L3 */
    uint32_t stay_seconds;      /**< 仅 event/stay 有意义 */
    bool offline_replayed;
} app_envelope_t;

/** event/fall 的 payload。*/
typedef struct {
    const char *stage;          /**< candidate/local_alarm/confirmed/cancelled */
    uint32_t t_radar_ms;
    uint32_t t_local_ms;
    bool tx2_confirmed;
} app_fall_payload_t;

/** event/stay 的 payload。*/
typedef struct {
    const char *stage;          /**< watch/warning/no_response */
    const char *scene;          /**< bath/bedroom */
    uint32_t stay_seconds;
} app_stay_payload_t;

/** event/help 的 payload。*/
typedef struct {
    const char *phrase;         /**< 救命/帮帮我/我没事 */
    bool cancelled;
} app_help_payload_t;

/** event/activity 的 payload。*/
typedef struct {
    uint32_t active_ms;
    bool pir_active;
} app_activity_payload_t;

/** event/environment 的 payload。*/
typedef struct {
    const char *channel;        /**< mq2 / mq4 */
    uint16_t raw_adc;
    bool over_threshold;
} app_env_payload_t;

/** 状态消息（§5.2）。*/
typedef struct {
    const char *device_id;
    bool online;
    const char *ts;
    bool radar_present;
    float radar_height_m;
    bool radar_link_ok;
    bool pir_active;
    uint16_t mq2_raw;
    bool mq2_over;
    uint16_t mq4_raw;
    bool mq4_over;
    bool voice_ok;
    bool link_stm32;
    const char *alarm_level;    /**< none / L1 / L2 / L3 */
    const char *fw_esp32;
    const char *fw_stm32;
    bool cache_overflow;        /**< §6 缓存溢出标志 */
} app_state_t;

/** 缓冲区太小等失败统一返回 0。*/
size_t app_json_event(char *out, size_t cap, app_event_topic_t topic,
                      const app_envelope_t *env, const void *payload);

/**
 * 只拼 payload 对象本身（含外层花括号），不含信封。
 *
 * 用于「先把 payload 落进缓存记录，补传时再拼信封」的路径：
 * cache_rec_t 里存的就是这里产出的字符串。
 */
size_t app_json_payload(char *out, size_t cap, app_event_topic_t topic,
                        const void *payload);

/**
 * 信封 + **已经拼好的 payload JSON 原文**。
 *
 * 补传时 payload 是从缓存里读回的字符串，不能当结构体解析，
 * 所以必须走这个版本（app_json_event 只接受结构体指针）。
 *
 * @param payload_json 必须是合法的 JSON 对象文本（形如 {"stage":"..."}）
 */
size_t app_json_event_raw(char *out, size_t cap, const app_envelope_t *env,
                          const char *payload_json, size_t payload_len);

size_t app_json_state(char *out, size_t cap, const app_state_t *st);

/** LWT 载荷（§4.2）：{"device_id":"…","online":false,"reason":"lwt","ts":…} */
size_t app_json_lwt(char *out, size_t cap, const char *device_id, const char *ts);

/** 主题名（不含前缀 elder/{device_id}/ 的部分）。*/
const char *app_topic_suffix(app_event_topic_t topic);

/** 非事件主题的后缀（§4 的 6、7 两条）。*/
#define APP_TOPIC_SUFFIX_STATE "state"
#define APP_TOPIC_SUFFIX_ACK   "ack"

/** 主题字符串拼装：elder/{device_id}/{suffix}。*/
size_t app_topic_build(char *out, size_t cap, const char *device_id,
                       const char *suffix);

/** payload 里 stage 等枚举到字符串的映射（供调用方用）。*/
const char *app_fall_stage_str(uint8_t stage);
const char *app_stay_stage_str(uint8_t stage);
const char *app_stay_scene_str(uint8_t scene);
const char *app_help_phrase_str(uint8_t phrase);
const char *app_severity_str(uint8_t severity);

#endif /* APP_JSON_H */
