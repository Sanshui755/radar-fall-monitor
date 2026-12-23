/**
 * 上行编排（链路 C 的中枢，§4 / §6）
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md
 *
 * 本模块回答三个问题，且只回答这三个问题：
 *   1. 事件来了，现在发还是先存？（在线 → 发；离线或发送失败 → 存）
 *   2. 补传时按什么顺序、字段怎么改？（按 event_id 递增；offline_replayed=true）
 *   3. 什么时候可以删缓存里的那条？（Broker 接受发布之后）
 *
 * 为什么单独一层：
 *   「在线就发、离线就存、补传改标志、成功才删」这套判断是 §6 的全部实质，
 *   也是最容易写错的地方（例如先删后发、补传顺序乱、event_id 重排）。
 *   把它抽成不依赖 esp-mqtt 的纯逻辑，就能在主机上跑完整测试，
 *   包括「断网 >10 min 攒 5 条后恢复」这种必须验收的场景。
 *
 * 端口注入（全部可 mock）：
 *   publish  —— 把一条消息交给 MQTT 层（同步返回是否已交给协议栈）
 *   is_online —— 当前是否可发（Wi-Fi 已连 + Broker 已连）
 *   now_ms   —— 单调时钟，用于时间有效性判断
 *   time_valid —— 当前系统时间是否已被 SNTP 校准
 */
#ifndef UPLINK_H
#define UPLINK_H

#include <stdbool.h>
#include <stdint.h>

#include "app_json.h"
#include "cache_store.h"
#include "event_id.h"

/** 发布端口：把 topic + payload 交给 MQTT 层。*/
typedef struct {
    void *ctx;
    /**
     * 发布一条消息。
     *
     * @param retain QoS1 的 state 主题要 retain=true
     * @return true 表示已成功交给协议栈（QoS1 的 PUBACK 由 MQTT 层异步确认，
     *         本层只关心「有没有发出去」；补传的删除时机见 uplink_on_puback）
     */
    bool (*publish)(void *ctx, const char *topic, const char *payload,
                    uint32_t len, bool retain);
    /** 当前是否可以发布（Wi-Fi 连上且 Broker 连上）。*/
    bool (*is_online)(void *ctx);
    /** 单调毫秒时钟。*/
    uint32_t (*now_ms)(void *ctx);
    /** 系统时间是否已被 SNTP 校准（未校准时 timestamp 不可信）。*/
    bool (*time_valid)(void *ctx);
} uplink_port_t;

/** 补传进度与统计。*/
typedef struct {
    uint32_t sent_live;      /**< 在线直接发出的条数 */
    uint32_t cached;         /**< 入缓存的条数 */
    uint32_t replayed;       /**< 补传成功的条数 */
    uint32_t replay_fail;    /**< 补传失败的条数（保留在缓存里） */
    uint32_t publish_fail;   /**< 在线发送失败转缓存的条数 */
    uint32_t state_pubs;     /**< state 上报次数 */
    uint32_t acks;           /**< 收到的 ack 消息数 */
} uplink_stats_t;

typedef struct {
    uplink_port_t port;
    event_id_t   *eid;        /**< 指向调用方的分配器（**不能拷贝**：拷贝会让两边各持一份计数器，号段分裂） */
    cache_t      *cache;      /**< 可为 NULL：表示不缓存（降级运行） */
    bool          replaying;  /**< 正在补传，避免重入 */
    uint32_t      replay_ok_run;  /**< 本轮连续补传成功数 */
    uplink_stats_t stats;
    /** 复用的拼装缓冲，避免每条事件在栈上开大数组 */
    char          buf[640];
} uplink_t;

/**
 * 初始化。
 *
 * @param cache 可为 NULL（LittleFS 挂载失败时的降级路径：事件发不出去就丢，
 *              但仍要能上报 state，不能让整个节点瘫掉）
 */
void uplink_init(uplink_t *u, const uplink_port_t *port, event_id_t *eid, cache_t *cache);

/**
 * 上报一条事件。
 *
 * 在线 → 立即发布（失败转缓存）；离线 → 入缓存。
 * event_id 在这里分配一次，入缓存后补传时复用同一个号（不重排）。
 *
 * @param rec 事件的元数据与 payload；event_id_num 由本函数填写
 * @return true 已发出或已成功入缓存
 */
bool uplink_event(uplink_t *u, cache_rec_t *rec);

/**
 * 按事件类型上报的便捷入口。
 *
 * 这几个函数负责「结构化 payload → JSON 原文 → 入缓存/发送」的转换，
 * 让调用方（main.c 的事件处理）不必关心 payload JSON 怎么拼。
 *
 * @param ts_epoch_ms 事件发生的绝对时刻；时间未校准时照传（本层会写占位串）
 * @param severity    1=L1 2=L2 3=L3
 * @param source      cache_source_t（CACHE_SOURCE_STM32 / CACHE_SOURCE_ESP32）
 */
bool uplink_event_fall(uplink_t *u, const app_fall_payload_t *p,
                       int64_t ts_epoch_ms, uint8_t severity, uint8_t source);
bool uplink_event_stay(uplink_t *u, const app_stay_payload_t *p,
                       int64_t ts_epoch_ms, uint8_t severity, uint8_t source);
bool uplink_event_help(uplink_t *u, const app_help_payload_t *p,
                       int64_t ts_epoch_ms, uint8_t severity, uint8_t source);
bool uplink_event_activity(uplink_t *u, const app_activity_payload_t *p,
                           int64_t ts_epoch_ms, uint8_t severity, uint8_t source);
bool uplink_event_environment(uplink_t *u, const app_env_payload_t *p,
                              int64_t ts_epoch_ms, uint8_t severity, uint8_t source);

/** 上报 state（QoS1 + Retain）。失败不入缓存：state 是快照，旧的不值得补传。*/
bool uplink_state(uplink_t *u, const app_state_t *st);

/** 连接建立后调用：开始补传缓存里的事件（按 event_id 递增）。*/
void uplink_on_connected(uplink_t *u);

/**
 * 主循环节拍调用：推进补传。
 *
 * 一次只推进一条，避免长时间占用主循环；返回 true 表示本轮有进展。
 */
bool uplink_pump_replay(uplink_t *u);

/** 收到 ack 主题消息时调用（仅统计与日志，协议里 ack 是后端→设备的确认）。*/
void uplink_on_ack(uplink_t *u);

/** 取统计快照。*/
void uplink_get_stats(const uplink_t *u, uplink_stats_t *out);

/** 缓存溢出标志（上报 state 时带上，上报后清除）。*/
bool uplink_take_overflow(uplink_t *u);

#endif /* UPLINK_H */
