/**
 * MQTT 连接层（链路 C，§4）
 *
 * 文件名不能叫 mqtt_client.h —— 那会与 esp-mqtt 的头文件同名，
 * 而 #include "mqtt_client.h" 会先命中本目录，导致 esp-mqtt 的 API 全部不可见。
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §4
 *
 * 职责边界（为什么单独一层）：
 *   uplink 只关心「发还是存、什么顺序、什么时候删」；
 *   本层只关心「怎么把字节交给 Broker，以及连接断了怎么重连」。
 *   把 esp-mqtt 关在这一层里，uplink 就能在主机上完整单测。
 *
 * 协议硬性要求（§4.2）：
 *   - clientId = {device_id}-node
 *   - KeepAlive 60 s，设备心跳 30 s
 *   - CleanSession 全程 true（可靠性靠应用层 event_id + 本地缓存，不靠会话持久化）
 *   - 只订阅 elder/{device_id}/ack；只发布 elder/{device_id}/#
 *   - LWT 挂到 elder/{device_id}/state，QoS1 + Retain
 */
#ifndef MQTT_CONN_H
#define MQTT_CONN_H

#include <stdbool.h>
#include <stdint.h>

#include "uplink.h"

/** KeepAlive（秒），§4.2。*/
#define MQTT_CONN_KEEPALIVE_S 60
/** 设备心跳间隔（毫秒），§4.2 的 30 s。*/
#define MQTT_CONN_HEARTBEAT_MS 30000u
/** 断线重连退避下限 / 上限（毫秒）。*/
#define MQTT_CONN_BACKOFF_MIN_MS 1000u
#define MQTT_CONN_BACKOFF_MAX_MS 30000u

typedef struct {
    uint32_t connects;        /**< 成功连上 Broker 的次数 */
    uint32_t disconnects;     /**< 断线次数 */
    uint32_t pubs_ok;         /**< 发布成功（已交给协议栈）的次数 */
    uint32_t pubs_fail;       /**< 发布失败次数 */
    uint32_t acks;            /**< 收到 ack 主题消息的次数 */
    uint32_t reconnects;      /**< 主动发起的重连次数 */
} mqtt_conn_stats_t;

typedef struct {
    void *client;                 /**< esp_mqtt_client_handle_t */
    bool  connected;              /**< 当前是否已连上 Broker */
    bool  ever_connected;         /**< 是否曾经连上过 */
    bool  connect_flag;           /**< 「刚新建连接」标志，由 take_connected_flag 消费 */
    bool  ack_flag;               /**< 收到 ack 主题消息的标志，由 take_ack_flag 消费 */
    uint32_t next_try_ms;         /**< 下次重连时刻（单调毫秒） */
    uint32_t backoff_ms;          /**< 当前退避间隔 */
    uint32_t last_heartbeat_ms;   /**< 上次心跳时刻 */
    mqtt_conn_stats_t stats;
} mqtt_conn_t;

/**
 * 初始化并启动 MQTT 客户端。
 *
 * 内部会用 CONFIG_ELDER_* 填写 Broker URI、账号、clientId、LWT。
 *
 * @return true 启动成功（不代表已连上；连上与否看 mqtt_conn_is_connected）
 */
bool mqtt_conn_init(mqtt_conn_t *m);

/** 取出可以直接交给 uplink_init 的端口。*/
void mqtt_conn_port(mqtt_conn_t *m, uplink_port_t *out);

/** 当前是否已连上 Broker。*/
bool mqtt_conn_is_connected(const mqtt_conn_t *m);

/** 是否曾经连上过。*/
bool mqtt_conn_ever_connected(const mqtt_conn_t *m);

/**
 * 主循环节拍调用：处理断线重连的指数退避。
 *
 * 不阻塞，只在到达 next_try_ms 时发起一次 esp_mqtt_client_reconnect。
 */
void mqtt_conn_on_tick(mqtt_conn_t *m);

/** 心跳是否到期（每 30 s 应上报一次 state，§4.2）。内部会推进 last_heartbeat_ms。*/
bool mqtt_conn_heartbeat_due(mqtt_conn_t *m);

/** 取统计快照。*/
void mqtt_conn_get_stats(const mqtt_conn_t *m, mqtt_conn_stats_t *out);

/**
 * 取出并清除「刚新建连接」标志。
 *
 * 补传只能在真正新建连接时启动一次，不能在每次心跳时重来，
 * 否则同一批缓存会被反复从头推送。
 */
bool mqtt_conn_take_connected_flag(mqtt_conn_t *m);

/**
 * 取出并清除「收到家属端 ack」标志。
 *
 * ack 回调在 esp-mqtt 任务上下文，不能在那里直接写 STM32 待发缓冲
 * （与接收任务的 0x12 确认共用同一个 tx 区），所以只置标志，
 * 由主循环消费后再发 0x11 取消帧。
 */
bool mqtt_conn_take_ack_flag(mqtt_conn_t *m);

#endif /* MQTT_CONN_H */
