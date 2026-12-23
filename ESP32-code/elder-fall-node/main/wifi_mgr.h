/**
 * Wi-Fi 连接与重连（链路 C 前置）
 *
 * 真源：项目文档/参考资料/毕业设计实施计划.md §7.1「Wi-Fi 连接和重连」；
 *       docs/通信协议_内部帧与MQTT主题表.md §4.2（Clean Session 全程 true，
 *       可靠性由应用层 event_id + 本地缓存保证，所以 Wi-Fi 断了不需要
 *       保留会话状态，重连后重新订阅即可）。
 *
 * 设计要点：
 *   1. 事件驱动，不轮询。esp_event 的 WIFI_EVENT / IP_EVENT 回调里改状态，
 *      主循环只读状态，不做阻塞等待。
 *   2. 重连不阻塞。断线后立刻发起重连，失败则按退避重试，
 *      期间主循环照常跑 UART 解析与本地缓存写入（本地报警不依赖网络）。
 *   3. 状态机对外只暴露一个 wifi_mgr_state()，MQTT 层据此决定是否连 Broker。
 */
#ifndef WIFI_MGR_H
#define WIFI_MGR_H

#include <stdbool.h>
#include <stdint.h>

/** Wi-Fi 状态。*/
typedef enum {
    WIFI_MGR_IDLE = 0,      /**< 未初始化 */
    WIFI_MGR_CONNECTING,    /**< 正在连（首次或重连中） */
    WIFI_MGR_CONNECTED,     /**< 已连上且拿到 IP */
    WIFI_MGR_DISCONNECTED,  /**< 断线，等待退避重试 */
    WIFI_MGR_FAILED,        /**< 凭据错误等不可恢复失败 */
} wifi_mgr_state_t;

/** 退避重连的初始与上限间隔（毫秒）。*/
#define WIFI_MGR_BACKOFF_MIN_MS 2000u
#define WIFI_MGR_BACKOFF_MAX_MS 60000u

/** 统计（便于串口日志与 state 上报）。*/
typedef struct {
    uint32_t connects;      /**< 成功连上次数（含重连） */
    uint32_t disconnects;   /**< 断线次数 */
    uint32_t retries;       /**< 发起的重连次数 */
    uint32_t auth_fails;    /**< 凭据错误次数 */
    int8_t   last_rssi;     /**< 最近一次 RSSI，0 表示未知 */
} wifi_mgr_stats_t;

/**
 * 初始化并开始连接。
 *
 * 凭据来自 menuconfig 的 CONFIG_ELDER_WIFI_SSID / CONFIG_ELDER_WIFI_PASSWORD，
 * 不硬编码在源码里（docs 要求敏感配置不入库）。
 *
 * @return true 已开始连接流程
 */
bool wifi_mgr_init(void);

/** 当前状态。*/
wifi_mgr_state_t wifi_mgr_state(void);

/** 是否已拿到 IP，可以连 Broker。*/
bool wifi_mgr_is_ready(void);

/** 取统计快照。*/
void wifi_mgr_get_stats(wifi_mgr_stats_t *out);

/**
 * 主循环节拍调用：处理退避重连。
 *
 * 不阻塞，内部只在到达重试时刻时发起一次 esp_wifi_connect()。
 */
void wifi_mgr_on_tick(void);

/** 是否曾经连上过（用于区分「从未连上」与「连上后断开」）。*/
bool wifi_mgr_ever_connected(void);

#endif /* WIFI_MGR_H */
