/**
  * link_app.h —— 内部帧链路（USART2 对接 ESP32）
  *
  * 分工：sl_frame 只做编解码，link_pending 只做重传调度，
  *       本模块负责「收字节 -> 解帧 -> 分发」和「组帧 -> 发 -> 等 ACK」。
  *
  * 关键点（与 ESP32 stm32_link.c / stm32_app.c 逐条对齐）：
  *   1) 只有 0x10 FALL 与 0x13 STAY 需要 0x12 确认，其余帧发完即走；
  *   2) 需要确认的帧，第一次发送用 sl_encode 分配的 SEQ，重发必须复用同 SEQ；
  *   3) 对端 ACK 帧的 SEQ 恒为 0，被确认的 SEQ 在 data[0..1]（小端）；
  *   4) 对端 0x01 RADAR_STATUS 是 **ESP32 -> STM32** 方向（协议文档 §2.2 第 73 行）。
  *      ESP32 固件每 1 s（边沿变化立即）转发一次 present/is_fall/height_m，
  *      所以 radar_valid 要区分「从没收到过」与「收到过但已过期」：
  *      超过 APP_RADAR_LOST_TIMEOUT_MS 未更新即清掉，上层退化为 PIR/TX2。
  */
#ifndef LINK_APP_H
#define LINK_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "sl_frame.h"

typedef struct {
    /* 链路状态 */
    bool link_ok;
    uint32_t last_rx_ms;
    bool ever_rx;

    /* 0x01 雷达状态转发（ESP32 -> STM32）*/
    bool radar_valid;      /**< 收到过至少一帧 0x01 */
    bool radar_present;
    bool radar_fall;
    bool radar_height_valid;
    int32_t radar_height_mm;
    uint32_t radar_rx_ms;

    /* 0x11 取消（由家属 App 经 ESP32 下发）*/
    bool cancel_req;
    uint32_t cancels;

    /* 0x14 播报请求 */
    bool announce_req;
    uint8_t announce_phrase;
    uint8_t announce_timeout_s;
    uint32_t announces;

    /* 0x15 云端状态（2026-12-15 加：ESP32 把 MQTT 连接状态同步过来，
     * OLED 显示 NET:ON/OFF——现场一眼区分「链路 B 挂了」还是「Wi-Fi 挂了」） */
    bool net_ok;          /**< MQTT 已连（ESP32 → 云端通） */
    uint32_t net_rx_ms;   /**< 最近一次 0x15 帧时刻 */
    uint32_t net_frames;  /**< 0x15 收帧计数（诊断用） */

    /* 统计 */
    uint32_t tx_frames;
    uint32_t rx_frames;
    uint32_t rx_errors;
    uint32_t pending_full;
} link_app_t;

void link_app_init(uint32_t now_ms);

/** USART2 收到 1 字节时由中断回调调用（只入环形缓冲，不做解析）。*/
void link_app_on_rx_byte(uint8_t b);

/** 主循环里每拍调用：解析接收、处理超时重发。*/
void link_app_poll(uint32_t now_ms);

const link_app_t *link_app_status(void);

/* 上行帧（STM32 -> ESP32）---------------------------------------------------*/
void link_app_send_pir(uint32_t now_ms, bool active, uint16_t active_ms);
void link_app_send_mq(uint32_t now_ms, uint8_t ch, uint16_t raw, bool over);
void link_app_send_voice(uint32_t now_ms, uint8_t voice);
void link_app_send_fall(uint32_t now_ms, uint8_t stage, uint8_t sev,
                        uint32_t t_radar_ms, uint32_t t_local_ms, uint8_t flags);
void link_app_send_stay(uint32_t now_ms, uint8_t stage, uint8_t sev,
                        uint32_t stay_seconds, uint8_t scene);

/* 一次性事件消费：取走 0x11 取消标志 */
bool link_app_take_cancel(void);

/** 一次性事件消费：取走 0x14 播报请求。
  * announce_req 是电平式标志，调用方若每拍都看它就会每 1 ms 重播一句，
  * 所以必须用取走式接口。有请求时写入 phrase_id 并返回 true。*/
bool link_app_take_announce(uint8_t *phrase_id);

/** 当前待确认帧数（屏显 / 诊断用）。*/
uint8_t link_app_pending(void);

#endif /* LINK_APP_H */
