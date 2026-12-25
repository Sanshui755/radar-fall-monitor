/**
  * oled.h —— 0.96" OLED 状态显示（SSD1306，128x64，I2C1）
  *
  * 定位：**只做状态显示，不参与任何判定**。OLED 没插、地址不对、I2C 被拉死
  * 都不能影响跌倒判定与报警链路——所有接口在失败时安静退化为空操作。
  *
  * 真源：
  *   docs/接线图与连线表.md 2.3（PB6=SCL / PB7=SDA，I2C1）
  *   硬件搭建说明书.md §4.4.1 第 9 步「oled_poll 状态刷新（限速 200 ms）」
  *
  * 刷新策略（为什么不是整屏直刷）：
  *   128x64 单色整屏 1024 B，100 kHz 下光传输就要 92 ms，会打断 1 ms 节拍。
  *   所以：① 内容只在「与上次不同」时才重画；② 每次 poll 最多刷 2 页（128 B/页）；
  *   ③ refresh 周期由 APP_OLED_REFRESH_MS 限速；④ 连续失败 3 次就整体停试，
  *   每 30 s 才重试一次，避免屏没接时每 200 ms 白等一次超时。
  */
#ifndef OLED_H
#define OLED_H

#include <stdbool.h>
#include <stdint.h>

/** 一屏要显示的内容。由 app.c 从各模块取值填好，oled 不反向依赖任何模块。*/
typedef struct {
    const char *fall_name;  /**< 跌倒状态机当前态名（sm_fall_name）*/
    const char *stay_name;  /**< 久滞状态机当前态名（sm_stay_name）*/
    uint16_t mq2_raw;
    uint16_t mq4_raw;
    bool mq2_over;
    bool mq4_over;
    bool v5_present;
    bool warm;              /**< MQ 加热稳定期是否已过 */
    bool link_ok;
    bool net_ok;            /**< 云端 MQTT 已连（0x15 帧 + 15s 超时，2026-12-15 加）*/
    bool radar_valid;       /**< 最近 60 s 内收到过 0x01（false 时高度判据不可用）*/
    bool pir_active;
    uint8_t pending;        /**< 待确认帧数（0x10/0x13 等 0x12）*/
    uint32_t tx_frames;
    uint32_t rx_errors;
    bool height_valid;
    int32_t height_mm;
    uint32_t uptime_s;
    const char *ver;
} oled_view_t;

/** 上电初始化。**必须在 MX_I2C1_Init 之后调用**（内部会探测 0x3C / 0x3D）。*/
void oled_init(void);

/** 主循环里调用（限速 + 分页，单次最多阻塞约 2 页的 I2C 传送时间）。*/
void oled_poll(uint32_t now_ms, const oled_view_t *v);

/** 屏幕上是否真的有一块能应答的屏。false 时 poll 直接返回。*/
bool oled_ok(void);

/** I2C 错误 / 失败次数（给自检日志用）。*/
uint32_t oled_errors(void);

#endif /* OLED_H */
