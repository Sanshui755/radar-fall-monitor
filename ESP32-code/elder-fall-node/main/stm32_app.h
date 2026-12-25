/**
 * 链路 B 业务层：内部帧的确认应答、去重与链路健康
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md
 *   §2.2 表：0x10 跌倒 / 0x13 久滞 由 STM32 -> ESP32
 *   §2.3 关键决定：「只有 0x10 与 0x13 两条帧走『发送方等 0x12 确认，
 *        200 ms 未确认则重发，最多 3 次』」
 *
 * 【方向澄清】0x10/0x13 的发送方是 STM32，所以「等确认」的是 STM32。
 * ESP32 是接收方，职责是：收到即回 0x12，并且对 STM32 的重发做去重
 * （重发时 SEQ 相同，不能再报一次跌倒事件给云端）。
 *
 * 本模块纯逻辑，不碰 UART，可直接主机单测。
 *
 * 线程/任务上下文：sl_app_on_frame（含 queue_ack 排帧）在 stm32_rx 接收任务
 * 里执行——0x12 必须在那里立刻排上并发出，不能等主循环 20 ms 节拍，否则
 * 叠加 UART 发送耗时容易逼近 STM32 只等的 200 ms（README §链路 B 确认机制、
 * A1 §7.1①）；sl_app_send_radar_status / send_cancel / send_announce 在主循环
 * 调用。app->tx 是两方共用的**单槽**，跨任务竞态的后果与缓解见 .c 内注释。
 *
 * 已知限制（双端对查 2026-10-24，P2，2026-10-25 已修复）：去重原先只记
 * 最后一组 (seq,cmd)，与 STM32 待确认队列深度 4（0x10 多 stage 与 0x13
 * 可并发 pending）不匹配；现改为 4 槽 (seq,cmd) 环形表，槽数与对端
 * LINK_PENDING_MAX=4 一致——对端窗口里最多同时挂着 4 条未确认帧，
 * 它们的重发都可能在交错后到达，表深一致即可全部命中。
 */
#ifndef STM32_APP_H
#define STM32_APP_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32_link.h"

/** 连续失败多少次判链路断（§3.3）。*/
#define SL_LINK_FAIL_LIMIT 5u
/** 超过这么久没收到任何帧也判链路断。*/
#define SL_LINK_SILENCE_MS 5000u

/** 0x12 的 result 取值（§2.2）。*/
#define SL_ACK_RESULT_OK 0u
#define SL_ACK_RESULT_CRC 1u
#define SL_ACK_RESULT_UNKNOWN_CMD 2u

/** 一帧带来的业务事件类型，供上层（MQTT）决定发哪个主题。*/
typedef enum {
    SL_EV_NONE = 0,
    SL_EV_RADAR,        /**< 0x01 雷达状态 -> event/activity 或 state */
    SL_EV_PIR,          /**< 0x02 PIR      -> event/activity */
    SL_EV_MQ,           /**< 0x03 气体     -> event/environment */
    SL_EV_VOICE,        /**< 0x04 语音结果 -> event/help */
    SL_EV_FALL,         /**< 0x10 跌倒     -> event/fall */
    SL_EV_STAY,         /**< 0x13 久滞     -> event/stay */
    SL_EV_ANNOUNCE_ACK, /**< 0x12 收到对方确认 */
} sl_event_kind_t;

/** 去重表槽数：与 STM32 link_pending 的 LINK_PENDING_MAX=4 匹配（A1 §7.1）。*/
#define SL_DEDUP_SLOTS 4u

/** 业务层上下文。*/
typedef struct {
    /* 去重：最近 SL_DEDUP_SLOTS 条需确认帧的 (seq,cmd) 环形表。
     * STM32 同一事件未确认会用同 SEQ 重发，命中任一槽即重复事件；
     * 表满后新 key 淘汰最旧的（对端 pending 窗口同样深度 4，
     * 更老的 SEQ 若还在重发说明链路已异常，由重发上限兜底）。 */
    uint16_t dedup_seq[SL_DEDUP_SLOTS];
    uint8_t dedup_cmd[SL_DEDUP_SLOTS];
    uint32_t dedup_count;   /**< 已记录条数，<= SL_DEDUP_SLOTS */
    uint32_t dedup_next;    /**< 下一个写入槽下标（环形） */

    /* 链路健康 */
    uint32_t consec_err;
    bool link_ok;

    /* 统计 */
    uint32_t ack_sent;
    uint32_t ack_dup;
    uint32_t cancels;
    uint32_t announces;
    uint32_t rx_acks;

    /* 待发缓冲 */
    uint8_t tx[SL_MAX_FRAME_LEN];
    size_t tx_len;
} sl_app_t;

/** 初始化。*/
void sl_app_init(sl_app_t *app);

/**
 * 处理一帧收到的内部帧。
 *
 * @param kind  输出：本帧对应的业务事件类型（SL_EV_NONE 表示无需上报）
 * @param dup   输出：是否为 STM32 重发导致的重复帧（true 时上层不要重复上报）
 * @return true 表示有一帧待发（0x12 确认），用 sl_app_take_tx 取
 */
bool sl_app_on_frame(sl_app_t *app, const sl_frame_t *fr, uint32_t now_ms,
                     sl_event_kind_t *kind, bool *dup);

/** 收到一帧坏帧（CRC 错等）时调用，累计连续失败。*/
void sl_app_on_rx_error(sl_app_t *app);

/** 每周期调用：静默超时判定链路断。返回链路状态是否发生变化。*/
bool sl_app_on_tick(sl_app_t *app, uint32_t now_ms);

/** 取出发送缓冲内容，取走后清空。返回长度，0 表示没有。*/
size_t sl_app_take_tx(sl_app_t *app, uint8_t *out, size_t cap);

/** 构造一条 ESP32 -> STM32 的取消帧（0x11，LEN=0）。返回是否成功置入待发。*/
bool sl_app_send_cancel(sl_app_t *app);

/** 构造一条 ESP32 -> STM32 的语音播报帧（0x14，2 字节）。*/
bool sl_app_send_announce(sl_app_t *app, uint8_t phrase_id, uint8_t resp_timeout_s);

/** 构造一条 ESP32 -> STM32 的云端状态帧（0x15，1 字节，2026-12-15 加）。
 *  @param mqtt_up MQTT broker 已连接（bit0）；STM32 侧 15s 无此帧判 NET:OFF。*/
bool sl_app_send_net_status(sl_app_t *app, bool mqtt_up);

/**
 * 构造一条 ESP32 -> STM32 的雷达状态转发帧（0x01，7 字节，§2.2）。
 *
 * ESP32 是唯一同时面对雷达链路（TF 帧）与内部链路（本模块）的器件，
 * 所以由它把 `present / is_fall / height_m` 规范化后转发给 STM32。
 * STM32 的确认窗口与久滞判定都依赖这三个字段（见
 * docs/判定与报警时效口径.md §2.2 与 §3.3），拿不到就只能退化为 TX2 单判据。
 *
 * @param present 雷达判定为有人
 * @param is_fall 雷达报告跌倒置信（TF 0x0E02）
 * @param height_m 雷达测距高度（m），无效时传 0.0f
 * @param source  0=UART 解析结果，1=TX2 硬线，2=两者一致
 * @return false 表示待发槽已被占用（例如刚排了一条 0x12 确认），本次未排队
 */
bool sl_app_send_radar_status(sl_app_t *app, bool present, bool is_fall,
                              float height_m, uint8_t source);

/** 该命令是否属于「需要回 0x12 确认」的两类。*/
bool sl_cmd_needs_ack(uint8_t cmd);

/** 事件类型名（日志/测试用）。*/
const char *sl_event_name(sl_event_kind_t kind);

#endif /* STM32_APP_H */
