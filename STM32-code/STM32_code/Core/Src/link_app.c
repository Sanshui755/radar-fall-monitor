/**
  * link_app.c —— 内部帧链路实现（USART2 ↔ ESP32）
  *
  * @module 运行上下文：
  *   - link_app_on_rx_byte() 在 USART2 接收**中断**里被调（app.c 回调分发）；
  *   - 其余全部函数在 1 ms 主循环调用。
  *   帧格式/CRC/命令布局的唯一真源 = A1《通信协议_内部帧与MQTT主题表》；
  *   字节级编解码在 sl_frame.c，重发队列在 link_pending.c，本文件只做
  *   「组帧 → 发送 → 收帧 → 分发到状态」的粘合。
  * @design 重发语义（README §3.5）：需要 ACK 的 0x10/0x13 登记的是
  *   **已编码整帧**，超时重发直接 memcpy 原样再发——SEQ/TICK/CRC 不变，
  *   对端凭 SEQ 去重，不会把重发当成新事件。
  */
#include "link_app.h"

#include <string.h>

#include "app_config.h"
#include "link_pending.h"
#include "main.h"

extern UART_HandleTypeDef huart2;

/* USART2 接收环形缓冲：中断写、主循环读 */
static uint8_t s_rx[APP_LINK_RX_RING];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;

static sl_dec_t s_dec;
static lp_t s_pending;
static link_app_t s_st;

/* ---------------- 发送底层 ---------------- */

/** 阻塞发送一帧。内部帧最坏 270 B / 115200 bps 约 23 ms，
  * 但只在主循环的发送点调用，且 gcc 的 HAL 会在中断里推进，
  * 这里用阻塞版是为了保证「同一时刻只有一帧在线上」，简化对端解析。*/
static void tx_raw(const uint8_t *buf, uint16_t len)
{
    if ((buf == NULL) || (len == 0u)) {
        return;
    }
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, len, 50u);
    s_st.tx_frames++;
}

/** 发一帧，不要求确认。*/
static void send_plain(uint32_t now_ms, uint8_t cmd, const void *data, uint16_t len)
{
    uint8_t buf[SL_MAX_FRAME_LEN];
    size_t n = sl_encode(buf, sizeof(buf), cmd, data, len, now_ms);
    if (n > 0u) {
        tx_raw(buf, (uint16_t)n);
    }
}

/** 发一帧并要求 0x12 确认：登记到待确认队列，重发复用同一 SEQ。*/
static void send_need_ack(uint32_t now_ms, uint8_t cmd, const void *data, uint16_t len)
{
    uint8_t buf[SL_MAX_FRAME_LEN];

    /* 关键：先编码拿到 SEQ，再把它连同整帧登记。
     * 待确认队列里的副本是「已编码的整帧」，重发时原样发出，
     * 这样 SEQ / TICK / CRC 全部保持不变，对端才认得出是重发。*/
    size_t n = sl_encode(buf, sizeof(buf), cmd, data, len, now_ms);
    if (n == 0u) {
        return;
    }
    /* SEQ 在帧头 byte3..4（大端）*/
    uint16_t seq = (uint16_t)(((uint16_t)buf[3] << 8) | buf[4]);

    tx_raw(buf, (uint16_t)n);

    if (lp_push(&s_pending, buf, (uint16_t)n, seq, cmd, now_ms) < 0) {
        s_st.pending_full++;
    }
}

/* ---------------- 接收 ---------------- */

/** @brief 收帧分发：更新链路活性，按命令字拆载荷。
 *  @note   0x01 高度换算成毫米在这里完成（§3.3：之后全整数比较）；
 *          0x12 ACK 依次按 FALL/STAY 两个命令试匹配（对端 ACK 不带命令字）；
 *          0x11/0x13 只置请求标志，动作由 app.c 的 take_* 取走后执行。*/
static void handle_frame(const sl_frame_t *fr, uint32_t now_ms)
{
    s_st.rx_frames++;
    s_st.last_rx_ms = now_ms;
    s_st.ever_rx = true;
    if (!s_st.link_ok) {
        s_st.link_ok = true;
    }

    switch (fr->cmd) {
    case SL_CMD_RADAR_STATUS:
        if ((fr->data != NULL) && (fr->len >= SL_LEN_RADAR_STATUS)) {
            s_st.radar_present = (fr->data[0] != 0u);
            s_st.radar_fall = (fr->data[1] != 0u);
            float h = sl_get_f32_le(&fr->data[2]);
            /* 高度合法性：0 和明显超范围都当无效（雷达未测到时会给 0）*/
            if ((h > 0.05f) && (h < 4.0f)) {
                s_st.radar_height_valid = true;
                s_st.radar_height_mm = (int32_t)(h * 1000.0f);
            } else {
                s_st.radar_height_valid = false;
            }
            s_st.radar_valid = true;
            s_st.radar_rx_ms = now_ms;
        }
        break;

    case SL_CMD_ACK:
        if ((fr->data != NULL) && (fr->len >= SL_LEN_ACK)) {
            uint16_t acked = sl_get_u16_le(&fr->data[0]);
            uint8_t result = fr->data[2];
            /* ACK 帧的 SEQ 恒为 0，被确认的 SEQ 在 data 里 */
            (void)result;
            for (uint8_t c = 0u; c < 2u; c++) {
                uint8_t cmd = (c == 0u) ? SL_CMD_FALL : SL_CMD_STAY;
                if (lp_on_ack(&s_pending, acked, cmd)) {
                    break;
                }
            }
        }
        break;

    case SL_CMD_CANCEL_ALARM:
        s_st.cancel_req = true;
        s_st.cancels++;
        break;

    case SL_CMD_ANNOUNCE:
        if ((fr->data != NULL) && (fr->len >= SL_LEN_ANNOUNCE)) {
            s_st.announce_phrase = fr->data[0];
            s_st.announce_timeout_s = fr->data[1];
            s_st.announce_req = true;
            s_st.announces++;
        }
        break;

    default:
        /* 未知命令：直接忽略。（历史上这里曾想对称地回 UNKNOWN_CMD ACK，
         * 但 A1 只规定了 ESP32→STM32 方向的行为，STM32 主动回 ACK 会
         * 占用对端发送槽并产生未登记的流量，故不做。）*/
        break;
    }
}

/** @brief 复位接收缓冲、解码器、重发队列与链路状态。
 *  @note   link_ok 初值 false：未收到任何一帧前按断链处理（与对端一致）。*/
void link_app_init(uint32_t now_ms)
{
    s_rx_head = 0u;
    s_rx_tail = 0u;
    sl_dec_init(&s_dec);
    lp_init(&s_pending);
    memset(&s_st, 0, sizeof(s_st));
    s_st.link_ok = false; /* 未收到任何帧前按断链（与对端 sl_app_init 一致）*/
    s_st.last_rx_ms = now_ms;
}

/** @brief USART2 单字节接收中断入口：只入环形缓冲，解码留给 poll。 */
void link_app_on_rx_byte(uint8_t b)
{
    uint16_t next = (uint16_t)((uint16_t)(s_rx_head + 1u) % APP_LINK_RX_RING);
    if (next == s_rx_tail) {
        s_st.rx_errors++;
        return;
    }
    s_rx[s_rx_head] = b;
    s_rx_head = next;
}

/**
 * @brief  链路主泵（主循环第 2 步），五件事按序执行：
 *         1) 环形缓冲字节喂解码器，成帧即分发（错帧 drain 回吐重扫）；
 *         2) 半包超时计数；
 *         3) lp_due 驱动 ACK 超时重发 / 放弃（同一 SEQ，见 §3.5）；
 *         4) 静默超 SL_LINK_SILENCE_MS 判链路异常；
 *         5) 雷达数据超 60 s 未更新则整体作废（见函数内注释：防冻结高度）。*/
void link_app_poll(uint32_t now_ms)
{
    sl_frame_t fr;

    /* 1) 把环形缓冲里的字节喂进解码器 */
    while (s_rx_tail != s_rx_head) {
        uint8_t b = s_rx[s_rx_tail];
        s_rx_tail = (uint16_t)((uint16_t)(s_rx_tail + 1u) % APP_LINK_RX_RING);

        int r = sl_dec_feed(&s_dec, b, now_ms, &fr);
        if (r == SL_BYTE_FRAME) {
            handle_frame(&fr, now_ms);
        } else if (r == SL_BYTE_ERROR) {
            s_st.rx_errors++;
            /* 回吐重扫：错帧里可能藏着真帧头 */
            while (sl_dec_drain(&s_dec, now_ms, &fr) == SL_BYTE_FRAME) {
                handle_frame(&fr, now_ms);
            }
        }
    }

    /* 2) 半包超时 */
    if (sl_dec_check_timeout(&s_dec, now_ms)) {
        s_st.rx_errors++;
    }

    /* 3) ACK 超时重发 / 放弃 */
    for (;;) {
        uint8_t out[SL_MAX_FRAME_LEN];
        uint16_t out_len = 0u;
        uint16_t out_seq = 0u;
        lp_due_t d = lp_due(&s_pending, now_ms, APP_LINK_ACK_TIMEOUT_MS,
                           (uint8_t)APP_LINK_RETRY_MAX, out, sizeof(out), &out_len, &out_seq);
        if (d == LP_DUE_RESEND) {
            tx_raw(out, out_len);
        } else if (d == LP_DUE_GIVE_UP) {
            (void)out_seq;
        } else {
            break;
        }
    }

    /* 4) 静默超时：链路判异常 */
    if (s_st.ever_rx &&
        ((uint32_t)(now_ms - s_st.last_rx_ms) > SL_LINK_SILENCE_MS)) {
        s_st.link_ok = false;
    }

    /*
     * 5) 雷达数据过期：ESP32 每 1 s 转发一帧 0x01，超过 60 s 没更新说明
     * 雷达侧断了（或 ESP32 版本不支持转发）。此时必须把 radar_valid 清掉，
     * 否则上层会拿着一个冻结的高度做确认判据——人早走了还判「躺着」，
     * 或者人躺下了高度永不更新。
     * 清掉后上层退化为 PIR/TX2 单判据（见 app.c 的 else 分支）。
     */
    if (s_st.radar_valid &&
        ((uint32_t)(now_ms - s_st.radar_rx_ms) > APP_RADAR_LOST_TIMEOUT_MS)) {
        s_st.radar_valid = false;
        s_st.radar_height_valid = false;
        s_st.radar_present = false;
        s_st.radar_fall = false;
    }
}

/** @brief 只读状态快照（app.c 组 OLED/log 显示用；结构体定义见 link_app.h）。 */
const link_app_t *link_app_status(void)
{
    return &s_st;
}

/** @brief 发 0x02 PIR 状态（无需 ACK，变化即发）。 */
void link_app_send_pir(uint32_t now_ms, bool active, uint16_t active_ms)
{
    uint8_t d[SL_LEN_PIR];
    d[0] = active ? 1u : 0u;
    sl_put_u16_le(&d[1], active_ms);
    send_plain(now_ms, SL_CMD_PIR, d, SL_LEN_PIR);
}

/** @brief 发 0x03 燃气原始值（无需 ACK；ch: 0=MQ2 1=MQ4）。 */
void link_app_send_mq(uint32_t now_ms, uint8_t ch, uint16_t raw, bool over)
{
    uint8_t d[SL_LEN_MQ];
    d[0] = ch;
    sl_put_u16_le(&d[1], raw);
    d[3] = over ? 1u : 0u;
    send_plain(now_ms, SL_CMD_MQ, d, SL_LEN_MQ);
}

/** @brief 发 0x04 语音事件（无需 ACK；voice: 1=呼救 2=取消 3=应答）。 */
void link_app_send_voice(uint32_t now_ms, uint8_t voice)
{
    uint8_t d[SL_LEN_VOICE];
    d[0] = voice;
    send_plain(now_ms, SL_CMD_VOICE, d, SL_LEN_VOICE);
}

/** @brief 发 0x10 跌倒阶段上报（**需 ACK**，登记重发队列，同一 SEQ，§3.5）。 */
void link_app_send_fall(uint32_t now_ms, uint8_t stage, uint8_t sev,
                        uint32_t t_radar_ms, uint32_t t_local_ms, uint8_t flags)
{
    uint8_t d[SL_LEN_FALL];
    d[0] = stage;
    d[1] = sev;
    sl_put_u32_le(&d[2], t_radar_ms);
    sl_put_u32_le(&d[6], t_local_ms);
    d[10] = flags;
    send_need_ack(now_ms, SL_CMD_FALL, d, SL_LEN_FALL);
}

/** @brief 发 0x13 久滞阶段上报（**需 ACK**，同上；载荷布局见 A1）。 */
void link_app_send_stay(uint32_t now_ms, uint8_t stage, uint8_t sev,
                        uint32_t stay_seconds, uint8_t scene)
{
    uint8_t d[SL_LEN_STAY];
    d[0] = stage;
    d[1] = sev;
    sl_put_u32_le(&d[2], stay_seconds);
    d[6] = scene;
    send_need_ack(now_ms, SL_CMD_STAY, d, SL_LEN_STAY);
}

/** @brief 取走式读「ESP32 下发 0x11 取消报警」请求（读后即焚）。 */
bool link_app_take_cancel(void)
{
    bool v = s_st.cancel_req;
    s_st.cancel_req = false;
    return v;
}

/** @brief 取走式读「ESP32 下发 0x13 语音播报」请求；出参 phrase_id 可为 NULL。 */
bool link_app_take_announce(uint8_t *phrase_id)
{
    if (!s_st.announce_req) {
        return false;
    }
    s_st.announce_req = false;
    if (phrase_id != NULL) {
        *phrase_id = s_st.announce_phrase;
    }
    return true;
}

/** @brief 当前待确认（等 ACK）帧数，OLED/日志显示用。 */
uint8_t link_app_pending(void)
{
    return lp_count(&s_pending);
}
