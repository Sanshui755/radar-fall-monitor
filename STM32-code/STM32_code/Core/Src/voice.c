/**
  * voice.c —— SU-03T 语音模块驱动
  *
  * @module 运行上下文：
  *   - voice_on_rx_byte() 在 USART3 接收**中断**里被调（经 app.c 回调分发）；
  *   - voice_poll()/voice_take_event()/voice_say() 在 1 ms 主循环调用；
  *   - voice_on_tx_complete() 在 USART3 发送完成**中断**里被调——漏接这一条
  *     时 busy 永不清零，SU-03T 只能播第一句（README §3.12 缺口之一）。
  * @design 帧格式是**占位实现**（app_config.h 顶部说明）：全仓没有 SU-03T
  *   串口协议资料，当前按「可选 0xA0 帧头 + 1 字节命令字」解析，
  *   拿到厂商资料后只改 app_config.h 的五个宏，不动本文件。
  * @design 事件队列「满则丢新不丢旧」：呼救/取消事件旧的那条更接近
  *   真实发生时刻，覆盖旧事件会让时序分析失真。
  */
#include "voice.h"

#include "app_config.h"
#include "main.h"
#include "uart_tx.h"

extern UART_HandleTypeDef huart3;

static uart_tx_t s_tx;

/* 接收环形缓冲：中断写、主循环读 */
static uint8_t s_rx[APP_VOICE_RX_RING];
static volatile uint16_t s_rx_head;
static volatile uint16_t s_rx_tail;

#define VOICE_EV_QUEUE 8u
static voice_event_t s_events[VOICE_EV_QUEUE];
static uint8_t s_ev_head;
static uint8_t s_ev_tail;

static uint32_t s_errors;
static bool s_pending_hdr; /* 上一个字节是 0xA0 帧头 */

static void push_event(voice_event_t e)
{
    uint8_t next = (uint8_t)((s_ev_head + 1u) % VOICE_EV_QUEUE);
    if (next == s_ev_tail) {
        s_errors++;
        return; /* 队列满就丢新的，别覆盖旧事件 */
    }
    s_events[s_ev_head] = e;
    s_ev_head = next;
}

/** @brief 命令字 → 语义事件映射（命令字取值是占位，见文件头 @design）。 */
static bool decode_cmd(uint8_t b, voice_event_t *out)
{
    switch (b) {
    case APP_VOICE_RX_HELP:
        *out = VOICE_EV_HELP;
        return true;
    case APP_VOICE_RX_CANCEL:
        *out = VOICE_EV_CANCEL;
        return true;
    case APP_VOICE_RX_ANSWER:
        *out = VOICE_EV_ANSWER;
        return true;
    default:
        return false;
    }
}

/** @brief 初始化收发缓冲、事件队列与非阻塞发送器（绑定 USART3）。 */
void voice_init(void)
{
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_ev_head = 0u;
    s_ev_tail = 0u;
    s_errors = 0u;
    s_pending_hdr = false;
    uart_tx_init(&s_tx, &huart3);
}

/** @brief USART3 单字节接收中断入口：只入环形缓冲，解析留给 voice_poll。 */
void voice_on_rx_byte(uint8_t b)
{
    uint16_t next = (uint16_t)((uint16_t)(s_rx_head + 1u) % APP_VOICE_RX_RING);
    if (next == s_rx_tail) {
        s_errors++;
        return;
    }
    s_rx[s_rx_head] = b;
    s_rx_head = next;
}

/** @brief 主循环第 3 步：泵发送器 + 把收到的字节流解成事件入队。
 *  @note   解析规则：0xA0 后一字节按命令字解；裸命令字（无 0xA0 前导）
 *         也接受，兼容模块直发模式。协议本身是占位（见文件头 @design）。*/
void voice_poll(void)
{
    uart_tx_poll(&s_tx);

    while (s_rx_tail != s_rx_head) {
        uint8_t b = s_rx[s_rx_tail];
        s_rx_tail = (uint16_t)((uint16_t)(s_rx_tail + 1u) % APP_VOICE_RX_RING);

        voice_event_t ev = VOICE_EV_NONE;

        if (s_pending_hdr) {
            s_pending_hdr = false;
            if (decode_cmd(b, &ev)) {
                push_event(ev);
            } else {
                s_errors++;
            }
            continue;
        }
        if (b == APP_VOICE_TX_HDR) {
            s_pending_hdr = true; /* 等命令字 */
            continue;
        }
        if (decode_cmd(b, &ev)) {
            push_event(ev);
        } else {
            s_errors++;
        }
    }
}

/** @brief 取走式读一个语音事件（无事件返回 VOICE_EV_NONE）。
 *  @note   必须取走式：app_loop 第 3 步循环取空并各自发 0x04 帧。*/
voice_event_t voice_take_event(void)
{
    if (s_ev_tail == s_ev_head) {
        return VOICE_EV_NONE;
    }
    voice_event_t e = s_events[s_ev_tail];
    s_ev_tail = (uint8_t)((uint8_t)(s_ev_tail + 1u) % VOICE_EV_QUEUE);
    return e;
}

/** @brief 播报一条语音（0xA0 + phrase_id 两字节，经 uart_tx 非阻塞发出）。
 *  @param  phrase_id 词条号（占位映射：1=呼救 2=询问 3=取消提示）。
 *  @return true=已入队；false=发送缓冲满被丢弃（[stat] 的 voxerr 可见）。*/
bool voice_say(uint8_t phrase_id)
{
    uint8_t buf[2];
    buf[0] = APP_VOICE_TX_HDR;
    buf[1] = phrase_id;
    return uart_tx_put(&s_tx, buf, 2u);
}

/** @brief USART3 发送完成中断：释放发送器（漏接则只能播第一句，README §3.12）。 */
void voice_on_tx_complete(void)
{
    uart_tx_on_complete(&s_tx);
}

/** @brief 累计错误数（收缓冲溢出 + 无法识别的命令字），[stat] 诊断用。 */
uint32_t voice_errors(void)
{
    return s_errors;
}
