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
#include "board_pins.h"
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

/* ---------------- GPIO 边沿通道（2026-12-15 最终方案） ----------------
 * 平台「添加控制」只支持 GPIO 输出（无串口输出项），实机验证串口路也不通
 * （B0 恒低、字节流全 0）。改为：三条命令词 → SU-03T A25/A26/A27 输出脉冲
 * → STM32 PB12/PB13/PB14 输入边沿检测（1ms 主循环轮询，消抖 50ms）。
 * 串口解析代码保留（协议已知，后续固件若开串口可切回），本版不参与。 */

typedef struct {
    GPIO_TypeDef *port;
    uint16_t pin;
    voice_event_t ev;
    bool last;      /* 上次采样电平 */
    uint32_t last_edge_ms; /* 上次边沿时刻（消抖） */
} voice_gpio_ch_t;

static const voice_gpio_ch_t s_gpio_ch[3] = {
    { PIN_VOICE_HELP_PORT,   PIN_VOICE_HELP,   VOICE_EV_HELP,   false, 0u },
    { PIN_VOICE_CANCEL_PORT, PIN_VOICE_CANCEL, VOICE_EV_CANCEL, false, 0u },
    { PIN_VOICE_ANSWER_PORT, PIN_VOICE_ANSWER, VOICE_EV_ANSWER, false, 0u },
};

static bool s_gpio_last[3];       /* 上轮采样电平 */
static uint32_t s_gpio_edge_ms[3]; /* 上次边沿时刻（消抖） */

/* 串口 AA55 帧解析状态机（备用路径，保留编译） */
typedef enum {
    ST_IDLE = 0,  /* 等帧头 AA */
    ST_HDR2,      /* 等帧头 55 */
    ST_MSGNO,     /* 读 msgno */
    ST_TAIL1,     /* 吞 params / 等帧尾 55 */
    ST_TAIL2,     /* 等帧尾 AA */
} voice_rx_st_t;
static voice_rx_st_t s_st;
static uint8_t s_msg; /* 当前帧 msgno */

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

/** @brief 命令字 → 语义事件映射（串口协议，保留备用）。
 *  @note  平台串口输出帧 AA 55 msgno 55 AA，msgno：2=help 3=cancel 4=answer。
 *         2026-12-15 实测平台固件无串口输出行为（ctrl_items 空），当前主路径
 *         走 GPIO 边沿（见上），本函数仅被串口状态机调用。 */
static bool decode_cmd(uint8_t b, voice_event_t *out)
{
    switch (b) {
    case APP_VOICE_RX_HELP: /* msgno=2，help */
        *out = VOICE_EV_HELP;
        return true;
    case APP_VOICE_RX_CANCEL: /* msgno=3，cancel */
        *out = VOICE_EV_CANCEL;
        return true;
    case APP_VOICE_RX_ANSWER: /* msgno=4，answer */
        *out = VOICE_EV_ANSWER;
        return true;
    default:
        return false;
    }
}

/** @brief 初始化收发缓冲、事件队列与非阻塞发送器（绑定 USART3）。
 *  @note  GPIO 边沿通道的三根输入脚由 app_init 统一做 GPIO 初始化
 *         （board_voice_gpio_init，见 board.c），这里只清状态。 */
void voice_init(void)
{
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_ev_head = 0u;
    s_ev_tail = 0u;
    s_errors = 0u;
    s_st = ST_IDLE;
    s_msg = 0u;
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

/** @brief 主循环第 3 步：泵发送器 + 串口解析 + GPIO 边沿检测。
 *  @note  主路径（2026-12-15）：GPIO 边沿——SU-03T A25/A26/A27 输出脉冲，
 *         PB12/PB13/PB14 上升沿产生 HELP/CANCEL/ANSWER 事件，50ms 消抖。
 *         串口 AA55 状态机保留备用（当前平台固件无串口输出行为）。 */
void voice_poll(void)
{
    uart_tx_poll(&s_tx);

    /* GPIO 边沿检测：上升沿 = 模块命令词脉冲（输出脉冲动作） */
    uint32_t now = board_millis();
    for (uint8_t i = 0u; i < 3u; i++) {
        bool cur = (HAL_GPIO_ReadPin(s_gpio_ch[i].port, s_gpio_ch[i].pin) == GPIO_PIN_SET);
        if (cur && !s_gpio_last[i] && ((uint32_t)(now - s_gpio_edge_ms[i]) > APP_VOICE_GPIO_DEBOUNCE_MS)) {
            push_event(s_gpio_ch[i].ev);
            s_gpio_edge_ms[i] = now;
        }
        s_gpio_last[i] = cur;
    }

    /* 串口解析（备用路径，协议已落定 AA 55 msgno 55 AA） */
    while (s_rx_tail != s_rx_head) {
        uint8_t b = s_rx[s_rx_tail];
        s_rx_tail = (uint16_t)((uint16_t)(s_rx_tail + 1u) % APP_VOICE_RX_RING);

        switch (s_st) {
        case ST_IDLE:
            s_st = (b == APP_VOICE_HDR1) ? ST_HDR2 : ST_IDLE;
            break;
        case ST_HDR2:
            s_st = (b == APP_VOICE_HDR2) ? ST_MSGNO : ST_IDLE;
            break;
        case ST_MSGNO:
            s_msg = b;
            s_st = ST_TAIL1; /* msgno 后直接找帧尾（params 已含在尾前字节里，
                              * 无 param 帧尾紧跟 msgno——两种都兼容） */
            break;
        case ST_TAIL1:
            if (b == APP_VOICE_TAIL1) {
                s_st = ST_TAIL2;
            } else if (b == APP_VOICE_HDR1) {
                /* params 里出现 AA（下一帧头），前面没有 55——丢当前帧重同步 */
                s_st = ST_HDR2;
            }
            /* 其它字节继续吞 params */
            break;
        case ST_TAIL2:
            if (b == APP_VOICE_TAIL2) {
                voice_event_t ev = VOICE_EV_NONE;
                if (decode_cmd(s_msg, &ev)) {
                    push_event(ev);
                } else {
                    s_errors++; /* 唤醒(1)/退出等合法但无事件的帧不算错？算——
                                  * 唤醒帧每轮都有，计数便于诊断 */
                }
                s_st = ST_IDLE;
            } else {
                s_st = (b == APP_VOICE_HDR1) ? ST_HDR2 : ST_TAIL1; /* 假尾重吞 */
            }
            break;
        default:
            s_st = ST_IDLE;
            break;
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
