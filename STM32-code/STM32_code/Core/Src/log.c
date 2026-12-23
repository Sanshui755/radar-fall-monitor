/**
  * log.c —— USART1 日志实现（环形缓冲 + 中断发送，永不阻塞主循环）
  *
  * @module 运行上下文：
  *   - log_printf() / log_poll() 在 1 ms 主循环（及 app_init）调用；
  *   - log_tx_complete_isr() 在 USART1 发送完成**中断**里被调
  *     （app.c 的 HAL_UART_TxCpltCallback → log_tx_complete_isr）。
  * @design 与 uart_tx.c 同一套「环形缓冲 + Transmit_IT 分块」结构，
  *   但日志只有一路，直接用文件内静态状态，不做成可复用结构体——
  *   少一层指针间接，[stat] 诊断行的 logdrop 也直接读 s_dropped。
  * @note   缓冲 512 B：一行诊断最长 ~128 B，4 行余量；被挤掉时整行丢弃
  *   并计数（见 log_printf），不产出半行。
  */
#include "log.h"

#include <stdarg.h>
#include <stdio.h>

#include "app_config.h"
#include "main.h"

extern UART_HandleTypeDef huart1;

#define LOG_RING 512u
#define LOG_LINE 128u

static uint8_t s_ring[LOG_RING];
static volatile uint16_t s_head; /* 写入位置 */
static volatile uint16_t s_tail; /* 读出位置 */
static volatile bool s_tx_busy;
static uint8_t s_tx_chunk[LOG_LINE]; /* 中断发送期间必须保持有效 */
static volatile uint32_t s_dropped;

static uint16_t ring_used(void)
{
    return (uint16_t)((uint16_t)(s_head + LOG_RING - s_tail) % LOG_RING);
}

/** @brief 复位环形缓冲与丢行计数（app_init 用）。 */
void log_init(void)
{
    s_head = 0u;
    s_tail = 0u;
    s_tx_busy = false;
    s_dropped = 0u;
}

/** @brief 累计丢弃的日志字节数（[stat] 诊断行用；判断日志 UART 是否跟得上）。 */
uint32_t log_dropped(void)
{
    return s_dropped;
}

/** 从环形缓冲取一段到 s_tx_chunk 并启动中断发送 */
static void kick(void)
{
    if (s_tx_busy) {
        return;
    }
    uint16_t n = ring_used();
    if (n == 0u) {
        return;
    }
    if (n > LOG_LINE) {
        n = LOG_LINE;
    }
    for (uint16_t i = 0u; i < n; i++) {
        s_tx_chunk[i] = s_ring[s_tail];
        s_tail = (uint16_t)((uint16_t)(s_tail + 1u) % LOG_RING);
    }
    s_tx_busy = true;
    if (HAL_UART_Transmit_IT(&huart1, s_tx_chunk, n) != HAL_OK) {
        s_tx_busy = false;
    }
}

/** @brief 主循环第 10 步的「日志泵」：空闲则取一段启动中断发送。 */
void log_poll(void)
{
    kick();
}

/** @brief USART1 发送完成中断：清 busy 标志，允许 kick 发下一块。 */
void log_tx_complete_isr(void)
{
    s_tx_busy = false;
}

/**
 * @brief  格式化一行日志并入队（非阻塞，最多占用一次 vsnprintf 的时间）。
 * @param  fmt printf 风格格式串，调用方自带 \r\n。
 * @return 实际入队字节数；0=格式化失败或缓冲不足被整行丢弃（计入 dropped）。
 * @note   整行「要么全进、要么全丢」：半行日志会把串口输出刷乱，
 *         还会让下一条日志的开头粘在残行后面。
 */
int log_printf(const char *fmt, ...)
{
    char line[LOG_LINE];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);

    if (n <= 0) {
        return 0;
    }
    uint16_t len = (uint16_t)n;
    if (len >= LOG_LINE) {
        len = LOG_LINE - 1u; /* 被截断 */
    }

    /* 整行要么全进、要么丢弃并留计数，避免半行日志把输出刷乱 */
    uint16_t free_bytes = (uint16_t)(LOG_RING - 1u - ring_used());
    if (free_bytes < len) {
        s_dropped += len;
        return 0;
    }
    for (uint16_t i = 0u; i < len; i++) {
        s_ring[s_head] = (uint8_t)line[i];
        s_head = (uint16_t)((uint16_t)(s_head + 1u) % LOG_RING);
    }
    kick();
    return (int)len;
}

/** @brief 上电横幅：固件版本 + 全部关键判定/上报阈值，一行一条。
 *  @note  现场没接调试器时，看串口第一屏就能核对固件里烧的是哪组参数。*/
void log_banner(void)
{
    log_printf("\r\n=== elder-fall-ctrl fw %s ===\r\n", APP_VERSION_STR);
    log_printf("[cfg] confirm=%lums cancel=%lums height=%dmm\r\n",
               (unsigned long)APP_CONFIRM_WINDOW_MS, (unsigned long)APP_CANCEL_WINDOW_MS,
               (int)(APP_HEIGHT_FALL_M * 1000.0f));
    log_printf("[cfg] stay watch=%lums warn_extra=%lums answer=%lums\r\n",
               (unsigned long)APP_STAY_WATCH_MS, (unsigned long)APP_STAY_WARNING_MS,
               (unsigned long)APP_STAY_ANSWER_WAIT_MS);
    log_printf("[cfg] mq over=%u hyst=%u v5=%u\r\n", (unsigned)APP_MQ_OVER_RAW,
               (unsigned)APP_MQ_CLEAR_HYST_RAW, (unsigned)APP_V5_PRESENT_RAW);
}
