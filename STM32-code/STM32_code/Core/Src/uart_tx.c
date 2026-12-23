/**
  * uart_tx.c —— 非阻塞串口发送实现（voice / log 的公共底座）
  *
  * @module 运行上下文：
  *   - uart_tx_put() / uart_tx_poll() 在 1 ms 主循环调用；
  *   - uart_tx_on_complete() 在 USART 发送完成**中断**里被调
  *     （app.c 的 HAL_UART_TxCpltCallback 分发）。
  * @design 为什么要非阻塞：直接 HAL_UART_Transmit 一行日志 ~1ms@115200，
  *   会顶住 1 ms 节拍。做法：环形缓冲 + HAL_UART_Transmit_IT 分块发送，
  *   主循环每拍只「补一脚」。
  * @warning uart_tx_on_complete 必须真的被接进 TxCpltCallback——曾因零调用
  *   导致 busy 永不清零、SU-03T 只能播第一句（README §3.12 接线缺口之一；
  *   编译器对「没人调用的外部函数」不产生任何警告）。
  */
#include "uart_tx.h"

#include <stddef.h>
#include <string.h>

/** 环形缓冲当前占用字节数（head 在前时避免减法下溢：先加回容量再取模）。 */
static uint16_t used(const uart_tx_t *t)
{
    return (uint16_t)((uint16_t)(t->head + UART_TX_RING - t->tail) % UART_TX_RING);
}

/** @brief 绑定 UART 句柄并清空缓冲。 */
void uart_tx_init(uart_tx_t *t, UART_HandleTypeDef *hu)
{
    if (t == NULL) {
        return;
    }
    memset(t, 0, sizeof(*t));
    t->hu = hu;
}

/**
 * @brief  把一段字节入队并尝试立刻启动发送。
 * @param  buf/len 待发数据；整段要么全进、要么整段丢弃（计数 dropped），
 *         避免半截帧上线干扰对端解析。
 * @return true=已全部入队（发送由中断推进）；false=参数非法或剩余空间不足。
 */
bool uart_tx_put(uart_tx_t *t, const uint8_t *buf, uint16_t len)
{
    if ((t == NULL) || (t->hu == NULL) || (buf == NULL) || (len == 0u)) {
        return false;
    }
    if (len > (uint16_t)(UART_TX_RING - 1u - used(t))) {
        t->dropped += len;
        return false;
    }
    for (uint16_t i = 0u; i < len; i++) {
        t->ring[t->head] = buf[i];
        t->head = (uint16_t)((uint16_t)(t->head + 1u) % UART_TX_RING);
    }
    uart_tx_poll(t);
    return true;
}

/** @brief 空闲时从环形缓冲取最多 UART_TX_CHUNK 字节启动中断发送；忙则直接返回。 */
void uart_tx_poll(uart_tx_t *t)
{
    if ((t == NULL) || (t->hu == NULL) || t->busy) {
        return;
    }
    uint16_t n = used(t);
    if (n == 0u) {
        return;
    }
    if (n > UART_TX_CHUNK) {
        n = UART_TX_CHUNK;
    }
    for (uint16_t i = 0u; i < n; i++) {
        t->chunk[i] = t->ring[t->tail];
        t->tail = (uint16_t)((uint16_t)(t->tail + 1u) % UART_TX_RING);
    }
    t->busy = true;
    if (HAL_UART_Transmit_IT(t->hu, t->chunk, n) != HAL_OK) {
        t->busy = false;
    }
}

/** @brief 发送完成中断回调：清 busy，让下一次 poll 能继续发后续块。 */
void uart_tx_on_complete(uart_tx_t *t)
{
    if (t == NULL) {
        return;
    }
    t->busy = false;
}

/** @brief 累计被丢弃的字节数（诊断日志用；只增不清）。 */
uint32_t uart_tx_dropped(const uart_tx_t *t)
{
    return (t == NULL) ? 0u : t->dropped;
}
