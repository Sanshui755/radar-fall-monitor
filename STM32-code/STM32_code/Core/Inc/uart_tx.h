/**
  * uart_tx.h —— 非阻塞串口发送（环形缓冲 + HAL_UART_Transmit_IT）
  *
  * 为什么不用 HAL_UART_Transmit 阻塞版：
  *   115200 bps 下 270 B 的一帧要 23 ms，主循环是 1 ms 节拍，
  *   阻塞发送会把状态机和 PIR 采样全都拖慢。
  * 语义：put 只管拷进环形缓冲，实际发送在 poll/中断里推进；
  *       缓冲满时 put 返回 false 并计数，调用方自己决定重试或丢弃。
  */
#ifndef UART_TX_H
#define UART_TX_H

#include <stdbool.h>
#include <stdint.h>

#include "main.h"

#define UART_TX_RING 512u
#define UART_TX_CHUNK 64u

typedef struct {
    UART_HandleTypeDef *hu;
    uint8_t ring[UART_TX_RING];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile bool busy;
    uint8_t chunk[UART_TX_CHUNK];
    volatile uint32_t dropped;
} uart_tx_t;

void uart_tx_init(uart_tx_t *t, UART_HandleTypeDef *hu);

/** 入队若干字节。返回 false 表示缓冲不够，一个字节都没写入。*/
bool uart_tx_put(uart_tx_t *t, const uint8_t *buf, uint16_t len);

/** 主循环里调用：若空闲且有积压就启动下一段中断发送。*/
void uart_tx_poll(uart_tx_t *t);

/** HAL_UART_TxCpltCallback 里转发（只转发给对应的实例）。*/
void uart_tx_on_complete(uart_tx_t *t);

uint32_t uart_tx_dropped(const uart_tx_t *t);

#endif /* UART_TX_H */
