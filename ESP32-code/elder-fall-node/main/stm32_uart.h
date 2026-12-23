/**
 * 链路 B：STM32 <-> ESP32 的 UART 驱动
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §1–§3
 * 引脚：docs/接线图与连线表.md —— ESP32 GPIO15=TX -> STM32 PA3(USART2_RX)，
 *       ESP32 GPIO16=RX <- STM32 PA2(USART2_TX)
 *
 * 本模块只负责「字节进、帧出」与「帧进、字节出」，不含业务判定。
 * 帧编解码在 stm32_link.c，两者用同一个 UART。
 *
 * 线程/任务上下文：回调 cb 在 stm32_rx 接收任务里执行——0x10/0x13 的
 * 0x12 确认必须在那里当场发出（STM32 只等 200 ms，README §链路 B 确认
 * 机制、A1 §7.1①），所以回调里只允许「解析 + 回确认 + 事件入队」，
 * 任何 Flash/MQTT 操作都留给主循环。
 */
#ifndef STM32_UART_H
#define STM32_UART_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "stm32_link.h"

/** UART 端口号（UART1 给雷达，这里用 UART2）。*/
#define STM32_UART_PORT 2
#define STM32_UART_TX_GPIO 15
#define STM32_UART_RX_GPIO 16
#define STM32_UART_BAUD 115200

/** 收到一帧完整内部帧时回调（在接收任务上下文执行）。*/
typedef void (*stm32_frame_cb_t)(const sl_frame_t *fr, void *user);

/** 初始化 UART 并启动接收任务。*/
esp_err_t stm32_uart_init(stm32_frame_cb_t cb, void *user);

/** 发送一帧（内部加互斥，可在任意任务调用）。*/
esp_err_t stm32_uart_send(const uint8_t *buf, size_t len);

/** 累计收帧统计。*/
void stm32_uart_get_stats(uint32_t *frames_ok, uint32_t *frames_err);

/** 距上次成功收帧的毫秒数（用于判断链路是否还活着）。*/
uint32_t stm32_uart_silence_ms(void);

#endif /* STM32_UART_H */
