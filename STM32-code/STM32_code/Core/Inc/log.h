/**
  * log.h —— USART1 调试串口日志（115200-8-N-1）
  *
  * 为什么要自己写而不用 printf 重定向：
  *   1) newlib-nano 的 printf 重定向通常是阻塞写，1 ms 主循环里
  *      一次 100 字节输出就是约 8.7 ms，会把节拍拖垮；
  *   2) 日志必须能丢：串口堵住时丢日志，不能堵住状态机。
  * 所以这里用环形缓冲 + HAL_UART_Transmit_IT，满了就丢并计数。
  */
#ifndef LOG_H
#define LOG_H

#include <stdbool.h>
#include <stdint.h>

/** 初始化环形缓冲（USART1 已由 MX_USART1_UART_Init 初始化）。*/
void log_init(void);

/** USART1 TX 完成回调里调用（由 HAL_UART_TxCpltCallback 转发）。*/
void log_tx_complete_isr(void);

/** 主循环里调用：若串口空闲且有积压，启动下一段发送。*/
void log_poll(void);

/** 格式化输出（vsnprintf 到栈上 128 B，超长截断）。返回入队字节数。*/
int log_printf(const char *fmt, ...);

/** 已丢弃的字节数（缓冲满时）。*/
uint32_t log_dropped(void);

/** 上电自检：打印版本与配置摘要。*/
void log_banner(void);

#endif /* LOG_H */
