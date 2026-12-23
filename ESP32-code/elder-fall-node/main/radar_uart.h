#pragma once

/**
 * LD6002C 雷达 UART 驱动 —— 链路 A 的物理层。
 *
 * 真源：docs/通信协议_LD6002C_TF帧.md §9（串口物理参数）、附录 A（接线）
 *   UART 115200 / 8 / N / 1，无流控，IO 3.3V
 *   雷达 TX0(Pin7) -> ESP32 RX，雷达 RX0(Pin8) <- ESP32 TX
 *   雷达 P19(Pin3/Boot1) 必须接低电平后才能启动
 *
 * 引脚依据《毕业设计实施计划》§5.2 B 表：
 *   雷达 UART GPIO17(TX) / GPIO18(RX)，雷达 TX2 -> GPIO4，调试串口 GPIO43/44
 *
 * 设计要点：
 *   - 接收用 UART 事件队列 + 后台任务，一次性把 FIFO 读空再逐字节喂状态机，
 *     避免高波特率下丢字节。
 *   - 发送与接收分离：发送走互斥锁保护的小队列，不阻塞接收。
 *   - 本模块不解析业务，只把解出的帧回调出去。
 */

#include "ld6002c_tf.h"

#include "esp_err.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 默认引脚（实施计划 §5.2 B 表）。 */
#define RADAR_UART_PORT 1        /* UART_NUM_1，避开调试口 UART0 */
#define RADAR_UART_TX_GPIO 17
#define RADAR_UART_RX_GPIO 18
#define RADAR_UART_TX2_GPIO 4    /* 雷达 TX2 硬线跌倒输出，可作为串口丢帧兜底 */
#define RADAR_UART_BAUD 115200

/** 解出一帧时回调。在雷达接收任务上下文执行，不要在里面做阻塞操作。 */
typedef void (*radar_frame_cb_t)(const tf_frame_t *frame, void *user);

/** 初始化 UART（含事件队列）但不起任务。*/
esp_err_t radar_uart_init(radar_frame_cb_t cb, void *user);

/** 启动接收任务。必须在 radar_uart_init 成功之后调用。*/
esp_err_t radar_uart_start_task(void);

/** 发送一帧（阻塞直到送进硬件 FIFO）。*/
esp_err_t radar_uart_send(const uint8_t *buf, uint32_t len);

/** 读 TX2 电平（跌倒高电平）。返回 true 表示有跌倒指示。*/
bool radar_uart_tx2_is_fall(void);

/** 读取解码器统计。*/
void radar_uart_get_stats(uint32_t *frames_ok, uint32_t *frames_err);

/** 最近一次收到合法帧的毫秒时间戳（esp_timer 口径），用于判链路存活。*/
uint32_t radar_uart_last_frame_ms(void);

#ifdef __cplusplus
}
#endif
