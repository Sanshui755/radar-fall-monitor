/**
  * app.h —— 应用层入口（app_init / app_loop）
  *
  * 结构对应 项目文档/参考资料/硬件搭建说明书.md §4.4.1 的 11 步非阻塞主循环：
  *   sensors_poll -> link_app_poll -> voice_poll -> 组 sm_in_t -> sm_step
  *   -> alarm_step -> voice_say -> 上报 -> oled_poll -> log_poll+喂狗 -> 状态灯
  * 每一步都拆成独立模块，app.c 只做编排与数据搬运，不含任何判定逻辑。
  */
#ifndef APP_H
#define APP_H

#include <stdbool.h>
#include <stdint.h>

/** 上电初始化：必须在所有 MX_xxx_Init 之后、进主循环之前调用一次。*/
void app_init(void);

/** 主循环体：每个 1 ms 节拍调用一次（内部自己判 tick）。*/
void app_loop(void);

/** USART2（ESP32 内部帧）收到 1 字节时由中断回调转发。*/
void app_on_uart2_rx(uint8_t b);

/** USART3（SU-03T 语音）收到 1 字节时由中断回调转发。*/
void app_on_uart3_rx(uint8_t b);

/** TIM2 1 ms 更新中断转发。*/
void app_on_tick_isr(void);

#endif /* APP_H */
