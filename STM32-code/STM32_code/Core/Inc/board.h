/**
  * board.h —— 板级驱动：声光、按键、喂狗、毫秒节拍。
  *
  * 引脚分配在 board_pins.h；本模块是唯一碰 HAL_GPIO 的地方。
  * 主机单元测试不编译本文件（依赖 HAL）。
  */
#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>

/** 初始化：把输出拉到安全态（声光关、喂狗线低）。*/
void board_init(void);

/** 毫秒计数（TIM2 1 ms 中断里累加，单调递增，49 天回绕）。*/
uint32_t board_millis(void);

/** TIM2 更新中断里调用：推进毫秒计数并置该跑一次主循环的标志。*/
void board_tick_isr(void);

/** 主循环节拍：取一次自上电以来的毫秒数。有新节拍返回 true。*/
bool board_take_tick(uint32_t *now_ms);

/* 声光 ----------------------------------------------------------------------*/
void board_led_red(bool on);
void board_led_green(bool on);
void board_buzzer(bool on);
void board_status_led(bool on);
void board_all_outputs_off(void);

/* 按键：本次扫描若产生一次消抖后的按下事件返回 true */
bool board_button_pressed(void);

/* 输入 ----------------------------------------------------------------------*/
bool board_pir_active(void);
bool board_radar_tx2(void);

/* 看门狗：主用片内 IWDG（1 s 超时），外部 TPL5010 预留（PB9 周期翻转）。
 * board_watchdog_start() 必须在所有初始化之后调用——IWDG 启动后无法关闭。*/
void board_watchdog_start(void);
void board_watchdog_feed(void);   /* 周期 ≤ APP_WDG_FEED_MS(200 ms) 调一次 */

/* 自检用：读回输出引脚电平 */
bool board_led_red_state(void);
bool board_buzzer_state(void);

#endif /* BOARD_H */
