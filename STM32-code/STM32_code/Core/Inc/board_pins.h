/**
  ******************************************************************************
  * @file    board_pins.h
  * @brief   GPIO 引脚分配（唯一允许出现 HAL 引脚宏的地方）。
  *
  * 为什么单独一个文件：
  *   app_config.h 要能在主机用 gcc 编译（无 HAL），所以引脚宏只能放这里。
  *   本文件只在固件里 include，主机测试不碰它。
  *
  * 真源：docs/接线图与连线表.md 2.3。改引脚先改文档再改这里。
  * CubeMX 的 .ioc 里已经把这些脚配好了（gpio.c），这里只做名字绑定。
  ******************************************************************************
  */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "main.h"

/* 本地输出：声光报警 --------------------------------------------------------*/
#define PIN_LED_RED_PORT    GPIOA
#define PIN_LED_RED         GPIO_PIN_5
#define PIN_LED_GREEN_PORT  GPIOA
#define PIN_LED_GREEN       GPIO_PIN_6
#define PIN_BUZZER_PORT     GPIOB
#define PIN_BUZZER          GPIO_PIN_5

/* 交互 ----------------------------------------------------------------------*/
#define PIN_BUTTON_PORT     GPIOB
#define PIN_BUTTON          GPIO_PIN_8  /* 内部上拉，按下为低 */
#define PIN_BUTTON_ACTIVE   0u

/* 外部看门狗预留：TPL5010 类，周期翻转喂狗（主用片内 IWDG，见 board.c）-----*/
#define PIN_WDOG_PORT       GPIOB
#define PIN_WDOG            GPIO_PIN_9

/* 输入 ----------------------------------------------------------------------*/
#define PIN_PIR_PORT        GPIOB
#define PIN_PIR             GPIO_PIN_0  /* HC-SR501 OUT，高 = 有活动 */
#define PIN_RADAR_TX2_PORT  GPIOB
#define PIN_RADAR_TX2       GPIO_PIN_1  /* 雷达硬件跌倒输出，高 = 跌倒 */

/* 板载状态灯（蓝 Pill 的 PC13，低电平点亮）----------------------------------*/
#define PIN_STATUS_LED_PORT GPIOC
#define PIN_STATUS_LED      GPIO_PIN_13
#define PIN_STATUS_LED_ON   0u

/* SU-03T 语音命令词 GPIO 边沿通道（2026-12-15，A25/A26/A27 → PB12/13/14）----*/
#define PIN_VOICE_HELP_PORT   GPIOB
#define PIN_VOICE_HELP        GPIO_PIN_12  /* 我不舒服 → help 脉冲 */
#define PIN_VOICE_CANCEL_PORT GPIOB
#define PIN_VOICE_CANCEL      GPIO_PIN_13  /* 取消报警 → cancel 脉冲 */
#define PIN_VOICE_ANSWER_PORT GPIOB
#define PIN_VOICE_ANSWER      GPIO_PIN_14  /* 我没事 → answer 脉冲 */

#endif /* BOARD_PINS_H */
