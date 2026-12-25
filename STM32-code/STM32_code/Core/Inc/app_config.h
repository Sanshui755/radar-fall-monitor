/**
  ******************************************************************************
  * @file    app_config.h
  * @brief   应用层集中配置：阈值、时间窗、超时、通道号、语音命令字。
  *
  * 设计约束（很重要，别往里加别的东西）：
  *   本文件只允许出现纯数字/纯字符串常量，不得 include 任何 HAL 头文件。
  *   原因是它同时被固件模块（Core/Src）和主机单元测试
  *   （STM32-code/test，用 MinGW gcc 编译）包含。
  *   一旦这里出现 GPIOA / GPIO_PIN_x 这类 HAL 宏，主机测试就会报
  *   fatal error: stm32f1xx_hal.h: No such file or directory。
  *   引脚相关的宏全部放在 board_pins.h（那个文件只在固件里 include）。
  *
  * 真源：docs/判定与报警时效口径.md 1.3/2/3、
  *       docs/通信协议_内部帧与MQTT主题表.md 1-3、
  *       docs/接线图与连线表.md 2.3（引脚在 board_pins.h）。
  * 本文件只把文档里的数搬成宏，不复制理由；改文档要回来对齐。
  ******************************************************************************
  */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

/* 版本 ----------------------------------------------------------------------*/
#define APP_VERSION_MAJOR   0
#define APP_VERSION_MINOR   1
#define APP_VERSION_PATCH   0
#define APP_VERSION_STR     "0.1.0"

/* 主循环节拍（TIM2 1 ms 中断推进）-------------------------------------------*/
#define APP_TICK_HZ         1000u
#define APP_TICK_MS         1u

/* ADC 通道（DMA 循环扫描，顺序必须与 CubeMX 的 Rank 一致）------------------
 * Rank1 = ADC_CHANNEL_0 / PA0 -> MQ-2 AO
 * Rank2 = ADC_CHANNEL_1 / PA1 -> MQ-4 AO
 * Rank3 = ADC_CHANNEL_4 / PA4 -> 5 V 母线经 1/2 分压
 * 注意：DMA 半满/全满中断里必须按 (CNDTR + i) % 3 换算索引（README §3.9），
 * 通道顺序与这里的 APP_ADC_IDX_* 是同一份契约。                            */
#define APP_ADC_BUF_LEN     3u
#define APP_ADC_IDX_MQ2     0u
#define APP_ADC_IDX_MQ4     1u
#define APP_ADC_IDX_V5      2u
#define APP_ADC_FULL_SCALE  4095u
#define APP_ADC_VREF_MV     3300u

/* MQ 阈值：相对阈值，不是浓度 -----------------------------------------------
 * 首轮经验初值，必须用实测数据标定后回来改这里。
 * 越限只在 0x03 帧里报 over_threshold，绝不报 ppm。                        */
#define APP_MQ_OVER_RAW         2200u /* 2026-12-15：1800 被基线漂移逼穿（24h 长稳末基线 1788，监视窗实测两次假越限触发燃气报警），抬高到 2200。真燃气实测 2800+ 不漏报；根治=动态基线（6.10 论文讨论） */
#define APP_MQ_CLEAR_HYST_RAW   150u  /* 回差随阈值同步放大（原 100） */
#define APP_MQ_WARMUP_MS        120000u /* 加热稳定期，期间不报越限 */

/* 5 V 母线检测：PA4 = 5 V/2 = 2.5 V -> raw 约 3102；
 * 判据取 4.5 V 对应约 2790，留回差防抖。                                   */
#define APP_V5_PRESENT_RAW      2790u
#define APP_V5_HYSTERESIS_RAW   100u

/* 跌倒判定（真源：判定与报警时效口径 1.3 / 2.2 / 2.3 / 2.4）----------------*/
#define APP_CONFIRM_WINDOW_MS   5000u   /* 确认窗口 */
#define APP_CANCEL_WINDOW_MS    30000u  /* 取消窗口，从雷达上报时刻起算 */
#define APP_CANCEL_HOLD_MS      5000u   /* 取消态保持多久再回 OCCUPIED */
#define APP_HEIGHT_FALL_M       0.65f   /* 雷达 0x0E0E 高度阈值 */

/* 久滞（真源：3.3 / 3.4）---------------------------------------------------*/
#define APP_STAY_WATCH_MS           300000u /* 观察期 5 min，只记录 */
#define APP_STAY_WARNING_MS         900000u /* 观察期之后再满 15 min（合计 20 min）进预警 */
#define APP_STAY_ANSWER_WAIT_MS     60000u  /* 询问后 60 s 无应答 -> 无应答级 */
#define APP_STAY_QUIET_WINDOW_MS    60000u  /* 活动量滑动窗 60 s */
#define APP_STAY_QUIET_MAX_MS       10000u  /* 窗口内 PIR 累计 < 10 s 视为静止 */

/* 雷达静默超时：只标异常，不当作久滞（真源：2.5）---------------------------*/
#define APP_RADAR_LOST_TIMEOUT_MS   60000u

/* 交互与显示 ----------------------------------------------------------------*/
#define APP_BTN_DEBOUNCE_MS     20u    /* PB8 按键消抖（board.c 按此采样） */
#define APP_OLED_REFRESH_MS     200u   /* OLED 重组/限频刷屏周期（§3.8） */
#define APP_WDG_FEED_MS         200u  /* 喂狗周期，必须显著小于 IWDG 的 1 s 超时（外部 TPL5010 预留）*/

/* 内部帧链路（真源：通信协议_内部帧与MQTT主题表 3、7.1）---------------------*/
#define APP_LINK_ACK_TIMEOUT_MS 200u  /* 等 0x12 的超时，与 ESP32 一致 */
#define APP_LINK_RETRY_MAX      3u    /* 超时最多重发 3 次 */
#define APP_LINK_PENDING_MAX    4u    /* 待确认队列深度 */
#define APP_LINK_RX_RING        256u  /* USART2 中断收 -> 主循环解析的环形缓冲 */
/* PIR 心跳周期：必须显著小于 ESP32 的 SL_LINK_SILENCE_MS=5000（stm32_link.c）。
 * 旧值 10 s > 5 s，平静时 ESP32 link_stm32 每 10 s 假翻转一次（双端审计 P1-1）；
 * 取 3 s 留双倍余量。变化仍立即上报，心跳只兜底。                        */
#define APP_LINK_PIR_HEARTBEAT_MS 3000u

/* 场景（0x13 帧 data[6]）----------------------------------------------------*/
#define APP_SCENE_BATH          1u
#define APP_SCENE_BEDROOM       2u
#define APP_SCENE_DEFAULT       APP_SCENE_BATH

/* SU-03T 语音（真源：通信协议 2 的 0x04 帧）---------------------------------
 * 2026-12-15 实机协议落定（平台 product_config.json + 固件包 readme）：
 * 模块串口输出帧 = AA 55 msgno [params] 55 AA，msgno 按 action_config 行为
 * 顺序编号（1=wakeup 2=help 3=cancel 4=answer）。voice.c 的状态机解析
 * 「帧头 AA 55 → msgno → 帧尾 55 AA」，本组宏即 msgno 取值（9600-8N1，
 * pin_config baud_rate=9600）。 */
#define APP_VOICE_HDR1          0xAAu /* 帧头第 1 字节 */
#define APP_VOICE_HDR2          0x55u /* 帧头第 2 字节 */
#define APP_VOICE_TAIL1         0x55u /* 帧尾第 1 字节 */
#define APP_VOICE_TAIL2         0xAAu /* 帧尾第 2 字节 */
#define APP_VOICE_RX_HELP       0x02u /* msgno=2：我不舒服（help） */
#define APP_VOICE_RX_CANCEL     0x03u /* msgno=3：取消报警（cancel） */
#define APP_VOICE_RX_ANSWER     0x04u /* msgno=4：我没事（answer） */
#define APP_VOICE_TX_HDR        0xA0u /* 播报帧头占位（voice_say 用） */
#define APP_VOICE_RX_RING       32u

/* SU-03T GPIO 边沿通道（2026-12-15 最终方案：平台仅支持 GPIO 输出控制）----
 * 三条命令词 → A25/A26/A27 输出脉冲 → PB12/PB13/PB14 上升沿。 */
#define APP_VOICE_GPIO_DEBOUNCE_MS 50u

/* OLED（SSD1306，地址按实物丝印确认；0x3C << 1 = 0x78）---------------------*/
#define APP_OLED_ADDR_PRIMARY   (0x3C << 1)
#define APP_OLED_ADDR_ALT       (0x3D << 1)
#define APP_OLED_I2C_TIMEOUT_MS 50u

#endif /* APP_CONFIG_H */
