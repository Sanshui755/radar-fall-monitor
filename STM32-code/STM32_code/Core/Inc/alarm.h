/**
  * alarm.h —— 声光报警模式（把「要不要报」翻译成闪烁/断续鸣叫）
  *
  * 为什么不直接用 LED 常亮：常亮在夜间刺眼且耗电，断续模式更能引起注意，
  * 也便于和「链路正常」的绿灯区分。模式参数集中在 app_config.h。
  */
#ifndef ALARM_H
#define ALARM_H

#include <stdbool.h>
#include <stdint.h>

void alarm_init(void);

/**
  * 每毫秒节拍调用一次。
  *   alarm_on：L3 声光（跌倒 / 久滞无应答）
  *   tone_on ：L2 提示音（久滞预警）
  *   link_ok ：链路正常时绿灯常亮
  */
void alarm_step(uint32_t now_ms, bool alarm_on, bool tone_on, bool link_ok);

/** 取消/静音：立刻停掉声光（下一拍 alarm_step 会按状态重算）。*/
void alarm_silence(void);

#endif /* ALARM_H */
