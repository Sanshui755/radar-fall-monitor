/**
  * alarm.c —— 声光模式实现
  *
  * @module 运行上下文：alarm_step() 在 1 ms 主循环第 6 步调用；纯输出映射，
  *   「要不要报」由 fall_sm 决定，这里只负责「怎么响怎么闪」。
  * @design 声光模式对齐 A3 §5 告警级别表：
  *   - L3 紧急（跌倒 LOCAL_ALARM / 久滞无应答）：红灯+蜂鸣器 1 s 周期、
  *     各 500 ms 通断——「一秒一通断」；
  *   - L2 预警（久滞 20 min）：每 3 s 短鸣 150 ms + 红灯同步闪。
  *   本地报警不因取消窗口延迟（A3 §2.3：进 LOCAL_ALARM 立即鸣响）。
  * @note   相位直接用 now_ms 取模而不是自维护计数器：省一个状态变量，
  *   且报警起点不依赖本模块上次被调用的时刻（久滞路径与跌倒路径共用）。
  */
#include "alarm.h"

#include "board.h"

#define ALARM_PERIOD_MS 1000u /* L3：响 500 ms / 停 500 ms */
#define TONE_PERIOD_MS 3000u  /* L2：每 3 s 短鸣 150 ms */
#define TONE_ON_MS 150u

static bool s_active;

/** @brief 复位并全灭输出（app_init 用；配合显式 silence 不依赖全局零值）。 */
void alarm_init(void)
{
    s_active = false;
    board_all_outputs_off();
}

/** @brief 立即静音（app_init 里明确压到静音态；取消报警走 alarm_step 的 off 路径）。 */
void alarm_silence(void)
{
    s_active = false;
    board_all_outputs_off();
}

/**
 * @brief  每拍驱动声光输出。
 * @param  alarm_on L3：红灯+蜂鸣 1 Hz 方波（优先级高）。
 * @param  tone_on  L2：3 s 周期短鸣（alarm_on 为真时被前者覆盖）。
 * @param  link_ok  链路健康，直接驱动绿灯常亮/灭（与报警无关的诊断灯）。
 * @note   s_active 只用于「报警刚结束时把输出压灭」——连续 off 拍反复写
 *         GPIO 没有意义，所以只在从活动转静止的那一拍写一次。
 */
void alarm_step(uint32_t now_ms, bool alarm_on, bool tone_on, bool link_ok)
{
    /* 链路指示灯：绿灯常亮 = 内部帧链路正常 */
    board_led_green(link_ok);

    if (alarm_on) {
        s_active = true;
        bool phase_on = ((now_ms % ALARM_PERIOD_MS) < (ALARM_PERIOD_MS / 2u));
        board_led_red(phase_on);
        board_buzzer(phase_on);
        return;
    }

    if (tone_on) {
        s_active = true;
        bool beep = (now_ms % TONE_PERIOD_MS) < TONE_ON_MS;
        board_led_red(beep);
        board_buzzer(beep);
        return;
    }

    if (s_active) {
        s_active = false;
        board_led_red(false);
        board_buzzer(false);
    }
}
