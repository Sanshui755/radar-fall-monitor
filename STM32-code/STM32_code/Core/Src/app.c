/**
  * app.c —— 应用层编排
  *
  * @module 运行上下文：
  *   - app_loop() 由 main.c while(1) 反复调用，靠 board_take_tick 限到
  *     1 ms 一拍（不足 1 ms 的调用直接返回，全非阻塞、无 HAL_Delay）；
  *   - app_on_uart2_rx/3_rx、app_on_tick_isr、HAL_UART_*Callback 在中断里。
  *
  * 数据流：
  *   ESP32 --USART2--> link_app --> sm_in --> fall_sm --> sm_out
  *        --> alarm(声光) / voice(播报) / link_app(上报 0x10 0x13)
  *   本地传感器 --> sensors --> sm_in，同时按变化上报 0x02 / 0x03
  *
  * @note  HAL_UART_TxCpltCallback 必须把 USART3 的完成事件转给 voice：
  *   这类「回调没接」的错误编译器完全不警告，是 §3.12 记录过的实坑。
  */
#include "app.h"

#include <stdio.h>
#include <string.h>

#include "alarm.h"
#include "app_config.h"
#include "board.h"
#include "fall_sm.h"
#include "link_app.h"
#include "log.h"
#include "main.h"
#include "oled.h"
#include "sensors.h"
#include "voice.h"

extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;
extern TIM_HandleTypeDef htim2;

/* USART2 / USART3 的单字节中断接收缓冲 */
static uint8_t s_rx2;
static uint8_t s_rx3;

static sm_t s_sm;
static sm_cfg_t s_cfg;
static uint32_t s_boot_ms;

/* 上报节流 */
static bool s_pir_last;
static uint32_t s_pir_sent_ms;
static uint16_t s_pir_active_ms;
static bool s_mq2_last_over;
static bool s_mq4_last_over;
static uint32_t s_mq_sent_ms;
static uint32_t s_wdg_ms;
static uint32_t s_status_ms;
static uint32_t s_diag_ms;

/* ---------------- 上报辅助 ---------------- */

/** @brief 变化即报 + 3 s 心跳发 PIR；active_ms 累计本次持续时长（封顶 60 s）。
 *  @note   心跳周期 APP_LINK_PIR_HEARTBEAT_MS：必须 < ESP32 的
 *   SL_LINK_SILENCE_MS(5 s)，否则平静时对端周期性假断链
 *   （双端审计 P1-1，2026-10-25 修复：10 s -> 3 s）。*/
static void report_pir(uint32_t now, bool active)
{
    if (active) {
        s_pir_active_ms = (uint16_t)(s_pir_active_ms + 1u < 60000u ? s_pir_active_ms + 1u : 60000u);
    } else if (s_pir_active_ms > 0u) {
        s_pir_active_ms = 0u;
    }

    /* 变化即报；不然心跳兜底，维持 ESP32 侧 link_ok */
    bool changed = (active != s_pir_last);
    if (changed || ((uint32_t)(now - s_pir_sent_ms) >= APP_LINK_PIR_HEARTBEAT_MS)) {
        link_app_send_pir(now, active, s_pir_active_ms);
        s_pir_last = active;
        s_pir_sent_ms = now;
    }
}

/** @brief 变化即报 + 30 s 心跳发 MQ2/MQ4 原始值。 */
static void report_mq(uint32_t now)
{
    const sensor_mq_t *m2 = sensors_mq2();
    const sensor_mq_t *m4 = sensors_mq4();

    bool changed = (m2->over != s_mq2_last_over) || (m4->over != s_mq4_last_over);
    if (changed || ((uint32_t)(now - s_mq_sent_ms) >= 30000u)) {
        link_app_send_mq(now, 2u, m2->raw, m2->over);
        link_app_send_mq(now, 4u, m4->raw, m4->over);
        s_mq2_last_over = m2->over;
        s_mq4_last_over = m4->over;
        s_mq_sent_ms = now;
    }
}

/* ---------------- 上电自检 ---------------- */

/** 声光输出回读自检：拉高后立刻读回引脚电平，能查出「引脚配错模式 / 焊反 /
  * 三极管没供电」这三类最常犯的硬件错误。整个自检 < 5 ms，不阻塞启动。
  * 只读回 GPIO 输出寄存器，不能证明外部器件真的响/亮——那是 §4.5 上板实测的事。*/
static void selftest_outputs(void)
{
    board_led_red(true);
    bool red = board_led_red_state();
    /* 2026-11-23：MH-FMD 低电平触发（board_buzzer 已反相），「验到响」要拉低。
     * v5 三连嘀：间隔 80→300ms。v4 等价三段仍"两强一弱/两声"——低触发模块
     * 连续方波驱动下响度衰减（压电腔余振/驱动恢复），80ms 间隔不足以复位，
     * 拉开到 300ms 给模块喘息。若仍不齐则判模块特性，接受两声即可。 */
    for (int i = 0; i < 3; i++) {
        board_buzzer(false);      /* 低 = 响 */
        HAL_Delay(150);
        board_buzzer(true);       /* 高 = 停 */
        HAL_Delay(300);
    }
    board_all_outputs_off();
    log_printf("[selftest] led_red=%s buzzer=beeped\r\n", red ? "ok" : "FAIL");
}

/** @brief 上电可见自检序列（2026-11-23 加）：红灯亮 1.5 s → 绿灯亮 1.5 s →
 *         全灭。裸眼直接判 PA5/PA6 引脚与外部 LED 好坏：哪只不亮且对应
 *         引脚无电压，即该路损坏。HAL_Delay 仅 3 s 且此时 IWDG 未启动、
 *         TIM2 节拍未开（调度未起），阻塞安全。 */
static void selftest_visual(void)
{
    board_led_red(true);
    HAL_Delay(1500);
    board_led_red(false);
    board_led_green(true);
    HAL_Delay(1500);
    board_led_green(false);
}

/* ---------------- 初始化 ---------------- */

/**
 * @brief 上电初始化全部分层模块（顺序即依赖序：board→log→sensors→voice→
 *        link→alarm→oled→sm），最后才启动 IWDG（见函数内注释 §3.10）。
 * @note   末尾挂 USART2/3 单字节中断接收并启动 TIM2 1 ms 节拍。*/
void app_init(void)
{
    board_init();
    log_init();
    log_banner();

    s_boot_ms = board_millis();

    sensors_init(s_boot_ms);
    voice_init();
    link_app_init(s_boot_ms);
    alarm_init();
    alarm_silence(); /* 明确把声光压到静音态，不依赖全局变量初值 */
    selftest_outputs();
    selftest_visual(); /* PA5/PA6 引脚+外部 LED 裸眼判决序列 */
    /* 屏没接 / 地址不对 / 没上拉都会安静返回，不影响任何判定链路 */
    oled_init();
    if (!oled_ok()) {
        log_printf("[oled] no panel at 0x3C/0x3D, display disabled\r\n");
    }

    sm_cfg_default(&s_cfg);
    sm_init(&s_sm, s_boot_ms);

    s_pir_last = false;
    s_pir_sent_ms = 0u;
    s_pir_active_ms = 0u;
    s_mq2_last_over = false;
    s_mq4_last_over = false;
    s_mq_sent_ms = 0u;
    s_wdg_ms = 0u;
    s_status_ms = 0u;
    s_diag_ms = 0u;

    /* 启动单字节中断接收：两个串口都用 Receive_IT + 完成回调重新挂上 */
    (void)HAL_UART_Receive_IT(&huart2, &s_rx2, 1u);
    (void)HAL_UART_Receive_IT(&huart3, &s_rx3, 1u);

    /* TIM2 1 ms 节拍 */
    (void)HAL_TIM_Base_Start_IT(&htim2);

    /* 片内 IWDG 放最后启动：此前任何一步初始化卡死都不会进「复位—再卡」循环。
     * 启动后主循环每 200 ms 喂一次（app_loop 第 10 步）。*/
    board_watchdog_start();

    log_printf("[app] init done, tick=%lums, iwdg=1s\r\n", (unsigned long)APP_TICK_MS);
}

/* ---------------- 中断转发 ---------------- */

/** @brief USART2（链路）单字节中断转发（stm32f1xx_it.c 里调用）。 */
void app_on_uart2_rx(uint8_t b)
{
    link_app_on_rx_byte(b);
}

/** @brief USART3（语音）单字节中断转发。 */
void app_on_uart3_rx(uint8_t b)
{
    voice_on_rx_byte(b);
}

/** @brief TIM2 1 ms 节拍中断转发（board.c 维护毫秒计数与 tick 令牌）。 */
void app_on_tick_isr(void)
{
    board_tick_isr();
}

/** HAL 接收完成回调（每个字节都会进来一次）*/
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        link_app_on_rx_byte(s_rx2);
        (void)HAL_UART_Receive_IT(&huart2, &s_rx2, 1u);
    } else if (huart->Instance == USART3) {
        voice_on_rx_byte(s_rx3);
        (void)HAL_UART_Receive_IT(&huart3, &s_rx3, 1u);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        log_tx_complete_isr();
    } else if (huart->Instance == USART3) {
        /* 释放 voice 的发送器：漏了这句只有第一句能播出去 */
        voice_on_tx_complete();
    }
}

/* ---------------- 主循环 ---------------- */

/**
 * @brief 1 ms 主循环（11 步固定顺序，见各步骤注释）。
 * @note   开头 board_take_tick 不到 1 ms 就直接返回——这是全工程
 *         「非阻塞 + 1 ms 节拍」的唯一闸门；任何步骤都不许阻塞 >1 ms。*/
void app_loop(void)
{
    uint32_t now;
    if (!board_take_tick(&now)) {
        return;
    }

    /* 1) 传感器采样（ADC 快照 + 回差判定）*/
    sensors_poll(now);

    /* 2) 链路解析 / 重发 */
    link_app_poll(now);
    const link_app_t *lk = link_app_status();

    /* 3) 语音事件 */
    voice_poll();
    voice_event_t ve;
    bool voice_answer = false;
    bool voice_cancel = false;
    bool voice_help = false;
    while ((ve = voice_take_event()) != VOICE_EV_NONE) {
        switch (ve) {
        case VOICE_EV_HELP:
            voice_help = true;
            link_app_send_voice(now, SL_VOICE_HELP);
            break;
        case VOICE_EV_CANCEL:
            voice_cancel = true;
            link_app_send_voice(now, SL_VOICE_CANCEL);
            break;
        case VOICE_EV_ANSWER:
            voice_answer = true;
            link_app_send_voice(now, SL_VOICE_ANSWER);
            break;
        default:
            break;
        }
    }

    /* 4) 组判定输入 */
    sm_in_t in;
    memset(&in, 0, sizeof(in));
    in.now_ms = now;

    bool pir = sensors_pir_active();
    bool tx2 = sensors_radar_tx2();

    /* 有人判据：优先用 ESP32 转发的 0x01（协议文档 §2.2 的正规方向）。
     * ESP32 固件已按 1 s 周期（边沿变化立即发）转发 present/is_fall/height_m，
     * 所以正常情况下走上面的分支，高度判据可用。
     * 下面的退化分支只在两种场合生效，论文里要写明：
     *   1) ESP32 是旧固件、从未发过 0x01；
     *   2) 超过 APP_RADAR_LOST_TIMEOUT_MS(60 s) 没收到 0x01（link_app 已清 radar_valid）。
     * 此时只有 PIR 电平与 TX2 硬线可用，没有高度信息。*/
    if (lk->radar_valid) {
        in.radar_present = lk->radar_present;
        in.radar_fall = lk->radar_fall;
        in.height_valid = lk->radar_height_valid;
        in.height_mm = lk->radar_height_mm;
    } else {
        in.radar_present = pir || tx2;
        in.radar_fall = false;
        in.height_valid = false;
        in.height_mm = 0;
    }
    in.tx2_level = tx2;
    in.pir_active = pir;
    /* 2026-11-25 补：燃气越限进本地报警路径（此前 over 只上云不报警，
     * 打火机实验 SWD 实证 over=1 无声光——功能缺口）。预热闭锁/回差
     * 已由 sensors 层处理，此处只传真事实。 */
    in.gas_over = (sensors_mq2()->over || sensors_mq4()->over);
    /* 取消请求三个来源：语音「取消」、家属 App 经 ESP32 的 0x11、板上 PB8 按键。
     * 按键是现场最直接的撤销手段（老人够不到手机、也说不清话时用）。*/
    bool btn_cancel = board_button_pressed();
    bool app_cancel = link_app_take_cancel(); /* 必须无条件取走，否则短路会把它留在标志里 */
    in.cancel_req = voice_cancel || app_cancel || btn_cancel;
    in.voice_answer = voice_answer;

    /* 5) 判定状态机 */
    sm_out_t out;
    sm_step(&s_sm, &s_cfg, &in, &out);

    /* 6) 声光 */
    alarm_step(now, out.alarm_on, out.tone_on, lk->link_ok);

    /* 7) 语音播报 */
    if (out.voice_help || voice_help) {
        (void)voice_say(1u);
    }
    if (out.voice_ask || out.voice_stay) {
        (void)voice_say(2u);
    }
    if (out.voice_cancel) {
        (void)voice_say(3u);
    }
    /* 0x14 播报请求是一次性事件，必须取走；否则每 1 ms 重播一次。*/
    uint8_t phrase = 0u;
    if (link_app_take_announce(&phrase)) {
        (void)voice_say(phrase);
    }

    /* 8) 上报 */
    if (out.fall_stage != 0u) {
        link_app_send_fall(now, out.fall_stage, out.fall_sev, out.fall_t_radar_ms,
                           out.fall_t_local_ms, out.fall_flags);
        log_printf("[fall] stage=%u sev=%u tr=%lu\r\n", (unsigned)out.fall_stage,
                   (unsigned)out.fall_sev, (unsigned long)out.fall_t_radar_ms);
    }
    if (out.stay_stage != 0u) {
        link_app_send_stay(now, out.stay_stage, out.stay_sev, out.stay_seconds,
                           out.stay_scene);
        log_printf("[stay] stage=%u sev=%u sec=%lu\r\n", (unsigned)out.stay_stage,
                   (unsigned)out.stay_sev, (unsigned long)out.stay_seconds);
    }
    report_pir(now, pir);
    report_mq(now);

    /* 9) OLED 状态刷新（模块内部限速 + 分页，单次最多阻塞 2 页）*/
    {
        oled_view_t ov;
        memset(&ov, 0, sizeof(ov));
        ov.fall_name = sm_fall_name(s_sm.fall);
        ov.stay_name = sm_stay_name(s_sm.stay);
        ov.mq2_raw = sensors_mq2()->raw;
        ov.mq4_raw = sensors_mq4()->raw;
        ov.mq2_over = sensors_mq2()->over;
        ov.mq4_over = sensors_mq4()->over;
        ov.v5_present = sensors_v5_present();
        ov.warm = sensors_warm();
        ov.link_ok = lk->link_ok;
        /* 云端状态：0x15 帧值 + 15 s 超时（ESP32 5 s 一发；停更即 Wi-Fi/MQTT 断）
         * 2026-12-15 加，OLED NET 显示——现场一眼区分链路 B 与云端断谁。 */
        ov.net_ok = lk->net_ok && ((now - lk->net_rx_ms) < 15000u);
        ov.radar_valid = lk->radar_valid;
        ov.pir_active = pir;
        ov.pending = link_app_pending();
        ov.tx_frames = lk->tx_frames;
        ov.rx_errors = lk->rx_errors;
        ov.height_valid = lk->radar_height_valid;
        ov.height_mm = lk->radar_height_mm;
        ov.uptime_s = (now - s_boot_ms) / 1000u;
        ov.ver = APP_VERSION_STR;
        oled_poll(now, &ov);
    }

    /* 10) 日志泵、诊断计数与看门狗 */
    log_poll();
    /* 每分钟一行统计：现场不接调试器也能判断是丢日志、丢语音帧还是屏超时。
     * 一行约 110 B，远小于 512 B 日志环形缓冲，不会被自身挤掉。*/
    if ((uint32_t)(now - s_diag_ms) >= 60000u) {
        s_diag_ms = now;
        log_printf("[stat] up=%lus link=%u tx=%lu rx=%lu err=%lu pend=%u logdrop=%lu voxerr=%lu olenerr=%lu\r\n",
                   (unsigned long)((now - s_boot_ms) / 1000u), lk->link_ok ? 1u : 0u,
                   (unsigned long)lk->tx_frames, (unsigned long)lk->rx_frames,
                   (unsigned long)lk->rx_errors, (unsigned)link_app_pending(),
                   (unsigned long)log_dropped(), (unsigned long)voice_errors(),
                   (unsigned long)oled_errors());
    }
    if ((uint32_t)(now - s_wdg_ms) >= APP_WDG_FEED_MS) {
        s_wdg_ms = now;
        board_watchdog_feed();
    }

    /* 11) 状态灯：1 Hz 心跳（链路异常时改为 4 Hz 快闪，便于现场判断）*/
    uint32_t period = lk->link_ok ? 1000u : 250u;
    if ((uint32_t)(now - s_status_ms) >= period) {
        s_status_ms = now;
        board_status_led(((now / period) % 2u) == 0u);
    }
}
