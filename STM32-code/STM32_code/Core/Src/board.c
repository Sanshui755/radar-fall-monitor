/**
  * board.c —— 板级驱动实现
  *
  * @module 运行上下文（README §5.1）：
  *   - board_tick_isr() / ISR 上下文：TIM2 1 ms 中断里被 app_on_tick_isr() 调用，
  *     只做两次变量写，其余全部函数都在 1 ms 主循环里调用。
  *   - 只做「引脚电平 <-> 语义」的翻译，不含任何判定逻辑；判定一律在
  *     fall_sm.c，这样状态机才能在主机上跑纯逻辑单测（README §3.2）。
  *
  * @design 看门狗选型（README §3.10）：
  *   主用片内 IWDG（直接写 4 个寄存器，不启用 HAL_IWDG_MODULE_ENABLED——
  *   仓库里没有 stm32f1xx_hal_iwdg.c，开宏会在 CubeMX 重生成后链接失败）；
  *   外部 TPL5010（PB9 翻转）只作预留：片内 IWDG 只能复位 MCU，
  *   需要让外设供电域一起断电重启时才装芯片。
  */
#include "board.h"

#include <stddef.h>

#include "app_config.h"
#include "board_pins.h"

/* 片内独立看门狗 IWDG（主用）-------------------------------------------------
 * 时钟：LSI ≈ 40 kHz（独立于 HSE/PLL，主时钟跑飞时它照常计时）
 * PR = /64 → 计数 ≈625 Hz（LSI 30~60 kHz 实测漂移）；RLR = 625-1
 *   → 标称超时 1.0 s，实际落在 0.67~1.33 s（LSI 频偏）
 * 喂狗周期 APP_WDG_FEED_MS = 200 ms，留 5 倍余量
 * 注意：IWDG 一旦启动只能靠复位停止（STM32F1 的安全特性），所以启动点放在
 *       app_init() 末尾——初始化阶段卡死不会进入「复位—再卡」的循环。      */
#define IWDG_KEY_RELOAD        0x0000AAAAu
#define IWDG_KEY_ENABLE        0x0000CCCCu
#define IWDG_KEY_ACCESS_ENABLE 0x00005555u
#define IWDG_PRESCALER_DIV64   0x04u
#define IWDG_RELOAD_1S         625u

/* TIM2 1 ms 中断累加的毫秒数。volatile：ISR 写、主循环读。*/
static volatile uint32_t s_millis;
static volatile bool s_tick_flag;

/* 看门狗引脚当前电平（每次喂狗翻转）*/
static bool s_wdog_level;

/* 按键消抖状态 */
static bool s_btn_raw_last;
static bool s_btn_stable;
static uint32_t s_btn_change_ms;

static bool pin_is_high(GPIO_TypeDef *port, uint16_t pin)
{
    return HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET;
}

/**
 * @brief  启动片内独立看门狗 IWDG（标称 1 s 超时）。
 * @note   只能在 app_init() 的**最后一行**调用（README §3.10）：
 *         IWDG 一旦启动只能靠复位停止（F1 安全特性），放最后可避免
 *         「初始化卡死 -> 复位 -> 再卡死」的循环。副作用（有意）：
 *         Error_Handler() 的 while(1) 会在 1 s 后被 IWDG 打回重启。
 *         复位来源可查 RCC->CSR 的 IWDGRSTF。
 */
void board_watchdog_start(void)
{
    IWDG->KR = IWDG_KEY_ENABLE;          /* 启动，LSI 由硬件自动使能 */
    IWDG->KR = IWDG_KEY_ACCESS_ENABLE;   /* 允许改 PR/RLR */
    IWDG->PR  = IWDG_PRESCALER_DIV64;
    IWDG->RLR = IWDG_RELOAD_1S - 1u;
    while (IWDG->SR != 0u) {
        /* 等 PVU / RVU 同步完成，最长约 5 个 LSI 周期（~125 us）*/
    }
    IWDG->KR = IWDG_KEY_RELOAD;
}

/** @brief 板级初始化：毫秒计清零、输出全灭、按键消抖采初值。
 *  @note  按键上电先读一次作为消抖基准，否则首次扫描会把「未按下」
 *         误当成电平变化，白等一个消抖周期才稳定。*/
void board_init(void)
{
    s_millis = 0u;
    s_tick_flag = false;

    board_all_outputs_off();

    s_wdog_level = false;
    HAL_GPIO_WritePin(PIN_WDOG_PORT, PIN_WDOG, GPIO_PIN_RESET);

    /* 按键：上电时读一次作为初值，避免首次扫描误报按下 */
    s_btn_raw_last = pin_is_high(PIN_BUTTON_PORT, PIN_BUTTON);
    s_btn_stable = s_btn_raw_last;
    s_btn_change_ms = 0u;
}

/** @brief 取启动以来的毫秒数（TIM2 1 ms 中断累加，32 位回绕约 49.7 天）。*/
uint32_t board_millis(void)
{
    return s_millis;
}

/** @brief TIM2 1 ms 中断入口：只写两个变量，禁止在此做任何别的事。*/
void board_tick_isr(void)
{
    s_millis++;
    s_tick_flag = true;
}

/** @brief 取走一个 1 ms 节拍令牌；到点返回 true 并带出当前时刻。
 *  @param now_ms 输出：本次节拍的毫秒时刻（可为 NULL）。
 *  @return true=新节拍到（本轮 app_loop 该干活）；false=没到点直接 return。
 *  @note   「令牌」语义保证不会重复消费同一拍；这是全工程禁 HAL_Delay
 *          的替代机制（README 约束 3、§5.1）。*/
bool board_take_tick(uint32_t *now_ms)
{
    if (!s_tick_flag) {
        return false;
    }
    s_tick_flag = false;
    if (now_ms != NULL) {
        *now_ms = s_millis;
    }
    return true;
}

/** @brief 红色报警灯（PA5，高=亮）。 */
void board_led_red(bool on)
{
    HAL_GPIO_WritePin(PIN_LED_RED_PORT, PIN_LED_RED, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/** @brief 绿色链路灯（PA6，高=亮）；alarm_step 每拍按 link_ok 驱动常亮/灭。 */
void board_led_green(bool on)
{
    HAL_GPIO_WritePin(PIN_LED_GREEN_PORT, PIN_LED_GREEN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/** @brief 蜂鸣器（PB5）。2026-11-17 改：实机模块 MH-FMD 为「低电平触发」（A5 §1.1c），
 *  低 = 响；alarm 层语义不变（on = 响），极性在此反转。 */
void board_buzzer(bool on)
{
    HAL_GPIO_WritePin(PIN_BUZZER_PORT, PIN_BUZZER, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/** @brief 板载状态灯（PC13，低=亮）：链路 1 Hz 心跳 / 断链 4 Hz 快闪（app.c 第 11 步）。 */
void board_status_led(bool on)
{
    /* PC13 低电平点亮 */
    HAL_GPIO_WritePin(PIN_STATUS_LED_PORT, PIN_STATUS_LED, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/** @brief 三个报警输出全灭；上电 / 报警结束时用来压到确定态。 */
void board_all_outputs_off(void)
{
    board_led_red(false);
    board_led_green(false);
    board_buzzer(false);
}

/** @brief PB8 取消按键：消抖后取「按下沿」事件。
 *  @return true=本次调用检测到一次新按下（只在沿上返回一次，长按不重复触发）。
 *  @note   消抖窗 APP_BTN_DEBOUNCE_MS，内部用 board_millis() 做时间基准。
 *          本地取消三来源之一（README §3.12：曾因零调用整条链路失效，
 *          现并入 app_loop 第 4 步的 in.cancel_req）。*/
bool board_button_pressed(void)
{
    uint32_t now = s_millis;
    /* PIN_BUTTON_ACTIVE=0 表示低电平按下；统一成 pressed 语义 */
    bool raw = pin_is_high(PIN_BUTTON_PORT, PIN_BUTTON) == (PIN_BUTTON_ACTIVE != 0u);

    if (raw != s_btn_raw_last) {
        s_btn_raw_last = raw;
        s_btn_change_ms = now;
    }

    bool fired = false;
    if (raw != s_btn_stable && (uint32_t)(now - s_btn_change_ms) >= APP_BTN_DEBOUNCE_MS) {
        s_btn_stable = raw;
        if (raw) {
            fired = true; /* 只在按下沿上报一次 */
        }
    }
    return fired;
}

/** @brief PIR（PB0，HC-SR501 OUT，高=检测到活动）。判定输入，直接透传电平。 */
bool board_pir_active(void)
{
    return pin_is_high(PIN_PIR_PORT, PIN_PIR);
}

/** @brief 雷达 TX2 硬线（PB1，高=跌倒）。与 ESP32 GPIO4 并联、两端各读各（A9 §2.3）。 */
bool board_radar_tx2(void)
{
    return pin_is_high(PIN_RADAR_TX2_PORT, PIN_RADAR_TX2);
}

/** @brief 喂狗（app_loop 第 10 步，周期 APP_WDG_FEED_MS=200 ms，对 1 s IWDG 留 5 倍余量）。 */
void board_watchdog_feed(void)
{
    /* 主用：片内 IWDG 重装 */
    IWDG->KR = IWDG_KEY_RELOAD;

    /* 预留：外部 TPL5010（PB9 周期翻转）。未装芯片时该引脚空转，无副作用 */
    s_wdog_level = !s_wdog_level;
    HAL_GPIO_WritePin(PIN_WDOG_PORT, PIN_WDOG, s_wdog_level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/** @brief 读回红灯输出寄存器电平（上电自检用，见 app.c selftest_outputs）。
 *  @note   只能证明 MCU 侧配置正确，不能证明灯真的亮——那是实机验收的事。*/
bool board_led_red_state(void)
{
    return pin_is_high(PIN_LED_RED_PORT, PIN_LED_RED);
}

/** @brief 读回蜂鸣器输出寄存器电平（用途同上）。 */
bool board_buzzer_state(void)
{
    return pin_is_high(PIN_BUZZER_PORT, PIN_BUZZER);
}
