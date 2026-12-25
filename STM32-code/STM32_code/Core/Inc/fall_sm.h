/**
 * fall_sm.h —— 跌倒 / 久滞判定状态机（纯逻辑，可在主机单元测试）
 *
 * 口径真源：docs/判定与报警时效口径.md
 *   §2.2  IDLE -> OCCUPIED -> SUSPECTED_FALL -> LOCAL_ALARM -> CANCELLED / CONFIRMED
 *   §2.3  进 LOCAL_ALARM 立即声光，30 s 窗口只决定事件最终标记
 *   §2.4  LOCAL_ALARM 时刻即上报，取消后补发 CANCELLED
 *   §3.3/§3.4  久滞 WATCH(5 min) -> WARNING(再 15 min) -> NO_RESPONSE(询问后 60 s)
 *   §1.3  取消窗口从「雷达上报 is_fall 的时刻」起算，不是从本地报警起算
 *
 * 重要约定（写论文时要按这个说，别混）：
 *   - 本模块**不重写跌倒检测算法**，只在雷达判定之上叠加「确认 + 抑制」（§2.1）。
 *   - STM32 拿不到雷达原始串口（雷达 UART 只在 ESP32 侧），
 *     t_radar 取「ESP32 转发 0x01 帧到达 STM32 的时刻」，
 *     与 ESP32 自己记录的时刻相差一个内部帧传输时延（实测记录，<20 ms）。
 */
#ifndef FALL_SM_H
#define FALL_SM_H

#include <stdbool.h>
#include <stdint.h>

#include "sl_frame.h"

typedef enum {
    SM_IDLE = 0,       /**< 无人 */
    SM_OCCUPIED,       /**< 有人，正常 */
    SM_SUSPECTED_FALL, /**< 雷达报跌倒，确认窗口内 */
    SM_LOCAL_ALARM,    /**< 本地声光报警，30 s 取消窗口内 */
    SM_CANCELLED,      /**< 已取消 */
    SM_CONFIRMED,      /**< 窗口超时未取消，已确认 */
} sm_fall_t;

typedef enum {
    STAY_NONE = 0,
    STAY_WATCH,      /**< 5 min 观察期，只记录 */
    STAY_WARNING,    /**< 再满 15 min（合计 20 min），提示音 + 语音询问 */
    STAY_NO_RESPONSE /**< 询问后 60 s 无应答，声光报警 */
} sm_stay_t;

/** 可调参数。默认值由 sm_cfg_default() 给出（来自 app_config.h）。*/
typedef struct {
    uint32_t confirm_ms;      /**< 确认窗口 */
    uint32_t cancel_ms;       /**< 取消窗口（从 t_radar 起算） */
    int32_t height_fall_mm;   /**< 跌倒高度阈值（毫米整数，避免软浮点） */
    uint32_t confirm_pir_max_ms; /**< 确认窗口内允许的 PIR 活动上限，0=完全不许有 */
    uint32_t cancel_hold_ms;  /**< 取消后保持 CANCELLED 的时长 */
    uint32_t stay_watch_ms;   /**< 观察窗 */
    uint32_t stay_warning_extra_ms; /**< 观察窗之后再满多久进预警 */
    uint32_t stay_answer_wait_ms;   /**< 询问后等应答 */
    uint32_t stay_quiet_window_ms;  /**< 滑动窗长 */
    uint32_t stay_quiet_max_ms;     /**< 窗口内活动低于此值算「静止」 */
    uint8_t scene;            /**< SL_SCENE_BATH / SL_SCENE_BEDROOM */
} sm_cfg_t;

/** 每步输入。所有 flag 都是「本步观测到的事实」，不带记忆。*/
typedef struct {
    uint32_t now_ms;
    bool radar_present;
    bool radar_fall;  /**< 0x01 帧 is_fall */
    bool tx2_level;   /**< PB1 电平（已换算成「跌倒=高」语义） */
    bool height_valid;/**< 本轮是否拿到有效高度 */
    int32_t height_mm;
    bool pir_active;
    bool gas_over;    /**< MQ 越限（2026-11-25 补：本地燃气报警路径，A3 §5 L3）。
                           事实型输入不带记忆——回波/预热压制由 sensors 层负责 */
    bool cancel_req;  /**< 按键 / 语音取消词 / 0x11 帧，一次性事件 */
    bool voice_answer;/**< 语音应答词，一次性事件 */
} sm_in_t;

/** 每步输出（动作 + 需要上报的帧）。每步先清零再填。*/
typedef struct {
    bool alarm_on;   /**< 声光报警（L3 / 跌倒） */
    bool tone_on;    /**< 仅提示音（L2） */
    bool voice_ask;
    bool voice_stay;
    bool voice_help;
    bool voice_cancel;

    uint8_t fall_stage; /**< 0=无需上报，否则 SL_FALL_STAGE_* */
    uint8_t fall_sev;
    uint32_t fall_t_radar_ms;
    uint32_t fall_t_local_ms;
    uint8_t fall_flags;

    uint8_t stay_stage; /**< 0=无需上报，否则 SL_STAY_STAGE_* */
    uint8_t stay_sev;
    uint32_t stay_seconds;
    uint8_t stay_scene;
} sm_out_t;

typedef struct {
    sm_fall_t fall;
    sm_stay_t stay;

    uint32_t t_last;
    uint32_t t_enter;
    uint32_t t_radar;
    uint32_t t_local;
    uint32_t t_ask;
    uint32_t stay_start;
    bool stay_active;    /**< 久滞计时是否已锚定（用 0 当哨兵会和 now_ms=0 冲突）*/

    uint8_t pir_sec[60]; /**< 60 个 1 s 桶，单位 100 ms（0..10） */
    uint8_t pir_idx;
    uint32_t sec_acc_ms;
    uint32_t pir_ms_in_sec;

    uint32_t pir_acc_ms; /**< 确认窗口内 PIR 活动累计 */
    uint32_t candidates; /**< 确认失败（无后果候选）次数 */
    uint32_t alarms;     /**< 进入 LOCAL_ALARM 次数 */

    bool fall_latch;     /**< 已触发过，需信号复位才允许再次触发 */
    bool saw_height_low;
    bool saw_height_high;
    bool reported_local;
    bool gas_muted;      /**< 2026-11-25：燃气报警已被取消键静音，气体散去（over 落）后自动复位 */
} sm_t;

void sm_cfg_default(sm_cfg_t *cfg);
void sm_init(sm_t *sm, uint32_t now_ms);
void sm_step(sm_t *sm, const sm_cfg_t *cfg, const sm_in_t *in, sm_out_t *out);

/** 60 s 滑动窗内 PIR 累计活动毫秒（判断「低位静止」用）。*/
uint32_t sm_pir_quiet_ms(const sm_t *sm);

const char *sm_fall_name(sm_fall_t s);
const char *sm_stay_name(sm_stay_t s);

#endif /* FALL_SM_H */
