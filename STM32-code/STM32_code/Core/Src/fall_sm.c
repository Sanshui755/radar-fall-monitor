/**
 * fall_sm.c —— 跌倒 / 久滞判定状态机实现
 *
 * @module 纯逻辑模块（不碰 HAL），在主机用 gcc 跑 191 项单测（test_fall_sm）。
 *   sm_step() 在 1 ms 主循环第 5 步调用；输入 sm_in_t 由 app.c 第 4 步组装。
 *
 * @design 全部用整数毫秒比较（README §3.3）：Cortex-M3 没有 FPU，
 *   浮点比较走 __aeabi_fcmp* 软件模拟，在 1 ms 主循环里既没必要也浪费。
 *   高度统一换算成毫米（link_app.c 收到 0x01 后立即乘 1000），
 *   全工程只有「解析帧里的 IEEE754 字段」这一处碰浮点。
 *
 * @design 状态机总图与判据真源 = A3《判定与报警时效口径》§2.2（跌倒六态）
 *   与 §3.4（久滞四级）；取消窗口 30 s 从雷达上报时刻起算（A3 §1.3）。
 *
 * @warning 毫秒计时里 0 不是「空值」（README §3.7 的教训）：单测从 now=0
 *   开始跑，任何拿 0 当哨兵的写法（如 if (stay_start == 0)）都会失效。
 *   「是否已锚定」一律用显式 bool（stay_active）。
 */
#include "fall_sm.h"

#include <string.h>

#include "app_config.h"

/** @brief 填入默认配置；各字段取值来源见 app_config.h 对应宏的注释（A1/A3）。 */
void sm_cfg_default(sm_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->confirm_ms = APP_CONFIRM_WINDOW_MS;
    cfg->cancel_ms = APP_CANCEL_WINDOW_MS;
    cfg->height_fall_mm = (int32_t)(APP_HEIGHT_FALL_M * 1000.0f);
    /* 文档 §2.2 要求「PIR 窗口内无活动」。这里留成可调：
     * 真实跌倒瞬间人砸到地上，HC-SR501 多半会触发一次，
     * 严格 0 会让确认几乎不可能通过。默认给 0（守文档），
     * 实测若确认率过低，改这个值并把理由写进论文实验章节。 */
    cfg->confirm_pir_max_ms = 0u;
    cfg->cancel_hold_ms = APP_CANCEL_HOLD_MS;
    cfg->stay_watch_ms = APP_STAY_WATCH_MS;
    cfg->stay_warning_extra_ms = APP_STAY_WARNING_MS;
    cfg->stay_answer_wait_ms = APP_STAY_ANSWER_WAIT_MS;
    cfg->stay_quiet_window_ms = APP_STAY_QUIET_WINDOW_MS;
    cfg->stay_quiet_max_ms = APP_STAY_QUIET_MAX_MS;
    cfg->scene = (uint8_t)APP_SCENE_DEFAULT;
}

/** @brief 复位两台状态机到初始态并锚定时间基准。
 *  @param  now_ms  调用时刻的毫秒值（HAL_GetTick），t_enter/t_last 都锚到它，
 *                  保证「进入态时长」从 0 起算而不是从一个随机差值起算。*/
void sm_init(sm_t *sm, uint32_t now_ms)
{
    if (sm == NULL) {
        return;
    }
    memset(sm, 0, sizeof(*sm));
    sm->fall = SM_IDLE;
    sm->stay = STAY_NONE;
    sm->t_last = now_ms;
    sm->t_enter = now_ms;
}

/* ------------------------------------------------------------------ */
/* PIR 60 s 滑动窗                                                    */
/* ------------------------------------------------------------------ */

/**
 * 维护 1 s 分桶的滑动窗：每满 1 s 记一格「该秒内 PIR 活动了多久」，
 * 单位 100 ms（0..10），60 格正好 60 s。
 * 用分桶而不是环形时间戳链，是为了在 STM32 上省 RAM 和比较次数。
 */
static void pir_window_step(sm_t *sm, bool pir_active, uint32_t dt)
{
    if (pir_active) {
        sm->pir_ms_in_sec += dt;
    }
    sm->sec_acc_ms += dt;

    while (sm->sec_acc_ms >= 1000u) {
        sm->sec_acc_ms -= 1000u;
        uint32_t in_sec = sm->pir_ms_in_sec;
        if (in_sec > 1000u) {
            in_sec = 1000u;
        }
        uint32_t units = in_sec / 100u;
        if (units > 10u) {
            units = 10u;
        }
        sm->pir_sec[sm->pir_idx] = (uint8_t)units;
        sm->pir_idx = (uint8_t)((sm->pir_idx + 1u) % 60u);
        sm->pir_ms_in_sec = 0u;
    }
}

uint32_t sm_pir_quiet_ms(const sm_t *sm)
{
    if (sm == NULL) {
        return 0u;
    }
    uint32_t sum = 0u;
    for (uint8_t i = 0u; i < 60u; i++) {
        sum += (uint32_t)sm->pir_sec[i] * 100u;
    }
    return sum;
}

/* ------------------------------------------------------------------ */
/* 久滞                                                               */
/* ------------------------------------------------------------------ */

static void stay_reset(sm_t *sm, uint32_t now_ms)
{
    sm->stay = STAY_NONE;
    sm->stay_start = now_ms;
    sm->stay_active = false;
    sm->t_ask = 0u;
}

/**
 * 久滞推进。只在 OCCUPIED 里跑：
 * 跌倒流程优先，一旦进入 SUSPECTED_FALL 就把久滞清零，
 * 否则报警时还在问「您需要帮助吗」会很混乱。
 */
static void stay_step(sm_t *sm, const sm_cfg_t *cfg, const sm_in_t *in,
                      sm_out_t *out, uint32_t quiet_ms)
{
    uint32_t now = in->now_ms;

    /* 人走了：清零，等下次有人重新计 */
    if (!in->radar_present) {
        stay_reset(sm, now);
        return;
    }

    if (!sm->stay_active) {
        sm->stay_active = true;
        sm->stay_start = now;
    }

    /* 有明显活动：不是「低位静止」，直接把停留计时挪到现在 */
    if (quiet_ms >= cfg->stay_quiet_max_ms) {
        if (sm->stay != STAY_NONE) {
            stay_reset(sm, now);
        } else {
            sm->stay_start = now;
        }
        return;
    }

    /* 语音应答 = 老人有反应，久滞计时重来 */
    if (in->voice_answer) {
        stay_reset(sm, now);
        return;
    }

    uint32_t dwell = (uint32_t)(now - sm->stay_start);

    /* 预警 / 无应答阶段被取消：停止声光，计时重来 */
    if ((sm->stay == STAY_WARNING || sm->stay == STAY_NO_RESPONSE) && in->cancel_req) {
        out->voice_cancel = true;
        stay_reset(sm, now);
        return;
    }

    if (sm->stay == STAY_NONE) {
        if (dwell >= cfg->stay_watch_ms) {
            sm->stay = STAY_WATCH; /* L1：只记录，没有本地动作（§5） */
        }
        return;
    }

    if (sm->stay == STAY_WATCH) {
        if (dwell >= (cfg->stay_watch_ms + cfg->stay_warning_extra_ms)) {
            sm->stay = STAY_WARNING;
            sm->t_ask = now;
            out->tone_on = true;
            out->voice_ask = true;
            out->voice_stay = true;
            out->stay_stage = SL_STAY_STAGE_WARNING;
            out->stay_sev = 2u;
            out->stay_seconds = dwell / 1000u;
            out->stay_scene = cfg->scene;
        }
        return;
    }

    if (sm->stay == STAY_WARNING) {
        if (sm->t_ask != 0u && (uint32_t)(now - sm->t_ask) >= cfg->stay_answer_wait_ms) {
            sm->stay = STAY_NO_RESPONSE;
            out->alarm_on = true;
            out->voice_help = true;
            out->stay_stage = SL_STAY_STAGE_NO_RESPONSE;
            out->stay_sev = 3u;
            out->stay_seconds = dwell / 1000u;
            out->stay_scene = cfg->scene;
        }
        return;
    }
}

/* ------------------------------------------------------------------ */
/* 跌倒                                                               */
/* ------------------------------------------------------------------ */

static void enter_occupied(sm_t *sm, uint32_t now_ms)
{
    sm->fall = SM_OCCUPIED;
    sm->t_enter = now_ms;
    /* 久滞从「首次有人」起算，所以进 OCCUPIED 就把计时锚定在此刻 */
    sm->stay_start = now_ms;
    sm->stay_active = true;
    sm->stay = STAY_NONE;
    sm->t_ask = 0u;
    sm->reported_local = false;
}

static void fill_fall_report(sm_out_t *out, uint8_t stage, uint8_t sev,
                            uint32_t t_radar, uint32_t t_local, uint8_t flags)
{
    out->fall_stage = stage;
    out->fall_sev = sev;
    out->fall_t_radar_ms = t_radar;
    out->fall_t_local_ms = t_local;
    out->fall_flags = flags;
}

/**
 * @brief 推进一拍状态机（1 ms 一次），跌倒与久滞两台机器在这里合流。
 * @param  in   输入快照（app.c 第 4 步组装：雷达/PIR/高度/语音事件/取消）。
 * @param  out  输出事件（一次性，读后即焚；memset 起步，无事件字段全 0）。
 * @note   跌倒链六态：IDLE→OCCUPIED→SUSPECTED_FALL(5s 确认窗)→
 *   LOCAL_ALARM(30s 取消窗, 起点 t_radar=雷达上报时刻 §1.3)→
 *   CONFIRMED(持续声光) / CANCELLED(保持 cancel_hold_ms 防抖)。
 *   确认判据 = 窗内 PIR 累计 ≤ confirm_pir_max_ms 且未见过「高度恢复」。
 * @note   fall_latch：信号有效期间只触发一次，信号退掉才复位——
 *   否则一条持续 3 s 的雷达跌倒标志会把 5 s 窗口连续触发三次。
 */
void sm_step(sm_t *sm, const sm_cfg_t *cfg, const sm_in_t *in, sm_out_t *out)
{
    if ((sm == NULL) || (cfg == NULL) || (in == NULL) || (out == NULL)) {
        return;
    }
    memset(out, 0, sizeof(*out));

    uint32_t now = in->now_ms;
    uint32_t dt = (uint32_t)(now - sm->t_last);
    if (dt > 1000u) {
        dt = 1000u; /* 掉电/长时间阻塞后不要把窗口一次跳过去 */
    }
    sm->t_last = now;

    pir_window_step(sm, in->pir_active, dt);
    uint32_t quiet_ms = sm_pir_quiet_ms(sm);

    /* 高度判据：整个确认窗口内不允许出现「高于阈值」的有效读数 */
    if (in->height_valid) {
        if (in->height_mm < cfg->height_fall_mm) {
            sm->saw_height_low = true;
        } else {
            sm->saw_height_high = true;
        }
    }

    bool fall_signal = in->radar_fall || in->tx2_level;
    if (!fall_signal) {
        sm->fall_latch = false; /* 信号退掉才允许下一次触发 */
    }

    switch (sm->fall) {
    case SM_IDLE:
        /* 2026-11-25 燃气报警路径（A3 §5 L3）：IDLE 态下 MQ 越限也应立即声光——
         * 燃气是「危害在场」事实，不依赖「有人在」判据（老人可能已昏迷）。
         * 取消语义：cancel_req 是一拍事件，故用 gas_muted 锁存——按一次取消
         * 即静音到气体散去（gas_over 回落）为止，否则松开按键立刻复响。
         * 状态不迁移（IDLE 保持，气体散去 over=false 自然停）。 */
        if (in->gas_over) {
            if (in->cancel_req) {
                sm->gas_muted = true;
            }
            if (!sm->gas_muted) {
                out->alarm_on = true;
            }
        } else {
            sm->gas_muted = false;   /* 气体散去 → 解除静音，下次可再报 */
        }
        if (in->radar_present) {
            enter_occupied(sm, now);
        }
        break;

    case SM_OCCUPIED:
        /* 2026-11-25 燃气报警路径（OCCUPIED 态同 IDLE，语义一致）：
         * gas_muted 锁存取消——按一次静音到气体散去；不迁移状态机。 */
        if (in->gas_over) {
            if (in->cancel_req) {
                sm->gas_muted = true;
            }
            if (!sm->gas_muted) {
                out->alarm_on = true;
            }
        } else {
            sm->gas_muted = false;
        }
        if (!in->radar_present) {
            sm->fall = SM_IDLE;
            sm->t_enter = now;
            stay_reset(sm, now);
            break;
        }

        if (fall_signal && !sm->fall_latch) {
            sm->fall_latch = true;
            sm->fall = SM_SUSPECTED_FALL;
            sm->t_enter = now;
            /* 取消窗口的起点：雷达上报时刻（§1.3）。
             * STM32 只能取「0x01 帧到达时刻」，见 fall_sm.h 顶部说明。 */
            sm->t_radar = now;
            sm->t_local = now;
            sm->pir_acc_ms = 0u;
            sm->saw_height_low = false;
            sm->saw_height_high = false;
            sm->reported_local = false;
            /* 跌倒优先，久滞让位 */
            stay_reset(sm, now);
            break;
        }

        stay_step(sm, cfg, in, out, quiet_ms);
        break;

    case SM_SUSPECTED_FALL: {
        if (in->pir_active) {
            sm->pir_acc_ms += dt;
        }

        /* 高度恢复 = 人站起来了，立刻判失败（等满 5 s 没意义） */
        if (sm->saw_height_high) {
            sm->candidates++;
            enter_occupied(sm, now);
            break;
        }

        if ((uint32_t)(now - sm->t_local) < cfg->confirm_ms) {
            break;
        }

        bool pir_ok = (sm->pir_acc_ms <= cfg->confirm_pir_max_ms);
        bool height_ok = (!sm->saw_height_high && sm->saw_height_low) || in->tx2_level;

        if (!pir_ok || !height_ok) {
            sm->candidates++; /* 无后果候选：记一次，回正常有人态 */
            enter_occupied(sm, now);
            break;
        }

        sm->fall = SM_LOCAL_ALARM;
        sm->t_enter = now;
        sm->alarms++;
        sm->reported_local = true;
        out->alarm_on = true;
        fill_fall_report(out, SL_FALL_STAGE_LOCAL_ALARM, 3u, sm->t_radar, sm->t_local,
                         (uint8_t)(in->tx2_level ? SL_FALL_FLAG_TX2 : 0u));
        break;
    }

    case SM_LOCAL_ALARM:
        out->alarm_on = true;

        if (in->cancel_req) {
            sm->fall = SM_CANCELLED;
            sm->t_enter = now;
            out->alarm_on = false;
            out->voice_cancel = true;
            fill_fall_report(out, SL_FALL_STAGE_CANCELLED, 1u, sm->t_radar, sm->t_local,
                             (uint8_t)(SL_FALL_FLAG_VOICE_CANCEL |
                                       (in->tx2_level ? SL_FALL_FLAG_TX2 : 0u)));
            break;
        }

        if ((uint32_t)(now - sm->t_radar) >= cfg->cancel_ms) {
            sm->fall = SM_CONFIRMED;
            sm->t_enter = now;
            fill_fall_report(out, SL_FALL_STAGE_CONFIRMED, 3u, sm->t_radar, sm->t_local,
                             (uint8_t)(in->tx2_level ? SL_FALL_FLAG_TX2 : 0u));
        }
        break;

    case SM_CONFIRMED:
        /* 已确认后继续声光，直到家属从 App 下发 0x11 或现场按键取消 */
        out->alarm_on = true;

        if (in->cancel_req) {
            sm->fall = SM_CANCELLED;
            sm->t_enter = now;
            out->alarm_on = false;
            out->voice_cancel = true;
            fill_fall_report(out, SL_FALL_STAGE_CANCELLED, 1u, sm->t_radar, sm->t_local,
                             SL_FALL_FLAG_VOICE_CANCEL);
            break;
        }
        if (!in->radar_present) {
            /* 人离开：报警自然结束，不额外上报（已确认事件已在库里） */
            sm->fall = SM_IDLE;
            sm->t_enter = now;
            stay_reset(sm, now);
        }
        break;

    case SM_CANCELLED:
        if ((uint32_t)(now - sm->t_enter) < cfg->cancel_hold_ms) {
            break;
        }
        if (in->radar_present) {
            enter_occupied(sm, now);
        } else {
            sm->fall = SM_IDLE;
            sm->t_enter = now;
            stay_reset(sm, now);
        }
        break;

    default:
        enter_occupied(sm, now);
        break;
    }
}

/** @brief 跌倒态名（日志/OLED 显示用；未知值返回 "?"）。 */
const char *sm_fall_name(sm_fall_t s)
{
    switch (s) {
    case SM_IDLE:           return "IDLE";
    case SM_OCCUPIED:       return "OCCUPIED";
    case SM_SUSPECTED_FALL: return "SUSPECTED_FALL";
    case SM_LOCAL_ALARM:    return "LOCAL_ALARM";
    case SM_CANCELLED:      return "CANCELLED";
    case SM_CONFIRMED:      return "CONFIRMED";
    default:                return "?";
    }
}

/** @brief 久滞态名（日志/OLED 显示用；未知值返回 "?"）。 */
const char *sm_stay_name(sm_stay_t s)
{
    switch (s) {
    case STAY_NONE:        return "NONE";
    case STAY_WATCH:       return "WATCH";
    case STAY_WARNING:     return "WARNING";
    case STAY_NO_RESPONSE: return "NO_RESPONSE";
    default:               return "?";
    }
}
