/**
 * test_fall_sm.c —— 判定状态机的主机单元测试
 *
 * 覆盖 docs/判定与报警时效口径.md 的关键口径，
 * 以及 项目文档/开工任务清单.md WP4 的 6 条验收项里可离线验证的部分。
 */
#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "fall_sm.h"

static int g_fail;
static int g_pass;

#define CHECK(cond, msg)                                                       \
    do {                                                                       \
        if (cond) {                                                            \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("  FAIL %s:%d  %s\n", __FILE__, __LINE__, msg);             \
        }                                                                      \
    } while (0)

#define CHECK_EQ_I(a, b, msg)                                                  \
    do {                                                                       \
        long _a = (long)(a), _b = (long)(b);                                   \
        if (_a == _b) {                                                        \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("  FAIL %s:%d  %s  got=%ld want=%ld\n", __FILE__, __LINE__, \
                   msg, _a, _b);                                               \
        }                                                                      \
    } while (0)

/** 一步输入的全部字段，省得每次写 10 个实参。*/
typedef struct {
    bool present;
    bool fall;
    bool tx2;
    bool hv;
    int32_t hmm;
    bool pir;
    bool cancel;
    bool answer;
    bool gas;
} in_t;

static void step(sm_t *sm, const sm_cfg_t *cfg, uint32_t now, const in_t *i,
                 sm_out_t *out)
{
    sm_in_t in;
    memset(&in, 0, sizeof(in));
    in.now_ms = now;
    in.radar_present = i->present;
    in.radar_fall = i->fall;
    in.tx2_level = i->tx2;
    in.height_valid = i->hv;
    in.height_mm = i->hmm;
    in.pir_active = i->pir;
    in.gas_over = i->gas;
    in.cancel_req = i->cancel;
    in.voice_answer = i->answer;
    sm_step(sm, cfg, &in, out);
}

/** 常规「有人、高度低、PIR 静」的基线输入。*/
static in_t base_in(void)
{
    in_t i;
    memset(&i, 0, sizeof(i));
    i.present = true;
    i.hv = true;
    i.hmm = 300; /* 0.3 m，低于 0.65 m 阈值 */
    return i;
}

/* ------------------------------------------------------------------ */

static void test_confirm_pass(void)
{
    printf("[fall] 5 s 确认窗口通过 -> LOCAL_ALARM\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);

    in_t i = base_in();
    sm_out_t out;
    uint32_t t = 0u;

    /* 先稳定进 OCCUPIED */
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.fall == SM_OCCUPIED, "occupied");

    /* 雷达报跌倒 */
    i.fall = true;
    t += 100u;
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.fall == SM_SUSPECTED_FALL, "suspected");
    CHECK_EQ_I(sm.t_radar, t, "t_radar = 上报时刻");

    /* 窗口内不应报警 */
    for (int k = 0; k < 40; k++) { /* 4 s */
        t += 100u;
        step(&sm, &cfg, t, &i, &out);
        CHECK(!out.alarm_on, "no alarm in window");
        CHECK_EQ_I(out.fall_stage, 0u, "no report in window");
    }

    /* 满 5 s（距 t_radar）→ 立即本地报警 + stage=2 上报 */
    bool got_alarm = false;
    bool got_report = false;
    for (int k = 0; k < 15 && !got_alarm; k++) {
        t += 100u;
        step(&sm, &cfg, t, &i, &out);
        if (out.alarm_on) {
            got_alarm = true;
        }
        if (out.fall_stage == SL_FALL_STAGE_LOCAL_ALARM) {
            got_report = true;
            CHECK_EQ_I(out.fall_sev, 3u, "L3 severity");
            CHECK_EQ_I(out.fall_t_radar_ms, sm.t_radar, "t_radar carried");
        }
    }
    CHECK(got_alarm, "alarm on");
    CHECK(got_report, "reported LOCAL_ALARM immediately");
    CHECK(sm.fall == SM_LOCAL_ALARM, "state LOCAL_ALARM");
}

static void test_confirm_fail_pir(void)
{
    printf("[fall] 确认窗口内 PIR 有活动 -> 退回 OCCUPIED 且记无后果候选\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i = base_in();
    uint32_t t = 0u;
    step(&sm, &cfg, t, &i, &out);

    i.fall = true;
    i.pir = true; /* 窗口内一直有活动 */
    for (int k = 0; k < 60; k++) { /* 6 s */
        t += 100u;
        step(&sm, &cfg, t, &i, &out);
        CHECK(!out.alarm_on, "never alarms");
    }
    CHECK(sm.fall == SM_OCCUPIED, "back to occupied");
    CHECK_EQ_I(sm.candidates, 1u, "candidate counted");
}

static void test_confirm_fail_height(void)
{
    printf("[fall] 高度恢复 -> 立即判失败，不等满窗口\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i = base_in();
    uint32_t t = 0u;
    step(&sm, &cfg, t, &i, &out);

    i.fall = true;
    t += 100u;
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.fall == SM_SUSPECTED_FALL, "suspected");

    i.fall = false;
    i.hmm = 1400; /* 1.4 m，站起来了 */
    t += 200u;
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.fall == SM_OCCUPIED, "immediately occupied");
    CHECK_EQ_I(sm.candidates, 1u, "candidate counted");
    CHECK(!out.alarm_on, "no alarm");
}

static void test_cancel_window_from_radar(void)
{
    printf("[fall] 30 s 取消窗口从 t_radar 起算（不是从进 LOCAL_ALARM 起算）\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i = base_in();
    uint32_t t = 0u;
    step(&sm, &cfg, t, &i, &out);

    i.fall = true;
    t += 1000u;
    step(&sm, &cfg, t, &i, &out);
    uint32_t t_radar = sm.t_radar;
    CHECK(sm.fall == SM_SUSPECTED_FALL, "suspected");

    /* 5 s 后进 LOCAL_ALARM（此时距 t_radar 已过 5 s） */
    while (sm.fall == SM_SUSPECTED_FALL) {
        t += 100u;
        step(&sm, &cfg, t, &i, &out);
    }
    CHECK(sm.fall == SM_LOCAL_ALARM, "local alarm");
    CHECK_EQ_I(t - t_radar, 5000, "entered alarm at t_radar+5s");

    /* t_radar + 29.9 s 仍是 LOCAL_ALARM（只过了 24.9 s 的报警态） */
    while ((uint32_t)(t - t_radar) < 29900u) {
        t += 100u;
        step(&sm, &cfg, t, &i, &out);
    }
    CHECK(sm.fall == SM_LOCAL_ALARM, "still alarm before t_radar+30s");

    /* 到 t_radar + 30 s 自动确认 */
    bool confirmed = false;
    for (int k = 0; k < 5 && !confirmed; k++) {
        t += 100u;
        step(&sm, &cfg, t, &i, &out);
        if (out.fall_stage == SL_FALL_STAGE_CONFIRMED) {
            confirmed = true;
            CHECK_EQ_I(out.fall_sev, 3u, "confirmed severity 3");
        }
    }
    CHECK(confirmed, "CONFIRMED reported at t_radar+30s");
    CHECK(sm.fall == SM_CONFIRMED, "state CONFIRMED");
    /* 关键：窗口是从 t_radar 起算，所以只用了 25 s 报警态 */
    CHECK_EQ_I(t - t_radar, 30000, "30 s measured from t_radar");
}

static void test_cancel_by_button(void)
{
    printf("[fall] 按键取消 -> 停声光 + 补发 CANCELLED\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i = base_in();
    uint32_t t = 0u;
    step(&sm, &cfg, t, &i, &out);

    i.fall = true;
    while (sm.fall != SM_LOCAL_ALARM) {
        t += 100u;
        step(&sm, &cfg, t, &i, &out);
    }

    i.cancel = true;
    t += 100u;
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.fall == SM_CANCELLED, "cancelled");
    CHECK(!out.alarm_on, "alarm stopped immediately");
    CHECK_EQ_I(out.fall_stage, SL_FALL_STAGE_CANCELLED, "stage 4 reported");
    CHECK_EQ_I(out.fall_flags & SL_FALL_FLAG_VOICE_CANCEL, SL_FALL_FLAG_VOICE_CANCEL,
               "cancel flag");

    /* 取消后保持一段时间再回 OCCUPIED */
    i.cancel = false;
    i.fall = false;
    for (int k = 0; k < 60; k++) {
        t += 100u;
        step(&sm, &cfg, t, &i, &out);
    }
    CHECK(sm.fall == SM_OCCUPIED, "back to occupied after hold");
}

static void test_tx2_only(void)
{
    printf("[fall] 只有 TX2 硬线拉高（0x01 还没来）也能触发\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i = base_in();
    uint32_t t = 0u;
    step(&sm, &cfg, t, &i, &out);

    i.tx2 = true;
    t += 100u;
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.fall == SM_SUSPECTED_FALL, "tx2 triggers suspected");

    /* TX2 高电平本身就是高度判据的旁证，即使没有有效高度也放行 */
    i.hv = false;
    while (sm.fall == SM_SUSPECTED_FALL) {
        t += 100u;
        step(&sm, &cfg, t, &i, &out);
    }
    CHECK(sm.fall == SM_LOCAL_ALARM, "tx2 alone confirms");
    CHECK_EQ_I(out.fall_flags & SL_FALL_FLAG_TX2, SL_FALL_FLAG_TX2, "tx2 flag");
}

static void test_stay_10min_no_alarm(void)
{
    printf("[stay] 卫生间 10 min 不告警\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i = base_in();
    i.hmm = 1400; /* 站着/坐着，不是低位 */
    uint32_t t = 0u;
    bool alarm = false;
    bool warned = false;
    for (uint32_t e = 0; e <= 600000u; e += 1000u) {
        t = e;
        step(&sm, &cfg, t, &i, &out);
        alarm = alarm || out.alarm_on;
        warned = warned || (out.stay_stage != 0u);
    }
    CHECK(!alarm, "no alarm at 10 min");
    CHECK(!warned, "no stay report at 10 min");
    CHECK(sm.stay == STAY_WATCH, "in WATCH after 5 min");
}

static void test_stay_20min_warning(void)
{
    printf("[stay] 卫生间 20 min -> 预警(2级) + 询问；再 60 s 无应答 -> 无应答(3级)\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i = base_in();
    i.hmm = 1400;
    uint32_t t = 0u;
    bool warned = false;
    uint32_t t_warn = 0u;

    for (uint32_t e = 0; e <= 1200000u && !warned; e += 1000u) {
        t = e;
        step(&sm, &cfg, t, &i, &out);
        if (out.stay_stage == SL_STAY_STAGE_WARNING) {
            warned = true;
            t_warn = t;
            CHECK_EQ_I(out.stay_sev, 2u, "warning severity 2");
            CHECK(out.tone_on, "tone on");
            CHECK(out.voice_ask, "voice ask");
            CHECK(!out.alarm_on, "no L3 alarm at warning");
        }
    }
    CHECK(warned, "warning about 20 min");
    CHECK_EQ_I(t_warn, 1200000u, "warning at 20 min from first presence");

    /* 询问后 60 s 无应答 -> 无应答级 L3 */
    bool no_resp = false;
    for (int k = 0; k < 70 && !no_resp; k++) {
        t += 1000u;
        step(&sm, &cfg, t, &i, &out);
        if (out.stay_stage == SL_STAY_STAGE_NO_RESPONSE) {
            no_resp = true;
            CHECK_EQ_I(out.stay_sev, 3u, "no-response severity 3");
            CHECK(out.alarm_on, "L3 alarm on");
        }
    }
    CHECK(no_resp, "no-response after 60 s");
    CHECK_EQ_I(t, t_warn + 60000u, "60 s wait honoured");
}

static void test_stay_answer_resets(void)
{
    printf("[stay] 语音应答 -> 久滞计时重来\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i = base_in();
    i.hmm = 1400;
    uint32_t t = 0u;
    for (uint32_t e = 0; e <= 600000u; e += 1000u) {
        t = e;
        step(&sm, &cfg, t, &i, &out);
    }
    CHECK(sm.stay == STAY_WATCH, "watching");

    i.answer = true;
    t += 1000u;
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.stay == STAY_NONE, "reset after answer");
    CHECK_EQ_I(sm.stay_start, t, "timer restarted");
}

static void test_stay_movement_resets(void)
{
    printf("[stay] PIR 明显活动 -> 不算静止\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i = base_in();
    i.hmm = 1400;
    uint32_t t = 0u;
    for (uint32_t e = 0; e <= 600000u; e += 1000u) {
        t = e;
        i.pir = true; /* 60 s 窗内累计活动远超 10 s */
        step(&sm, &cfg, t, &i, &out);
    }
    CHECK(sm.stay == STAY_NONE, "never enters watch");
    CHECK(sm_pir_quiet_ms(&sm) >= 10000u, "activity measured");
}

static void test_idle_occupied(void)
{
    printf("[fall] 无人 <-> 有人\n");
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_out_t out;

    in_t i;
    memset(&i, 0, sizeof(i));
    uint32_t t = 0u;
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.fall == SM_IDLE, "stays idle");

    i = base_in();
    i.hmm = 1400;
    t += 1000u;
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.fall == SM_OCCUPIED, "enters occupied");

    i.present = false;
    t += 1000u;
    step(&sm, &cfg, t, &i, &out);
    CHECK(sm.fall == SM_IDLE, "leaves to idle");
}

/* ---------- [燃气] 2026-11-25 补：IDLE/OCCUPIED 态 gas_over 直接声光 ---------- */

static void test_gas_over_alarm(void)
{
    printf("[gas] IDLE gas_over -> alarm_on (no radar needed)\n");
    sm_t sm;
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_init(&sm, 0);

    in_t i;
    memset(&i, 0, sizeof(i));
    i.gas = true;
    sm_out_t out;
    step(&sm, &cfg, 1000, &i, &out);
    CHECK(out.alarm_on, "IDLE gas_over -> alarm_on");

    i.gas = false;
    step(&sm, &cfg, 2000, &i, &out);
    CHECK(!out.alarm_on, "gas cleared -> alarm off");

    CHECK(sm.fall == SM_IDLE, "fall state untouched");
}

static void test_gas_over_with_cancel(void)
{
    printf("[gas] OCCUPIED gas_over + cancel -> alarm off, fall preserved\n");
    sm_t sm;
    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_init(&sm, 0);

    in_t i = base_in();
    sm_out_t out;
    step(&sm, &cfg, 1000, &i, &out);
    CHECK(sm.fall == SM_OCCUPIED, "occupied");

    i.gas = true;
    step(&sm, &cfg, 2000, &i, &out);
    CHECK(out.alarm_on, "occupied gas_over -> alarm_on");

    i.cancel = true;
    step(&sm, &cfg, 2100, &i, &out);
    CHECK(!out.alarm_on, "cancel -> alarm off");
    CHECK(sm.fall == SM_OCCUPIED, "fall state preserved");

    /* 关键：松开按键后（cancel_req 回到 false）仍应保持静音——gas_muted 锁存 */
    i.cancel = false;
    step(&sm, &cfg, 2200, &i, &out);
    CHECK(!out.alarm_on, "muted persists after key release");

    /* 气体散去 -> 静音解除 */
    i.gas = false;
    step(&sm, &cfg, 2300, &i, &out);
    CHECK(!out.alarm_on, "no alarm when gas cleared");

    /* 再次越限 -> 重新报警（静音已解除） */
    i.gas = true;
    step(&sm, &cfg, 2400, &i, &out);
    CHECK(out.alarm_on, "re-armed after gas cleared");
}

int main(void)
{
    printf("=== fall_sm host tests ===\n");
    test_confirm_pass();
    test_confirm_fail_pir();
    test_confirm_fail_height();
    test_cancel_window_from_radar();
    test_cancel_by_button();
    test_tx2_only();
    test_stay_10min_no_alarm();
    test_stay_20min_warning();
    test_stay_answer_resets();
    test_stay_movement_resets();
    test_idle_occupied();
    test_gas_over_alarm();
    test_gas_over_with_cancel();
    printf("=== pass=%d fail=%d ===\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
