/**
 * test_e2e_stack.c - software-in-the-loop end-to-end test (WP10 without boards).
 *
 * The chain under test is the real one:
 *
 *   fall_sm.c (STM32 decision)  ->  sl_frame.c (STM32 encoder)
 *     -> stm32_link.c/stm32_app.c (ESP32 decoder + duty layer, renamed symbols)
 *     -> uplink.c + app_json.c (ESP32 MQTT payload builder, real code)
 *
 * Nothing here re-implements the wire format: the bytes are produced by the
 * STM32 encoder and consumed by the ESP32 decoder, and the JSON is produced by
 * the ESP32 payload builder. The only duplicated logic is the field layout of
 * the 0x10/0x13/0x04/0x03 payloads (ESP32 main.c handle_event), which is
 * transcribed below with the exact same offsets.
 *
 * Keep this file ASCII-only: it is compiled with -Wall -Wextra -Werror.
 */
#include <stdio.h>
#include <string.h>

#include "fall_sm.h"
#include "sl_frame.h"

#include "esp_shim.h"
#include "esp_uplink_shim.h"

static unsigned g_pass;
static unsigned g_fail;

#define CHECK(cond, fmt, ...)                                                  \
    do {                                                                       \
        if (cond) {                                                            \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("  [FAIL] %s:%d  " fmt "\n", __FILE__, __LINE__,            \
                   ##__VA_ARGS__);                                             \
        }                                                                      \
    } while (0)

/* sl_event_kind_t values from the ESP32 side (stm32_app.h cannot be included
 * here: it redefines sl_frame_t / the SL_* macros of the STM32 headers). */
#define EV_NONE 0
#define EV_RADAR 1
#define EV_PIR 2
#define EV_MQ 3
#define EV_VOICE 4
#define EV_FALL 5
#define EV_STAY 6

#define TS_NOW 1793859787512LL /* 2026-11-05T14:23:07.512+08:00 */

/** Substring search. */
static bool has(const char *hay, const char *needle)
{
    return (hay != NULL) && (strstr(hay, needle) != NULL);
}

/** Pull the 8-digit event number out of ..."event_id":"bath01-00000007"... */
static uint32_t payload_eid(const char *p)
{
    const char *k = strstr(p, "\"event_id\":\"bath01-");
    if (k == NULL) {
        return 0u;
    }
    k += strlen("\"event_id\":\"bath01-");
    uint32_t v = 0u;
    for (unsigned i = 0u; i < 8u; i++) {
        if (k[i] < '0' || k[i] > '9') {
            return 0u;
        }
        v = v * 10u + (uint32_t)(k[i] - '0');
    }
    return v;
}

/* ------------------------------------------------------------------ */
/* helpers that mirror the STM32 / ESP32 duty layers                  */
/* ------------------------------------------------------------------ */

/** Same byte layout as link_app_send_fall() (0x10, 11 bytes). */
static size_t build_fall(uint8_t *buf, size_t cap, uint16_t seq,
                         const sm_out_t *out, uint32_t tick)
{
    uint8_t d[SL_LEN_FALL];
    d[0] = out->fall_stage;
    d[1] = out->fall_sev;
    sl_put_u32_le(&d[2], out->fall_t_radar_ms);
    sl_put_u32_le(&d[6], out->fall_t_local_ms);
    d[10] = out->fall_flags;
    return sl_encode_ex(buf, cap, seq, SL_CMD_FALL, d, (uint16_t)SL_LEN_FALL, tick);
}

/** Same byte layout as link_app_send_stay() (0x13, 7 bytes). */
static size_t build_stay(uint8_t *buf, size_t cap, uint16_t seq,
                         const sm_out_t *out, uint32_t tick)
{
    uint8_t d[SL_LEN_STAY];
    d[0] = out->stay_stage;
    d[1] = out->stay_sev;
    sl_put_u32_le(&d[2], out->stay_seconds);
    d[6] = out->stay_scene;
    return sl_encode_ex(buf, cap, seq, SL_CMD_STAY, d, (uint16_t)SL_LEN_STAY, tick);
}

/**
 * Feed one STM32 frame through the ESP32 decoder + duty layer, then reproduce
 * ESP32 main.c handle_event() for the fall command: pull the five fields out of
 * the payload and hand them to the real uplink code.
 */
static int esp32_handle_fall(const uint8_t *frame, size_t n, int *kind,
                             int *dup)
{
    esp_shim_frame_t view;
    int k = EV_NONE;
    int d = 0;
    (void)esp_shim_app_on_frame_view(frame, n, &view, &k, &d, NULL, 0u, NULL);
    if (kind != NULL) {
        *kind = k;
    }
    if (dup != NULL) {
        *dup = d;
    }
    if (k != EV_FALL) {
        return 0;
    }
    if (view.len < SL_LEN_FALL) {
        return 0;
    }
    uint8_t stage = view.data[0];
    uint8_t sev = view.data[1];
    uint32_t t_radar = sl_get_u32_le(&view.data[2]);
    uint32_t t_local = sl_get_u32_le(&view.data[6]);
    int tx2 = (view.data[10] & SL_FALL_FLAG_TX2) != 0u;
    return uplink_shim_event_fall((int)stage, (int)sev, t_radar, t_local, tx2,
                                  TS_NOW);
}

/** Same for the stay command (ESP32 main.c handle_event, SL_CMD_STAY). */
static int esp32_handle_stay(const uint8_t *frame, size_t n, int *kind,
                             int *dup)
{
    esp_shim_frame_t view;
    int k = EV_NONE;
    int d = 0;
    (void)esp_shim_app_on_frame_view(frame, n, &view, &k, &d, NULL, 0u, NULL);
    if (kind != NULL) {
        *kind = k;
    }
    if (dup != NULL) {
        *dup = d;
    }
    if (k != EV_STAY) {
        return 0;
    }
    if (view.len < SL_LEN_STAY) {
        return 0;
    }
    uint8_t stage = view.data[0];
    uint8_t sev = view.data[1];
    uint32_t stay_s = sl_get_u32_le(&view.data[2]);
    uint8_t scene = view.data[6];
    return uplink_shim_event_stay((int)stage, (int)sev, stay_s, (int)scene,
                                  TS_NOW);
}

/** Drive the machine until LOCAL_ALARM and return the triggering output. */
static bool drive_to_local_alarm(sm_t *sm, const sm_cfg_t *cfg, sm_in_t *in,
                                 sm_out_t *hit, uint32_t *t_alarm)
{
    in->radar_present = true;
    in->radar_fall = false;
    in->tx2_level = false;
    in->height_valid = false;
    in->pir_active = false;
    in->cancel_req = false;
    in->voice_answer = false;

    /* t=1000: someone is present -> OCCUPIED */
    in->now_ms = 1000u;
    sm_out_t out;
    sm_step(sm, cfg, in, &out);

    /* t=2000: radar reports a fall, height is low, TX2 confirms */
    in->now_ms = 2000u;
    in->radar_fall = true;
    in->tx2_level = true;
    in->height_valid = true;
    in->height_mm = 200;
    sm_step(sm, cfg, in, &out);
    if (sm->fall != SM_SUSPECTED_FALL) {
        return false;
    }

    /* keep the same evidence until the confirm window closes */
    for (uint32_t t = 3000u; t <= 20000u; t += 1000u) {
        in->now_ms = t;
        sm_step(sm, cfg, in, &out);
        if (out.fall_stage == SL_FALL_STAGE_LOCAL_ALARM) {
            *hit = out;
            *t_alarm = t;
            return true;
        }
    }
    return false;
}

/* ------------------------------------------------------------------ */
/* [1] fall: STM32 decision -> wire -> ESP32 -> MQTT payload          */
/* ------------------------------------------------------------------ */

static void case_fall_chain(void)
{
    printf("[1] fall chain: sm_step -> 0x10 -> ESP32 duty -> event/fall\n");
    uplink_shim_reset();
    esp_shim_reset();

    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_in_t in;
    memset(&in, 0, sizeof(in));
    sm_out_t hit;
    memset(&hit, 0, sizeof(hit));
    uint32_t t_alarm = 0u;

    CHECK(drive_to_local_alarm(&sm, &cfg, &in, &hit, &t_alarm),
          "should reach LOCAL_ALARM");
    CHECK(hit.fall_stage == SL_FALL_STAGE_LOCAL_ALARM, "stage=%u want 2",
          (unsigned)hit.fall_stage);
    CHECK(hit.fall_sev == 3u, "severity=%u want 3", (unsigned)hit.fall_sev);
    CHECK(hit.alarm_on, "local siren must be ON at LOCAL_ALARM");
    CHECK(hit.fall_t_radar_ms == 2000u, "t_radar=%lu want 2000",
          (unsigned long)hit.fall_t_radar_ms);
    CHECK((hit.fall_flags & SL_FALL_FLAG_TX2) != 0u, "TX2 flag must be set");
    CHECK(t_alarm == 7000u, "confirm window closes at 7000, got %lu",
          (unsigned long)t_alarm);

    uint8_t frame[SL_MAX_FRAME_LEN];
    size_t n = build_fall(frame, sizeof(frame), 0x0100u, &hit, 7000u);
    CHECK(n == 25u, "0x10 frame should be 25 bytes, got %u", (unsigned)n);
    CHECK(frame[0] == 0xEB && frame[1] == 0x90, "header EB 90");
    CHECK(frame[5] == SL_CMD_FALL, "cmd=0x10");

    int kind = -1;
    int dup = -1;
    CHECK(esp32_handle_fall(frame, n, &kind, &dup) == 1,
          "uplink must accept the event");
    CHECK(kind == EV_FALL, "ESP32 kind=%d want EV_FALL(5)", kind);
    CHECK(dup == 0, "first transmission must not be a duplicate");

    CHECK(uplink_shim_pub_count() == 1u, "exactly one publish, got %u",
          (unsigned)uplink_shim_pub_count());
    CHECK(strcmp(uplink_shim_last_topic(), "elder/bath01/event/fall") == 0,
          "topic=%s", uplink_shim_last_topic());
    CHECK(uplink_shim_last_retain() == 0, "event topics must not be retained");

    const char *p = uplink_shim_last_payload();
    CHECK(payload_eid(p) == 1u, "first event id must be 00000001, got %lu",
          (unsigned long)payload_eid(p));
    CHECK(has(p, "\"device_id\":\"bath01\""), "device_id");
    CHECK(has(p, "\"source\":\"stm32\""), "source=stm32");
    CHECK(has(p, "\"sensor_type\":\"mmwave\""), "sensor=mmwave");
    CHECK(has(p, "\"severity\":\"L3\""), "severity=L3");
    CHECK(has(p, "\"stage\":\"local_alarm\""), "stage=local_alarm");
    CHECK(has(p, "\"t_radar_ms\":2000"), "t_radar_ms");
    CHECK(has(p, "\"t_local_ms\":2000"), "t_local_ms");
    CHECK(has(p, "\"tx2_confirmed\":true"), "tx2_confirmed=true");
    CHECK(has(p, "\"offline_replayed\":false"), "offline_replayed=false");
    CHECK(has(p, "\"timestamp\":\"2026-11-05T14:23:07.512+08:00\""),
          "timestamp=%s", p);
    CHECK(has(p, "\"stay_seconds\":0"), "stay_seconds present");
}

/* ------------------------------------------------------------------ */
/* [2] fall confirmed (nobody cancelled within 30 s)                  */
/* ------------------------------------------------------------------ */

static void case_fall_confirmed(void)
{
    printf("[2] confirmed stage after the 30 s cancel window\n");
    /* Deliberately NOT reset here: this case continues the same node lifetime as
     * case 1, so the confirmed event must take the next event_id (2). */
    CHECK(uplink_shim_pub_count() == 1u, "case 2 expects case 1 to have published once");

    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_in_t in;
    memset(&in, 0, sizeof(in));
    sm_out_t hit;
    memset(&hit, 0, sizeof(hit));
    uint32_t t_alarm = 0u;
    CHECK(drive_to_local_alarm(&sm, &cfg, &in, &hit, &t_alarm), "reach alarm");

    sm_out_t out;
    memset(&out, 0, sizeof(out));
    bool confirmed = false;
    for (uint32_t t = t_alarm + 1000u; t <= t_alarm + 40000u; t += 1000u) {
        in.now_ms = t;
        sm_step(&sm, &cfg, &in, &out);
        if (out.fall_stage == SL_FALL_STAGE_CONFIRMED) {
            confirmed = true;
            break;
        }
    }
    CHECK(confirmed, "should reach CONFIRMED after cancel_ms");
    CHECK(out.fall_sev == 3u, "confirmed severity=%u want 3",
          (unsigned)out.fall_sev);
    CHECK((uint32_t)(in.now_ms - 2000u) >= cfg.cancel_ms,
          "confirm must wait the full 30 s window");

    uint8_t frame[SL_MAX_FRAME_LEN];
    size_t n = build_fall(frame, sizeof(frame), 0x0101u, &out, in.now_ms);
    int kind = -1;
    CHECK(esp32_handle_fall(frame, n, &kind, NULL) == 1, "uplink accepts");
    CHECK(kind == EV_FALL, "kind=%d", kind);
    const char *p = uplink_shim_last_payload();
    CHECK(has(p, "\"stage\":\"confirmed\""), "stage=confirmed");
    CHECK(payload_eid(p) == 2u, "confirmed event must reuse the next id (2), got %lu",
          (unsigned long)payload_eid(p));
    CHECK(uplink_shim_pub_count() == 2u, "two publishes so far, got %u",
          (unsigned)uplink_shim_pub_count());
}

/* ------------------------------------------------------------------ */
/* [3] reverse link: 0x11 from ESP32 cancels the local alarm          */
/* ------------------------------------------------------------------ */

static void case_cancel_from_app(void)
{
    printf("[3] reverse link: 0x11 -> CANCELLED (family pressed the button)\n");
    uplink_shim_reset();
    esp_shim_reset();

    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_in_t in;
    memset(&in, 0, sizeof(in));
    sm_out_t hit;
    memset(&hit, 0, sizeof(hit));
    uint32_t t_alarm = 0u;
    CHECK(drive_to_local_alarm(&sm, &cfg, &in, &hit, &t_alarm), "reach alarm");

    /* ESP32 sends 0x11 (LEN=0). Build it with the ESP32 encoder so the bytes
     * come from the sender's real code, then decode with the STM32 decoder. */
    uint8_t frame[SL_MAX_FRAME_LEN];
    size_t n = esp_shim_encode(frame, sizeof(frame), 0x0777u,
                               SL_CMD_CANCEL_ALARM, NULL, 0u, 0u);
    CHECK(n == 14u, "0x11 frame is 14 bytes, got %u", (unsigned)n);
    CHECK(frame[5] == SL_CMD_CANCEL_ALARM, "cmd=0x11");

    sl_dec_t dec;
    sl_dec_init(&dec);
    sl_frame_t fr;
    memset(&fr, 0, sizeof(fr));
    int res = SL_BYTE_MORE;
    for (size_t i = 0u; i < n; i++) {
        res = sl_dec_feed(&dec, frame[i], t_alarm, &fr);
        if (res == SL_BYTE_FRAME) {
            break;
        }
    }
    CHECK(res == SL_BYTE_FRAME, "STM32 must decode the cancel frame");
    CHECK(fr.cmd == SL_CMD_CANCEL_ALARM, "decoded cmd=0x%02X",
          (unsigned)fr.cmd);
    CHECK(fr.len == 0u, "LEN must be 0, got %u", (unsigned)fr.len);
    CHECK(fr.seq == 0x0777u, "seq=%u", (unsigned)fr.seq);

    /* link_app.c turns a received 0x11 into a one-shot cancel_req */
    in.now_ms = t_alarm + 1000u;
    in.cancel_req = true;
    sm_out_t out;
    sm_step(&sm, &cfg, &in, &out);
    CHECK(out.fall_stage == SL_FALL_STAGE_CANCELLED, "stage=%u want 4",
          (unsigned)out.fall_stage);
    CHECK(out.alarm_on == false, "siren must stop on cancel");
    CHECK(out.voice_cancel, "must play the cancel prompt");
    CHECK((out.fall_flags & SL_FALL_FLAG_VOICE_CANCEL) != 0u,
          "VOICE_CANCEL flag must be set");

    uint8_t f2[SL_MAX_FRAME_LEN];
    size_t n2 = build_fall(f2, sizeof(f2), 0x0102u, &out, in.now_ms);
    int kind = -1;
    CHECK(esp32_handle_fall(f2, n2, &kind, NULL) == 1, "uplink accepts");
    CHECK(kind == EV_FALL, "kind=%d", kind);
    const char *p = uplink_shim_last_payload();
    CHECK(has(p, "\"stage\":\"cancelled\""), "stage=cancelled");
    CHECK(has(p, "\"severity\":\"L1\""), "cancelled severity must be L1");
}

/* ------------------------------------------------------------------ */
/* [4] long stay: 20 min quiet -> STAY_WARNING -> event/stay          */
/* ------------------------------------------------------------------ */

static void case_stay_chain(void)
{
    printf("[4] long stay: 20 min quiet -> 0x13 -> event/stay\n");
    uplink_shim_reset();
    esp_shim_reset();

    sm_cfg_t cfg;
    sm_cfg_default(&cfg);
    sm_t sm;
    sm_init(&sm, 0u);
    sm_in_t in;
    memset(&in, 0, sizeof(in));
    in.radar_present = true;
    in.pir_active = false;

    sm_out_t out;
    memset(&out, 0, sizeof(out));
    bool warned = false;
    uint32_t t_warn = 0u;
    for (uint32_t t = 1000u; t <= 1300000u; t += 1000u) {
        in.now_ms = t;
        sm_step(&sm, &cfg, &in, &out);
        if (out.stay_stage == SL_STAY_STAGE_WARNING) {
            warned = true;
            t_warn = t;
            break;
        }
    }
    CHECK(warned, "should reach STAY_WARNING");
    CHECK(t_warn >= 1200000u, "warning comes after 20 min, got %lu",
          (unsigned long)t_warn);
    CHECK(out.stay_sev == 2u, "stay severity=%u want 2",
          (unsigned)out.stay_sev);
    CHECK(out.stay_seconds >= 1200u, "stay_seconds=%lu",
          (unsigned long)out.stay_seconds);
    CHECK(out.tone_on, "warning must beep");
    CHECK(out.voice_ask, "warning must ask the elder");

    uint8_t frame[SL_MAX_FRAME_LEN];
    size_t n = build_stay(frame, sizeof(frame), 0x0200u, &out, t_warn);
    CHECK(n == 21u, "0x13 frame is 21 bytes, got %u", (unsigned)n);
    CHECK(frame[5] == SL_CMD_STAY, "cmd=0x13");

    int kind = -1;
    CHECK(esp32_handle_stay(frame, n, &kind, NULL) == 1, "uplink accepts");
    CHECK(kind == EV_STAY, "kind=%d want EV_STAY(6)", kind);
    const char *p = uplink_shim_last_payload();
    CHECK(strcmp(uplink_shim_last_topic(), "elder/bath01/event/stay") == 0,
          "topic=%s", uplink_shim_last_topic());
    CHECK(has(p, "\"stage\":\"warning\""), "stage=warning");
    CHECK(has(p, "\"scene\":\"bath\""), "scene=bath (firmware sends the word)");
    CHECK(has(p, "\"severity\":\"L2\""), "severity=L2");
    CHECK(has(p, "\"sensor_type\":\"mmwave\""), "sensor=mmwave");
    CHECK(has(p, "\"stay_seconds\":1200"), "stay_seconds=%s", p);
}

/* ------------------------------------------------------------------ */
/* [5] state heartbeat                                                */
/* ------------------------------------------------------------------ */

static void case_state(void)
{
    printf("[5] state snapshot -> elder/bath01/state (retained)\n");
    uplink_shim_reset();

    CHECK(uplink_shim_state(1, 1, 1.94f, 1, 0, 412u, 0, 388u, 0, 1, 1,
                            "L3", TS_NOW) == 1,
          "state publish must be accepted");
    CHECK(strcmp(uplink_shim_last_topic(), "elder/bath01/state") == 0,
          "topic=%s", uplink_shim_last_topic());
    CHECK(uplink_shim_last_retain() == 1, "state must be retained");

    const char *p = uplink_shim_last_payload();
    CHECK(has(p, "\"device_id\":\"bath01\""), "device_id");
    CHECK(has(p, "\"online\":true"), "online");
    CHECK(has(p, "\"ts\":\"2026-11-05T14:23:07.512+08:00\""), "ts");
    CHECK(has(p, "\"present\":true"), "radar.present");
    CHECK(has(p, "\"height_m\":1.94"), "radar.height_m");
    CHECK(has(p, "\"link_ok\":true"), "radar.link_ok");
    CHECK(has(p, "\"pir_active\":false"), "pir_active");
    CHECK(has(p, "\"mq2\":{\"raw\":412,\"over\":false}"), "mq2");
    CHECK(has(p, "\"mq4\":{\"raw\":388,\"over\":false}"), "mq4");
    CHECK(has(p, "\"voice_ok\":true"), "voice_ok");
    CHECK(has(p, "\"link_stm32\":true"), "link_stm32");
    CHECK(has(p, "\"alarm_level\":\"L3\""), "alarm_level");
    CHECK(has(p, "\"fw\":{\"esp32\":\"0.1.0\",\"stm32\":\"0.1.0\"}"), "fw");
    CHECK(has(p, "\"cache_overflow\":false"), "cache_overflow");
}

/* ------------------------------------------------------------------ */
/* [6] offline -> cache -> replay (WP11 main scenario)                */
/* ------------------------------------------------------------------ */

static void case_offline_replay(void)
{
    printf("[6] offline: cache the event, replay with offline_replayed=true\n");
    uplink_shim_reset();

    uplink_shim_set_online(0);
    CHECK(uplink_shim_event_fall(2, 3, 2000u, 2000u, 1, TS_NOW) == 1,
          "offline event must be accepted into the cache");
    CHECK(uplink_shim_pub_count() == 0u, "nothing may be published offline");
    CHECK(uplink_shim_pending() == 1u, "pending=%u want 1",
          (unsigned)uplink_shim_pending());

    uplink_shim_set_online(1);
    CHECK(uplink_shim_pump_replay() == 1, "replay must publish one event");
    CHECK(uplink_shim_pub_count() == 1u, "pub=%u", (unsigned)uplink_shim_pub_count());
    CHECK(uplink_shim_pending() == 0u, "cache must be empty after replay");

    const char *p = uplink_shim_last_payload();
    CHECK(has(p, "\"offline_replayed\":true"), "offline_replayed=true");
    CHECK(payload_eid(p) == 1u, "replay must reuse the original id, got %lu",
          (unsigned long)payload_eid(p));
    CHECK(has(p, "\"timestamp\":\"2026-11-05T14:23:07.512+08:00\""),
          "device timestamp must be preserved on replay");
    CHECK(has(p, "\"stage\":\"local_alarm\""), "payload must survive the cache");
}

/* ------------------------------------------------------------------ */
/* [7] power cycle: no loss, no reuse, monotonic ids                  */
/* ------------------------------------------------------------------ */

static void case_power_cycle(void)
{
    printf("[7] power cycle: cache survives, event ids never go back\n");
    uplink_shim_reset();

    uplink_shim_set_online(0);
    CHECK(uplink_shim_event_fall(2, 3, 1000u, 1000u, 1, TS_NOW) == 1, "ev1");
    CHECK(uplink_shim_event_fall(3, 3, 30000u, 30000u, 1, TS_NOW) == 1, "ev2");
    CHECK(uplink_shim_event_stay(2, 2, 1200u, 1, TS_NOW) == 1, "ev3");
    CHECK(uplink_shim_pending() == 3u, "pending=%u want 3",
          (unsigned)uplink_shim_pending());

    uint32_t saved_before = uplink_shim_event_id_saved();
    CHECK(saved_before != 0u, "event_id high-water mark must be persisted");

    uplink_shim_reboot();
    CHECK(uplink_shim_pending() == 3u,
          "after reboot the cache must still hold 3 events, got %u",
          (unsigned)uplink_shim_pending());
    CHECK(uplink_shim_event_id_saved() >= saved_before,
          "event_id must not roll back over a reboot");

    uplink_shim_set_online(1);
    uint32_t last_eid = 0u;
    unsigned published = 0u;
    for (unsigned i = 0u; i < 5u; i++) {
        if (uplink_shim_pump_replay() != 1) {
            break;
        }
        uint32_t eid = payload_eid(uplink_shim_last_payload());
        CHECK(eid > last_eid, "replay must stay in ascending order (%lu then %lu)",
              (unsigned long)last_eid, (unsigned long)eid);
        last_eid = eid;
        published++;
    }
    CHECK(published == 3u, "all three cached events must be replayed, got %u",
          published);
    CHECK(uplink_shim_pending() == 0u, "cache drained");
    CHECK(uplink_shim_pub_count() == 3u, "three publishes, got %u",
          (unsigned)uplink_shim_pub_count());

    /* A brand-new event after the reboot must use a fresh, higher id. */
    uint32_t before = uplink_shim_event_id_saved();
    CHECK(uplink_shim_event_fall(2, 3, 1000u, 1000u, 0, TS_NOW) == 1, "ev4");
    uint32_t eid4 = payload_eid(uplink_shim_last_payload());
    CHECK(eid4 > last_eid, "new event id %lu must exceed replayed %lu",
          (unsigned long)eid4, (unsigned long)last_eid);
    CHECK(uplink_shim_event_id_saved() >= before, "high-water mark advances");
}

/* ------------------------------------------------------------------ */
/* [8] other sensor events + backend contract                         */
/* ------------------------------------------------------------------ */

static void case_voice_and_mq(void)
{
    printf("[8] voice help / gas over -> event/help, event/environment\n");
    uplink_shim_reset();

    CHECK(uplink_shim_event_voice(1, TS_NOW) == 1, "help must publish");
    CHECK(strcmp(uplink_shim_last_topic(), "elder/bath01/event/help") == 0,
          "topic=%s", uplink_shim_last_topic());
    const char *p = uplink_shim_last_payload();
    CHECK(has(p, "\"sensor_type\":\"voice\""), "sensor=voice");
    CHECK(has(p, "\"severity\":\"L3\""), "help is L3");
    CHECK(has(p, "\"cancelled\":false"), "help not cancelled");

    CHECK(uplink_shim_event_voice(2, TS_NOW) == 1, "cancel phrase must publish");
    p = uplink_shim_last_payload();
    CHECK(has(p, "\"cancelled\":true"), "cancel phrase flag");
    CHECK(has(p, "\"severity\":\"L1\""), "cancel phrase is L1");

    CHECK(uplink_shim_event_voice(3, TS_NOW) == 0,
          "answer (3) must NOT become a cloud event (main.c behaviour)");

    CHECK(uplink_shim_event_mq(2, 3210u, 1, TS_NOW) == 1, "mq2 over publishes");
    CHECK(strcmp(uplink_shim_last_topic(), "elder/bath01/event/environment") == 0,
          "topic=%s", uplink_shim_last_topic());
    p = uplink_shim_last_payload();
    CHECK(has(p, "\"channel\":\"mq2\""), "channel=mq2");
    CHECK(has(p, "\"raw_adc\":3210"), "raw_adc");
    CHECK(has(p, "\"over_threshold\":true"), "over_threshold");
    CHECK(has(p, "\"sensor_type\":\"mq2\""), "sensor=mq2");
    CHECK(has(p, "\"severity\":\"L2\""), "env severity=L2");

    CHECK(uplink_shim_event_mq(4, 3300u, 1, TS_NOW) == 1, "mq4 over publishes");
    p = uplink_shim_last_payload();
    CHECK(has(p, "\"channel\":\"mq4\""), "channel=mq4");
    CHECK(has(p, "\"sensor_type\":\"mq4\""), "sensor=mq4");

    CHECK(uplink_shim_event_pir(1, 1500u, TS_NOW) == 1, "pir publishes");
    p = uplink_shim_last_payload();
    CHECK(strcmp(uplink_shim_last_topic(), "elder/bath01/event/activity") == 0,
          "topic=%s", uplink_shim_last_topic());
    CHECK(has(p, "\"active_ms\":1500"), "active_ms");
    CHECK(has(p, "\"pir_active\":true"), "pir_active");
    CHECK(has(p, "\"sensor_type\":\"pir\""), "sensor=pir");
}

/**
 * The backend (backend/src/mqtt/ingest.js) rejects malformed envelopes. These
 * assertions encode the same rules in C so a firmware change that would make
 * ingest.js drop the message fails here first.
 */
static void case_backend_contract(void)
{
    printf("[9] backend contract: every envelope field ingest.js requires\n");
    uplink_shim_reset();
    (void)uplink_shim_event_fall(2, 3, 2000u, 2000u, 1, TS_NOW);
    const char *p = uplink_shim_last_payload();

    CHECK(has(p, "\"device_id\":\"bath01\""), "device_id required");
    CHECK(has(p, "\"event_id\":\"bath01-"), "event_id required");
    CHECK(has(p, "\"source\":\""), "source required");
    CHECK(has(p, "\"sensor_type\":\""), "sensor_type required");
    CHECK(has(p, "\"timestamp\":\""), "timestamp required");
    CHECK(has(p, "\"severity\":\""), "severity required");
    CHECK(has(p, "\"stay_seconds\":"), "stay_seconds required");
    CHECK(has(p, "\"offline_replayed\":"), "offline_replayed required");
    CHECK(has(p, "\"payload\":{"), "payload object required");

    /* event_id must be <topic device id>-<exactly 8 digits> */
    uint32_t eid = payload_eid(p);
    CHECK(eid >= 1u && eid <= 99999999u, "event id in range, got %lu",
          (unsigned long)eid);

    /* severity whitelist */
    CHECK(has(p, "\"severity\":\"L1\"") || has(p, "\"severity\":\"L2\"") ||
              has(p, "\"severity\":\"L3\""),
          "severity in {L1,L2,L3}");
    /* source whitelist */
    CHECK(has(p, "\"source\":\"stm32\"") || has(p, "\"source\":\"esp32\""),
          "source in {stm32,esp32}");
    /* sensor whitelist */
    CHECK(has(p, "\"sensor_type\":\"mmwave\"") ||
              has(p, "\"sensor_type\":\"pir\"") ||
              has(p, "\"sensor_type\":\"mq2\"") ||
              has(p, "\"sensor_type\":\"mq4\"") ||
              has(p, "\"sensor_type\":\"voice\""),
          "sensor_type in the ingest whitelist");
    /* the device id in the payload must match the topic segment */
    CHECK(has(uplink_shim_last_topic(), "/bath01/"), "topic carries the device id");
}

int main(void)
{
    printf("=== test_e2e_stack: STM32 sm -> 0x10 -> ESP32 uplink -> MQTT JSON ===\n");
    case_fall_chain();
    case_fall_confirmed();
    case_cancel_from_app();
    case_stay_chain();
    case_state();
    case_offline_replay();
    case_power_cycle();
    case_voice_and_mq();
    case_backend_contract();

    printf("test_e2e_stack: pass=%u fail=%u\n", g_pass, g_fail);
    return (g_fail == 0u) ? 0 : 1;
}