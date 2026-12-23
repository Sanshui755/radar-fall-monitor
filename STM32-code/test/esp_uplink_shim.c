/**
 * esp_uplink_shim.c - bridge between the host test and the ESP32 uplink stack.
 *
 * Compiled with the same -D renames as the other ESP32 objects (see
 * run_tests.ps1), so the symbols it references really exist in the linked
 * objects. Nothing ESP32-specific leaks out of this file.
 *
 * Two mocks are injected:
 *   - transport: records the last publish, honours an "online" flag
 *                (offline => publish returns false, which is exactly the
 *                condition that makes uplink cache the event)
 *   - storage:   a 64 KB RAM buffer behind cache_port_t, so cache_store.c
 *                runs for real (CRC, index, drop-oldest, overflow flag).
 *
 * Keep this file ASCII-only: it is compiled with -Wall -Wextra -Werror.
 */

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "app_json.h"
#include "app_time.h"
#include "cache_store.h"
#include "event_id.h"
#include "uplink.h"

#include "esp_uplink_shim.h"

/* ---- mock storage (cache_port_t) ------------------------------------- */

/* 500 events x (~146 B header+payload) ~= 73 KB, plus headroom. */
#define SHIM_STORE_SIZE (256u * 1024u)

static uint8_t s_store[SHIM_STORE_SIZE];
static uint32_t s_store_len;

static uint32_t store_read(void *ctx, uint32_t off, void *buf, uint32_t n)
{
    (void)ctx;
    if (off >= s_store_len) {
        return 0u;
    }
    uint32_t avail = s_store_len - off;
    if (n > avail) {
        n = avail;
    }
    memcpy(buf, &s_store[off], n);
    return n;
}

static bool store_write(void *ctx, uint32_t off, const void *buf, uint32_t n)
{
    (void)ctx;
    if (off > s_store_len || (uint32_t)n > (SHIM_STORE_SIZE - off)) {
        return false;
    }
    memcpy(&s_store[off], buf, n);
    if (off + n > s_store_len) {
        s_store_len = off + n;
    }
    return true;
}

static bool store_truncate(void *ctx, uint32_t size)
{
    (void)ctx;
    if (size > SHIM_STORE_SIZE) {
        return false;
    }
    if (size > s_store_len) {
        memset(&s_store[s_store_len], 0, size - s_store_len);
    }
    s_store_len = size;
    return true;
}

static uint32_t store_size(void *ctx)
{
    (void)ctx;
    return s_store_len;
}

/* ---- mock transport (uplink_port_t) ---------------------------------- */

static char s_topic[UPLINK_SHIM_TOPIC_MAX];
static char s_payload[UPLINK_SHIM_PAYLOAD_MAX];
static uint32_t s_pubs;
static int s_last_retain;
static int s_online = 1;

/*
 * Optional observer: the live-broker harness forwards the accepted bytes to a
 * real MQTT client, so it needs them without changing the recording logic.
 */
static void (*s_sink)(const char *topic, const char *payload, int retain);

void uplink_shim_set_publish_sink(void (*fn)(const char *topic,
                                             const char *payload, int retain))
{
    s_sink = fn;
}

static bool cap_publish(void *ctx, const char *topic, const char *payload,
                        uint32_t len, bool retain)
{
    (void)ctx;
    if (!s_online) {
        return false;
    }
    snprintf(s_topic, sizeof(s_topic), "%s", (topic != NULL) ? topic : "");
    if (payload == NULL) {
        s_payload[0] = '\0';
    } else {
        uint32_t n = len;
        if (n >= (uint32_t)sizeof(s_payload)) {
            n = (uint32_t)sizeof(s_payload) - 1u;
        }
        memcpy(s_payload, payload, n);
        s_payload[n] = '\0';
    }
    s_last_retain = retain ? 1 : 0;
    s_pubs++;
    if (s_sink != NULL) {
        s_sink(s_topic, s_payload, s_last_retain);
    }
    return true;
}

static bool cap_is_online(void *ctx)
{
    (void)ctx;
    return s_online != 0;
}

static uint32_t cap_now_ms(void *ctx)
{
    (void)ctx;
    return 1000u;
}

static bool cap_time_valid(void *ctx)
{
    (void)ctx;
    return true;
}

/* ---- mock event_id persistence --------------------------------------- */

static uint32_t s_eid_saved;

/**
 * Test-chosen starting id. The live-broker harness needs ids that cannot collide
 * with the rows already in the operator's database, so it seeds a high range.
 * Zero keeps the firmware's natural behaviour (start at 1).
 */
static uint32_t s_eid_base;

static bool eid_load(void *ctx, uint32_t *value)
{
    (void)ctx;
    *value = s_eid_saved;
    return s_eid_saved != 0u;
}

static bool eid_save(void *ctx, uint32_t value)
{
    (void)ctx;
    s_eid_saved = value;
    return true;
}

/* ---- instances -------------------------------------------------------- */

static uplink_t s_uplink;
static event_id_t s_eid;
static cache_t s_cache;

/*
 * One file-scope flag. An earlier version declared a local "static bool inited"
 * inside ensure_init() and a second one inside uplink_shim_reset(); those are
 * two different objects, so reset() silently failed to re-arm the init.
 */
static int s_inited;

static void ensure_init(void)
{
    if (s_inited) {
        return;
    }

    uplink_port_t port;
    memset(&port, 0, sizeof(port));
    port.publish = cap_publish;
    port.is_online = cap_is_online;
    port.now_ms = cap_now_ms;
    port.time_valid = cap_time_valid;

    event_id_port_t eport;
    memset(&eport, 0, sizeof(eport));
    eport.load = eid_load;
    eport.save = eid_save;

    cache_port_t cport;
    memset(&cport, 0, sizeof(cport));
    cport.read = store_read;
    cport.write = store_write;
    cport.truncate = store_truncate;
    cport.size = store_size;

    (void)event_id_init(&s_eid, &eport);
    /* cache_open() must run before uplink_init(): it rebuilds the index from
     * whatever survived in the (mock) storage, which is how the power-cycle
     * case gets exercised. */
    (void)cache_open(&s_cache, &cport);
    uplink_init(&s_uplink, &port, &s_eid, &s_cache);

    s_inited = 1;
}

void uplink_shim_reset(void)
{
    memset(s_topic, 0, sizeof(s_topic));
    memset(s_payload, 0, sizeof(s_payload));
    memset(s_store, 0, sizeof(s_store));
    memset(&s_uplink, 0, sizeof(s_uplink));
    memset(&s_eid, 0, sizeof(s_eid));
    memset(&s_cache, 0, sizeof(s_cache));

    s_store_len = 0u;
    s_pubs = 0u;
    s_last_retain = 0;
    s_online = 1;
    s_eid_saved = s_eid_base;
    s_inited = 0;

    ensure_init();
}

void uplink_shim_seed_event_id(uint32_t first_id)
{
    s_eid_base = first_id;
    uplink_shim_reset();
}

/**
 * Simulate a reboot without losing the stored log or the event_id high-water
 * mark: the RAM buffers stay, the in-memory instances are rebuilt from them.
 * This is the only honest way to test "power cycle does not lose or duplicate
 * events" with a RAM-backed cache.
 */
void uplink_shim_reboot(void)
{
    memset(&s_uplink, 0, sizeof(s_uplink));
    memset(&s_eid, 0, sizeof(s_eid));
    memset(&s_cache, 0, sizeof(s_cache));
    s_pubs = 0u;
    s_last_retain = 0;
    s_inited = 0;
    ensure_init();
}

void uplink_shim_set_online(int online)
{
    ensure_init();
    s_online = online ? 1 : 0;
}

int uplink_shim_event_fall(int stage, int severity, uint32_t t_radar_ms,
                           uint32_t t_local_ms, int tx2, int64_t ts_epoch_ms)
{
    ensure_init();
    app_fall_payload_t p;
    memset(&p, 0, sizeof(p));
    p.stage = app_fall_stage_str((uint8_t)stage);
    p.t_radar_ms = t_radar_ms;
    p.t_local_ms = t_local_ms;
    p.tx2_confirmed = tx2 != 0;
    return uplink_event_fall(&s_uplink, &p, ts_epoch_ms, (uint8_t)severity,
                             CACHE_SOURCE_STM32) ? 1 : 0;
}

int uplink_shim_event_stay(int stage, int severity, uint32_t stay_seconds,
                           int scene, int64_t ts_epoch_ms)
{
    ensure_init();
    app_stay_payload_t p;
    memset(&p, 0, sizeof(p));
    p.stage = app_stay_stage_str((uint8_t)stage);
    p.scene = app_stay_scene_str((uint8_t)scene);
    p.stay_seconds = stay_seconds;
    return uplink_event_stay(&s_uplink, &p, ts_epoch_ms, (uint8_t)severity,
                             CACHE_SOURCE_STM32) ? 1 : 0;
}

int uplink_shim_event_voice(int voice, int64_t ts_epoch_ms)
{
    ensure_init();
    app_help_payload_t p;
    memset(&p, 0, sizeof(p));
    if (voice == 1) {
        p.phrase = app_help_phrase_str(1);
        p.cancelled = false;
    } else if (voice == 2) {
        p.phrase = app_help_phrase_str(3);
        p.cancelled = true;
    } else {
        return 0; /* 3 = answer: main.c treats it as "not a help event" */
    }
    uint8_t sev = p.cancelled ? 1u : 3u;
    return uplink_event_help(&s_uplink, &p, ts_epoch_ms, sev,
                             CACHE_SOURCE_STM32) ? 1 : 0;
}

int uplink_shim_event_pir(int active, uint32_t active_ms, int64_t ts_epoch_ms)
{
    ensure_init();
    app_activity_payload_t p;
    memset(&p, 0, sizeof(p));
    p.active_ms = active_ms;
    p.pir_active = active != 0;
    return uplink_event_activity(&s_uplink, &p, ts_epoch_ms, 1u,
                                 CACHE_SOURCE_STM32) ? 1 : 0;
}

int uplink_shim_event_mq(int channel, uint16_t raw_adc, int over,
                         int64_t ts_epoch_ms)
{
    ensure_init();
    app_env_payload_t p;
    memset(&p, 0, sizeof(p));
    p.channel = (channel == 4) ? "mq4" : "mq2";
    p.raw_adc = raw_adc;
    p.over_threshold = over != 0;
    return uplink_event_environment(&s_uplink, &p, ts_epoch_ms, 2u,
                                    CACHE_SOURCE_STM32) ? 1 : 0;
}

int uplink_shim_state(int online, int radar_present, float height_m,
                      int radar_link_ok, int pir_active, uint16_t mq2_raw,
                      int mq2_over, uint16_t mq4_raw, int mq4_over,
                      int voice_ok, int link_stm32, const char *alarm_level,
                      int64_t ts_epoch_ms)
{
    ensure_init();
    char ts[APP_TIME_STR_MAX];
    if (!app_time_iso8601(ts_epoch_ms, 480, ts, sizeof(ts))) {
        return 0;
    }
    app_state_t st;
    memset(&st, 0, sizeof(st));
    st.device_id = "bath01";
    st.online = online != 0;
    st.ts = ts;
    st.radar_present = radar_present != 0;
    st.radar_height_m = height_m;
    st.radar_link_ok = radar_link_ok != 0;
    st.pir_active = pir_active != 0;
    st.mq2_raw = mq2_raw;
    st.mq2_over = mq2_over != 0;
    st.mq4_raw = mq4_raw;
    st.mq4_over = mq4_over != 0;
    st.voice_ok = voice_ok != 0;
    st.link_stm32 = link_stm32 != 0;
    st.alarm_level = (alarm_level != NULL) ? alarm_level : "none";
    st.fw_esp32 = "0.1.0";
    st.fw_stm32 = "0.1.0";
    st.cache_overflow = uplink_take_overflow(&s_uplink);
    return uplink_state(&s_uplink, &st) ? 1 : 0;
}

uint32_t uplink_shim_pub_count(void)
{
    ensure_init();
    return s_pubs;
}

const char *uplink_shim_last_topic(void)
{
    ensure_init();
    return s_topic;
}

const char *uplink_shim_last_payload(void)
{
    ensure_init();
    return s_payload;
}

int uplink_shim_last_retain(void)
{
    ensure_init();
    return s_last_retain;
}

uint32_t uplink_shim_pending(void)
{
    ensure_init();
    return cache_count(&s_cache);
}

uint32_t uplink_shim_event_id_saved(void)
{
    ensure_init();
    return s_eid_saved;
}

int uplink_shim_pump_replay(void)
{
    ensure_init();
    return uplink_pump_replay(&s_uplink) ? 1 : 0;
}