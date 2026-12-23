/**
 * test_e2e_live.c - emit the real firmware payloads for the live-broker check.
 *
 * The unit test (test_e2e_stack.c) asserts the payload text in-process. This
 * program takes the same real code path (fall_sm layout -> sl_frame -> ESP32
 * uplink/app_json) and prints one JSON line per publish so a host driver can
 * forward the exact bytes to a real broker and a real backend.
 *
 * Line shape:
 *   {"topic":"...","retain":0,"dup":0,
 *    "expect":{"type":"fall","severity":"L3","offline_replayed":0},
 *    "payload":{...}}
 *   {"kind":"selftest","offline_cached":true,"first_event_id":90000001}
 *
 * "dup":1 means "publish the previous payload again byte for byte", which is
 * what a QoS 1 redelivery or a cache replay looks like to the backend.
 *
 * Keep this file ASCII-only: it is compiled with -Wall -Wextra -Werror.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_shim.h"
#include "esp_uplink_shim.h"

#define LIVE_EID_SEED 90000001u /* keeps test rows obvious in any database */

/* Overridable so repeated live runs cannot collide with rows already stored. */
static uint32_t s_eid_seed = LIVE_EID_SEED;

static int64_t now_epoch_ms(void)
{
    time_t t = time(NULL);
    return (int64_t)t * 1000;
}

/** Print the publish the shim just accepted, with the expectation to verify. */
static int g_quiet;

static void emit_last(const char *type, const char *sev, int offline, int dup)
{
    if (g_quiet) {
        return;
    }
    printf("{\"topic\":\"%s\",\"retain\":%d,\"dup\":%d,"
           "\"expect\":{\"type\":\"%s\",\"severity\":\"%s\","
           "\"offline_replayed\":%d},"
           "\"payload\":%s}\n",
           uplink_shim_last_topic(), uplink_shim_last_retain(), dup, type, sev,
           offline, uplink_shim_last_payload());
    fflush(stdout);
}

int main(int argc, char **argv)
{
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-q") == 0) {
            g_quiet = 1;
        } else if ((strcmp(argv[i], "-s") == 0) && (i + 1 < argc)) {
            s_eid_seed = (uint32_t)strtoul(argv[++i], NULL, 10);
        }
    }
    const int64_t ts = now_epoch_ms();

    uplink_shim_reset();
    esp_shim_reset();
    /* Seed a high id range: if one of these rows ever leaks into an operator
     * database it is instantly recognisable as test data. */
    uplink_shim_seed_event_id(s_eid_seed);

    /* 1) fall -> LOCAL_ALARM, then the very same payload again (QoS 1 dup). */
    if (!uplink_shim_event_fall(2, 3, 2000u, 7000u, 1, ts)) {
        return 1;
    }
    emit_last("fall", "L3", 0, 0);
    emit_last("fall", "L3", 0, 1);

    /* 2) long stay -> warning. */
    if (!uplink_shim_event_stay(2, 2, 1200u, 1, ts)) {
        return 1;
    }
    emit_last("stay", "L2", 0, 0);

    /* 3) voice help -> help event. */
    if (!uplink_shim_event_voice(1, ts)) {
        return 1;
    }
    emit_last("help", "L3", 0, 0);

    /* 4) gas over threshold -> environment event. */
    if (!uplink_shim_event_mq(2, 3210u, 1, ts)) {
        return 1;
    }
    emit_last("environment", "L2", 0, 0);

    /* 5) retained state snapshot. */
    if (!uplink_shim_state(1, 1, 1.94f, 1, 0, 412, 0, 388, 0, 1, 1, "L3", ts)) {
        return 1;
    }
    emit_last("state", "", 0, 0);

    /* 6) offline: the event must go to the cache, then replay with the flag. */
    uplink_shim_set_online(0);
    if (!uplink_shim_event_fall(2, 3, 3000u, 8000u, 1, ts)) {
        return 1;
    }
    const uint32_t pending_before = uplink_shim_pending();
    uplink_shim_set_online(1);
    const int replayed = uplink_shim_pump_replay();
    const int ok = (pending_before == 1u) && (replayed == 1);
    emit_last("fall", "L3", 1, 0);

    printf("{\"kind\":\"selftest\",\"offline_cached\":%s,\"first_event_id\":%u}\n",
           ok ? "true" : "false", (unsigned)s_eid_seed);
    fflush(stdout);
    return ok ? 0 : 1;
}