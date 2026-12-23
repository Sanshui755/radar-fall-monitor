/**
 * esp_uplink_shim.h - plain-C bridge to the ESP32-side uplink stack.
 *
 * Why: the end-to-end (software-in-the-loop) test drives one event all the way
 * from the STM32 state machine to the MQTT payload, and the payload is produced
 * by the ESP32 firmware's own uplink/app_json code. Those ESP32 headers pull in
 * stm32_app.h, which redeclares sl_frame_t / the SL_* macros that the STM32
 * side also defines, so they cannot share a translation unit with sl_frame.h.
 *
 * The ESP32 sources are therefore compiled as separate units (public symbols
 * renamed by -D, see run_tests.ps1) and this header is the only surface the
 * test sees: plain C types, no ESP32 macros.
 *
 * Keep this file ASCII-only: it is compiled with -Wall -Wextra -Werror.
 */
#ifndef ESP_UPLINK_SHIM_H
#define ESP_UPLINK_SHIM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** Largest topic / payload the shim can hand back. */
#define UPLINK_SHIM_TOPIC_MAX 96
#define UPLINK_SHIM_PAYLOAD_MAX 768

/** Drop all state: cache, event_id counter, uplink instance, publish log. */
void uplink_shim_reset(void);

/**
 * Rebuild the in-memory instances from the (mock) persistent storage.
 *
 * Keeps the stored log and the event_id high-water mark, so it models a power
 * cycle rather than a factory reset.
 */
void uplink_shim_reboot(void);

/** Pretend Wi-Fi + Broker are connected (true) or the node is offline. */
void uplink_shim_set_online(int online);

/**
 * Report one fall event through the real uplink path.
 *
 * @param stage      SL_FALL_STAGE_* value (1..4)
 * @param severity   1=L1 2=L2 3=L3
 * @param t_radar_ms local tick when the 0x01 frame said "fall"
 * @param t_local_ms local tick when the confirm window closed
 * @param tx2        TX2 hard-wire level observed during the window
 * @param ts_epoch_ms wall clock in epoch ms (0 = time not synced)
 * @return 1 when the uplink accepted it (published or cached)
 */
int uplink_shim_event_fall(int stage, int severity, uint32_t t_radar_ms,
                           uint32_t t_local_ms, int tx2, int64_t ts_epoch_ms);

/** Same, for 0x13 stay events: stage 1..3, stay_seconds, scene 1/2. */
int uplink_shim_event_stay(int stage, int severity, uint32_t stay_seconds,
                           int scene, int64_t ts_epoch_ms);

/** Same, for 0x04 voice events: voice 1=help 2=cancel 3=answer. */
int uplink_shim_event_voice(int voice, int64_t ts_epoch_ms);

/** Same, for 0x02 PIR events. */
int uplink_shim_event_pir(int active, uint32_t active_ms, int64_t ts_epoch_ms);

/** Same, for 0x03 gas events: channel 2/4, raw ADC, over flag. */
int uplink_shim_event_mq(int channel, uint16_t raw_adc, int over,
                         int64_t ts_epoch_ms);

/** Publish a state snapshot (topic state). */
int uplink_shim_state(int online, int radar_present, float height_m,
                      int radar_link_ok, int pir_active, uint16_t mq2_raw,
                      int mq2_over, uint16_t mq4_raw, int mq4_over,
                      int voice_ok, int link_stm32, const char *alarm_level,
                      int64_t ts_epoch_ms);

/**
 * Observe every accepted publish (topic, payload, retain).
 *
 * The live-broker harness uses this to forward the bytes to a real MQTT broker
 * without touching the shim's recording logic. Pass NULL to detach.
 */
void uplink_shim_set_publish_sink(void (*fn)(const char *topic,
                                             const char *payload, int retain));

/** How many messages the mock transport has accepted so far. */
uint32_t uplink_shim_pub_count(void);

/** Topic of the last accepted publish ("" when none). */
const char *uplink_shim_last_topic(void);

/** Payload of the last accepted publish ("" when none). */
const char *uplink_shim_last_payload(void);

/** Retain flag of the last accepted publish. */
int uplink_shim_last_retain(void);

/** Number of cached (offline) events still waiting for replay. */
uint32_t uplink_shim_pending(void);

/** The event_id high-water mark the allocator has persisted. */
uint32_t uplink_shim_event_id_saved(void);

/**
 * Seed the event_id allocator: the next event gets this id.
 *
 * Needed by the live-broker harness, which must not collide with event ids that
 * already exist in the operator's database. Seeds survive uplink_shim_reset().
 */
void uplink_shim_seed_event_id(uint32_t first_id);

/**
 * Let the uplink replay its cache once (call while online).
 * @return 1 when a cached event was published this call
 */
int uplink_shim_pump_replay(void);

#endif /* ESP_UPLINK_SHIM_H */