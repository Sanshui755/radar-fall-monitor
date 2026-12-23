/**
 * esp_shim.h - plain-C bridge to the ESP32-side internal-frame code.
 *
 * Why this exists: the two MCUs implement the same link and their headers use
 * the same macro names, so they cannot be included into one translation unit.
 * The ESP32 sources are compiled as separate units with their public symbols
 * renamed by -D (see run_tests.ps1), and this header is the only thing the
 * STM32 test file sees. No ESP32 types or macros leak through.
 *
 * Keep this file ASCII-only: it is compiled with -Wall -Wextra -Werror.
 */
#ifndef ESP_SHIM_H
#define ESP_SHIM_H

#include <stddef.h>
#include <stdint.h>

/** One decoded frame, copied out so the caller never sees ESP32 internals. */
typedef struct {
    uint16_t seq;
    uint8_t cmd;
    uint16_t len;
    uint32_t tick;
    uint16_t data_len;
    uint8_t data[256];
} esp_shim_frame_t;

/** Drop all state (decoder, app dedup table, tx slot). */
void esp_shim_reset(void);

/**
 * Feed bytes one by one into the ESP32 decoder.
 * @return number of bytes consumed when a frame was decoded, 0 when none.
 */
int esp_shim_feed_all(const uint8_t *buf, size_t n, esp_shim_frame_t *out);

/** Encode a frame with the ESP32 encoder (explicit SEQ). */
size_t esp_shim_encode(uint8_t *out, size_t cap, uint16_t seq, uint8_t cmd,
                       const void *data, uint16_t len, uint32_t tick);

/** CRC16/MODBUS computed by the ESP32 implementation. */
uint16_t esp_shim_crc16(const uint8_t *buf, uint16_t len);

/**
 * Decode one complete frame and run the ESP32 business layer on it.
 * @param kind    out: SL_EV_* value (0 = none)
 * @param dup     out: 1 when the ESP32 treated it as a retransmission
 * @param out_tx  out: the 0x12 ACK frame the ESP32 queued, if any
 * @return 1 when an ACK was queued.
 */
int esp_shim_app_on_frame(const uint8_t *frame, size_t n, int *kind, int *dup,
                          uint8_t *out_tx, size_t cap, size_t *out_len);

/** Build a 0x01 radar-status frame from the ESP32 side (7-byte payload). */
int esp_shim_send_radar_status(uint8_t *out, size_t cap, size_t *out_len,
                              int present, int is_fall, float height_m,
                              uint8_t source);

/**
 * Same as esp_shim_app_on_frame(), but also hands back the decoded frame so the
 * caller can reproduce the ESP32 duty layer's field layout (see main.c
 * handle_event) without exposing any ESP32 type.
 */
int esp_shim_app_on_frame_view(const uint8_t *frame, size_t n,
                               esp_shim_frame_t *view, int *kind, int *dup,
                               uint8_t *out_tx, size_t cap, size_t *out_len);

#endif /* ESP_SHIM_H */