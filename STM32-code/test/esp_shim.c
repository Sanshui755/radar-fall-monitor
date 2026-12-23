/**
 * esp_shim.c - thin C shim that exposes the ESP32-side link code to host tests.

 * Why a shim: the ESP32 firmware sources (stm32_link.c / stm32_app.c) are
 * already host-compilable (no FreeRTOS, no esp_* calls), so we can link them
 * into a PC binary and check that both MCUs really agree byte-for-byte.
 * They must NOT be included directly by the test file: the ESP32 headers and
 * the STM32 headers both define sl_frame_t / SL_MAX_FRAME_LEN / the sl_*
 * codec symbols. So the ESP32 files are compiled in their own translation
 * units with -D sl_xxx=esp_xxx (see run_tests.ps1), and this shim is the only
 * bridge: everything it exposes is prefixed esp_shim_ and uses plain types.
 *
 * Keep this file ASCII-only: it is compiled with -Wall -Wextra -Werror.
 */

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32_link.h"
#include "stm32_app.h"

#include "esp_shim.h"

static sl_decoder_t s_dec;
static sl_app_t s_app;
static int s_inited;

static void ensure_init(void)
{
    if (!s_inited) {
        sl_decoder_init(&s_dec);
        sl_app_init(&s_app);
        s_inited = 1;
    }
}

void esp_shim_reset(void)
{
    sl_decoder_init(&s_dec);
    sl_app_init(&s_app);
    s_inited = 1;
}

int esp_shim_feed_all(const uint8_t *buf, size_t n, esp_shim_frame_t *out)
{
    if (buf == NULL || out == NULL) {
        return 0;
    }
    ensure_init();
    for (size_t i = 0; i < n; i++) {
        sl_frame_t fr;
        memset(&fr, 0, sizeof(fr));
        if (sl_feed(&s_dec, buf[i], 1000u, &fr, NULL) == SL_BYTE_FRAME) {
            out->seq = fr.seq;
            out->cmd = fr.cmd;
            out->len = fr.len;
            out->tick = fr.tick;
            out->data_len = (fr.len <= (uint16_t)sizeof(out->data)) ? fr.len : (uint16_t)sizeof(out->data);
            if (out->data_len > 0u && fr.data != NULL) {
                memcpy(out->data, fr.data, out->data_len);
            }
            return (int)(i + 1u);
        }
    }
    return 0;
}

size_t esp_shim_encode(uint8_t *out, size_t cap, uint16_t seq, uint8_t cmd,
                       const void *data, uint16_t len, uint32_t tick)
{
    return sl_encode_ex(out, cap, seq, cmd, data, len, tick);
}

uint16_t esp_shim_crc16(const uint8_t *buf, uint16_t len)
{
    return sl_crc16_modbus(buf, len);
}

int esp_shim_app_on_frame(const uint8_t *frame, size_t n, int *kind, int *dup,
                          uint8_t *out_tx, size_t cap, size_t *out_len)
{
    if (frame == NULL) {
        return 0;
    }
    ensure_init();

    esp_shim_frame_t view;
    memset(&view, 0, sizeof(view));
    if (esp_shim_feed_all(frame, n, &view) == 0) {
        return 0;
    }

    sl_frame_t fr;
    fr.seq = view.seq;
    fr.cmd = view.cmd;
    fr.len = view.len;
    fr.tick = view.tick;
    fr.data = (view.len > 0u) ? view.data : NULL;

    sl_event_kind_t k = SL_EV_NONE;
    bool is_dup = false;
    bool has_tx = sl_app_on_frame(&s_app, &fr, 1000u, &k, &is_dup);

    if (kind != NULL) {
        *kind = (int)k;
    }
    if (dup != NULL) {
        *dup = is_dup ? 1 : 0;
    }
    if (out_len != NULL) {
        *out_len = 0u;
    }
    if (has_tx && out_tx != NULL && out_len != NULL) {
        *out_len = sl_app_take_tx(&s_app, out_tx, cap);
    } else if (has_tx) {
        uint8_t sink[SL_MAX_FRAME_LEN];
        (void)sl_app_take_tx(&s_app, sink, sizeof(sink));
    }
    return has_tx ? 1 : 0;
}

int esp_shim_send_radar_status(uint8_t *out, size_t cap, size_t *out_len,
                              int present, int is_fall, float height_m,
                              uint8_t source)
{
    ensure_init();
    if (out_len != NULL) {
        *out_len = 0u;
    }
    if (!sl_app_send_radar_status(&s_app, present != 0, is_fall != 0, height_m, source)) {
        return 0;
    }
    if (out == NULL || out_len == NULL) {
        uint8_t sink[SL_MAX_FRAME_LEN];
        (void)sl_app_take_tx(&s_app, sink, sizeof(sink));
        return 1;
    }
    *out_len = sl_app_take_tx(&s_app, out, cap);
    return 1;
}
int esp_shim_app_on_frame_view(const uint8_t *frame, size_t n,
                               esp_shim_frame_t *view, int *kind, int *dup,
                               uint8_t *out_tx, size_t cap, size_t *out_len)
{
    if (frame == NULL || view == NULL) {
        return 0;
    }
    ensure_init();

    memset(view, 0, sizeof(*view));
    if (esp_shim_feed_all(frame, n, view) == 0) {
        return 0;
    }

    sl_frame_t fr;
    fr.seq = view->seq;
    fr.cmd = view->cmd;
    fr.len = view->len;
    fr.tick = view->tick;
    fr.data = (view->len > 0u) ? view->data : NULL;

    sl_event_kind_t k = SL_EV_NONE;
    bool is_dup = false;
    bool has_tx = sl_app_on_frame(&s_app, &fr, 1000u, &k, &is_dup);

    if (kind != NULL) {
        *kind = (int)k;
    }
    if (dup != NULL) {
        *dup = is_dup ? 1 : 0;
    }
    if (out_len != NULL) {
        *out_len = 0u;
    }
    if (has_tx) {
        if (out_tx != NULL && out_len != NULL) {
            *out_len = sl_app_take_tx(&s_app, out_tx, cap);
        } else {
            uint8_t sink[SL_MAX_FRAME_LEN];
            (void)sl_app_take_tx(&s_app, sink, sizeof(sink));
        }
    }
    return has_tx ? 1 : 0;
}
