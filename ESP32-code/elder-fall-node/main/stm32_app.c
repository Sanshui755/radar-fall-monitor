/**
 * 链路 B 业务层实现：内部帧的确认应答、去重与链路健康
 *
 * 关键方向（见头文件注释）：0x10/0x13 由 STM32 发出并等待 ESP32 的 0x12，
 * 因此本模块收到这两类帧就立刻回确认；STM32 若没收到确认会以相同 SEQ 重发，
 * 本模块据此去重，避免同一跌倒事件被重复上报到云端。
 *
 * 线程/任务上下文：sl_app_on_frame 在 stm32_rx 接收任务；send_* 系列在主循环。
 * app->tx 单槽被两个上下文共用且无锁：
 *   - queue_ack 无条件覆盖（确认优先级最高——0x12 晚 200 ms 就触发 STM32
 *     重发，而 0x01 丢了下拍再转发无妨）；
 *   - send_radar_status 先查 tx_len 再写（check-then-write），理论上可能与
 *     接收任务插入的 ACK 交错——最坏丢一次 0x01（下拍重发）或挤掉一次 ACK
 *     （STM32 超时重发一次，去重兜住）。后果被重发机制掩盖，暂不加锁；
 *     若要根治可加 portMUX 临界区（双端对查 2026-10-24 记录 P3）。
 */

#include "stm32_app.h"

#include <string.h>

bool sl_cmd_needs_ack(uint8_t cmd)
{
    return (cmd == SL_CMD_FALL) || (cmd == SL_CMD_STAY);
}

void sl_app_init(sl_app_t *app)
{
    if (app == NULL) {
        return;
    }
    memset(app, 0, sizeof(*app));
    app->link_ok = false;   /* 还没收到任何帧，先按断链处理 */
}

const char *sl_event_name(sl_event_kind_t kind)
{
    switch (kind) {
    case SL_EV_RADAR:        return "radar";
    case SL_EV_PIR:          return "pir";
    case SL_EV_MQ:           return "mq";
    case SL_EV_VOICE:        return "voice";
    case SL_EV_FALL:         return "fall";
    case SL_EV_STAY:         return "stay";
    case SL_EV_ANNOUNCE_ACK: return "ack";
    case SL_EV_NONE:
    default:                 return "none";
    }
}

/**
 * 把一条 0x12 确认帧放进待发缓冲。
 * acked_seq 是被确认的那条 STM32 帧的 SEQ。
 * ACK 帧自身的 SEQ 字段硬写 0（对端 link_app 以 data 里的 seq 匹配，
 * 不看帧头 SEQ）；TICK 填 0：确认的时延由 STM32 自己的定时器测，
 * 我们没有可信的对方时基。
 */
static void queue_ack(sl_app_t *app, uint16_t acked_seq, uint8_t result)
{
    uint8_t d[3];
    sl_put_u16_le(&d[0], acked_seq);
    d[2] = result;
    size_t n = sl_encode_ex(app->tx, sizeof(app->tx), 0u, SL_CMD_ACK, d, 3u, 0u);
    app->tx_len = n;
}

bool sl_app_on_frame(sl_app_t *app, const sl_frame_t *fr, uint32_t now_ms,
                     sl_event_kind_t *kind, bool *dup)
{
    if (app == NULL || fr == NULL) {
        return false;
    }
    (void)now_ms;

    if (kind != NULL) {
        *kind = SL_EV_NONE;
    }
    if (dup != NULL) {
        *dup = false;
    }

    /* 收到任何合法帧都说明链路活着，清连续失败计数 */
    app->consec_err = 0u;
    app->link_ok = true;

    sl_event_kind_t k = SL_EV_NONE;
    bool is_dup = false;
    bool need_ack = false;

    switch (fr->cmd) {
    case SL_CMD_RADAR_STATUS:
        k = SL_EV_RADAR;
        break;
    case SL_CMD_PIR:
        k = SL_EV_PIR;
        break;
    case SL_CMD_MQ:
        k = SL_EV_MQ;
        break;
    case SL_CMD_VOICE:
        k = SL_EV_VOICE;
        break;

    case SL_CMD_FALL:
        k = SL_EV_FALL;
        need_ack = true;
        break;
    case SL_CMD_STAY:
        k = SL_EV_STAY;
        need_ack = true;
        break;

    case SL_CMD_ACK:
        /* STM32 确认了我们发去的 0x11 取消 / 0x14 播报 */
        app->rx_acks++;
        k = SL_EV_ANNOUNCE_ACK;
        break;

    case SL_CMD_CANCEL_ALARM:
        /* 正常是 ESP32 -> STM32；若 STM32 也发来说明它自己按了取消 */
        app->cancels++;
        k = SL_EV_NONE;
        break;

    case SL_CMD_ANNOUNCE:
        app->announces++;
        k = SL_EV_NONE;
        break;

    default:
        /* 未知 CMD：按 §2.2 回 result=2 */
        queue_ack(app, fr->seq, SL_ACK_RESULT_UNKNOWN_CMD);
        app->ack_sent++;
        if (kind != NULL) {
            *kind = SL_EV_NONE;
        }
        if (dup != NULL) {
            *dup = false;
        }
        return true;
    }

    if (need_ack) {
        /* 去重：STM32 因没收到确认会用同一个 SEQ 重发同一事件。
         * 4 槽 (seq,cmd) 环形表，深度与对端 link_pending（LINK_PENDING_MAX=4）
         * 一致——0x10 多 stage 与 0x13 可并发 pending，交错到达的旧帧重发
         * 仍能命中（双端对查 2026-10-24 P2，2026-10-25 修复）。
         * 命中任一槽即 dup（仍要回 0x12，帮对端停掉重发定时器）；
         * 未命中则上报并记入表，表满淘汰最旧。 */
        uint32_t n = (app->dedup_count < SL_DEDUP_SLOTS) ? app->dedup_count
                                                         : SL_DEDUP_SLOTS;
        bool hit = false;
        for (uint32_t i = 0u; i < n; i++) {
            if (app->dedup_seq[i] == fr->seq && app->dedup_cmd[i] == fr->cmd) {
                hit = true;
                break;
            }
        }
        if (hit) {
            is_dup = true;
            app->ack_dup++;
        } else {
            app->dedup_seq[app->dedup_next] = fr->seq;
            app->dedup_cmd[app->dedup_next] = fr->cmd;
            app->dedup_next = (app->dedup_next + 1u) % SL_DEDUP_SLOTS;
            if (app->dedup_count < SL_DEDUP_SLOTS) {
                app->dedup_count++;
            }
        }

        queue_ack(app, fr->seq, SL_ACK_RESULT_OK);
        app->ack_sent++;
        if (kind != NULL) {
            *kind = k;
        }
        if (dup != NULL) {
            *dup = is_dup;
        }
        return true;
    }

    if (kind != NULL) {
        *kind = k;
    }
    return false;
}

void sl_app_on_rx_error(sl_app_t *app)
{
    if (app == NULL) {
        return;
    }
    if (app->consec_err < UINT32_MAX) {
        app->consec_err++;
    }
    if (app->consec_err >= SL_LINK_FAIL_LIMIT) {
        app->link_ok = false;
    }
}

bool sl_app_on_tick(sl_app_t *app, uint32_t now_ms)
{
    if (app == NULL) {
        return false;
    }
    (void)now_ms;

    /* 静默超时：本模块只根据「最近一次收帧时间」判断，
     * 由调用方把 silence 传进来更准确，这里保留接口以便后续扩展。 */
    if (app->link_ok && app->consec_err >= SL_LINK_FAIL_LIMIT) {
        app->link_ok = false;
        return true;
    }
    return false;
}

size_t sl_app_take_tx(sl_app_t *app, uint8_t *out, size_t cap)
{
    if (app == NULL || out == NULL || app->tx_len == 0u) {
        return 0u;
    }
    size_t n = app->tx_len;
    if (n > cap) {
        n = cap;
    }
    memcpy(out, app->tx, n);
    app->tx_len = 0u;
    return n;
}

bool sl_app_send_cancel(sl_app_t *app)
{
    if (app == NULL) {
        return false;
    }
    size_t n = sl_encode(app->tx, sizeof(app->tx), SL_CMD_CANCEL_ALARM, NULL, 0u, 0u);
    app->tx_len = n;
    return n > 0u;
}

bool sl_app_send_announce(sl_app_t *app, uint8_t phrase_id, uint8_t resp_timeout_s)
{
    if (app == NULL) {
        return false;
    }
    uint8_t d[2];
    d[0] = phrase_id;
    d[1] = resp_timeout_s;
    size_t n = sl_encode(app->tx, sizeof(app->tx), SL_CMD_ANNOUNCE, d, 2u, 0u);
    app->tx_len = n;
    return n > 0u;
}

bool sl_app_send_net_status(sl_app_t *app, bool mqtt_up)
{
    if (app == NULL) {
        return false;
    }
    uint8_t d = mqtt_up ? 0x01u : 0x00u; /* bit0=MQTT 已连（Wi-Fi 位预留 bit1） */
    size_t n = sl_encode(app->tx, sizeof(app->tx), SL_CMD_NET_STATUS, &d, 1u, 0u);
    app->tx_len = n;
    return n > 0u;
}

bool sl_app_send_radar_status(sl_app_t *app, bool present, bool is_fall,
                              float height_m, uint8_t source)
{
    if (app == NULL) {
        return false;
    }
    /*
     * tx 是**单槽**（不是队列）。若此刻还压着一条没发出去的帧
     * （通常是接收任务刚排的 0x12 确认，STM32 只等 200 ms），
     * 绝不能覆盖它——直接返回 false 让调用方下个节拍再试。
     */
    if (app->tx_len > 0u) {
        return false;
    }
    uint8_t d[SL_LEN_RADAR_STATUS];
    d[0] = present ? 1u : 0u;
    d[1] = is_fall ? 1u : 0u;
    sl_put_f32_le(&d[2], height_m);
    d[6] = source;
    size_t n = sl_encode(app->tx, sizeof(app->tx), SL_CMD_RADAR_STATUS,
                         d, (uint8_t)SL_LEN_RADAR_STATUS, 0u);
    if (n == 0u) {
        return false;
    }
    app->tx_len = n;
    return true;
}
