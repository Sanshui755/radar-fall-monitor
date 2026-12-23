/**
 * test_link_pending.c - host unit tests for the ACK pending queue (WP4).
 *
 * The queue is what makes "0x10/0x13 wait 200 ms for 0x12, retry at most 3
 * times, and resend with the SAME SEQ" testable without hardware. Every
 * assertion here maps to a clause in docs/通信协议_内部帧与MQTT主题表.md 3.3
 * and to the peer behaviour in ESP32-code/elder-fall-node/main/stm32_app.c.
 *
 * Keep this file ASCII-only: it is compiled by MinGW gcc with -Werror.
 */

#include <stdio.h>
#include <string.h>

#include "link_pending.h"
#include "sl_frame.h"

static int g_pass;
static int g_fail;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (cond) {                                                            \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);           \
        }                                                                      \
    } while (0)

#define CHECK_EQ(actual, want)                                                 \
    do {                                                                       \
        long a_ = (long)(actual);                                              \
        long w_ = (long)(want);                                                \
        if (a_ == w_) {                                                        \
            g_pass++;                                                          \
        } else {                                                               \
            g_fail++;                                                          \
            printf("FAIL %s:%d  %s got=%ld want=%ld\n", __FILE__, __LINE__,  \
                   #actual, a_, w_);                                          \
        }                                                                      \
    } while (0)

/** Encode a 0x10 FALL frame with an explicit SEQ so the test controls it. */
static uint16_t make_fall(uint8_t *buf, size_t cap, uint16_t seq, uint8_t stage)
{
    uint8_t d[SL_LEN_FALL];
    d[0] = stage;
    d[1] = 3u;
    sl_put_u32_le(&d[2], 1000u);
    sl_put_u32_le(&d[6], 2000u);
    d[10] = 0u;
    return (uint16_t)sl_encode_ex(buf, cap, seq, SL_CMD_FALL, d, SL_LEN_FALL, 0u);
}

/** Encode a 0x13 STAY frame with an explicit SEQ. */
static uint16_t make_stay(uint8_t *buf, size_t cap, uint16_t seq, uint8_t stage)
{
    uint8_t d[SL_LEN_STAY];
    d[0] = stage;
    d[1] = 2u;
    sl_put_u32_le(&d[2], 900u);
    d[6] = 1u;
    return (uint16_t)sl_encode_ex(buf, cap, seq, SL_CMD_STAY, d, SL_LEN_STAY, 0u);
}

/* 1) An empty queue is idle and reports nothing due, no matter how late. */
static void case_empty_idle(void)
{
    lp_t lp;
    uint8_t out[SL_MAX_FRAME_LEN];
    uint16_t out_len = 0u;
    uint16_t out_seq = 0xFFFFu;

    lp_init(&lp);
    CHECK_EQ(lp_count(&lp), 0);
    CHECK_EQ(lp.acked, 0u);
    CHECK_EQ(lp.given_up, 0u);
    CHECK_EQ(lp_due(&lp, 100000u, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_NONE);
    CHECK_EQ(out_len, 0);
    CHECK(!lp_on_ack(&lp, 0x1234u, SL_CMD_FALL));
    CHECK_EQ(lp_count(&lp), 0);
}

/* 2) push stores the frame verbatim, keeps SEQ/CMD, and counts the slot. */
static void case_push_stores_frame(void)
{
    lp_t lp;
    uint8_t frame[SL_MAX_FRAME_LEN];
    uint16_t len;

    lp_init(&lp);
    len = make_fall(frame, sizeof(frame), 0x0102u, SL_FALL_STAGE_CANDIDATE);
    CHECK(len > 0u);
    CHECK_EQ(lp_push(&lp, frame, len, 0x0102u, SL_CMD_FALL, 5000u), 0);
    CHECK_EQ(lp_count(&lp), 1);
    CHECK(lp.e[0].used);
    CHECK_EQ(lp.e[0].seq, 0x0102u);
    CHECK_EQ(lp.e[0].cmd, SL_CMD_FALL);
    CHECK_EQ(lp.e[0].len, len);
    CHECK_EQ(lp.e[0].retries, 0);
    CHECK_EQ(lp.e[0].t_sent, 5000u);
    CHECK_EQ(memcmp(lp.e[0].frame, frame, len), 0);
}

/* 3) Not due before the 200 ms timeout, due exactly at it. */
static void case_timeout_boundary(void)
{
    lp_t lp;
    uint8_t frame[SL_MAX_FRAME_LEN];
    uint16_t len;
    uint8_t out[SL_MAX_FRAME_LEN];
    uint16_t out_len = 0u;
    uint16_t out_seq = 0u;

    lp_init(&lp);
    len = make_fall(frame, sizeof(frame), 7u, SL_FALL_STAGE_LOCAL_ALARM);
    (void)lp_push(&lp, frame, len, 7u, SL_CMD_FALL, 1000u);

    CHECK_EQ(lp_due(&lp, 1199u, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_NONE);
    CHECK_EQ(lp_due(&lp, 1200u, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_RESEND);
    CHECK_EQ(out_len, len);
    CHECK_EQ(out_seq, 7u);
    /* the resent bytes are the original frame, CRC included, SEQ unchanged */
    CHECK_EQ(memcmp(out, frame, len), 0);
    CHECK_EQ(lp.e[0].retries, 1);
    CHECK_EQ(lp.e[0].t_sent, 1200u);
}

/* 4) After three resends the next timeout gives up and removes the entry. */
static void case_give_up_after_three(void)
{
    lp_t lp;
    uint8_t frame[SL_MAX_FRAME_LEN];
    uint16_t len;
    uint8_t out[SL_MAX_FRAME_LEN];
    uint16_t out_len = 0u;
    uint16_t out_seq = 0u;
    uint32_t now = 0u;
    int i;

    lp_init(&lp);
    len = make_fall(frame, sizeof(frame), 9u, SL_FALL_STAGE_LOCAL_ALARM);
    (void)lp_push(&lp, frame, len, 9u, SL_CMD_FALL, now);

    for (i = 0; i < 3; i++) {
        now += 200u;
        CHECK_EQ(lp_due(&lp, now, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
                 LP_DUE_RESEND);
    }
    now += 200u;
    CHECK_EQ(lp_due(&lp, now, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_GIVE_UP);
    CHECK_EQ(out_seq, 9u);
    CHECK_EQ(lp.given_up, 1u);
    CHECK_EQ(lp_count(&lp), 0);
    /* the slot is free again: the next push reuses slot 0 */
    CHECK_EQ(lp_push(&lp, frame, len, 10u, SL_CMD_FALL, now), 0);
}

/* 5) A matching ACK drops the entry and stops future resends. */
static void case_ack_stops_retry(void)
{
    lp_t lp;
    uint8_t frame[SL_MAX_FRAME_LEN];
    uint16_t len;
    uint8_t out[SL_MAX_FRAME_LEN];
    uint16_t out_len = 0u;
    uint16_t out_seq = 0u;

    lp_init(&lp);
    len = make_fall(frame, sizeof(frame), 0x00ABu, SL_FALL_STAGE_LOCAL_ALARM);
    (void)lp_push(&lp, frame, len, 0x00ABu, SL_CMD_FALL, 0u);

    CHECK(lp_on_ack(&lp, 0x00ABu, SL_CMD_FALL));
    CHECK_EQ(lp.acked, 1u);
    CHECK_EQ(lp_count(&lp), 0);
    CHECK_EQ(lp_due(&lp, 100000u, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_NONE);
    /* a duplicate ACK for the same SEQ no longer matches */
    CHECK(!lp_on_ack(&lp, 0x00ABu, SL_CMD_FALL));
}

/* 6) SEQ matches but CMD differs: do not consume. */
static void case_ack_needs_both_key_fields(void)
{
    lp_t lp;
    uint8_t frame[SL_MAX_FRAME_LEN];
    uint16_t len;

    lp_init(&lp);
    len = make_fall(frame, sizeof(frame), 0x0021u, SL_FALL_STAGE_LOCAL_ALARM);
    (void)lp_push(&lp, frame, len, 0x0021u, SL_CMD_FALL, 0u);

    CHECK(!lp_on_ack(&lp, 0x0021u, SL_CMD_STAY));
    CHECK_EQ(lp_count(&lp), 1);
    CHECK(lp_on_ack(&lp, 0x0021u, SL_CMD_FALL));
    CHECK_EQ(lp_count(&lp), 0);
}

/* 7) FALL and STAY coexist: each keeps its own slot and its own timer. */
static void case_two_commands_coexist(void)
{
    lp_t lp;
    uint8_t f1[SL_MAX_FRAME_LEN];
    uint8_t f2[SL_MAX_FRAME_LEN];
    uint16_t l1;
    uint16_t l2;
    uint8_t out[SL_MAX_FRAME_LEN];
    uint16_t out_len = 0u;
    uint16_t out_seq = 0u;

    lp_init(&lp);
    l1 = make_fall(f1, sizeof(f1), 0x0100u, SL_FALL_STAGE_LOCAL_ALARM);
    l2 = make_stay(f2, sizeof(f2), 0x0101u, SL_STAY_STAGE_WARNING);
    CHECK_EQ(lp_push(&lp, f1, l1, 0x0100u, SL_CMD_FALL, 0u), 0);
    CHECK_EQ(lp_push(&lp, f2, l2, 0x0101u, SL_CMD_STAY, 100u), 1);
    CHECK_EQ(lp_count(&lp), 2);

    /* at 200 ms only the FALL is due; STAY was sent 100 ms later */
    CHECK_EQ(lp_due(&lp, 200u, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_RESEND);
    CHECK_EQ(out_seq, 0x0100u);
    CHECK_EQ(lp_due(&lp, 200u, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_NONE);
    /* STAY becomes due at 300 ms */
    CHECK_EQ(lp_due(&lp, 300u, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_RESEND);
    CHECK_EQ(out_seq, 0x0101u);

    /* ACK the STAY only; FALL must survive */
    CHECK(lp_on_ack(&lp, 0x0101u, SL_CMD_STAY));
    CHECK_EQ(lp_count(&lp), 1);
    CHECK(lp.e[0].used);
    CHECK_EQ(lp.e[0].seq, 0x0100u);
}

/* 8) Queue full: push fails, earlier entries stay intact. */
static void case_queue_full(void)
{
    lp_t lp;
    uint8_t frame[SL_MAX_FRAME_LEN];
    uint16_t len;
    int i;
    int last;

    lp_init(&lp);
    for (i = 0; i < (int)LINK_PENDING_MAX; i++) {
        len = make_fall(frame, sizeof(frame), (uint16_t)(0x0200u + (uint16_t)i),
                        SL_FALL_STAGE_LOCAL_ALARM);
        CHECK_EQ(lp_push(&lp, frame, len, (uint16_t)(0x0200u + (uint16_t)i),
                         SL_CMD_FALL, (uint32_t)i),
                 i);
    }
    CHECK_EQ(lp_count(&lp), LINK_PENDING_MAX);

    len = make_fall(frame, sizeof(frame), 0x0300u, SL_FALL_STAGE_LOCAL_ALARM);
    last = lp_push(&lp, frame, len, 0x0300u, SL_CMD_FALL, 99u);
    CHECK_EQ(last, -1);
    CHECK_EQ(lp_count(&lp), LINK_PENDING_MAX);
    CHECK_EQ(lp.e[0].seq, 0x0200u);
}

/* 9) An output buffer that is too small must not silently drop the entry,
 *    and must not burn a retry either (the caller can retry with a bigger one). */
static void case_small_out_buffer(void)
{
    lp_t lp;
    uint8_t frame[SL_MAX_FRAME_LEN];
    uint16_t len;
    uint8_t tiny[4];
    uint16_t out_len = 0u;
    uint16_t out_seq = 0u;

    lp_init(&lp);
    len = make_fall(frame, sizeof(frame), 0x0044u, SL_FALL_STAGE_LOCAL_ALARM);
    (void)lp_push(&lp, frame, len, 0x0044u, SL_CMD_FALL, 0u);

    CHECK_EQ(lp_due(&lp, 200u, 200u, 3u, tiny, sizeof(tiny), &out_len, &out_seq),
             LP_DUE_NONE);
    CHECK_EQ(lp_count(&lp), 1);
    CHECK_EQ(lp.e[0].retries, 0);
    CHECK_EQ(lp.e[0].t_sent, 0u);
}

/* 10) A push after give-up starts a fresh retry budget. */
static void case_retry_budget_resets(void)
{
    lp_t lp;
    uint8_t frame[SL_MAX_FRAME_LEN];
    uint16_t len;
    uint8_t out[SL_MAX_FRAME_LEN];
    uint16_t out_len = 0u;
    uint16_t out_seq = 0u;
    uint32_t now = 0u;
    int i;

    lp_init(&lp);
    len = make_stay(frame, sizeof(frame), 0x0055u, SL_STAY_STAGE_NO_RESPONSE);
    (void)lp_push(&lp, frame, len, 0x0055u, SL_CMD_STAY, now);
    for (i = 0; i < 3; i++) {
        now += 200u;
        (void)lp_due(&lp, now, 200u, 3u, out, sizeof(out), &out_len, &out_seq);
    }
    now += 200u;
    CHECK_EQ(lp_due(&lp, now, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_GIVE_UP);

    len = make_stay(frame, sizeof(frame), 0x0056u, SL_STAY_STAGE_WARNING);
    CHECK_EQ(lp_push(&lp, frame, len, 0x0056u, SL_CMD_STAY, now), 0);
    CHECK_EQ(lp.e[0].retries, 0);
    now += 200u;
    CHECK_EQ(lp_due(&lp, now, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_RESEND);
    CHECK_EQ(out_seq, 0x0056u);
}

/* 11) Wrong-SEQ ACK leaves everything alone (peer only ACKs what we sent). */
static void case_foreign_ack_ignored(void)
{
    lp_t lp;
    uint8_t frame[SL_MAX_FRAME_LEN];
    uint16_t len;
    uint8_t out[SL_MAX_FRAME_LEN];
    uint16_t out_len = 0u;
    uint16_t out_seq = 0u;

    lp_init(&lp);
    len = make_fall(frame, sizeof(frame), 0x0066u, SL_FALL_STAGE_LOCAL_ALARM);
    (void)lp_push(&lp, frame, len, 0x0066u, SL_CMD_FALL, 0u);

    CHECK(!lp_on_ack(&lp, 0x0067u, SL_CMD_FALL));
    CHECK_EQ(lp.acked, 0u);
    CHECK_EQ(lp_count(&lp), 1);
    CHECK_EQ(lp_due(&lp, 200u, 200u, 3u, out, sizeof(out), &out_len, &out_seq),
             LP_DUE_RESEND);
}

/* 12) A zero-length frame is rejected rather than queued as garbage. */
static void case_reject_empty_frame(void)
{
    lp_t lp;

    lp_init(&lp);
    CHECK_EQ(lp_push(&lp, NULL, 0u, 1u, SL_CMD_FALL, 0u), -1);
    CHECK_EQ(lp_count(&lp), 0);
}

int main(void)
{
    case_empty_idle();
    case_push_stores_frame();
    case_timeout_boundary();
    case_give_up_after_three();
    case_ack_stops_retry();
    case_ack_needs_both_key_fields();
    case_two_commands_coexist();
    case_queue_full();
    case_small_out_buffer();
    case_retry_budget_resets();
    case_foreign_ack_ignored();
    case_reject_empty_frame();

    printf("test_link_pending: pass=%d fail=%d\n", g_pass, g_fail);
    return (g_fail == 0) ? 0 : 1;
}
