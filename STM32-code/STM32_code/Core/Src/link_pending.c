/**
  * link_pending.c —— 内部帧待确认队列实现
  *
  * @module 纯逻辑模块（不碰 HAL），可在主机用 gcc 单测（test_link_pending 76 项）。
  * @design 重发必须用**同一个 SEQ**（README §3.5 / A1 §7.1）：
  *   ESP32 侧的去重只认 (seq, cmd)。队列里存的是**已编码的整帧**，
  *   重发时 memcpy 原样发出——SEQ / TICK / CRC 全部不变，对端才认得出
  *   这是重发（只回 ACK 不再上报）。若重发时重新编码换新 SEQ，
  *   云端会出现两条跌倒（test_cross_link 有反向对照用例钉死这一点）。
  * @design 只有 0x10/0x13 走本队列（A1 §2「可靠性的关键决定」）：
  *   传感器状态帧丢一帧无妨，不重传，避免重传风暴。
  */
#include "link_pending.h"

#include <string.h>

/** @brief 清空队列与统计。 */
void lp_init(lp_t *lp)
{
    if (lp == NULL) {
        return;
    }
    memset(lp, 0, sizeof(*lp));
}

/**
 * @brief  登记一条待确认帧（保存已编码整帧的副本）。
 * @param  frame 已编码的整帧字节（调用方编码时得到的 SEQ 必须与 frame 内一致）。
 * @param  len   整帧长度；seq/cmd 冗余保存一份，供 lp_on_ack 匹配。
 * @return 入队槽位号；-1=参数非法或队列满（调用方应记 pending_full）。
 */
int lp_push(lp_t *lp, const uint8_t *frame, uint16_t len, uint16_t seq, uint8_t cmd,
            uint32_t now_ms)
{
    if ((lp == NULL) || (frame == NULL) || (len == 0u) || (len > SL_MAX_FRAME_LEN)) {
        return -1;
    }
    for (uint8_t i = 0u; i < LINK_PENDING_MAX; i++) {
        if (lp->e[i].used) {
            continue;
        }
        lp->e[i].used = true;
        memcpy(lp->e[i].frame, frame, len);
        lp->e[i].len = len;
        lp->e[i].seq = seq;
        lp->e[i].cmd = cmd;
        lp->e[i].retries = 0u;
        lp->e[i].t_sent = now_ms;
        return (int)i;
    }
    return -1;
}

/**
 * @brief  收到 0x12 确认时销账：按 (seq, cmd) 匹配并移除。
 * @param  seq/cmd 对端 ACK 帧里带回的被确认帧键。
 * @return true=确有匹配条目并已移除；false=无匹配（迟到 ACK，忽略）。
 * @note   同时匹配多条时移除第一条（正常情况下 SEQ 唯一，不会有两条同键）。
 */
bool lp_on_ack(lp_t *lp, uint16_t seq, uint8_t cmd)
{
    if (lp == NULL) {
        return false;
    }
    for (uint8_t i = 0u; i < LINK_PENDING_MAX; i++) {
        if (!lp->e[i].used) {
            continue;
        }
        if ((lp->e[i].seq == seq) && (lp->e[i].cmd == cmd)) {
            lp->e[i].used = false;
            lp->acked++;
            return true;
        }
    }
    return false;
}

/**
 * @brief  到期检查：找出第一条「超时未确认」的帧，决定重发或放弃。
 * @param  timeout_ms ACK 超时（APP_LINK_ACK_TIMEOUT_MS=200ms，A1 §7.1）。
 * @param  max_retry  最大重发次数（APP_LINK_RETRY_MAX=3，用尽即放弃）。
 * @param  out/out_cap 调用方提供的输出缓冲；重发帧整包 memcpy 到这里（SEQ 不变）。
 * @param  out_len/out_seq 回填整帧长度与 SEQ（GIVE_UP 时也回填 SEQ 供日志）。
 * @return LP_DUE_RESEND=应重发 out；LP_DUE_GIVE_UP=重试用尽已移除；
 *         LP_DUE_NONE=无到期条目。
 * @note   一次调用只处理一条，调用方循环到 NONE（见 link_app_poll 第 3 步）。
 * @note   输出缓冲不够时不消耗重试次数、直接 NONE——宁可晚一拍重发，
 *         不能因为栈不够就把事件丢掉。
 */
lp_due_t lp_due(lp_t *lp, uint32_t now_ms, uint32_t timeout_ms, uint8_t max_retry,
                uint8_t *out, uint16_t out_cap, uint16_t *out_len, uint16_t *out_seq)
{
    if (lp == NULL) {
        return LP_DUE_NONE;
    }
    for (uint8_t i = 0u; i < LINK_PENDING_MAX; i++) {
        lp_entry_t *p = &lp->e[i];
        if (!p->used) {
            continue;
        }
        if ((uint32_t)(now_ms - p->t_sent) < timeout_ms) {
            continue;
        }

        if (p->retries >= max_retry) {
            /* 重发次数用尽：移除并让调用方记一次「上报失败」*/
            if (out_seq != NULL) {
                *out_seq = p->seq;
            }
            p->used = false;
            lp->given_up++;
            return LP_DUE_GIVE_UP;
        }

        if ((out == NULL) || (p->len > out_cap)) {
            return LP_DUE_NONE; /* 缓冲不够：不消耗重试次数，下拍再说 */
        }
        memcpy(out, p->frame, p->len); /* 原样重发，SEQ 不变 */
        if (out_len != NULL) {
            *out_len = p->len;
        }
        if (out_seq != NULL) {
            /* 重发也把 SEQ 报出来，调用方日志才能和抓包对上 */
            *out_seq = p->seq;
        }
        p->retries++;
        p->t_sent = now_ms;
        return LP_DUE_RESEND;
    }
    return LP_DUE_NONE;
}

/** @brief 当前待确认条数（OLED 诊断与 [stat] 日志用）。 */
uint8_t lp_count(const lp_t *lp)
{
    if (lp == NULL) {
        return 0u;
    }
    uint8_t n = 0u;
    for (uint8_t i = 0u; i < LINK_PENDING_MAX; i++) {
        if (lp->e[i].used) {
            n++;
        }
    }
    return n;
}
