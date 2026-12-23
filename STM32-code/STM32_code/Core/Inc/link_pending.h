/**
  * link_pending.h —— 内部帧待确认队列（纯逻辑，可在主机单元测试）
  *
  * 为什么把「重传调度」抽成独立模块：
  *   1) 它是 WP4 验收里最容易出错的一环（同 SEQ 重发、超时 3 次、
  *      收到 ACK 后立刻停止重传），必须能离线跑用例；
  *   2) 它不碰 HAL，只操作字节数组，主机 gcc 直接编译。
  *
  * 与 ESP32 对端的约定（见 stm32_app.c 的 sl_app_on_frame）：
  *   - 对端只对 0x10 / 0x13 回 ACK；
  *   - 对端去重只记最后一组 (seq,cmd)，所以**重发必须复用同一 SEQ**；
  *   - ACK 帧的 SEQ 固定是 0，ACK 的 data[0..1] 才是被确认的 SEQ。
  */
#ifndef LINK_PENDING_H
#define LINK_PENDING_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "sl_frame.h"

#ifndef LINK_PENDING_MAX
#define LINK_PENDING_MAX 4u
#endif

typedef struct {
    bool used;
    uint8_t frame[SL_MAX_FRAME_LEN]; /**< 编码好的整帧，重发时原样再发 */
    uint16_t len;
    uint16_t seq;
    uint8_t cmd;
    uint8_t retries; /**< 已重发次数 */
    uint32_t t_sent; /**< 上次发送时刻 */
} lp_entry_t;

typedef struct {
    lp_entry_t e[LINK_PENDING_MAX];
    uint32_t acked;
    uint32_t given_up;
} lp_t;

void lp_init(lp_t *lp);

/**
  * 登记一帧待确认。frame/len 是已经编码好的整帧（含 CRC）。
  * 返回槽位下标；队列满返回 -1（调用方应丢弃并计数）。
  */
int lp_push(lp_t *lp, const uint8_t *frame, uint16_t len, uint16_t seq, uint8_t cmd,
            uint32_t now_ms);

/** 收到 0x12：把匹配 (seq,cmd) 的待确认项移除。返回是否命中。*/
bool lp_on_ack(lp_t *lp, uint16_t seq, uint8_t cmd);

typedef enum {
    LP_DUE_NONE = 0,   /**< 没有到期的 */
    LP_DUE_RESEND,     /**< 该重发，out/out_len/out_seq 已填（SEQ 与首发相同）*/
    LP_DUE_GIVE_UP,    /**< 重发次数用尽，已移除；out_seq 给出放弃的 SEQ */
} lp_due_t;

/**
  * 检查是否有一项超时需要处理。
  * timeout_ms：等 ACK 的超时（200 ms）；max_retry：最多重发几次（3）。
  *
  * 两个返回值都会填 out_seq（RESEND 填正在重发的 SEQ，GIVE_UP 填放弃的 SEQ），
  * 方便调用方日志与抓包对账。out 缓冲不够时返回 NONE 且**不消耗重试次数**。
  */
lp_due_t lp_due(lp_t *lp, uint32_t now_ms, uint32_t timeout_ms, uint8_t max_retry,
                uint8_t *out, uint16_t out_cap, uint16_t *out_len, uint16_t *out_seq);

/** 当前待确认项数量。*/
uint8_t lp_count(const lp_t *lp);

#endif /* LINK_PENDING_H */
