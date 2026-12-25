/**
 * 链路 B：STM32 <-> ESP32 节点内部帧（0xEB90）编解码
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §1–§3
 *
 * 帧结构（头部大端，TICK 与 DATA 小端）：
 *   0   2  HEAD     0xEB 0x90
 *   2   1  VERSION  0x01
 *   3   2  SEQ      大端
 *   5   1  CMD
 *   6   2  LEN      大端，0~256
 *   8   4  TICK     小端，发送方 1 ms 计数
 *  12  LEN  DATA
 * 12+LEN 2 CRC16/MODBUS 小端，覆盖偏移 0 .. 11+LEN
 *
 * 整帧长度 = 14 + LEN。LEN=0 时 CRC 覆盖 12 字节。
 * 本文件为纯逻辑，不依赖 ESP-IDF，可主机单测。
 *
 * 线程/任务上下文：解码路径只在 stm32_rx 接收任务调用；编码路径会被
 * 接收任务（0x12 确认）与主循环（0x01/0x11/0x14）共用（详见 .c 文件头）。
 * 文档对应：A1 = docs/通信协议_内部帧与MQTT主题表.md §1–§3、§7.1。
 */
#ifndef STM32_LINK_H
#define STM32_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 固定头长度（HEAD..TICK）。*/
#define SL_HEADER_LEN 12u
/** LEN 上限。*/
#define SL_MAX_DATA 256u
/** 整帧上限 = 12 + 256 + 2。*/
#define SL_MAX_FRAME_LEN (SL_HEADER_LEN + SL_MAX_DATA + 2u)
/** 重同步回吐缓冲上限 = 整帧上限。*/
#define SL_REPLAY_MAX SL_MAX_FRAME_LEN
/** 协议版本。*/
#define SL_VERSION 0x01u
/** 开始收帧后超过该时长未收齐即丢弃。*/
#define SL_FRAME_TIMEOUT_MS 100u
/** 连续失败多少次置 link_stm32 = false。*/
#define SL_FAIL_THRESHOLD 5u
/** 关键帧等待 0x12 确认的超时与最大重发次数。*/
#define SL_ACK_TIMEOUT_MS 200u
#define SL_ACK_MAX_RETRY 3u

/** 命令码（§2）。*/
#define SL_CMD_RADAR_STATUS 0x01u
#define SL_CMD_PIR 0x02u
#define SL_CMD_MQ 0x03u
#define SL_CMD_VOICE 0x04u
#define SL_CMD_FALL 0x10u
#define SL_CMD_CANCEL_ALARM 0x11u
#define SL_CMD_ACK 0x12u
#define SL_CMD_STAY 0x13u
#define SL_CMD_ANNOUNCE 0x14u
#define SL_CMD_NET_STATUS 0x15u /* 2026-12-15 加：云端状态 → STM32（OLED NET 显示） */

/** 各命令的负载长度。*/
#define SL_LEN_RADAR_STATUS 7u
#define SL_LEN_PIR 3u
#define SL_LEN_MQ 4u
#define SL_LEN_VOICE 1u
#define SL_LEN_FALL 11u
#define SL_LEN_CANCEL_ALARM 0u
#define SL_LEN_ACK 3u
#define SL_LEN_STAY 7u
#define SL_LEN_ANNOUNCE 2u
#define SL_LEN_NET_STATUS 1u

/** 0x10 跌倒事件 stage。*/
#define SL_FALL_STAGE_CANDIDATE 1u
#define SL_FALL_STAGE_LOCAL_ALARM 2u
#define SL_FALL_STAGE_CONFIRMED 3u
#define SL_FALL_STAGE_CANCELLED 4u
/** 0x10 flags 位。*/
#define SL_FALL_FLAG_TX2 0x01u
#define SL_FALL_FLAG_VOICE_CANCEL 0x02u
/** 0x13 久滞 stage。*/
#define SL_STAY_STAGE_WATCH 1u
#define SL_STAY_STAGE_WARNING 2u
#define SL_STAY_STAGE_NO_RESPONSE 3u
/** 0x13 scene。*/
#define SL_SCENE_BATH 1u
#define SL_SCENE_BEDROOM 2u
/** 0x04 语音结果。*/
#define SL_VOICE_HELP 1u
#define SL_VOICE_CANCEL 2u
#define SL_VOICE_ANSWER 3u
/** 0x12 result。*/
#define SL_ACK_RESULT_OK 0u
#define SL_ACK_RESULT_CRC 1u
#define SL_ACK_RESULT_UNKNOWN_CMD 2u

typedef enum {
    SL_OK = 0,
    SL_ERR_NULL,
    SL_ERR_TOO_LONG,   /**< LEN > 256 */
    SL_ERR_CRC,        /**< CRC16 校验失败 */
    SL_ERR_VERSION,    /**< VERSION != 0x01 */
} sl_status_t;

typedef enum {
    SL_BYTE_CONTINUE = 0,
    SL_BYTE_FRAME,     /**< 成功解出一帧 */
    SL_BYTE_ERROR,     /**< 本字节导致丢弃/重同步 */
} sl_byte_result_t;

/** 解码后的帧视图，data 指向解码器内部缓冲，下次 feed 即失效。*/
typedef struct {
    uint16_t seq;
    uint8_t cmd;
    uint16_t len;
    uint32_t tick;
    const uint8_t *data;
} sl_frame_t;

/** 接收状态机状态。*/
typedef enum {
    SL_ST_HEAD1 = 0,   /**< 等 0xEB */
    SL_ST_HEAD2,       /**< 等 0x90 */
    SL_ST_VERSION,
    SL_ST_SEQ,
    SL_ST_CMD,
    SL_ST_LEN,
    SL_ST_TICK,
    SL_ST_DATA,
    SL_ST_CRC,
    SL_ST_COUNT
} sl_state_t;

typedef struct {
    uint8_t state;
    uint8_t idx;            /**< 当前字段已收字节数 */
    uint8_t hdr[SL_HEADER_LEN];
    uint16_t len;
    uint16_t crc_calc;      /**< 增量 CRC，边收边算（可选校验用） */
    uint16_t data_len;
    uint16_t seq;
    uint8_t cmd;
    uint32_t tick;
    uint8_t data[SL_MAX_DATA];
    uint8_t replay[SL_REPLAY_MAX]; /**< 重同步回吐缓冲（不放栈上，避免递归爆栈） */
    uint16_t replay_len;
    uint16_t replay_pos;
    uint32_t frames_ok;
    uint32_t frames_err;
    uint32_t crc_err;
    uint32_t len_err;
    uint32_t ver_err;
    uint32_t timeout_drop;   /**< 由 sl_decoder_check_timeout 累计 */
    uint32_t frame_start_ms; /**< 开始收本帧的时刻 */
    bool in_frame;           /**< 已收到 HEAD1，正在收帧 */
} sl_decoder_t;

/** 复位解码器（保留统计计数不清零请用 sl_decoder_reset_stats）。*/
void sl_decoder_init(sl_decoder_t *dec);

/** 只清统计。*/
void sl_decoder_reset_stats(sl_decoder_t *dec);

/** 只复位状态机与帧内缓存，保留统计计数（重同步时用）。*/
void sl_decoder_reset_state(sl_decoder_t *dec);

/**
 * 喂一个字节。
 * @param out  收到完整合法帧时填充（可为 NULL，仅做校验）
 * @return SL_BYTE_FRAME 表示 out 有效。
 */
sl_byte_result_t sl_feed(sl_decoder_t *dec, uint8_t byte, uint32_t now_ms,
                        sl_frame_t *out, sl_status_t *status);

/** 每周期调用，检查 100 ms 整帧超时。返回 true 表示丢弃了半个帧。*/
bool sl_decoder_check_timeout(sl_decoder_t *dec, uint32_t now_ms);

/**
 * 重同步回吐：把 buf 中的字节重新当作「未来输入」稍后重扫。
 *
 * 为什么不直接递归调用 sl_feed：一次 CRC 失败要回吐最多 258 字节，
 * 递归会在每一层栈帧上叠加解码器状态，ESP32 任务栈直接爆掉。
 * 这里的做法是把字节存进解码器自带缓冲，由 sl_replay_pump 迭代处理。
 * 若当前已在 pump 中（嵌套回吐），新字节会追加到未处理部分之后。
 */
void sl_replay_begin(sl_decoder_t *dec, const uint8_t *buf, size_t n);

/**
 * 迭代处理待重扫字节。返回本次解出的帧数。
 *
 * 接收任务每轮读完 UART 后应调用一次，直到返回 0 且 sl_replay_pending 为 false。
 */
size_t sl_replay_pump(sl_decoder_t *dec, uint32_t now_ms, sl_frame_t *out);

/** 是否还有待重扫字节。*/
bool sl_replay_pending(const sl_decoder_t *dec);

/** CRC16/MODBUS（§3 定案算法）。*/
uint16_t sl_crc16_modbus(const uint8_t *buf, uint16_t len);

/** CRC16/MODBUS 分段续算：先用 sl_crc16_modbus 起步，再对后续段调用本函数。*/
uint16_t sl_crc16_continue(uint16_t crc, const uint8_t *buf, uint16_t len);

/**
 * 编码一帧到 out。
 * @param out_cap  输出缓冲容量，需 >= 14+len
 * @return 写入的字节数，0 表示参数错误或空间不足。
 */
size_t sl_encode_ex(uint8_t *out, size_t out_cap, uint16_t seq, uint8_t cmd,
                    const void *data, uint16_t len, uint32_t tick);

/** 同上，seq 用内部递增值。*/
size_t sl_encode(uint8_t *out, size_t out_cap, uint8_t cmd,
                 const void *data, uint16_t len, uint32_t tick);

/** 载入下一帧使用的 SEQ（掉电后从 NVS 恢复时用）。*/
void sl_encode_set_next_seq(uint16_t seq);
uint16_t sl_encode_next_seq(void);

/** 小端读写辅助。*/
uint16_t sl_get_u16_le(const uint8_t *p);
uint32_t sl_get_u32_le(const uint8_t *p);
float sl_get_f32_le(const uint8_t *p);
void sl_put_u16_le(uint8_t *p, uint16_t v);
void sl_put_u32_le(uint8_t *p, uint32_t v);
void sl_put_f32_le(uint8_t *p, float v);

/** CMD 名称，便于日志。*/
const char *sl_cmd_name(uint8_t cmd);

#ifdef __cplusplus
}
#endif

#endif /* STM32_LINK_H */
