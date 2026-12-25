/**
 * sl_frame.h —— STM32 侧内部帧编解码（链路 B，USART2）
 *
 * 与 ESP32 侧 ESP32-code/elder-fall-node/main/stm32_link.h **字节级一致**：
 * 帧头 0xEB90、VER 0x01、SEQ 大端、LEN 大端、TICK 小端、DATA、CRC16/MODBUS 小端。
 * 对端实现见 ESP32-code/elder-fall-node/main/stm32_link.c，改动必须两边同步。
 *
 * 为什么单独成模块：编解码是纯逻辑，可以在主机用 gcc 跑单元测试
 * （STM32-code/test/test_sl_frame.c），不必等硬件。
 */
#ifndef SL_FRAME_H
#define SL_FRAME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ---------------- 帧格式常量（与 ESP32 同名同值） ---------------- */
#define SL_HEADER_LEN 12u
#define SL_MAX_DATA 256u
#define SL_MAX_FRAME_LEN 270u /* 12 + 256 + 2 */
#define SL_REPLAY_MAX 270u
#define SL_VERSION 0x01u
#define SL_FRAME_TIMEOUT_MS 100u /* 半包超时：超过即丢弃并复位状态机 */
#define SL_FAIL_THRESHOLD 5u     /* 连续错帧数 → link_ok=false */
#define SL_LINK_SILENCE_MS 5000u /* 静默超过 5 s → link_ok=false */

/* ---------------- 命令码 ---------------- */
#define SL_CMD_RADAR_STATUS 0x01u /* ESP32 → STM32 */
#define SL_CMD_PIR 0x02u          /* STM32 → ESP32 */
#define SL_CMD_MQ 0x03u           /* STM32 → ESP32 */
#define SL_CMD_VOICE 0x04u        /* STM32 → ESP32 */
#define SL_CMD_FALL 0x10u         /* STM32 → ESP32，需 0x12 确认 */
#define SL_CMD_CANCEL_ALARM 0x11u /* ESP32 → STM32 */
#define SL_CMD_ACK 0x12u          /* ESP32 → STM32 */
#define SL_CMD_STAY 0x13u         /* STM32 → ESP32，需 0x12 确认 */
#define SL_CMD_ANNOUNCE 0x14u     /* ESP32 → STM32 */
#define SL_CMD_NET_STATUS 0x15u   /* ESP32 → STM32：云端状态（2026-12-15 加，OLED NET 显示）。DATA[0] bit0=MQTT 已连 bit1=Wi-Fi 已连 */

/* ---------------- 各命令 DATA 长度 ---------------- */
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

/* ---------------- stage / flag / scene 枚举 ---------------- */
#define SL_FALL_STAGE_CANDIDATE 1u
#define SL_FALL_STAGE_LOCAL_ALARM 2u
#define SL_FALL_STAGE_CONFIRMED 3u
#define SL_FALL_STAGE_CANCELLED 4u

#define SL_FALL_FLAG_TX2 0x01u
#define SL_FALL_FLAG_VOICE_CANCEL 0x02u

#define SL_STAY_STAGE_WATCH 1u
#define SL_STAY_STAGE_WARNING 2u
#define SL_STAY_STAGE_NO_RESPONSE 3u

#define SL_SCENE_BATH 1u
#define SL_SCENE_BEDROOM 2u

#define SL_VOICE_HELP 1u
#define SL_VOICE_CANCEL 2u
#define SL_VOICE_ANSWER 3u

#define SL_ACK_RESULT_OK 0u
#define SL_ACK_RESULT_CRC 1u
#define SL_ACK_RESULT_UNKNOWN_CMD 2u

/* ---------------- 解码器内部状态 ---------------- */
#define SL_ST_HEAD1 0u
#define SL_ST_HEAD2 1u
#define SL_ST_VERSION 2u
#define SL_ST_SEQ_H 3u
#define SL_ST_SEQ_L 4u
#define SL_ST_CMD 5u
#define SL_ST_LEN_H 6u
#define SL_ST_LEN_L 7u
#define SL_ST_TICK 8u
#define SL_ST_DATA 12u
#define SL_ST_CRC 13u

/** 喂字节的返回值。*/
#define SL_BYTE_MORE 0  /**< 还没凑齐一帧 */
#define SL_BYTE_FRAME 1 /**< 解出一帧，fr 有效 */
#define SL_BYTE_ERROR 2 /**< 错帧，已回吐待重扫（调用方应随后 drain） */

/** 解出的一帧。data 指向解码器内部缓冲，下次喂字节即失效。*/
typedef struct {
    uint16_t seq;
    uint8_t cmd;
    uint16_t len;
    uint32_t tick;
    const uint8_t *data;
} sl_frame_t;

/**
 * 接收状态机。
 * replay 缓冲是「回吐重扫」用的：CRC 校验失败时不能整帧丢弃，
 * 因为假帧头（DATA 里恰好出现 EB 90）会让真帧永久错位；
 * 必须把 DATA+CRC 字节回吐，从里面重新找 0xEB90。
 */
typedef struct {
    uint8_t state;
    uint8_t idx;
    uint8_t hdr[SL_HEADER_LEN];
    uint16_t len;
    uint16_t data_len;
    uint16_t crc_calc; /**< 收 CRC 低字节时的暂存 */
    uint16_t seq;
    uint8_t cmd;
    uint32_t tick;
    uint8_t data[SL_MAX_DATA];
    uint8_t replay[SL_REPLAY_MAX];
    uint16_t replay_len;
    uint16_t replay_pos;
    uint32_t frames_ok;
    uint32_t frames_err;
    uint32_t crc_err;
    uint32_t len_err;
    uint32_t ver_err;
    uint32_t timeout_drop;
    uint32_t frame_start_ms;
    bool in_frame;
} sl_dec_t;

void sl_dec_init(sl_dec_t *d);

/* CRC16/MODBUS（poly 0xA001 反射，初值 0xFFFF） */
uint16_t sl_crc16_modbus(const uint8_t *buf, uint16_t len);
uint16_t sl_crc16_continue(uint16_t crc, const uint8_t *buf, uint16_t len);

/* 小端 / 大端读写（对端也用同一组，避免手写移位出错） */
void sl_put_u16_le(uint8_t *p, uint16_t v);
void sl_put_u32_le(uint8_t *p, uint32_t v);
void sl_put_f32_le(uint8_t *p, float v);
uint16_t sl_get_u16_le(const uint8_t *p);
uint32_t sl_get_u32_le(const uint8_t *p);
float sl_get_f32_le(const uint8_t *p);

/** 编码一帧（显式 SEQ，重发必须用它保持同 SEQ）。返回整帧字节数，失败返回 0。*/
size_t sl_encode_ex(uint8_t *out, size_t out_cap, uint16_t seq, uint8_t cmd,
                    const void *data, uint16_t len, uint32_t tick);

/** 编码一帧（内部自增 SEQ，从 1 开始，与 ESP32 一致）。*/
size_t sl_encode(uint8_t *out, size_t out_cap, uint8_t cmd, const void *data,
                 uint16_t len, uint32_t tick);

/** 喂一个字节。now_ms 用于半包超时与帧起始时间戳。*/
int sl_dec_feed(sl_dec_t *d, uint8_t byte, uint32_t now_ms, sl_frame_t *fr);

/** 把回吐缓冲里的字节重新喂一遍；解出一帧返回 1。调用方循环到返回 0。*/
int sl_dec_drain(sl_dec_t *d, uint32_t now_ms, sl_frame_t *fr);

/** 半包超时检查：超时返回 true 并复位（调用方应记一次 timeout_drop）。*/
bool sl_dec_check_timeout(sl_dec_t *d, uint32_t now_ms);

const char *sl_cmd_name(uint8_t cmd);

#endif /* SL_FRAME_H */
