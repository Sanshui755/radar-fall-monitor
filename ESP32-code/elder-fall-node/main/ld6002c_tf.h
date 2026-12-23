#pragma once

/**
 * LD6002C TinyFrame（TF）帧编解码 —— 真源：docs/通信协议_LD6002C_TF帧.md
 *
 * 帧结构（头部字段全部大端，DATA 为小端）：
 *   SOF(1)=0x01 | ID(2) | LEN(2) | TYPE(2) | HEAD_CKSUM(1) | DATA(LEN) | DATA_CKSUM(1)
 *   LEN=0 时没有 DATA、也没有 DATA_CKSUM，整帧固定 8 字节。
 *
 * 校验：异或后取反。
 *   HEAD_CKSUM = ~(SOF ^ ID_H ^ ID_L ^ LEN_H ^ LEN_L ^ TYPE_H ^ TYPE_L)
 *   DATA_CKSUM = ~(DATA[0] ^ ... ^ DATA[LEN-1])
 *
 * 纯逻辑模块：不依赖 ESP-IDF，可直接在主机上做单元测试。
 *
 * 线程/任务上下文：tf_feed 只在 radar_rx 接收任务里被驱动（radar_uart.c），
 * tf_encode* 只在主循环（radar_config 配置序列）里产出帧；本模块自身无锁、
 * 无静态收发共享（发送 ID 是单一写者），因此不需要互斥。
 * 文档对应：docs/通信协议_LD6002C_TF帧.md（A2，链路 A 唯一真源）。
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 头部固定长度 8 字节（含 HEAD_CKSUM）。 */
#define TF_HEADER_LEN 8

/** 接收缓冲上限：协议称「总数据帧长度不超过 1024」，但未说明指 LEN 还是整帧，
 *  故按较宽松的一种留 8 + 1024 + 1 = 1033 字节（A2 §2.2 / §10 清单 ⑦）。 */
#define TF_MAX_LEN 1024
#define TF_MAX_FRAME_LEN (TF_HEADER_LEN + TF_MAX_LEN + 1)

/** 关心的 TYPE 码（A2 §4）。 */
#define TF_TYPE_FW_INFO 0xFFFFu     /* 固件状态：下发空帧，被动回包 */
#define TF_TYPE_FALL 0x0E02u        /* is_fall u8，雷达主动上传 */
#define TF_TYPE_SET_HEIGHT 0x0E04u  /* 安装高度 f32 / 回包 u8 */
#define TF_TYPE_GET_PARAM 0x0E06u   /* 读参数：下发空帧 / 回包 28B */
#define TF_TYPE_SET_THRESH 0x0E08u  /* 跌倒阈值 f32 / 回包 u8 */
#define TF_TYPE_SET_SENS 0x0E0Au    /* 灵敏度，LEN 1 或 4 存疑，见 §10 清单 ① */
#define TF_TYPE_SET_AREA 0x0E0Cu    /* 报警区域 4×f32 / 回包长度存疑，见 §10 清单 ③ */
#define TF_TYPE_HEIGHT 0x0E0Eu      /* 当前高度 f32，雷达主动上传 */
#define TF_TYPE_USERLOG 0x010Eu     /* Userlog 开关 u32，仅下发 */
#define TF_TYPE_RESET 0x2110u       /* 恢复出厂，下发空帧 */
#define TF_TYPE_POINT_CLOUD 0x0A08u /* 点云，需先开 Userlog */
#define TF_TYPE_HUMAN 0x0F09u       /* is_human u8，雷达主动上传 */

/** 已解析出的一帧。data 指向解码器内部缓冲，下一次 feed 即失效。 */
typedef struct {
    uint16_t id;
    uint16_t type;
    uint16_t len;
    const uint8_t *data;
} tf_frame_t;

typedef enum {
    TF_OK = 0,
    TF_ERR_NULL,
    TF_ERR_TOO_LONG,
    TF_ERR_CKSUM,
} tf_status_t;

typedef enum {
    TF_ST_SOF = 0,
    TF_ST_ID,
    TF_ST_LEN,
    TF_ST_TYPE,
    TF_ST_HEAD_CKSUM,
    TF_ST_DATA,
    TF_ST_DATA_CKSUM,
} tf_state_t;

typedef enum {
    TF_BYTE_CONTINUE = 0, /* 本字节被吸收，尚未构成完整帧 */
    TF_BYTE_FRAME,        /* 完整且校验通过的帧 */
    TF_BYTE_ERROR,        /* 本帧判错，解码器已复位 */
} tf_byte_result_t;

typedef struct {
    tf_state_t state;
    uint8_t ck;    /* 异或累加值 */
    uint8_t idx;   /* 当前状态内已收字节数 */
    uint16_t id;
    uint16_t len;
    uint16_t type;
    uint16_t data_len;
    uint8_t hdr[TF_HEADER_LEN];
    uint8_t data[TF_MAX_LEN];
    uint32_t frames_ok;
    uint32_t frames_err;
} tf_decoder_t;

/** 复位解码器。 */
void tf_decoder_init(tf_decoder_t *dec);

/** 喂入一个字节驱动 7 状态机；校验失败或 LEN 越界立即丢弃整帧并复位。 */
tf_byte_result_t tf_feed(tf_decoder_t *dec, uint8_t byte, tf_frame_t *out, tf_status_t *status);

/** 异或后取反（与厂商 getCksum 一致）。 */
uint8_t tf_cksum(const uint8_t *buf, size_t len);

/** 以固定 ID 编码整帧；返回写入字节数，参数非法返回 0。 */
size_t tf_encode_ex(uint16_t id, uint16_t type, const uint8_t *body, uint16_t len,
                    uint8_t *out, size_t out_cap);

/** 用本端自增 ID 编码整帧；自动避开 SOF(0x01) 与上一帧的 ID。 */
size_t tf_encode(uint16_t type, const uint8_t *body, uint16_t len, uint8_t *out, size_t out_cap);

/** 供单元测试固定自增起点。 */
void tf_encode_set_next_id(uint16_t id);

/* ---------- DATA 小端取值助手（对齐与严格别名安全） ---------- */

uint16_t tf_get_u16_le(const uint8_t *p);
uint32_t tf_get_u32_le(const uint8_t *p);

/** 按小端拼出 float32（协议原文即「拼出 0x41A26666 再强转」，这里用 memcpy 规避别名问题）。 */
float tf_get_f32_le(const uint8_t *p);

void tf_put_u32_le(uint8_t *p, uint32_t v);
void tf_put_f32_le(uint8_t *p, float v);

#ifdef __cplusplus
}
#endif
