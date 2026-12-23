#pragma once

/**
 * LD6002C 上电配置序列状态机 —— 真源：docs/通信协议_LD6002C_TF帧.md §12、附录 A
 *
 * 为什么需要单独一个模块：
 *   雷达的设置应答与主动上传**共用同一个 TYPE**（例如 0x0E04 既是「下发安装高度」也是
 *   「应答安装高度」）。收到一帧 0x0E04 时，只有靠「刚刚发出去的是哪条请求」才知道它是
 *   回包还是别的东西。这段上下文逻辑放在这里，UART 驱动只负责收发字节。
 *
 * 上电序列（A2 附录 A）：
 *   0xFFFF 查版本 → 0x0E06 读回参数 → 需要时 0x0E04/0x0E08/0x0E0A/0x0E0C 逐条下发
 *   → 可选 0x010E=1 开 Userlog（仅下发，无回包）
 *   每条设置请求都要等 1 字节回包且 0x01=成功才算写入生效；失败按 A2 §12 重发。
 *
 * 纯逻辑模块：不依赖 ESP-IDF、不做 IO、不含 FreeRTOS，可在主机上完整单测。
 *
 * 线程/任务上下文：rcfg_on_frame 在 radar_rx 接收任务回调里推进（main.c 的
 * on_radar_frame），rcfg_on_tick / rcfg_take_frame / rcfg_start 在主循环里调用。
 * 跨线程共享靠「接收任务只置 s_cfg_busy 标记、发送一律回到主循环」的约定
 * （见 main.c 线程模型注释），本模块自身不做加锁。
 * 文档对应：docs/通信协议_LD6002C_TF帧.md（A2）§12、附录 A。
 */

#include "ld6002c_tf.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 单条设置请求的最大重发次数（A2 §12「失败须重发」，未给具体次数，取 3）。 */
#define RCFG_MAX_RETRY 3

/** 回包超时：ms。A2 未给雷达应答时延，按实测抓包取保守值。 */
#define RCFG_ACK_TIMEOUT_MS 1000u

/** 雷达回包 result 字节的成功值。 */
#define RCFG_RESULT_OK 0x01u

/** 配置阶段。 */
typedef enum {
    RCFG_ST_IDLE = 0,     /* 未启动 */
    RCFG_ST_QUERY_FW,     /* 已发 0xFFFF，等版本回包 */
    RCFG_ST_READ_PARAM,   /* 已发 0x0E06，等 28B 参数回包 */
    RCFG_ST_APPLY,        /* 逐条下发设置项 */
    RCFG_ST_USERLOG,      /* 下发 0x010E（无回包，发完即算完成） */
    RCFG_ST_DONE,         /* 全部完成 */
    RCFG_ST_FAILED,       /* 不可恢复失败（重试用尽） */
} rcfg_state_t;

/** 设置项种类，决定 LEN 与 DATA 布局。 */
typedef enum {
    RCFG_ITEM_HEIGHT = 0, /* 0x0E04 f32 */
    RCFG_ITEM_THRESH,     /* 0x0E08 f32 */
    RCFG_ITEM_SENS,       /* 0x0E0A u32（见 A2 §10 清单 ①，下发按 4 字节） */
    RCFG_ITEM_AREA,       /* 0x0E0C 4×f32 */
    RCFG_ITEM_COUNT,
} rcfg_item_t;

/** 期望下发的目标参数。 */
typedef struct {
    float height_m;     /* 1~5 m */
    float threshold_m;  /* 跌倒阈值，地面为 0 m */
    uint32_t sensitivity; /* 3~30 */
    float area[4];      /* rect_XL / rect_XR / rect_ZF / rect_ZB，0.3~1.5 */
    bool enable_userlog;
} rcfg_target_t;

/** 0x0E06 读回的雷达实际参数。 */
typedef struct {
    bool valid;
    float height_m;
    float threshold_m;
    uint32_t sensitivity;
    float area[4];
} rcfg_param_t;

/** 0xFFFF 回包解析结果。 */
typedef struct {
    bool valid;
    uint8_t project_name;
    uint8_t major;
    uint8_t sub;
    uint8_t modified;
} rcfg_fw_t;

/** 状态机对外动作：由调用方执行真正的 UART 发送。 */
typedef enum {
    RCFG_ACT_NONE = 0,
    RCFG_ACT_SEND,   /* 需要发送 frame[0..frame_len) */
} rcfg_action_t;

typedef struct {
    rcfg_state_t state;

    /* 待发送缓冲 */
    uint8_t frame[TF_MAX_FRAME_LEN];
    size_t frame_len;

    /* 当前在等什么 */
    uint16_t pending_type;   /* 已发出、正在等回包的 TYPE；0 = 没在等 */
    uint8_t retry_left;
    uint32_t deadline_ms;

    /* 设置项进度 */
    rcfg_item_t item;
    uint8_t item_result[RCFG_ITEM_COUNT]; /* 1=成功 0=失败(重试用尽) */

    /* 读回与识别结果 */
    rcfg_target_t target;
    rcfg_param_t param;
    rcfg_fw_t fw;

    /* 统计 */
    uint32_t frames_sent;
    uint32_t acks_ok;
    uint32_t acks_bad;
    uint32_t timeouts;
    uint32_t unexpected; /* 配置期间收到的主动上传帧（0x0E02/0x0E0E/0x0F09），正常存在 */
} rcfg_ctx_t;

/** 用默认目标参数初始化（值取自 A2 §6.7 的规格书 GUI 实测列，而非协议默认值）。 */
void rcfg_init(rcfg_ctx_t *ctx, const rcfg_target_t *target);

/** 填充一份与 A2 §6.7 一致的建议目标参数。 */
void rcfg_default_target(rcfg_target_t *out);

/** 启动配置序列。返回 TRUE 表示需要立即发送 ctx->frame。 */
bool rcfg_start(rcfg_ctx_t *ctx, uint32_t now_ms);

/** 取出当前待发送帧；调用后 frame_len 清零，避免重复发送。 */
size_t rcfg_take_frame(rcfg_ctx_t *ctx);

/**
 * 喂入一帧已解析的雷达帧。返回 TRUE 表示状态机产生了新的待发送帧
 * （重发或下发下一项），调用方应取 rcfg_take_frame 发出去。
 */
bool rcfg_on_frame(rcfg_ctx_t *ctx, const tf_frame_t *frame, uint32_t now_ms);

/** 周期调用；超时则重发，重试用尽则判该项失败。返回 TRUE 表示有新帧待发送。 */
bool rcfg_on_tick(rcfg_ctx_t *ctx, uint32_t now_ms);

/** 状态名，便于日志。 */
const char *rcfg_state_name(rcfg_state_t st);

/** 设置项名，便于日志。 */
const char *rcfg_item_name(rcfg_item_t item);

/* ---------- 纯解析助手（单测直接覆盖） ---------- */

/** 解析 0xFFFF 回包的 4 字节 DATA。 */
void rcfg_parse_fw(const uint8_t *data, uint16_t len, rcfg_fw_t *out);

/** 解析 0x0E06 回包的 28 字节 DATA：high f32 | threshold f32 | sensitivity u32 | 4×f32。 */
void rcfg_parse_param(const uint8_t *data, uint16_t len, rcfg_param_t *out);

#ifdef __cplusplus
}
#endif
