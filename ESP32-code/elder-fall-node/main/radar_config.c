#include "radar_config.h"

#include <string.h>

/* ---------- 目标参数 ---------- */

void rcfg_default_target(rcfg_target_t *out)
{
    if (out == NULL) {
        return;
    }
    /* 阈值 0.600（2026-11-13 实验临时档：A3 定案 0.65 下躺姿未触发，按用户指示降 0.6 验证
     *   是否衣物/垫子抬高离地读数；0.6 = 出厂默认，实验数据过渡自然。WP12 分档实验后再定稿。
     * 其余取 A3 §4 项目定案（2026-11-04 随实机校准更新；旧值 2.2/0.65/3/1.0 出自别人家模组的 GUI 截图）：
     *   灵敏度 10（A3 §4.1 定案默认）、区域 1.500×4（出厂起步，WP12 覆盖标定后更新）。
     *   安装高度 = 现场实际挂高（A3 §4「现场按实际挂高设定」）——当前测试架 1.600 m，
     *   壁挂装配后须随顶装高度重设；差值会全额加进离地高度读数，见 A6 §2.7 几何教训。
     * 真实值仍以 0x0E06 读回为准，这里只是下发目标。 */
    out->height_m = 1.6f;
    out->threshold_m = 0.6f;
    out->sensitivity = 10u;
    out->area[0] = 1.5f;
    out->area[1] = 1.5f;
    out->area[2] = 1.5f;
    out->area[3] = 1.5f;
    out->enable_userlog = false; /* 默认不开点云，省带宽 */
}

const char *rcfg_state_name(rcfg_state_t st)
{
    switch (st) {
    case RCFG_ST_IDLE: return "IDLE";
    case RCFG_ST_QUERY_FW: return "QUERY_FW";
    case RCFG_ST_READ_PARAM: return "READ_PARAM";
    case RCFG_ST_APPLY: return "APPLY";
    case RCFG_ST_USERLOG: return "USERLOG";
    case RCFG_ST_DONE: return "DONE";
    case RCFG_ST_FAILED: return "FAILED";
    default: return "?";
    }
}

const char *rcfg_item_name(rcfg_item_t item)
{
    switch (item) {
    case RCFG_ITEM_HEIGHT: return "height";
    case RCFG_ITEM_THRESH: return "threshold";
    case RCFG_ITEM_SENS: return "sensitivity";
    case RCFG_ITEM_AREA: return "area";
    default: return "?";
    }
}

/* ---------- 内部：组帧 ---------- */

static void clear_pending(rcfg_ctx_t *ctx)
{
    ctx->pending_type = 0;
    ctx->frame_len = 0;
    ctx->deadline_ms = 0;
}

/* 发一帧并把对应的回包 TYPE 记为待等。 */
static void emit(rcfg_ctx_t *ctx, uint16_t type, const uint8_t *body, uint16_t len, uint32_t now_ms)
{
    size_t n = tf_encode(type, body, len, ctx->frame, sizeof(ctx->frame));
    ctx->frame_len = n;
    ctx->frames_sent++;
    if (n == 0u) {
        /* 组帧失败属编程错误，直接判死，避免静默死循环 */
        ctx->state = RCFG_ST_FAILED;
        ctx->pending_type = 0;
        return;
    }
    ctx->pending_type = type;
    ctx->deadline_ms = now_ms + RCFG_ACK_TIMEOUT_MS;
}

/** 下发当前 item 对应的设置帧。 */
static void emit_current_item(rcfg_ctx_t *ctx, uint32_t now_ms)
{
    uint8_t body[16];

    switch (ctx->item) {
    case RCFG_ITEM_HEIGHT:
        tf_put_f32_le(body, ctx->target.height_m);
        emit(ctx, TF_TYPE_SET_HEIGHT, body, 4, now_ms);
        break;
    case RCFG_ITEM_THRESH:
        tf_put_f32_le(body, ctx->target.threshold_m);
        emit(ctx, TF_TYPE_SET_THRESH, body, 4, now_ms);
        break;
    case RCFG_ITEM_SENS:
        /* A2 §10 清单 ①：0x0E0A 下发 LEN 究竟是 1 还是 4 未定。
         * 这里按 4 字节 u32 下发（与同组其他设置项一致），
         * 实机若回包 0x00 失败，第一件事就是改成 1 字节重试。 */
        tf_put_u32_le(body, ctx->target.sensitivity);
        emit(ctx, TF_TYPE_SET_SENS, body, 4, now_ms);
        break;
    case RCFG_ITEM_AREA:
        for (int i = 0; i < 4; i++) {
            tf_put_f32_le(&body[i * 4], ctx->target.area[i]);
        }
        emit(ctx, TF_TYPE_SET_AREA, body, 16, now_ms);
        break;
    default:
        ctx->state = RCFG_ST_FAILED;
        break;
    }
}

/* ---------- 生命周期 ---------- */

void rcfg_init(rcfg_ctx_t *ctx, const rcfg_target_t *target)
{
    if (ctx == NULL) {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->state = RCFG_ST_IDLE;
    if (target != NULL) {
        ctx->target = *target;
    } else {
        rcfg_default_target(&ctx->target);
    }
}

bool rcfg_start(rcfg_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx == NULL) {
        return false;
    }
    ctx->state = RCFG_ST_QUERY_FW;
    ctx->retry_left = RCFG_MAX_RETRY;
    ctx->item = RCFG_ITEM_HEIGHT;
    memset(ctx->item_result, 0, sizeof(ctx->item_result));
    ctx->param.valid = false;
    ctx->fw.valid = false;
    /* 0xFFFF 下发空帧，LEN=0 */
    emit(ctx, TF_TYPE_FW_INFO, NULL, 0, now_ms);
    return ctx->frame_len > 0u;
}

size_t rcfg_take_frame(rcfg_ctx_t *ctx)
{
    size_t n;

    if (ctx == NULL) {
        return 0;
    }
    n = ctx->frame_len;
    ctx->frame_len = 0;
    return n;
}

/* ---------- 解析 ---------- */

void rcfg_parse_fw(const uint8_t *data, uint16_t len, rcfg_fw_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if ((data == NULL) || (len < 4u)) {
        return;
    }
    out->project_name = data[0];
    out->major = data[1];
    out->sub = data[2];
    out->modified = data[3];
    out->valid = true;
}

void rcfg_parse_param(const uint8_t *data, uint16_t len, rcfg_param_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if ((data == NULL) || (len < 28u)) {
        return;
    }
    out->height_m = tf_get_f32_le(&data[0]);
    out->threshold_m = tf_get_f32_le(&data[4]);
    out->sensitivity = tf_get_u32_le(&data[8]);
    for (int i = 0; i < 4; i++) {
        out->area[i] = tf_get_f32_le(&data[12 + i * 4]);
    }
    out->valid = true;
}

/* ---------- 主状态机 ---------- */

/** 判断这一帧是不是我们正在等的回包。 */
static bool is_expected_reply(const rcfg_ctx_t *ctx, const tf_frame_t *fr)
{
    return (ctx->pending_type != 0u) && (fr->type == ctx->pending_type);
}

/** 进入下一设置项；没有下一项则转 USERLOG 或 DONE。 */
static bool advance_item(rcfg_ctx_t *ctx, uint32_t now_ms)
{
    while (ctx->item < RCFG_ITEM_COUNT) {
        ctx->item = (rcfg_item_t)((int)ctx->item + 1);
        if (ctx->item >= RCFG_ITEM_COUNT) {
            break;
        }
        ctx->retry_left = RCFG_MAX_RETRY;
        emit_current_item(ctx, now_ms);
        if (ctx->state == RCFG_ST_FAILED) {
            return false;
        }
        return ctx->frame_len > 0u;
    }

    if (ctx->target.enable_userlog) {
        uint8_t body[4];
        ctx->state = RCFG_ST_USERLOG;
        tf_put_u32_le(body, 1u);
        /* 0x010E 仅下发、无回包，故不设 pending_type */
        {
            size_t n = tf_encode(TF_TYPE_USERLOG, body, 4, ctx->frame, sizeof(ctx->frame));
            ctx->frame_len = n;
            ctx->frames_sent++;
        }
        ctx->state = RCFG_ST_DONE; /* 无回包可等，发完即完成 */
        return ctx->frame_len > 0u;
    }

    ctx->state = RCFG_ST_DONE;
    clear_pending(ctx);
    return false;
}

bool rcfg_on_frame(rcfg_ctx_t *ctx, const tf_frame_t *frame, uint32_t now_ms)
{
    if ((ctx == NULL) || (frame == NULL)) {
        return false;
    }

    /* 主动上传帧在配置期间也会来（0x0E02/0x0E0E/0x0F09），它们不是回包 */
    if (frame->type == TF_TYPE_FALL || frame->type == TF_TYPE_HEIGHT ||
        frame->type == TF_TYPE_HUMAN || frame->type == TF_TYPE_POINT_CLOUD) {
        ctx->unexpected++;
        return false;
    }

    if (!is_expected_reply(ctx, frame)) {
        /* 非期望 TYPE：可能上一条请求的迟到回包，忽略，让 on_tick 处理超时重发 */
        return false;
    }

    /* 走到这里：这是我们在等的那条请求的回包 */
    switch (ctx->state) {
    case RCFG_ST_QUERY_FW:
        rcfg_parse_fw(frame->data, frame->len, &ctx->fw);
        if (!ctx->fw.valid) {
            ctx->acks_bad++;
            return false; /* 长度不对，等超时重发 */
        }
        ctx->acks_ok++;
        /* 下一步：读回参数 */
        ctx->state = RCFG_ST_READ_PARAM;
        ctx->retry_left = RCFG_MAX_RETRY;
        emit(ctx, TF_TYPE_GET_PARAM, NULL, 0, now_ms);
        return ctx->frame_len > 0u;

    case RCFG_ST_READ_PARAM:
        rcfg_parse_param(frame->data, frame->len, &ctx->param);
        if (!ctx->param.valid) {
            ctx->acks_bad++;
            return false;
        }
        ctx->acks_ok++;
        /* 下一步：从第一项开始下发 */
        ctx->state = RCFG_ST_APPLY;
        ctx->item = RCFG_ITEM_HEIGHT;
        ctx->retry_left = RCFG_MAX_RETRY;
        emit_current_item(ctx, now_ms);
        return ctx->frame_len > 0u;

    case RCFG_ST_APPLY: {
        /* 设置应答固定 LEN=1，DATA[0]: 0x01=成功，其余=失败 */
        uint8_t result = (frame->len >= 1u && frame->data != NULL) ? frame->data[0] : 0u;
        if (result == RCFG_RESULT_OK) {
            ctx->acks_ok++;
            ctx->item_result[ctx->item] = 1u;
            return advance_item(ctx, now_ms);
        }
        ctx->acks_bad++;
        /* 失败：还有重试机会就重发同一项 */
        if (ctx->retry_left > 0u) {
            ctx->retry_left--;
            emit_current_item(ctx, now_ms);
            return ctx->frame_len > 0u;
        }
        /* 重试用尽：记失败，继续下一项（不整体判死，尽量把能设的都设上） */
        ctx->item_result[ctx->item] = 0u;
        return advance_item(ctx, now_ms);
    }

    default:
        return false;
    }
}

bool rcfg_on_tick(rcfg_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx == NULL) {
        return false;
    }
    if (ctx->state == RCFG_ST_DONE || ctx->state == RCFG_ST_FAILED || ctx->state == RCFG_ST_IDLE) {
        return false;
    }
    if (ctx->pending_type == 0u) {
        return false;
    }
    /* 有符号差判超时，天然兼容 ms 计数回绕：
     * 未到期时 (int32)(now - deadline) 为负，到期或刚过为正。 */
    if ((int32_t)(now_ms - ctx->deadline_ms) < 0) {
        return false;
    }

    /* 到这里：已超时。retry_left 语义是「还能再发几次」，
     * 必须先用掉当前这次再判断，否则最后一次重发会被漏掉。 */
    ctx->timeouts++;

    if (ctx->retry_left > 0u) {
        ctx->retry_left--;
        if (ctx->state == RCFG_ST_QUERY_FW) {
            emit(ctx, TF_TYPE_FW_INFO, NULL, 0, now_ms);
            return ctx->frame_len > 0u;
        }
        if (ctx->state == RCFG_ST_READ_PARAM) {
            emit(ctx, TF_TYPE_GET_PARAM, NULL, 0, now_ms);
            return ctx->frame_len > 0u;
        }
        if (ctx->state == RCFG_ST_APPLY) {
            emit_current_item(ctx, now_ms);
            return ctx->frame_len > 0u;
        }
        return false;
    }

    /* 重试用尽 */
    if (ctx->state == RCFG_ST_APPLY) {
        /* 单项失败不整体判死：记下来继续设下一项，尽量把能配的都配上 */
        ctx->item_result[ctx->item] = 0u;
        return advance_item(ctx, now_ms);
    }

    /* 连版本/参数都读不到，说明雷达不在线，整体失败 */
    ctx->state = RCFG_ST_FAILED;
    clear_pending(ctx);
    return false;
}
