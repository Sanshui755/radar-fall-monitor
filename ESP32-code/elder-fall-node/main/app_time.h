/**
 * 时间格式化：epoch 毫秒 -> ISO 8601 带时区
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §5.1、§6
 *   timestamp 形如 "2026-11-05T14:23:07.512+08:00"
 *   时间源是 ESP32-S3 经 SNTP 校时
 *
 * 纯整数运算，不依赖 libc 的 gmtime/localtime，便于主机单测与跨平台一致。
 */
#ifndef APP_TIME_H
#define APP_TIME_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** ISO 8601 字符串最长长度（含结尾 0）。*/
#define APP_TIME_STR_MAX 32

/**
 * 把 epoch 毫秒格式化成 ISO 8601。
 *
 * @param epoch_ms      UTC 毫秒时间戳（1970-01-01 起）
 * @param tz_offset_min 时区偏移分钟数，东八区为 +480
 * @param out           输出缓冲
 * @param cap           缓冲容量，至少 APP_TIME_STR_MAX
 * @return true 成功
 */
bool app_time_iso8601(int64_t epoch_ms, int tz_offset_min, char *out, size_t cap);

/**
 * 判断时间是否可信（SNTP 已校时）。
 *
 * 未校时时 epoch 通常还停在 1970 附近，用它打 timestamp 会让后端看到 1970 年。
 * 阈值取 2020-01-01，低于此值一律视为不可信。
 */
bool app_time_is_valid(int64_t epoch_ms);

/** 时间不可信时使用的时间戳常量（1970-01-01T00:00:00.000Z）。*/
#define APP_TIME_INVALID_ISO "1970-01-01T00:00:00.000Z"

#endif /* APP_TIME_H */
