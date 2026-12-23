/**
 * SNTP 校时（链路 C，§6）
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §6
 *   「ESP32-S3 经 SNTP 校时打 timestamp；无网时缓存并 offline_replayed=true」
 *
 * 为什么单独一层：
 *   timestamp 是事件信封里唯一「可能不可信」的字段。协议要求无网时
 *   **明确标记**而不是编一个看起来合理的时间。所以「现在时间可信吗」
 *   必须是一个能被 uplink 查询的明确状态，而不是看 epoch 大不大来猜。
 *
 * 设计要点：
 *   1. 只在 Wi-Fi 拿到 IP 后才发起 SNTP，避免空转。
 *   2. 校时成功后记下「已校时」标志与校时时刻；重连后若已校过时，
 *      不必再等一次同步才能发事件。
 *   3. sntp_time_valid() 是纯查询，不阻塞、不触发网络动作，
 *      可以安全地在 MQTT 发布路径里调用。
 */
#ifndef SNTP_TIME_H
#define SNTP_TIME_H

#include <stdbool.h>
#include <stdint.h>

/** 校时重试间隔：没校上就每 10 s 再问一次，避免一直不可信。*/
#define SNTP_TIME_RETRY_MS 10000u

/** 认为时间可信的最小 epoch 毫秒（2020-01-01），低于此值一定是没校时。*/
#define SNTP_TIME_MIN_VALID_MS 1577836800000LL

typedef struct {
    bool     started;        /**< 是否已启动 SNTP */
    bool     synced;         /**< 是否已成功校时过 */
    uint32_t last_try_ms;    /**< 上次发起校时的单调毫秒 */
    uint32_t sync_count;     /**< 成功校时次数 */
    int64_t  last_sync_ms;   /**< 上次校时得到的 epoch 毫秒 */
} sntp_time_t;

/**
 * 初始化 SNTP（幂等）。
 *
 * 内部用 CONFIG_ELDER_TZ_OFFSET_MIN 设置时区，这样 localtime 类函数
 * 输出的本地时间就是项目要求的东八区。时间戳本身仍由 app_time 用
 * epoch + 偏移格式化，不依赖 libc 时区。
 *
 * @return true 启动成功
 */
bool sntp_time_init(sntp_time_t *s);

/**
 * 主循环节拍调用：还没校上就按 SNTP_TIME_RETRY_MS 重试。
 *
 * 只应在 Wi-Fi 已连上时调用（由调用方判断）。
 */
void sntp_time_on_tick(sntp_time_t *s);

/**
 * 当前时间是否可信。
 *
 * 判据：已成功校时过，且当前 epoch 大于 SNTP_TIME_MIN_VALID_MS。
 * 注意这里**不要求**「最近刚校过」——已校过的设备断网后时钟仍在走，
 * 事件时刻依然有意义；协议关心的是「这条时间是不是编的」。
 */
bool sntp_time_valid(void);

/** 取当前 epoch 毫秒（不可信时也照样返回，由调用方结合 valid 判断）。*/
int64_t sntp_time_now_ms(void);

/** 取校时状态快照（日志/state 用）。*/
void sntp_time_get(const sntp_time_t *s, sntp_time_t *out);

#endif /* SNTP_TIME_H */
