/**
 * event_id 分配器（链路 C，§4.1 / §6）
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md
 *   - event_id 格式 {device_id}-{8 位十进制}
 *   - 单调递增且**掉电保持**
 *   - 断网补传也按 event_id 递增
 *
 * 为什么需要「预占号段」：
 *   如果每条事件都往 NVS 写一次计数器，500 条缓存就是 500 次 Flash 擦写，
 *   长期运行会把 NVS 分区写坏。这里一次预占 EVENT_ID_RESERVE 个号，把
 *   「已发放到的号」写进 NVS，重启后从预留段末尾继续，最多浪费
 *   EVENT_ID_RESERVE 个号，但把擦写次数降到 1/100。
 *
 *   代价：重启后 event_id 会跳号（例如从 42 跳到 200）。这可以接受：
 *   协议只要求单调递增，不要求连续；后端按 event_id 做幂等去重，
 *   跳号不影响去重正确性。
 *
 * 本模块不含 NVS 调用，只依赖 event_id_port_t 的两个函数，
 * 因此号段逻辑可以在主机上单测（含「掉电后必须继续变大」的用例）。
 */
#ifndef EVENT_ID_H
#define EVENT_ID_H

#include <stdbool.h>
#include <stdint.h>

/** 一次预占多少个号。100 意味着每 100 条事件才写一次 NVS。*/
#define EVENT_ID_RESERVE 100u

/** event_id 十进制部分上限：8 位十进制 → 最大 99999999。*/
#define EVENT_ID_MAX 99999999u

/** 持久化端口。只存一个 u32，失败时调用方继续用内存值。*/
typedef struct {
    void *ctx;
    /** 读出上次持久化的「已发放到」的值。没有记录时返回 false。*/
    bool (*load)(void *ctx, uint32_t *value);
    /** 持久化「已发放到」的值。*/
    bool (*save)(void *ctx, uint32_t value);
} event_id_port_t;

typedef struct {
    event_id_port_t port;
    uint32_t next;       /**< 下一个要发的号（已含预占余量） */
    uint32_t reserved;   /**< 本次预占段的上界（不含）；next < reserved 时无需写 NVS */
    uint32_t last_saved; /**< 上次成功写入 NVS 的 reserved 值 */
    bool     dirty;      /**< 预占段还没落盘 */
} event_id_t;

/**
 * 初始化。
 *
 * 从 port 读回上次的 reserved 作为起点，再预占一个新的号段。
 * 读不到（首次启动）从 1 开始。
 *
 * @return true 成功；false 表示连预占都写不下去（调用方应降级：仍可发号，
 *         但掉电会回退，需要在 state 里标记）
 */
bool event_id_init(event_id_t *e, const event_id_port_t *port);

/**
 * 取下一个 event_id 的十进制部分。
 *
 * 到达 EVENT_ID_MAX 时回绕到 1（8 位十进制用尽，实际不可能在毕设周期内发生）。
 * 若本次取号跨出了已预占段，会尝试写 NVS；写失败不影响本次发号（只在下次
 * 重启时可能回退），但会把 dirty 置为 true。
 */
uint32_t event_id_next(event_id_t *e);

/** 是否还有未落盘的预占段（关机前可调用 event_id_flush）。*/
bool event_id_pending(const event_id_t *e);

/** 立刻把当前预占段落盘。返回是否成功。*/
bool event_id_flush(event_id_t *e);

/**
 * 把 event_id 格式化成 "{device_id}-{8 位十进制}"。
 *
 * @param out 输出缓冲；cap 不足时返回 false（绝不输出半截）
 */
bool event_id_format(char *out, unsigned cap, const char *device_id, uint32_t num);

#endif /* EVENT_ID_H */
