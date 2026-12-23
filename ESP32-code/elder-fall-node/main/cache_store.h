/**
 * 断网事件缓存（链路 C，§6）
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §6
 *   - 无网时事件入本地缓存，补传时 offline_replayed=true
 *   - 按 event_id 递增补传
 *   - 本地最多缓存 500 条，溢出丢弃最旧并置「缓存溢出」标志，在 state 中上报
 *   - event_id 单调递增且掉电保持
 *
 * 设计要点（为什么这么分）：
 *   1. 本模块不含任何文件系统调用，只依赖 cache_port_t 的 4 个函数。
 *      这样 500 条上限、溢出、掉电截断、补传顺序全部可在主机上单测，
 *      不必插板子、不必挂 LittleFS。
 *   2. 记录只存 payload JSON + 元数据，不存整个信封。
 *      补传时要改 offline_replayed 与 timestamp（无网时时间不可信），
 *      存整个信封就得改字符串，容易改坏；存元数据则重新拼装即可。
 *   3. 追加写 + 内存索引。补传只推进 head，不做逐条删除，
 *      攒到阈值再整段压缩一次，减少 Flash 擦写。
 */
#ifndef CACHE_STORE_H
#define CACHE_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** §6：本地最多缓存 500 条。*/
#define CACHE_MAX_EVENTS 500

/** 单条 payload JSON 上限。event/fall 约 120 B，留足余量。*/
#define CACHE_MAX_PAYLOAD 512

/** 记录头固定长度（见 cache_store.c 的布局注释）。*/
#define CACHE_REC_HEADER 26u

/** 单条记录最大长度。*/
#define CACHE_REC_MAX (CACHE_REC_HEADER + CACHE_MAX_PAYLOAD)

/** 累计丢弃超过这个字节数就压缩一次日志，避免文件无限增长。*/
#define CACHE_COMPACT_THRESHOLD 16384u

/** 存储后端端口。全部返回 bool，失败时调用方保持原状态。*/
typedef struct {
    void *ctx;
    /** 读 [off, off+n)，返回实际读到的字节数。*/
    uint32_t (*read)(void *ctx, uint32_t off, void *buf, uint32_t n);
    /** 在 off 处写入 n 字节，成功返回 true。off 必须 <= size。*/
    bool (*write)(void *ctx, uint32_t off, const void *buf, uint32_t n);
    /** 把文件截断/扩展到 size 字节。*/
    bool (*truncate)(void *ctx, uint32_t size);
    /** 当前文件长度。*/
    uint32_t (*size)(void *ctx);
} cache_port_t;

/** sensor_type 的紧凑编码（存盘用，省空间）。*/
typedef enum {
    CACHE_SENSOR_MMWAVE = 0,
    CACHE_SENSOR_PIR,
    CACHE_SENSOR_MQ2,
    CACHE_SENSOR_MQ4,
    CACHE_SENSOR_VOICE,
} cache_sensor_t;

/** source 的紧凑编码。*/
typedef enum {
    CACHE_SOURCE_STM32 = 0,
    CACHE_SOURCE_ESP32,
} cache_source_t;

/** 一条缓存记录。*/
typedef struct {
    uint8_t topic;          /**< app_event_topic_t */
    uint8_t sensor;         /**< cache_sensor_t */
    uint8_t source;         /**< cache_source_t */
    uint8_t severity;       /**< 1=L1 2=L2 3=L3 */
    uint32_t event_id_num;  /**< 8 位十进制序号 */
    int64_t ts_epoch_ms;    /**< 事件发生时刻；无网时可能不可信，仍原样保留 */
    uint32_t stay_seconds;
    bool offline_replayed;  /**< 入缓存时是否已标记补传 */
    uint16_t payload_len;
    uint8_t payload[CACHE_MAX_PAYLOAD];   /**< payload JSON（不含信封） */
} cache_rec_t;

/** 缓存实例。索引占 CACHE_MAX_EVENTS * 6 B ≈ 3 KB。*/
typedef struct {
    cache_port_t port;
    uint32_t idx_off[CACHE_MAX_EVENTS];
    uint16_t idx_len[CACHE_MAX_EVENTS];
    uint32_t head;        /**< 最旧记录在环形索引中的位置 */
    uint32_t count;       /**< 当前有效条数，0..CACHE_MAX_EVENTS */
    uint32_t write_off;   /**< 日志文件当前写入位置（= 有效长度） */
    uint32_t dropped;     /**< 累计丢弃条数 */
    bool overflow;        /**< 是否发生过溢出（要上报给云端） */
    bool dirty_head;      /**< head 前进了但还没压缩 */
} cache_t;

/**
 * 打开缓存：扫描日志重建索引。
 *
 * 掉电保护：扫描到半条记录（长度不足或 magic/version 不符）时，
 * 把文件截断到最后一条完整记录的末尾，丢弃这条残缺记录。
 *
 * @return true 成功（包括文件为空的情况）
 */
bool cache_open(cache_t *c, const cache_port_t *port);

/**
 * 追加一条事件。缓存已满时丢弃最旧的一条并置 overflow。
 *
 * @return true 写入成功
 */
bool cache_append(cache_t *c, const cache_rec_t *rec);

/** 当前有效条数。*/
uint32_t cache_count(const cache_t *c);

/**
 * 取第 i 条（0 = 最旧）。
 *
 * @param out 记录元数据与 payload 拷贝到这里
 */
bool cache_get(const cache_t *c, uint32_t i, cache_rec_t *out);

/**
 * 删除最旧的一条（补传成功后调用）。
 * 只推进 head，不立刻改文件；攒够 CACHE_COMPACT_THRESHOLD 再压缩。
 */
bool cache_drop_oldest(cache_t *c);

/**
 * 把 [head, write_off) 区间重写到文件开头，回收已删除记录占用的空间。
 * 调用频率由调用方控制（阈值或空闲时）。
 */
bool cache_compact(cache_t *c);

/** 是否该压缩了。*/
bool cache_should_compact(const cache_t *c);

/** 取并清除 overflow 标志（上报一次即可，避免每条 state 都带 true）。*/
bool cache_take_overflow(cache_t *c);

/** 记录头的编码/解码（供单测与调试用）。*/
void cache_encode_header(const cache_rec_t *rec, uint8_t out[CACHE_REC_HEADER]);
bool cache_decode_header(const uint8_t *buf, uint32_t len, cache_rec_t *out);

/** sensor/source 到协议字符串。*/
const char *cache_sensor_str(uint8_t sensor);
const char *cache_source_str(uint8_t source);

#endif /* CACHE_STORE_H */
