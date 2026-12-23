/**
 * 断网事件缓存实现（纯逻辑 + 可替换存储端口）
 *
 * 记录布局（小端，共 CACHE_REC_HEADER + payload_len 字节）：
 *   0..1   magic 0xCA 0xFE
 *   2      version 0x01
 *   3      topic
 *   4      sensor
 *   5      source
 *   6      severity
 *   7      flags（bit0 = offline_replayed）
 *   8..11  event_id_num  u32
 *   12..19 ts_epoch_ms   i64（可负，按补码原样存）
 *   20..21 stay_seconds  u16
 *   22..23 payload_len   u16
 *   24..25 crc16         覆盖 0..23 与偏移 26 起的 payload
 *   26..    payload JSON（payload_len 字节）
 *
 * 为什么自带 CRC：掉电可能只写了一半记录，扫描时靠 magic+len+crc 三重判断，
 * 只丢掉残缺的尾巴，前面的完整记录必须全部保住（§6 缓存不丢）。
 */

#include "cache_store.h"

#include <string.h>

#define REC_MAGIC0 0xCAu
#define REC_MAGIC1 0xFEu
#define REC_VERSION 0x01u
#define FLAG_OFFLINE_REPLAYED 0x01u

/** CRC16/MODBUS，与链路 B 用同一套算法（同一仓库不引入第二种校验）。*/
static uint16_t crc16_continue(uint16_t crc, const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 1u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

/**
 * 一条记录的 CRC：覆盖头部 0..23（不含 CRC 字段自身）与偏移 26 起的 payload。
 * 必须分段算——payload 不在 24，直接 crc16(rec, 24+plen) 会把 CRC 字段算进去，
 * 于是「写入时算的」和「校验时算的」永远不同。
 */
static uint16_t rec_crc(const uint8_t *rec, uint32_t payload_len)
{
    uint16_t crc = crc16_continue(0xFFFFu, rec, 24u);
    return crc16_continue(crc, &rec[CACHE_REC_HEADER], payload_len);
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_i64(uint8_t *p, int64_t v)
{
    uint64_t u = (uint64_t)v;
    for (int i = 0; i < 8; i++) {
        p[i] = (uint8_t)((u >> (8 * i)) & 0xFFu);
    }
}

static int64_t get_i64(const uint8_t *p)
{
    uint64_t u = 0u;
    for (int i = 0; i < 8; i++) {
        u |= ((uint64_t)p[i] << (8 * i));
    }
    return (int64_t)u;
}

void cache_encode_header(const cache_rec_t *rec, uint8_t out[CACHE_REC_HEADER])
{
    out[0] = REC_MAGIC0;
    out[1] = REC_MAGIC1;
    out[2] = REC_VERSION;
    out[3] = rec->topic;
    out[4] = rec->sensor;
    out[5] = rec->source;
    out[6] = rec->severity;
    out[7] = rec->offline_replayed ? FLAG_OFFLINE_REPLAYED : 0u;
    put_u32(&out[8], rec->event_id_num);
    put_i64(&out[12], rec->ts_epoch_ms);
    put_u16(&out[20], (uint16_t)rec->stay_seconds);
    put_u16(&out[22], rec->payload_len);

    /* CRC 覆盖 0..23 与 payload；这里先写占位，由调用方在拼好 payload 后回填 */
    put_u16(&out[24], 0u);
}

bool cache_decode_header(const uint8_t *buf, uint32_t len, cache_rec_t *out)
{
    if (buf == NULL || out == NULL || len < CACHE_REC_HEADER) {
        return false;
    }
    if (buf[0] != REC_MAGIC0 || buf[1] != REC_MAGIC1 || buf[2] != REC_VERSION) {
        return false;
    }
    out->topic = buf[3];
    out->sensor = buf[4];
    out->source = buf[5];
    out->severity = buf[6];
    out->offline_replayed = (buf[7] & FLAG_OFFLINE_REPLAYED) != 0u;
    out->event_id_num = get_u32(&buf[8]);
    out->ts_epoch_ms = get_i64(&buf[12]);
    out->stay_seconds = get_u16(&buf[20]);
    out->payload_len = get_u16(&buf[22]);
    if (out->payload_len > CACHE_MAX_PAYLOAD) {
        return false;
    }
    return true;
}

const char *cache_sensor_str(uint8_t sensor)
{
    switch (sensor) {
    case CACHE_SENSOR_MMWAVE: return "mmwave";
    case CACHE_SENSOR_PIR:    return "pir";
    case CACHE_SENSOR_MQ2:    return "mq2";
    case CACHE_SENSOR_MQ4:    return "mq4";
    case CACHE_SENSOR_VOICE:  return "voice";
    default:                  return "mmwave";
    }
}

const char *cache_source_str(uint8_t source)
{
    return (source == CACHE_SOURCE_ESP32) ? "esp32" : "stm32";
}

/** 校验一条完整记录（头 + payload）的 CRC。*/
static bool rec_crc_ok(const uint8_t *rec, uint32_t payload_len)
{
    uint16_t want = get_u16(&rec[24]);
    uint16_t got = rec_crc(rec, payload_len);
    return want == got;
}

/** 尝试在 off 处解析一条完整记录；成功返回 true 并给出记录长度。*/
static bool try_parse_rec(cache_port_t *port, uint32_t off, uint32_t total,
                          uint32_t *rec_len_out)
{
    if (off + CACHE_REC_HEADER > total) {
        return false;
    }
    uint8_t hdr[CACHE_REC_HEADER];
    if (port->read(port->ctx, off, hdr, CACHE_REC_HEADER) != CACHE_REC_HEADER) {
        return false;
    }
    cache_rec_t rec;
    if (!cache_decode_header(hdr, CACHE_REC_HEADER, &rec)) {
        return false;
    }
    uint32_t rec_len = CACHE_REC_HEADER + (uint32_t)rec.payload_len;
    if (off + rec_len > total) {
        return false;
    }
    uint8_t tmp[CACHE_REC_MAX];
    if (rec_len > sizeof(tmp)) {
        return false;
    }
    if (port->read(port->ctx, off, tmp, rec_len) != rec_len) {
        return false;
    }
    if (!rec_crc_ok(tmp, rec.payload_len)) {
        return false;
    }
    *rec_len_out = rec_len;
    return true;
}

/**
 * 从 from 起找下一条有效记录的起点。
 *
 * 为什么需要它：日志是顺序追加的，如果中间某条记录因 Flash 位翻转或掉电损坏，
 * 后面的记录其实完好。直接放弃就等于「一条坏记录把几百条好记录一起废掉」，
 * 与 §6「缓存不丢」相悖。这里逐字节找 magic，再用 CRC 确认。
 */
static bool find_next_valid(cache_port_t *port, uint32_t from, uint32_t total,
                            uint32_t *found)
{
    uint8_t chunk[128];
    for (uint32_t off = from; off + CACHE_REC_HEADER <= total; ) {
        /* 分块读，避免逐字节读放大 Flash 访问次数 */
        uint32_t want = (uint32_t)sizeof(chunk);
        if (off + want > total) {
            want = total - off;
        }
        if (want < 3u) {
            return false;
        }
        if (port->read(port->ctx, off, chunk, want) != want) {
            return false;
        }
        for (uint32_t i = 0u; i + CACHE_REC_HEADER <= want; i++) {
            if (chunk[i] == REC_MAGIC0 && chunk[i + 1u] == REC_MAGIC1 &&
                chunk[i + 2u] == REC_VERSION) {
                uint32_t cand = off + i;
                uint32_t len = 0u;
                if (try_parse_rec(port, cand, total, &len)) {
                    *found = cand;
                    return true;
                }
            }
        }
        /* 重叠前进：块末尾 CACHE_REC_HEADER-1 字节里的 magic 会被下一块覆盖到，
         * 否则正好跨块边界的记录起点会被漏掉。 */
        if (want < CACHE_REC_HEADER) {
            return false;
        }
        off += want - (CACHE_REC_HEADER - 1u);
    }
    return false;
}

/** 把索引里的有效记录重写到文件开头，抹掉中间的垃圾与已丢弃的旧记录。*/
static bool rewrite_compact(cache_t *c)
{
    uint8_t tmp[CACHE_REC_MAX];
    uint32_t new_off = 0u;
    for (uint32_t i = 0u; i < c->count; i++) {
        uint32_t slot = (c->head + i) % CACHE_MAX_EVENTS;
        uint32_t old_off = c->idx_off[slot];
        uint32_t len = c->idx_len[slot];
        if (len > sizeof(tmp)) {
            return false;
        }
        if (c->port.read(c->port.ctx, old_off, tmp, len) != len) {
            return false;
        }
        /* 目标位置恒小于源位置（前面删掉了垃圾），顺序前移不会自覆盖 */
        if (!c->port.write(c->port.ctx, new_off, tmp, len)) {
            return false;
        }
        c->idx_off[slot] = new_off;
        new_off += len;
    }
    if (!c->port.truncate(c->port.ctx, new_off)) {
        return false;
    }
    c->write_off = new_off;
    c->dropped = 0u;
    c->dirty_head = false;
    return true;
}

bool cache_open(cache_t *c, const cache_port_t *port)
{
    if (c == NULL || port == NULL || port->read == NULL ||
        port->write == NULL || port->truncate == NULL || port->size == NULL) {
        return false;
    }
    memset(c, 0, sizeof(*c));
    c->port = *port;

    uint32_t total = port->size(port->ctx);
    uint32_t off = 0u;
    bool skipped_garbage = false;

    while (off + CACHE_REC_HEADER <= total) {
        uint32_t rec_len = 0u;
        if (try_parse_rec(&c->port, off, total, &rec_len)) {
            if (c->count < CACHE_MAX_EVENTS) {
                uint32_t slot = (c->head + c->count) % CACHE_MAX_EVENTS;
                c->idx_off[slot] = off;
                c->idx_len[slot] = (uint16_t)rec_len;
                c->count++;
            } else {
                /* 文件里的记录比 500 条还多（例如上限调小了）：
                 * 保留最新的 500 条，丢最旧。 */
                memmove(&c->idx_off[0], &c->idx_off[1],
                        (CACHE_MAX_EVENTS - 1u) * sizeof(c->idx_off[0]));
                memmove(&c->idx_len[0], &c->idx_len[1],
                        (CACHE_MAX_EVENTS - 1u) * sizeof(c->idx_len[0]));
                c->idx_off[CACHE_MAX_EVENTS - 1u] = off;
                c->idx_len[CACHE_MAX_EVENTS - 1u] = (uint16_t)rec_len;
                c->dropped++;
                c->overflow = true;
                c->dirty_head = true;
            }
            off += rec_len;
            continue;
        }

        /* 解析失败：后面可能还有好记录，回跳重同步 */
        uint32_t next = 0u;
        if (!find_next_valid(&c->port, off + 1u, total, &next)) {
            break;   /* 剩余全是垃圾或残缺尾巴，到此为止 */
        }
        skipped_garbage = true;
        off = next;
    }

    /* off 之后是残缺尾巴（掉电写一半）：截掉，避免下次又扫到 */
    if (off != total && !skipped_garbage) {
        if (!port->truncate(port->ctx, off)) {
            return false;
        }
    }
    c->write_off = off;

    /* 中间有垃圾时，必须重写一次把垃圾挤掉；否则下次扫描又会在同一处停下，
     * 而且追加会落在垃圾之后，文件只增不减。 */
    if (skipped_garbage) {
        if (!rewrite_compact(c)) {
            return false;
        }
    }
    return true;
}

uint32_t cache_count(const cache_t *c)
{
    return (c == NULL) ? 0u : c->count;
}

bool cache_get(const cache_t *c, uint32_t i, cache_rec_t *out)
{
    if (c == NULL || out == NULL || i >= c->count) {
        return false;
    }
    uint32_t slot = (c->head + i) % CACHE_MAX_EVENTS;
    uint32_t off = c->idx_off[slot];
    uint32_t len = c->idx_len[slot];

    uint8_t tmp[CACHE_REC_MAX];
    if (len > sizeof(tmp)) {
        return false;
    }
    if (c->port.read(c->port.ctx, off, tmp, len) != len) {
        return false;
    }
    if (!cache_decode_header(tmp, len, out)) {
        return false;
    }
    if (!rec_crc_ok(tmp, out->payload_len)) {
        return false;
    }
    memcpy(out->payload, &tmp[CACHE_REC_HEADER], out->payload_len);
    return true;
}

bool cache_append(cache_t *c, const cache_rec_t *rec)
{
    if (c == NULL || rec == NULL) {
        return false;
    }
    if (rec->payload_len > CACHE_MAX_PAYLOAD) {
        return false;
    }

    /* 满了先丢最旧：§6「溢出丢弃最旧并置缓存溢出标志」 */
    if (c->count >= CACHE_MAX_EVENTS) {
        (void)cache_drop_oldest(c);
        c->overflow = true;
    }

    uint8_t tmp[CACHE_REC_MAX];
    cache_encode_header(rec, tmp);
    memcpy(&tmp[CACHE_REC_HEADER], rec->payload, rec->payload_len);
    uint16_t crc = rec_crc(tmp, rec->payload_len);
    put_u16(&tmp[24], crc);

    uint32_t rec_len = CACHE_REC_HEADER + (uint32_t)rec->payload_len;
    if (!c->port.write(c->port.ctx, c->write_off, tmp, rec_len)) {
        return false;
    }

    uint32_t slot = (c->head + c->count) % CACHE_MAX_EVENTS;
    c->idx_off[slot] = c->write_off;
    c->idx_len[slot] = (uint16_t)rec_len;
    c->count++;
    c->write_off += rec_len;
    return true;
}

bool cache_drop_oldest(cache_t *c)
{
    if (c == NULL || c->count == 0u) {
        return false;
    }
    c->dropped += c->idx_len[c->head];
    c->head = (c->head + 1u) % CACHE_MAX_EVENTS;
    c->count--;
    c->dirty_head = true;
    return true;
}

bool cache_should_compact(const cache_t *c)
{
    if (c == NULL) {
        return false;
    }
    /* 没有可回收空间时压缩纯属白擦一次 Flash */
    if (c->count == 0u) {
        return c->write_off > 0u;
    }
    return c->dirty_head && c->dropped >= CACHE_COMPACT_THRESHOLD;
}

bool cache_compact(cache_t *c)
{
    if (c == NULL) {
        return false;
    }
    if (c->count == 0u) {
        if (!c->port.truncate(c->port.ctx, 0u)) {
            return false;
        }
        c->write_off = 0u;
        c->head = 0u;
        c->dropped = 0u;
        c->dirty_head = false;
        return true;
    }
    if (!rewrite_compact(c)) {
        return false;
    }
    /* 重写后记录从 0 开始紧凑排列，head 必须归零 */
    c->head = 0u;
    return true;
}

bool cache_take_overflow(cache_t *c)
{
    if (c == NULL) {
        return false;
    }
    bool v = c->overflow;
    c->overflow = false;
    return v;
}
