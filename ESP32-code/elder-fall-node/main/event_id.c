/**
 * event_id 分配器实现
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §4.1 / §6
 */
#include "event_id.h"

#include <stdio.h>
#include <string.h>

/** 把 next 向上取整到号段边界，得到新的 reserved。*/
static uint32_t reserve_from(uint32_t next)
{
    /* 号段：[next, next + RESERVE)。持久化的是上界，重启后从该上界继续，
     * 所以上界本身必须 >= next，且单调递增。 */
    uint32_t upper = next + EVENT_ID_RESERVE;
    if (upper > (EVENT_ID_MAX + 1u) || upper < next) {
        /* 溢出或接近上限：不预占，逐号走 */
        return next + 1u;
    }
    return upper;
}

bool event_id_init(event_id_t *e, const event_id_port_t *port)
{
    if (e == NULL || port == NULL || port->load == NULL || port->save == NULL) {
        return false;
    }
    memset(e, 0, sizeof(*e));
    e->port = *port;

    uint32_t saved = 0u;
    bool have = port->load(port->ctx, &saved);

    /* 起点：有记录就从上界继续（跳号但不回退），否则从 1 开始 */
    uint32_t start = have ? saved : 1u;
    if (start == 0u || start > EVENT_ID_MAX) {
        start = 1u;
    }
    e->next = start;
    e->last_saved = saved;

    /* 立刻预占一个新段并尝试落盘 */
    e->reserved = reserve_from(e->next);
    e->dirty = true;
    bool ok = port->save(port->ctx, e->reserved);
    if (ok) {
        e->last_saved = e->reserved;
        e->dirty = false;
    }
    /* 即使写失败也返回 true：内存里已有可用号段，能继续发号。
     * 调用方通过 event_id_pending 判断是否需要告警。 */
    return true;
}

uint32_t event_id_next(event_id_t *e)
{
    if (e == NULL) {
        return 0u;
    }
    /* 号段用尽 → 预占下一段并落盘 */
    if (e->next >= e->reserved) {
        e->reserved = reserve_from(e->next);
        e->dirty = true;
        if (e->port.save != NULL && e->port.save(e->port.ctx, e->reserved)) {
            e->last_saved = e->reserved;
            e->dirty = false;
        }
    }

    uint32_t id = e->next;
    e->next = (id >= EVENT_ID_MAX) ? 1u : (id + 1u);
    return id;
}

bool event_id_pending(const event_id_t *e)
{
    return (e != NULL) && e->dirty;
}

bool event_id_flush(event_id_t *e)
{
    if (e == NULL || e->port.save == NULL) {
        return false;
    }
    if (!e->dirty) {
        return true;
    }
    if (!e->port.save(e->port.ctx, e->reserved)) {
        return false;
    }
    e->last_saved = e->reserved;
    e->dirty = false;
    return true;
}

bool event_id_format(char *out, unsigned cap, const char *device_id, uint32_t num)
{
    if (out == NULL || device_id == NULL || cap == 0u) {
        return false;
    }
    int n = snprintf(out, (size_t)cap, "%s-%08lu", device_id, (unsigned long)num);
    return (n > 0) && ((unsigned)n < cap);
}
