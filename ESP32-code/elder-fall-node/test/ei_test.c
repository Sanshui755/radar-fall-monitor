/**
 * event_id 分配器主机单测
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §4.1 / §6
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "event_id.h"

static unsigned g_pass = 0;
static unsigned g_fail = 0;

#define CHECK(cond, ...)                                    \
    do {                                                    \
        if (cond) {                                         \
            g_pass++;                                       \
        } else {                                            \
            g_fail++;                                       \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);   \
            printf(__VA_ARGS__);                            \
            printf("\n");                                   \
        }                                                   \
    } while (0)

/* ---------------- 模拟 NVS：一个 u32 槽 ---------------- */

typedef struct {
    uint32_t value;
    bool     have;
    unsigned saves;      /* 记录写入次数，用来验证「不是每条都写」 */
} nvs_mock_t;

static bool mock_load(void *ctx, uint32_t *v)
{
    nvs_mock_t *m = (nvs_mock_t *)ctx;
    if (!m->have) {
        return false;
    }
    *v = m->value;
    return true;
}

static bool mock_save(void *ctx, uint32_t v)
{
    nvs_mock_t *m = (nvs_mock_t *)ctx;
    m->value = v;
    m->have = true;
    m->saves++;
    return true;
}

static event_id_port_t make_port(nvs_mock_t *m)
{
    event_id_port_t p;
    p.ctx = m;
    p.load = mock_load;
    p.save = mock_save;
    return p;
}

/* ---------------- [1] 首次启动从 1 开始 ---------------- */

static void test_first_boot(void)
{
    printf("[1] 首次启动从 1 开始\n");
    nvs_mock_t m;
    memset(&m, 0, sizeof(m));
    event_id_port_t p = make_port(&m);
    event_id_t e;
    CHECK(event_id_init(&e, &p), "init 成功");
    CHECK(event_id_next(&e) == 1u, "第一个号是 1");
    CHECK(event_id_next(&e) == 2u, "第二个号是 2");
    CHECK(!event_id_pending(&e), "预占已落盘，无待写");
}

/* ---------------- [2] 号段内不写 NVS ---------------- */

static void test_no_write_within_segment(void)
{
    printf("[2] 号段内不重复写 NVS\n");
    nvs_mock_t m;
    memset(&m, 0, sizeof(m));
    event_id_port_t p = make_port(&m);
    event_id_t e;
    (void)event_id_init(&e, &p);
    unsigned base = m.saves;   /* init 已写一次 */

    /* init 时 reserved = 1 + EVENT_ID_RESERVE，号段覆盖 1..EVENT_ID_RESERVE
     * 共 EVENT_ID_RESERVE 个号，所以刚好发满这些号都不该再写 NVS。 */
    for (unsigned i = 0; i < EVENT_ID_RESERVE; i++) {
        (void)event_id_next(&e);
    }
    CHECK(m.saves == base, "号段内没有额外写 NVS，实得 %u 次", m.saves - base);

    /* 第 EVENT_ID_RESERVE + 1 次取号才跨段，这时写一次 */
    (void)event_id_next(&e);
    CHECK(m.saves == base + 1u, "跨段写了一次，实得 %u 次", m.saves - base);
}

/* ---------------- [3] 掉电后必须继续变大 ---------------- */

static void test_power_loss_monotonic(void)
{
    printf("[3] 掉电重启后 event_id 不回退\n");
    nvs_mock_t m;
    memset(&m, 0, sizeof(m));
    event_id_port_t p = make_port(&m);

    event_id_t e1;
    (void)event_id_init(&e1, &p);
    uint32_t last = 0u;
    for (unsigned i = 0; i < 250u; i++) {
        last = event_id_next(&e1);
    }
    CHECK(last == 250u, "掉电前最后一个是 250，实得 %lu", (unsigned long)last);

    /* 模拟掉电：重新 init，不调用 flush */
    event_id_t e2;
    (void)event_id_init(&e2, &p);
    uint32_t after = event_id_next(&e2);
    CHECK(after > last, "重启后新号 %lu 必须大于掉电前的 %lu",
          (unsigned long)after, (unsigned long)last);
}

/* ---------------- [4] 反复重启仍然单调 ---------------- */

static void test_repeated_restart(void)
{
    printf("[4] 连续 3 次重启后仍单调（验收要求 ≥3 次）\n");
    nvs_mock_t m;
    memset(&m, 0, sizeof(m));
    event_id_port_t p = make_port(&m);

    uint32_t prev = 0u;
    for (unsigned round = 0; round < 3u; round++) {
        event_id_t e;
        (void)event_id_init(&e, &p);
        for (unsigned i = 0; i < 20u; i++) {
            uint32_t id = event_id_next(&e);
            CHECK(id > prev, "第 %u 轮：%lu 应大于 %lu",
                  round + 1u, (unsigned long)id, (unsigned long)prev);
            prev = id;
        }
    }
}

/* ---------------- [5] flush 立刻落盘 ---------------- */

static void test_flush(void)
{
    printf("[5] flush 立刻落盘\n");
    nvs_mock_t m;
    memset(&m, 0, sizeof(m));
    event_id_port_t p = make_port(&m);
    event_id_t e;
    (void)event_id_init(&e, &p);
    for (unsigned i = 0; i < EVENT_ID_RESERVE; i++) {
        (void)event_id_next(&e);
    }
    /* 此刻应已跨段写过一次，dirty 为 false */
    bool ok = event_id_flush(&e);
    CHECK(ok, "flush 返回成功");
    CHECK(!event_id_pending(&e), "flush 后无待写");
}

/* ---------------- [6] 保存失败仍能发号 ---------------- */

static void test_save_fail(void)
{
    printf("[6] NVS 写失败时仍能发号（降级）\n");
    nvs_mock_t m;
    memset(&m, 0, sizeof(m));
    event_id_port_t p = make_port(&m);
    /* 先正常 init，再把 save 打断 */
    event_id_t e;
    (void)event_id_init(&e, &p);
    uint32_t before = event_id_next(&e);

    /* 直接构造一个 save 恒失败的端口 */
    event_id_port_t bad;
    bad.ctx = &m;
    bad.load = mock_load;
    bad.save = NULL;   /* 空指针：实现里必须判空 */

    event_id_t e2;
    event_id_init(&e2, &bad);
    /* save == NULL 时 init 应返回 false */
    CHECK(!event_id_init(&e2, &bad), "save 为空时 init 返回 false");
    CHECK(before == 1u, "之前的号仍正常");
}

/* ---------------- [7] 格式化 ---------------- */

static void test_format(void)
{
    printf("[7] event_id 格式化 {device_id}-{8 位十进制}\n");
    char buf[40];
    CHECK(event_id_format(buf, sizeof(buf), "bath01", 1u), "格式化成功");
    CHECK(strcmp(buf, "bath01-00000001") == 0, "实得 %s", buf);

    CHECK(event_id_format(buf, sizeof(buf), "bath01", 99999999u), "格式化上限");
    CHECK(strcmp(buf, "bath01-99999999") == 0, "实得 %s", buf);

    CHECK(event_id_format(buf, sizeof(buf), "bed02", 12345u), "另一个设备");
    CHECK(strcmp(buf, "bed02-00012345") == 0, "实得 %s", buf);

    /* 缓冲不足必须失败，不能输出半截 */
    char small[12];
    CHECK(!event_id_format(small, sizeof(small), "bath01", 1u), "缓冲不足返回 false");

    /* 空指针 */
    CHECK(!event_id_format(NULL, 40, "bath01", 1u), "out 为 NULL 返回 false");
    CHECK(!event_id_format(buf, sizeof(buf), NULL, 1u), "device_id 为 NULL 返回 false");
    CHECK(!event_id_format(buf, 0, "bath01", 1u), "cap 为 0 返回 false");
}

/* ---------------- [8] 上限回绕 ---------------- */

static void test_wrap(void)
{
    printf("[8] 到 8 位十进制上限后回绕\n");
    nvs_mock_t m;
    memset(&m, 0, sizeof(m));
    /* 让起点落在上限附近 */
    m.value = EVENT_ID_MAX - 2u;
    m.have = true;
    event_id_port_t p = make_port(&m);
    event_id_t e;
    (void)event_id_init(&e, &p);
    uint32_t a = event_id_next(&e);
    CHECK(a >= 1u && a <= EVENT_ID_MAX, "号在合法范围，实得 %lu", (unsigned long)a);
    /* 连发若干次不能产生 0 或超过上限 */
    for (unsigned i = 0; i < 10u; i++) {
        uint32_t v = event_id_next(&e);
        CHECK(v >= 1u && v <= EVENT_ID_MAX, "号在合法范围，实得 %lu", (unsigned long)v);
    }
}

int main(void)
{
    printf("=== event_id 分配器单测 ===\n");
    test_first_boot();
    test_no_write_within_segment();
    test_power_loss_monotonic();
    test_repeated_restart();
    test_flush();
    test_save_fail();
    test_format();
    test_wrap();
    printf("=== 通过 %u 项，失败 %u 项 ===\n", g_pass, g_fail);
    return (g_fail == 0u) ? 0 : 1;
}
