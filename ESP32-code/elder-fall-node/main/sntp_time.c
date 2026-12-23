/**
 * SNTP 校时实现（链路 C，§6）
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §6
 */
#include "sntp_time.h"

#include <string.h>
#include <time.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_netif_sntp.h"
#include "esp_timer.h"
#include "sdkconfig.h"

static const char *TAG = "sntp";

#ifndef CONFIG_ELDER_TZ_OFFSET_MIN
#define CONFIG_ELDER_TZ_OFFSET_MIN 480
#endif

/** 全局校时状态：sntp_time_valid() 是无参纯查询，状态必须全局可见。*/
static sntp_time_t s_state;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000LL);
}

static int64_t wall_now_ms(void)
{
    struct timeval tv;
    if (gettimeofday(&tv, NULL) != 0) {
        return 0;
    }
    return (int64_t)tv.tv_sec * 1000LL + (int64_t)(tv.tv_usec / 1000);
}

bool sntp_time_init(sntp_time_t *s)
{
    if (s == NULL) {
        return false;
    }
    memset(s, 0, sizeof(*s));

    /*
     * 时区：POSIX TZ 字符串。东八区固定偏移无夏令时，直接写 <+08>-8。
     * 注意符号与直觉相反：POSIX 里正数表示西经，所以东八区写 -8。
     */
    int off_min = CONFIG_ELDER_TZ_OFFSET_MIN;
    char tz[24];
    int off_h = off_min / 60;
    int off_m = off_min % 60;
    if (off_m < 0) {
        off_m = -off_m;
    }
    if (off_min == 480) {
        snprintf(tz, sizeof(tz), "CST-8");
    } else {
        snprintf(tz, sizeof(tz), "UTC%+d:%02d", -off_h, off_m);
    }
    setenv("TZ", tz, 1);
    tzset();

    esp_sntp_config_t cfg = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_err_t err = esp_netif_sntp_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SNTP 初始化失败：%s", esp_err_to_name(err));
        return false;
    }

    s->started = true;
    s->last_try_ms = now_ms();
    s_state = *s;
    ESP_LOGI(TAG, "SNTP 已启动，TZ=%s（偏移 %d 分钟）", tz, off_min);
    return true;
}

void sntp_time_on_tick(sntp_time_t *s)
{
    if (s == NULL || !s->started) {
        return;
    }

    /* 已校过时就不再反复请求：SNTP 每 10 s 一轮纯属浪费流量 */
    if (s->synced) {
        return;
    }

    uint32_t t = now_ms();

    /*
     * 【绝不阻塞主循环】esp_netif_sntp_sync_wait() 会挂起最多一个超时周期，
     * 主循环一旦被它卡住，state 心跳、补传节拍和事件出队都会跟着推迟。
     * SNTP 客户端本身由 lwIP 的后台任务驱动、失败会自动重试，所以这里
     * 只做两件非阻塞的事：① 轮询系统时间是否已经有效；② 隔一段时间
     * 主动 re-kick 一次（esp_netif_sntp_start 也是非阻塞的），
     * 覆盖「开机时 Wi-Fi 还没连上、首个请求发不出去」这种情况。
     */
    int64_t w = wall_now_ms();
    if (w >= SNTP_TIME_MIN_VALID_MS) {
        s->synced = true;
        s->sync_count++;
        s->last_sync_ms = w;
        s_state = *s;
        ESP_LOGI(TAG, "校时成功：epoch=%lld ms", (long long)w);
        return;
    }

    if ((uint32_t)(t - s->last_try_ms) < SNTP_TIME_RETRY_MS) {
        return;
    }
    s->last_try_ms = t;

    esp_err_t err = esp_netif_sntp_start();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "重新发起校时失败：%s", esp_err_to_name(err));
    } else {
        ESP_LOGW(TAG, "尚未校时成功，已重新发起（每 %u ms 一次）",
                 (unsigned)SNTP_TIME_RETRY_MS);
    }
    s_state = *s;
}

bool sntp_time_valid(void)
{
    if (!s_state.synced) {
        return false;
    }
    return wall_now_ms() >= SNTP_TIME_MIN_VALID_MS;
}

int64_t sntp_time_now_ms(void)
{
    return wall_now_ms();
}

void sntp_time_get(const sntp_time_t *s, sntp_time_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = (s != NULL) ? *s : s_state;
}
