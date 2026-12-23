/**
 * Wi-Fi 连接与重连实现
 * 真源：项目文档/参考资料/毕业设计实施计划.md §7.1；docs/通信协议_内部帧与MQTT主题表.md §4.2
 */
#include "wifi_mgr.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "wifi_mgr";

/* 凭据走 menuconfig（见 Kconfig.projbuild）。这里给编译期兜底，
 * 但绝不把真实 SSID/密码写进源码。 */
#ifndef CONFIG_ELDER_WIFI_SSID
#define CONFIG_ELDER_WIFI_SSID "CHANGE_ME"
#endif
#ifndef CONFIG_ELDER_WIFI_PASSWORD
#define CONFIG_ELDER_WIFI_PASSWORD "CHANGE_ME"
#endif

static volatile wifi_mgr_state_t s_state = WIFI_MGR_IDLE;
static wifi_mgr_stats_t s_stats;
static bool s_ever_connected = false;
static bool s_inited = false;

/* 退避重连：下一次允许发起重连的时刻（tick 计数）*/
static TickType_t s_retry_at = 0;
static uint32_t s_backoff_ms = WIFI_MGR_BACKOFF_MIN_MS;

static void schedule_retry(void)
{
    TickType_t now = xTaskGetTickCount();
    s_retry_at = now + pdMS_TO_TICKS(s_backoff_ms);
    /* 指数退避，封顶 */
    uint32_t next = s_backoff_ms * 2u;
    if (next > WIFI_MGR_BACKOFF_MAX_MS) {
        next = WIFI_MGR_BACKOFF_MAX_MS;
    }
    s_backoff_ms = next;
}

static void reset_backoff(void)
{
    s_backoff_ms = WIFI_MGR_BACKOFF_MIN_MS;
}

/* ---------- 事件处理 ---------- */

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;

    switch (id) {
    case WIFI_EVENT_STA_START:
        ESP_LOGI(TAG, "STA 已启动，开始连接");
        s_state = WIFI_MGR_CONNECTING;
        esp_wifi_connect();
        break;

    case WIFI_EVENT_STA_CONNECTED:
        /* 连上 AP 但还没拿到 IP，仍在 CONNECTING */
        ESP_LOGI(TAG, "已关联 AP，等待 DHCP");
        break;

    case WIFI_EVENT_STA_DISCONNECTED: {
        wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;
        s_stats.disconnects++;
        if (ev != NULL && (ev->reason == WIFI_REASON_AUTH_FAIL ||
                           ev->reason == WIFI_REASON_NO_AP_FOUND ||
                           ev->reason == WIFI_REASON_HANDSHAKE_TIMEOUT)) {
            if (ev->reason == WIFI_REASON_AUTH_FAIL) {
                s_stats.auth_fails++;
                /* 密码错是配置问题，重试也连不上；但仍定时重试，
                 * 以免用户改了路由器密码后必须重启设备。 */
                ESP_LOGW(TAG, "认证失败（检查 SSID/密码），稍后重试");
            } else {
                ESP_LOGW(TAG, "找不到 AP 或握手超时（reason=%d）", (int)ev->reason);
            }
        } else if (ev != NULL) {
            ESP_LOGW(TAG, "Wi-Fi 断开（reason=%d），退避后重连", (int)ev->reason);
        }
        s_state = WIFI_MGR_DISCONNECTED;
        schedule_retry();
        break;
    }

    default:
        break;
    }
}

static void on_ip_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;
    if (id != IP_EVENT_STA_GOT_IP) {
        return;
    }
    const ip_event_got_ip_t *ev = (const ip_event_got_ip_t *)data;
    if (ev != NULL) {
        ESP_LOGI(TAG, "拿到 IP: " IPSTR, IP2STR(&ev->ip_info.ip));
    }
    s_state = WIFI_MGR_CONNECTED;
    s_stats.connects++;
    s_ever_connected = true;
    reset_backoff();
}

/* ---------- 对外 API ---------- */

bool wifi_mgr_init(void)
{
    if (s_inited) {
        return true;
    }
    memset(&s_stats, 0, sizeof(s_stats));

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init 失败: %s", esp_err_to_name(err));
        s_state = WIFI_MGR_FAILED;
        return false;
    }

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "创建默认事件循环失败: %s", esp_err_to_name(err));
        s_state = WIFI_MGR_FAILED;
        return false;
    }

    if (esp_netif_create_default_wifi_sta() == NULL) {
        ESP_LOGE(TAG, "创建 STA netif 失败");
        s_state = WIFI_MGR_FAILED;
        return false;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init 失败: %s", esp_err_to_name(err));
        s_state = WIFI_MGR_FAILED;
        return false;
    }

    /* 事件注册必须在 esp_wifi_start() 之前 */
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                        &on_wifi_event, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                        &on_ip_event, NULL, NULL));

    wifi_config_t wc;
    memset(&wc, 0, sizeof(wc));
    /* 长度截断必须显式处理：strncpy 到定长字段不做保证 */
    strncpy((char *)wc.sta.ssid, CONFIG_ELDER_WIFI_SSID, sizeof(wc.sta.ssid) - 1u);
    strncpy((char *)wc.sta.password, CONFIG_ELDER_WIFI_PASSWORD, sizeof(wc.sta.password) - 1u);
    wc.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
    wc.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_mode 失败: %s", esp_err_to_name(err));
        s_state = WIFI_MGR_FAILED;
        return false;
    }
    err = esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_config 失败: %s", esp_err_to_name(err));
        s_state = WIFI_MGR_FAILED;
        return false;
    }

    /* 关掉省电：跌倒事件的上报时延比省电重要 */
    (void)esp_wifi_set_ps(WIFI_PS_NONE);

    s_state = WIFI_MGR_CONNECTING;
    err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_start 失败: %s", esp_err_to_name(err));
        s_state = WIFI_MGR_FAILED;
        return false;
    }

    s_inited = true;
    ESP_LOGI(TAG, "Wi-Fi 初始化完成，SSID=%s", CONFIG_ELDER_WIFI_SSID);
    return true;
}

wifi_mgr_state_t wifi_mgr_state(void)
{
    return s_state;
}

bool wifi_mgr_is_ready(void)
{
    return s_state == WIFI_MGR_CONNECTED;
}

void wifi_mgr_get_stats(wifi_mgr_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = s_stats;
    /* RSSI 只在已连上时有意义；失败不改变 last_rssi */
    wifi_ap_record_t ap;
    if (s_state == WIFI_MGR_CONNECTED && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        out->last_rssi = ap.rssi;
        s_stats.last_rssi = ap.rssi;
    }
}

void wifi_mgr_on_tick(void)
{
    if (!s_inited) {
        return;
    }
    if (s_state != WIFI_MGR_DISCONNECTED) {
        return;
    }
    TickType_t now = xTaskGetTickCount();
    /* tick 回绕安全比较：差值转有符号后判负，即使计数器回绕也能得出
     * 「未到时刻」的正确结论（FreeRTOS 常规写法）。 */
    if ((int32_t)(now - s_retry_at) < 0) {
        return;   /* 还没到重试时刻 */
    }
    s_stats.retries++;
    s_state = WIFI_MGR_CONNECTING;
    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "重连调用失败: %s", esp_err_to_name(err));
        s_state = WIFI_MGR_DISCONNECTED;
        schedule_retry();
    }
}

bool wifi_mgr_ever_connected(void)
{
    return s_ever_connected;
}
