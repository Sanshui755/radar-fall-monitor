/**
 * event_id 的 NVS 持久化端口实现
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §4.1 / §6
 */
#include "evid_nvs.h"

#include "esp_log.h"
#include "nvs.h"

static const char *TAG = "evid";

bool evid_nvs_init(evid_nvs_t *n)
{
    if (n == NULL) {
        return false;
    }
    n->handle = NULL;
    n->opened = false;

    nvs_handle_t h;
    esp_err_t err = nvs_open(EVID_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_open 失败：%s", esp_err_to_name(err));
        return false;
    }
    n->handle = (void *)h;
    n->opened = true;
    return true;
}

/** 读回上次持久化的号段上界。没有记录（首次启动）返回 false。*/
static bool port_load(void *ctx, uint32_t *value)
{
    evid_nvs_t *n = (evid_nvs_t *)ctx;
    if (n == NULL || !n->opened || value == NULL) {
        return false;
    }
    uint32_t v = 0u;
    esp_err_t err = nvs_get_u32((nvs_handle_t)n->handle, EVID_NVS_KEY, &v);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        /* 首次启动：没有记录不是错误 */
        return false;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_get_u32 失败：%s", esp_err_to_name(err));
        return false;
    }
    *value = v;
    return true;
}

/** 写入号段上界。必须 commit，否则掉电丢失。*/
static bool port_save(void *ctx, uint32_t value)
{
    evid_nvs_t *n = (evid_nvs_t *)ctx;
    if (n == NULL || !n->opened) {
        return false;
    }
    esp_err_t err = nvs_set_u32((nvs_handle_t)n->handle, EVID_NVS_KEY, value);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_set_u32 失败：%s", esp_err_to_name(err));
        return false;
    }
    err = nvs_commit((nvs_handle_t)n->handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_commit 失败：%s", esp_err_to_name(err));
        return false;
    }
    return true;
}

void evid_nvs_port(evid_nvs_t *n, event_id_port_t *out)
{
    if (out == NULL) {
        return;
    }
    out->ctx = n;
    out->load = port_load;
    out->save = port_save;
}

void evid_nvs_deinit(evid_nvs_t *n)
{
    if (n == NULL || !n->opened) {
        return;
    }
    nvs_close((nvs_handle_t)n->handle);
    n->handle = NULL;
    n->opened = false;
}
