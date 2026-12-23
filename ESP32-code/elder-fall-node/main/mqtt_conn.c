/**
 * MQTT 连接层实现（链路 C，§4）
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §4
 */
#include "mqtt_conn.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>   /* strncasecmp：按 URI 方案判断是否走 TLS */

#include "esp_crt_bundle.h"   /* mbedtls 组件内置根证书 bundle */
#include "esp_log.h"
#include "esp_timer.h"
#include "mqtt_client.h"      /* esp-mqtt（espressif/mqtt 组件，不是 IDF 内核） */
#include "sdkconfig.h"

static const char *TAG = "mqtt";

#ifndef CONFIG_ELDER_DEVICE_ID
#define CONFIG_ELDER_DEVICE_ID "bath01"
#endif
#ifndef CONFIG_ELDER_MQTT_URI
#define CONFIG_ELDER_MQTT_URI "mqtts://mqtt.example.com:8883" /* 部署时改为自己的 Broker 地址 */
#endif
#ifndef CONFIG_ELDER_MQTT_USERNAME
#define CONFIG_ELDER_MQTT_USERNAME "device"
#endif
#ifndef CONFIG_ELDER_MQTT_PASSWORD
#define CONFIG_ELDER_MQTT_PASSWORD "CHANGE_ME"
#endif

/** esp-mqtt 的事件回调只有 void* 一个参数，只能走文件级指针回指实例。*/
static mqtt_conn_t *s_self;

/** 这些缓冲的地址会被 esp_mqtt_client_config_t 保存，必须活到客户端销毁。*/
static char s_client_id[64];
static char s_lwt_topic[96];
static char s_lwt_msg[192];

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000LL);
}

/**
 * LWT 载荷（§4.2）。
 *
 * 注意 ts 字段：LWT 由 Broker 在设备掉线时代发，设备自己已经没有机会
 * 决定时刻了。这里写占位串而不是编造一个时间——后端看到占位串就知道
 * 「这条是 Broker 代发的掉线通知，时间不可信」，与 §6 的约定一致。
 */
static void build_lwt(char *out, size_t cap)
{
    snprintf(out, cap,
             "{\"device_id\":\"%s\",\"online\":false,"
             "\"reason\":\"lwt\",\"ts\":\"%s\"}",
             CONFIG_ELDER_DEVICE_ID, "1970-01-01T00:00:00.000Z");
}

/** 取主题最后一段，判断是不是 ack。*/
static bool topic_is_ack(const char *topic, int topic_len)
{
    static const char suffix[] = "ack";
    const int n = (int)(sizeof(suffix) - 1u);
    if (topic == NULL || topic_len < n) {
        return false;
    }
    return memcmp(topic + topic_len - n, suffix, (size_t)n) == 0;
}

static void mqtt_event_handler(void *arg, esp_event_base_t base,
                               int32_t event_id, void *event_data)
{
    (void)arg;
    (void)base;
    esp_mqtt_event_handle_t ev = (esp_mqtt_event_handle_t)event_data;
    mqtt_conn_t *m = s_self;
    if (m == NULL) {
        return;
    }

    switch ((esp_mqtt_event_id_t)event_id) {
    case MQTT_EVENT_CONNECTED: {
        m->connected = true;
        m->ever_connected = true;
        m->connect_flag = true;
        m->backoff_ms = MQTT_CONN_BACKOFF_MIN_MS;
        m->last_heartbeat_ms = now_ms();
        m->stats.connects++;
        ESP_LOGI(TAG, "已连上 Broker");

        /* 只订阅自己的 ack 主题（§4.2 的 ACL 也只允许这一条）。
         * 注意：MQTT_EVENT_SUBSCRIBED 的 granted 只是 Broker 的 SUBACK 回执，
         * Mosquitto 对越权订阅同样回 granted qos1 却**不投递**消息（A1 §4.3.3 有
         * 2026-10-23 线上实测记录）。所以「订阅成功」不能当鉴权通过的证据，
         * 判断收不收得到只能看 MQTT_EVENT_DATA 是否真的到达。 */
        char topic[96];
        if (app_topic_build(topic, sizeof(topic), CONFIG_ELDER_DEVICE_ID,
                            APP_TOPIC_SUFFIX_ACK) > 0u) {
            int id = esp_mqtt_client_subscribe_single(
                (esp_mqtt_client_handle_t)m->client, topic, 1);
            if (id < 0) {
                ESP_LOGW(TAG, "订阅 %s 失败", topic);
            } else {
                ESP_LOGI(TAG, "订阅 %s", topic);
            }
        }
        break;
    }

    case MQTT_EVENT_DISCONNECTED:
        m->connected = false;
        m->stats.disconnects++;
        /* 退避重连由 mqtt_conn_on_tick 发起；回调里绝不阻塞。
         * 断开时 backoff 已在 CONNECTED 时重置为下限，这里直接用它排下次。 */
        m->next_try_ms = now_ms() + m->backoff_ms;
        ESP_LOGW(TAG, "与 Broker 断开，%u ms 后重试", (unsigned)m->backoff_ms);
        break;

    case MQTT_EVENT_DATA:
        if (ev != NULL && topic_is_ack(ev->topic, ev->topic_len) &&
            ev->data_len > 0) {
            m->stats.acks++;
            m->ack_flag = true;   /* 主循环消费后向 STM32 发 0x11 取消帧 */
            ESP_LOGI(TAG, "收到 ack：%.*s", ev->data_len, ev->data);
        }
        break;

    case MQTT_EVENT_ERROR:
        ESP_LOGW(TAG, "MQTT 错误事件");
        break;

    default:
        break;
    }
}

bool mqtt_conn_init(mqtt_conn_t *m)
{
    if (m == NULL) {
        return false;
    }
    memset(m, 0, sizeof(*m));
    m->backoff_ms = MQTT_CONN_BACKOFF_MIN_MS;
    m->last_heartbeat_ms = now_ms();

    /* clientId 必须 {device_id}-node（§4.2） */
    snprintf(s_client_id, sizeof(s_client_id), "%s-node", CONFIG_ELDER_DEVICE_ID);

    /* LWT 主题必须与 state 同一条（§4.2） */
    if (app_topic_build(s_lwt_topic, sizeof(s_lwt_topic), CONFIG_ELDER_DEVICE_ID,
                        APP_TOPIC_SUFFIX_STATE) == 0u) {
        ESP_LOGE(TAG, "LWT 主题拼装失败");
        return false;
    }
    build_lwt(s_lwt_msg, sizeof(s_lwt_msg));

    esp_mqtt_client_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.broker.address.uri = CONFIG_ELDER_MQTT_URI;
    cfg.credentials.username = CONFIG_ELDER_MQTT_USERNAME;
    cfg.credentials.authentication.password = CONFIG_ELDER_MQTT_PASSWORD;
    cfg.credentials.client_id = s_client_id;

    /* KeepAlive 60 s（§4.2） */
    cfg.session.keepalive = MQTT_CONN_KEEPALIVE_S;
    /* CleanSession 全程 true（§4.2）：可靠性靠应用层 event_id + 本地缓存 */
    cfg.session.disable_clean_session = false;

    /* TLS 由 URI 方案决定，两档部署共用同一份固件（A1 §4.3.1「切换 = 改配置值」）：
     *   mqtt://  → 明文，不设任何 verification 参数；
     *   mqtts:// → 挂 IDF 内置根证书 bundle 校验服务器证书链。
     * 用 bundle 而不是钉死单张证书，是因为服务器证书是 Let's Encrypt
     * shortlived 6 天档、每 6 天续期一次，钉证书必然每 6 天失效一次；
     * bundle 只需 CA 在信任列表里（ISRG Root X1 在），续期无需改固件。
     * sdkconfig 需 CONFIG_MBEDTLS_CERTIFICATE_BUNDLE=y（本工程已开）。
     * 注意：不设 verification.certificate 又走 mqtts:// 会被 esp-tls 直接拒绝
     * （esp_tls_mbedtls.c 的 "No server verification option set" 分支），
     * 不存在「静默不校验」这种危险默认。 */
    if (strncasecmp(CONFIG_ELDER_MQTT_URI, "mqtts://", 8) == 0) {
        cfg.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
    }

    /* 重连自己管（指数退避），关掉协议栈的自动重连 */
    cfg.network.disable_auto_reconnect = true;

    cfg.session.last_will.topic = s_lwt_topic;
    cfg.session.last_will.msg = s_lwt_msg;
    cfg.session.last_will.msg_len = (int)strlen(s_lwt_msg);
    cfg.session.last_will.qos = 1;
    cfg.session.last_will.retain = 1;

    s_self = m;
    esp_mqtt_client_handle_t c = esp_mqtt_client_init(&cfg);
    if (c == NULL) {
        ESP_LOGE(TAG, "esp_mqtt_client_init 失败");
        s_self = NULL;
        return false;
    }
    m->client = c;
    if (esp_mqtt_client_register_event(c, ESP_EVENT_ANY_ID,
                                       mqtt_event_handler, NULL) != ESP_OK) {
        ESP_LOGE(TAG, "注册事件处理失败");
        return false;
    }
    if (esp_mqtt_client_start(c) != ESP_OK) {
        ESP_LOGE(TAG, "esp_mqtt_client_start 失败");
        return false;
    }
    ESP_LOGI(TAG, "MQTT 启动：uri=%s clientId=%s", CONFIG_ELDER_MQTT_URI, s_client_id);
    return true;
}

/* ------------------------------------------------------------------ */
/* uplink 端口适配                                                     */
/* ------------------------------------------------------------------ */

static bool port_publish(void *ctx, const char *topic, const char *payload,
                         uint32_t len, bool retain)
{
    mqtt_conn_t *m = (mqtt_conn_t *)ctx;
    if (m == NULL || m->client == NULL || !m->connected) {
        return false;
    }
    /* QoS1（§4.2 全部 7 条主题都是 QoS1） */
    int msg_id = esp_mqtt_client_publish((esp_mqtt_client_handle_t)m->client,
                                         topic, payload, (int)len, 1,
                                         retain ? 1 : 0);
    if (msg_id < 0) {
        m->stats.pubs_fail++;
        return false;
    }
    m->stats.pubs_ok++;
    return true;
}

static bool port_is_online(void *ctx)
{
    mqtt_conn_t *m = (mqtt_conn_t *)ctx;
    return (m != NULL) && m->connected;
}

static uint32_t port_now_ms(void *ctx)
{
    (void)ctx;
    return now_ms();
}

static bool port_time_valid(void *ctx)
{
    (void)ctx;
    /* 与 SNTP 校时模块弱耦合：只问「现在的时间可信吗」。 */
    extern bool sntp_time_valid(void);
    return sntp_time_valid();
}

void mqtt_conn_port(mqtt_conn_t *m, uplink_port_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->ctx = m;
    out->publish = port_publish;
    out->is_online = port_is_online;
    out->now_ms = port_now_ms;
    out->time_valid = port_time_valid;
}

bool mqtt_conn_is_connected(const mqtt_conn_t *m)
{
    return (m != NULL) && m->connected;
}

bool mqtt_conn_ever_connected(const mqtt_conn_t *m)
{
    return (m != NULL) && m->ever_connected;
}

void mqtt_conn_on_tick(mqtt_conn_t *m)
{
    if (m == NULL || m->client == NULL || m->connected) {
        return;
    }
    uint32_t t = now_ms();
    /* 用有符号差值比较，避免 uint32 在 49.7 天回绕时判错（与 wifi_mgr 一致） */
    if ((int32_t)(t - m->next_try_ms) < 0) {
        return;
    }
    m->stats.reconnects++;
    ESP_LOGI(TAG, "尝试重连 Broker（第 %u 次）", (unsigned)m->stats.reconnects);
    (void)esp_mqtt_client_reconnect((esp_mqtt_client_handle_t)m->client);
    /* 指数退避，封顶 MQTT_CONN_BACKOFF_MAX_MS */
    m->backoff_ms *= 2u;
    if (m->backoff_ms > MQTT_CONN_BACKOFF_MAX_MS) {
        m->backoff_ms = MQTT_CONN_BACKOFF_MAX_MS;
    }
    m->next_try_ms = t + m->backoff_ms;
}

bool mqtt_conn_heartbeat_due(mqtt_conn_t *m)
{
    if (m == NULL) {
        return false;
    }
    uint32_t t = now_ms();
    if ((uint32_t)(t - m->last_heartbeat_ms) < MQTT_CONN_HEARTBEAT_MS) {
        return false;
    }
    m->last_heartbeat_ms = t;
    return true;
}

void mqtt_conn_get_stats(const mqtt_conn_t *m, mqtt_conn_stats_t *out)
{
    if (m == NULL || out == NULL) {
        return;
    }
    *out = m->stats;
}

bool mqtt_conn_take_connected_flag(mqtt_conn_t *m)
{
    if (m == NULL || !m->connect_flag) {
        return false;
    }
    m->connect_flag = false;
    return true;
}

bool mqtt_conn_take_ack_flag(mqtt_conn_t *m)
{
    if (m == NULL || !m->ack_flag) {
        return false;
    }
    m->ack_flag = false;
    return true;
}