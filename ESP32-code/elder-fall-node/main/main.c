/**
 * elder-fall-node —— 老年人跌倒监测系统 ESP32-S3 节点固件
 *
 * 职责（依据 docs/通信协议_内部帧与MQTT主题表.md 与 项目文档/开工任务清单.md WP5/WP6/WP7）：
 *   链路 A：LD6002C 毫米波雷达 <--UART1--> ESP32  （TinyFrame，ld6002c_tf.c / radar_uart.c）
 *   链路 B：STM32 <--UART2--> ESP32              （内部帧 0xEB90，stm32_link.c / stm32_uart.c / stm32_app.c）
 *   链路 C：ESP32 <--MQTT--> 后端                （elder/{device_id}/#，uplink.c / mqtt_conn.c）
 *
 * 已完成：WP5 雷达链路、WP6 内部帧编解码与确认应答、WP7 上行链路。
 *
 * 线程模型（为什么这样分）：
 *   - radar_rx / stm32_rx 两个接收任务只做解析与「标记」，把事件塞进队列；
 *   - 所有 Flash 写（LittleFS 缓存、NVS 号段）与 MQTT 发布都在主循环里做。
 *     这样 STM32 等待的 200 ms 确认不会被 LittleFS 写阻塞打断，接收也不会丢帧。
 */

#include "ld6002c_tf.h"
#include "radar_config.h"
#include "radar_uart.h"
#include "stm32_app.h"
#include "stm32_link.h"
#include "stm32_uart.h"

#include "app_json.h"
#include "app_time.h"
#include "cache_port_lfs.h"
#include "cache_store.h"
#include "event_id.h"
#include "evid_nvs.h"
#include "mqtt_conn.h"
#include "sntp_time.h"
#include "uplink.h"
#include "wifi_mgr.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

static const char *TAG = "elder-node";

/*
 * 固件版本：state 载荷的 fw 字段（§5.2）。
 * 后端只透传该字段（backend/src/repos/devices.js:89），
 * 但家属端要能据此判断设备固件是否需要升级，所以必须真实维护。
 * STM32 侧暂无版本宏，先与 ESP32 同步，待 STM32 加版本帧后改为动态获取。
 */
#define FW_ESP32 "0.1.0"
#define FW_STM32 "0.1.0"

/** 上报给云端的 state 心跳间隔上限（§4.2 要求 30 s，由 mqtt_conn 判定到期）。*/
#define STATE_MIN_INTERVAL_MS 5000u

/**
 * 补传节拍：两条缓存事件之间至少间隔这么久。
 *
 * 主循环 20 ms 一轮，若不限速就是 50 条/秒的 QoS1 发布，Broker 的
 * inflight 窗口会被瞬间塞满，反而拖慢整体补传并放大重传。200 ms/条
 * 即 5 条/秒，500 条满缓存约 100 s 补完，对毕设场景完全够用。
 */
#define REPLAY_INTERVAL_MS 200u

/** 事件队列深度：突发（跌倒 + 语音 + 环境）时的缓冲，满则丢最旧并告警。*/
#define EV_QUEUE_DEPTH 8

/** 链路 B 事件队列元素：接收任务 → 主循环。*/
typedef struct {
    sl_event_kind_t kind;
    uint16_t seq;
    uint8_t  cmd;
    uint8_t  len;
    uint8_t  data[SL_MAX_DATA];
    bool     dup;
} ev_item_t;

/** 雷达上电配置状态机。*/
static rcfg_ctx_t s_cfg;
static volatile bool s_cfg_busy;
static volatile bool s_started;

/** 链路 B 业务层。*/
static sl_app_t s_app;

/** 事件队列（接收任务 → 主循环）。*/
static QueueHandle_t s_evq;

/** 链路 C 各层实例。全部静态：cache_t 自带约 3 KB 索引，不能放栈上。*/
static cache_lfs_t s_lfs;
static cache_t     s_cache;
static bool        s_cache_ok;
static evid_nvs_t  s_nvs;
static event_id_t  s_eid;
static sntp_time_t s_sntp;
static mqtt_conn_t s_mqtt;
static uplink_t    s_uplink;

/** 最近一次传感器读数（用于拼 state）。*/
typedef struct {
    bool     radar_present;
    bool     radar_is_fall;    /**< 雷达最近一次跌倒置信（TF 0x0E02）*/
    float    radar_height_m;
    bool     pir_active;
    uint32_t pir_active_ms;
    uint16_t mq2_raw;
    bool     mq2_over;
    uint16_t mq4_raw;
    bool     mq4_over;
    bool     voice_ok;
    const char *alarm_level;   /**< none / L1 / L2 / L3，指向静态字符串 */
} rt_t;

static rt_t s_rt = { .alarm_level = "none" };

/*
 * 雷达读数有变化（is_human / is_fall 边沿）时置位，让主循环立刻转发一帧
 * 0x01，而不必等 1 s 周期。写在 radar_rx 任务上下文，主循环只读不写，
 * 单字节 bool 在 ESP32-S3 上是原子的。
 */
static volatile bool s_radar_dirty;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static int64_t wall_now_ms(void)
{
    return sntp_time_now_ms();
}

/* ------------------------------------------------------------------ */
/* 链路 A：雷达                                                        */
/* ------------------------------------------------------------------ */

/** 把雷达配置状态机刚产出的帧发出去。*/
static void pump_radar_tx(void)
{
    size_t n = rcfg_take_frame(&s_cfg);
    if (n > 0u) {
        (void)radar_uart_send(s_cfg.frame, (uint32_t)n);
        ESP_LOGI(TAG, "RADAR TX %u B  state=%s pending=0x%04X retry=%u",
                 (unsigned)n, rcfg_state_name(s_cfg.state),
                 (unsigned)s_cfg.pending_type, (unsigned)s_cfg.retry_left);
    }
}

/**
 * 雷达帧回调 —— 在 radar_rx 任务上下文执行。
 * 只推进状态机并更新读数快照，真正的发送放回主循环。
 */
static void on_radar_frame(const tf_frame_t *fr, void *user)
{
    (void)user;

    if (fr->type == TF_TYPE_HEIGHT && fr->len >= 4u) {
        s_rt.radar_height_m = tf_get_f32_le(fr->data);
        s_rt.radar_present = true;
        ESP_LOGI(TAG, "RADAR height=%.3f m", s_rt.radar_height_m);
    } else if (fr->type == TF_TYPE_FALL && fr->len >= 1u) {
        /* 雷达的跌倒判定是 STM32 本地报警的上游依据，
         * 事件本身由 STM32 的 0x10 帧上报（含 stage/severity 与双确认标志），
         * 这里只记日志并锁存 is_fall，避免同一动作上报两次。
         * 锁存值经 0x01 转发给 STM32，供其确认窗口的第二判据使用。 */
        s_rt.radar_is_fall = (fr->data[0] != 0u);
        s_radar_dirty = true;
        ESP_LOGW(TAG, "RADAR is_fall=%u (TX2=%d)", fr->data[0],
                 (int)radar_uart_tx2_is_fall());
    } else if (fr->type == TF_TYPE_HUMAN && fr->len >= 1u) {
        s_rt.radar_present = (fr->data[0] != 0u);
        if (!s_rt.radar_present) {
            /* 无人了就不可能还躺着：跌倒置信随之作废 */
            s_rt.radar_is_fall = false;
        }
        s_radar_dirty = true;
        ESP_LOGI(TAG, "RADAR is_human=%u", fr->data[0]);
    }

    if (s_started && rcfg_on_frame(&s_cfg, fr, now_ms())) {
        s_cfg_busy = true;
    }
}

/* ------------------------------------------------------------------ */
/* 链路 B：STM32                                                       */
/* ------------------------------------------------------------------ */

/** 把链路 B 业务层刚产出的帧发出去。*/
static void pump_stm32_tx(void)
{
    uint8_t out[SL_MAX_FRAME_LEN];
    size_t n = sl_app_take_tx(&s_app, out, sizeof(out));
    if (n > 0u) {
        (void)stm32_uart_send(out, n);
    }
}

/** 0x15 云端状态转发周期：STM32 侧 15 s 超时，5 s 一发有 3 倍余量。*/
#define NET_FWD_PERIOD_MS 5000u

/** 把 MQTT 连接状态转发给 STM32（0x15，2026-12-15 加）。
 *  OLED 显示 NET:ON/OFF——现场一眼区分「链路 B 断」与「云端断」。 */
static void forward_net_status(uint32_t now_ms)
{
    static uint32_t last_net_ms;
    if ((uint32_t)(now_ms - last_net_ms) < NET_FWD_PERIOD_MS) {
        return;
    }
    if (!sl_app_send_net_status(&s_app, mqtt_conn_is_connected(&s_mqtt))) {
        return;
    }
    last_net_ms = now_ms;
    pump_stm32_tx();
}

/** 0x01 转发的周期（边沿变化不受此限，立刻发）。STM32 侧 60 s 无更新判雷达失效，
 *  1 s 一次足够，不会挤占链路带宽（0x01 只有 7 B）。*/
#define RADAR_FWD_PERIOD_MS 1000u

/**
 * 把雷达状态转发给 STM32（0x01，协议 §2.2）。
 *
 * STM32 的确认窗口第二判据（0x0E0E 高度持续低于阈值）与久滞判定（0x0F09
 * 持续有人）都依赖这三个字段；没有 0x01 时 STM32 只能退化为 TX2 单判据。
 * source 固定填 0（UART 解析结果）：STM32 自己也能读 TX2 硬线，
 * 让两边各读各的硬线更有诊断价值，这里不替它下"两者一致"的判断。
 */
static void forward_radar_status(uint32_t now_ms, bool force)
{
    static uint32_t last_fwd_ms;
    bool dirty = s_radar_dirty;

    if (!force && !dirty && (uint32_t)(now_ms - last_fwd_ms) < RADAR_FWD_PERIOD_MS) {
        return;
    }
    /* 待发槽被 0x12 确认占着就下个节拍再来，别把确认帧挤掉 */
    if (!sl_app_send_radar_status(&s_app, s_rt.radar_present, s_rt.radar_is_fall,
                                  s_rt.radar_height_m, 0u)) {
        return;
    }
    s_radar_dirty = false;
    last_fwd_ms = now_ms;
    pump_stm32_tx();
}

/**
 * STM32 帧回调 —— 在 stm32_rx 任务上下文执行。
 *
 * 0x10/0x13 的确认必须立刻发出（STM32 只等 200 ms），所以先发确认；
 * 上报云端所需的结构化事件只入队，交给主循环（那里才碰 Flash 与 MQTT）。
 */
static void on_stm32_frame(const sl_frame_t *fr, void *user)
{
    (void)user;

    sl_event_kind_t kind = SL_EV_NONE;
    bool dup = false;
    bool has_tx = sl_app_on_frame(&s_app, fr, now_ms(), &kind, &dup);

    /* 需要确认：立刻发出，别等主循环的 20 ms 节拍 */
    if (has_tx) {
        pump_stm32_tx();
        ESP_LOGI(TAG, "STM32 %s seq=%u dup=%d -> ACK", sl_event_name(kind),
                 (unsigned)fr->seq, (int)dup);
    }

    if (kind == SL_EV_NONE) {
        return;
    }

    /* 重复帧（STM32 没收到确认后的同 SEQ 重发）只确认、不重复上报 */
    if (dup) {
        ESP_LOGW(TAG, "STM32 %s seq=%u 重复帧，已去重", sl_event_name(kind),
                 (unsigned)fr->seq);
        return;
    }

    ev_item_t it;
    it.kind = kind;
    it.seq = fr->seq;
    it.cmd = fr->cmd;
    it.len = (uint8_t)((fr->len > SL_MAX_DATA) ? SL_MAX_DATA : fr->len);
    it.dup = false;
    if (it.len > 0u && fr->data != NULL) {
        for (uint8_t i = 0; i < it.len; i++) {
            it.data[i] = fr->data[i];
        }
    }
    if (xQueueSend(s_evq, &it, 0) != pdTRUE) {
        ESP_LOGE(TAG, "事件队列已满，丢弃 %s seq=%u", sl_event_name(kind),
                 (unsigned)fr->seq);
    }
}

/* ------------------------------------------------------------------ */
/* 链路 C：事件上报                                                    */
/* ------------------------------------------------------------------ */

/** state 用的时间戳：未校时写占位串（§6 要求明确标记不可信）。*/
static const char *state_ts(char *buf, size_t cap)
{
    if (sntp_time_valid() &&
        app_time_iso8601(wall_now_ms(), CONFIG_ELDER_TZ_OFFSET_MIN, buf, cap)) {
        return buf;
    }
    return APP_TIME_INVALID_ISO;
}

/** 拼并上报一次 state（QoS1 + Retain）。*/
static void publish_state(void)
{
    if (!mqtt_conn_is_connected(&s_mqtt)) {
        return;
    }

    char tsbuf[APP_TIME_STR_MAX];
    app_state_t st;
    st.device_id      = CONFIG_ELDER_DEVICE_ID;
    st.online         = true;
    st.ts             = state_ts(tsbuf, sizeof(tsbuf));
    st.radar_present  = s_rt.radar_present;
    st.radar_height_m = s_rt.radar_height_m;
    /* 雷达链路是否健康：5 s 内收到过帧即认为正常 */
    st.radar_link_ok  = (radar_uart_last_frame_ms() != 0u) &&
                        ((uint32_t)(now_ms() - radar_uart_last_frame_ms()) < 5000u);
    st.pir_active     = s_rt.pir_active;
    st.mq2_raw        = s_rt.mq2_raw;
    st.mq2_over       = s_rt.mq2_over;
    st.mq4_raw        = s_rt.mq4_raw;
    st.mq4_over       = s_rt.mq4_over;
    st.voice_ok       = s_rt.voice_ok;
    st.link_stm32     = s_app.link_ok;
    st.alarm_level    = s_rt.alarm_level;
    st.fw_esp32       = FW_ESP32;
    st.fw_stm32       = FW_STM32;
    /* 溢出标志取一次就清，避免每条 state 都带 true */
    st.cache_overflow = uplink_take_overflow(&s_uplink);

    if (uplink_state(&s_uplink, &st)) {
        ESP_LOGI(TAG, "STATE 已上报（alarm=%s link_stm32=%d cache=%u）",
                 st.alarm_level, (int)st.link_stm32,
                 (unsigned)(s_cache_ok ? cache_count(&s_cache) : 0u));
    }
}

/** 处理一条 STM32 事件：更新本地读数并上报云端。*/
static void handle_event(const ev_item_t *it)
{
    int64_t ts = wall_now_ms();
    uint8_t severity = 1u;

    switch (it->cmd) {
    case SL_CMD_FALL: {
        if (it->len < SL_LEN_FALL) {
            return;
        }
        uint8_t stage = it->data[0];
        severity = it->data[1];
        app_fall_payload_t p;
        p.stage          = app_fall_stage_str(stage);
        p.t_radar_ms     = sl_get_u32_le(&it->data[2]);
        p.t_local_ms     = sl_get_u32_le(&it->data[6]);
        p.tx2_confirmed  = (it->data[10] & SL_FALL_FLAG_TX2) != 0u;

        /* alarm_level 跟随最近一次跌倒事件的严重度；取消后归零 */
        s_rt.alarm_level = (stage == SL_FALL_STAGE_CANCELLED)
                               ? "none" : app_severity_str(severity);
        bool ok = uplink_event_fall(&s_uplink, &p, ts, severity, CACHE_SOURCE_STM32);
        ESP_LOGW(TAG, "EVENT fall stage=%s sev=%s tx2=%d -> %s", p.stage,
                 app_severity_str(severity), (int)p.tx2_confirmed,
                 ok ? "ok" : "fail");
        break;
    }

    case SL_CMD_STAY: {
        if (it->len < SL_LEN_STAY) {
            return;
        }
        uint8_t stage = it->data[0];
        severity = it->data[1];
        app_stay_payload_t p;
        p.stage        = app_stay_stage_str(stage);
        p.scene        = app_stay_scene_str(it->data[6]);
        p.stay_seconds = sl_get_u32_le(&it->data[2]);
        bool ok = uplink_event_stay(&s_uplink, &p, ts, severity, CACHE_SOURCE_STM32);
        ESP_LOGW(TAG, "EVENT stay stage=%s scene=%s %us -> %s", p.stage, p.scene,
                 (unsigned)p.stay_seconds, ok ? "ok" : "fail");
        break;
    }

    case SL_CMD_VOICE: {
        if (it->len < SL_LEN_VOICE) {
            return;
        }
        uint8_t v = it->data[0];
        s_rt.voice_ok = true;
        if (v != SL_VOICE_HELP && v != SL_VOICE_CANCEL) {
            /* 3=应答：只是确认老人有反应，不构成 help 事件 */
            ESP_LOGI(TAG, "EVENT voice answer");
            return;
        }
        app_help_payload_t p;
        p.phrase    = (v == SL_VOICE_HELP) ? app_help_phrase_str(1)
                                          : app_help_phrase_str(3);
        p.cancelled = (v == SL_VOICE_CANCEL);
        severity = p.cancelled ? 1u : 3u;
        bool ok = uplink_event_help(&s_uplink, &p, ts, severity, CACHE_SOURCE_STM32);
        ESP_LOGW(TAG, "EVENT help phrase=%s cancelled=%d -> %s", p.phrase,
                 (int)p.cancelled, ok ? "ok" : "fail");
        break;
    }

    case SL_CMD_PIR: {
        if (it->len < SL_LEN_PIR) {
            return;
        }
        s_rt.pir_active    = (it->data[0] != 0u);
        s_rt.pir_active_ms = sl_get_u16_le(&it->data[1]);
        app_activity_payload_t p;
        p.active_ms  = s_rt.pir_active_ms;
        p.pir_active = s_rt.pir_active;
        (void)uplink_event_activity(&s_uplink, &p, ts, 1u, CACHE_SOURCE_STM32);
        ESP_LOGI(TAG, "EVENT activity pir=%d %ums", (int)p.pir_active,
                 (unsigned)p.active_ms);
        break;
    }

    case SL_CMD_MQ: {
        if (it->len < SL_LEN_MQ) {
            return;
        }
        uint8_t ch = it->data[0];
        uint16_t raw = sl_get_u16_le(&it->data[1]);
        bool over = (it->data[3] != 0u);

        app_env_payload_t p;
        p.channel        = (ch == 4u) ? "mq4" : "mq2";
        p.raw_adc        = raw;
        p.over_threshold = over;
        if (ch == 4u) {
            s_rt.mq4_raw = raw;
            s_rt.mq4_over = over;
        } else {
            s_rt.mq2_raw = raw;
            s_rt.mq2_over = over;
        }
        /* 只有越限才作为事件上报；正常读数走 state 心跳，避免刷屏 */
        if (over) {
            severity = 2u;
            bool ok = uplink_event_environment(&s_uplink, &p, ts, severity,
                                               CACHE_SOURCE_STM32);
            ESP_LOGW(TAG, "EVENT environment %s raw=%u over=1 -> %s", p.channel,
                     (unsigned)raw, ok ? "ok" : "fail");
        } else {
            ESP_LOGI(TAG, "ENV %s raw=%u", p.channel, (unsigned)raw);
        }
        break;
    }

    case SL_CMD_RADAR_STATUS:
        /* 0x01 是 ESP32 → STM32 的规范化转发帧；STM32 若回传同码只作参考，
         * 真正的雷达读数来自链路 A，这里不上云也不改 s_rt。 */
        break;

    case SL_CMD_ACK:
    default:
        /* 0x12 确认 / 0x11 取消 / 0x14 播报：本地统计即可，不上云。
         * 注意 switch 的分支对象是 fr->cmd（帧命令码），不是 sl_event_kind_t。 */
        uplink_on_ack(&s_uplink);
        break;
    }
}

/* ------------------------------------------------------------------ */
/* 链路 C：初始化                                                      */
/* ------------------------------------------------------------------ */

static void nvs_bringup(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* 首次烧录或分区格式变更：擦一次再初始化 */
        ESP_LOGW(TAG, "NVS 需擦除重建（%s）", esp_err_to_name(err));
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

static void uplink_bringup(void)
{
    /* ---- event_id：NVS 号段持久化 ---- */
    bool eid_ok = false;
    if (evid_nvs_init(&s_nvs)) {
        event_id_port_t ep;
        evid_nvs_port(&s_nvs, &ep);
        eid_ok = event_id_init(&s_eid, &ep);
    }
    if (!eid_ok) {
        /* 降级：没有持久化端口时仍要能发号，只是重启后会回退。
         * 这类设备必须靠后端去重兜住，日志里要能看出来。 */
        ESP_LOGE(TAG, "event_id 无持久化（NVS 不可用），重启后编号会回退");
        event_id_port_t nullp = { NULL, NULL, NULL };
        event_id_init(&s_eid, &nullp);
    } else if (event_id_pending(&s_eid)) {
        ESP_LOGW(TAG, "event_id 号段未落盘（下次取号时重试）");
    }

    /* ---- LittleFS 缓存：挂载失败则降级为「不缓存」 ---- */
    s_cache_ok = false;
    if (cache_lfs_init(&s_lfs)) {
        cache_port_t cp = cache_lfs_port(&s_lfs);
        if (cache_open(&s_cache, &cp)) {
            s_cache_ok = true;
            ESP_LOGI(TAG, "缓存就绪：%u 条待补传，剩余 %u B",
                     (unsigned)cache_count(&s_cache),
                     (unsigned)cache_lfs_free_bytes(&s_lfs));
        } else {
            ESP_LOGE(TAG, "缓存索引重建失败，降级为不缓存");
        }
    } else {
        ESP_LOGE(TAG, "LittleFS 挂载失败，降级为不缓存（事件发不出去就丢）");
    }

    /* ---- uplink：把 MQTT 层作为发布端口注入 ---- */
    uplink_port_t port;
    mqtt_conn_port(&s_mqtt, &port);
    uplink_init(&s_uplink, &port, &s_eid, s_cache_ok ? &s_cache : NULL);
}

/* ------------------------------------------------------------------ */
/* 主入口                                                             */
/* ------------------------------------------------------------------ */

void app_main(void)
{
    ESP_LOGI(TAG, "elder-fall-node booting (ESP-IDF %s)", esp_get_idf_version());

    /* ---- 基础设施：NVS 必须最先就绪（Wi-Fi 与 event_id 都依赖它） ---- */
    nvs_bringup();

    /* ---- 链路 A：雷达 ---- */
    rcfg_target_t target;
    rcfg_default_target(&target);
    rcfg_init(&s_cfg, &target);

    ESP_ERROR_CHECK(radar_uart_init(on_radar_frame, NULL));
    ESP_ERROR_CHECK(radar_uart_start_task());

    /* ---- 链路 B：STM32 ---- */
    s_evq = xQueueCreate(EV_QUEUE_DEPTH, sizeof(ev_item_t));
    if (s_evq == NULL) {
        ESP_LOGE(TAG, "事件队列创建失败，事件将无法上报");
    }
    sl_app_init(&s_app);
    ESP_ERROR_CHECK(stm32_uart_init(on_stm32_frame, NULL));

    /* ---- 链路 C：Wi-Fi → SNTP → MQTT → uplink ----
     * 顺序有依赖：Wi-Fi 建好 netif 与默认事件循环，SNTP 与 MQTT 才能工作。 */
    if (!wifi_mgr_init()) {
        ESP_LOGE(TAG, "Wi-Fi 初始化失败，节点将离线运行（事件全部进缓存）");
    }
    if (!sntp_time_init(&s_sntp)) {
        ESP_LOGW(TAG, "SNTP 初始化失败，时间戳将标记为不可信");
    }
    /*
     * uplink_bringup 必须在 mqtt_conn_init **之前**：
     * mqtt_conn_init 会启动客户端，Broker 若极快就连上，CONNECTED 回调会
     * 立刻置 connect_flag；主循环随即调 uplink_on_connected。若那时 uplink
     * 还没初始化（静态零值、cache 为 NULL），补传状态就是脏的。
     * mqtt_conn_port 只填函数指针与 ctx，不依赖客户端已创建，所以可以先取。
     */
    uplink_bringup();
    if (!mqtt_conn_init(&s_mqtt)) {
        ESP_LOGE(TAG, "MQTT 初始化失败，上行链路不可用");
    }

    /* 启动雷达上电配置序列：0xFFFF -> 0x0E06 -> 四项设置 */
    s_started = true;
    if (rcfg_start(&s_cfg, now_ms())) {
        pump_radar_tx();
    }

    uint32_t last_report = now_ms();
    uint32_t last_state_ms = 0u;
    uint32_t last_replay_ms = 0u;
    bool last_link_ok = false;

    for (;;) {
        uint32_t t = now_ms();

        /* ---- 链路 A 节拍 ---- */
        if (s_cfg_busy) {
            s_cfg_busy = false;
            pump_radar_tx();
        }
        if (rcfg_on_tick(&s_cfg, t)) {
            pump_radar_tx();
        }

        /* ---- 链路 B 健康：超过 5 s 没收到 STM32 任何帧就判断链 ---- */
        if (stm32_uart_silence_ms() > SL_LINK_SILENCE_MS && s_app.link_ok) {
            s_app.link_ok = false;
        }
        if (s_app.link_ok != last_link_ok) {
            last_link_ok = s_app.link_ok;
            ESP_LOGW(TAG, "link_stm32 = %s", s_app.link_ok ? "true" : "false");
            /* 链路刚恢复就把当前雷达状态补发一帧，别让 STM32 空等 1 s */
            forward_radar_status(t, s_app.link_ok);
        }

        /* 0x01 雷达状态转发（协议 §2.2）。必须在主循环发：
         * tx 槽与接收任务的 0x12 确认共用，不能在 radar_rx 任务里抢占。 */
        forward_radar_status(t, false);

        /* 0x15 云端状态 → STM32（2026-12-15 启用：WDT 已解=USB 供电问题，
         * 与 0x15 代码无关）。5s 一发，STM32 15s 超时判 NET:OFF。 */
        forward_net_status(t);

        /* ---- 链路 C 节拍 ---- */
        wifi_mgr_on_tick();
        sntp_time_on_tick(&s_sntp);
        mqtt_conn_on_tick(&s_mqtt);

        /* 新建连接：开始补传 + 立刻上报一次 state，让家属端马上看到在线 */
        if (mqtt_conn_take_connected_flag(&s_mqtt)) {
            ESP_LOGI(TAG, "Broker 已连接，进入补传流程");
            uplink_on_connected(&s_uplink);
            publish_state();
            last_state_ms = t;
        }

        /* 家属端确认（A1 §4 主题 7）：收到 ack 就向 STM32 发 0x11 取消本地声光。
         * 必须在主循环发，不能在 esp-mqtt 回调里发——tx 区与接收任务的 0x12 确认共用。 */
        if (mqtt_conn_take_ack_flag(&s_mqtt)) {
            if (sl_app_send_cancel(&s_app)) {
                pump_stm32_tx();
                ESP_LOGI(TAG, "收到家属端 ack，已下发 0x11 取消本地报警");
            } else {
                ESP_LOGW(TAG, "收到 ack 但构造 0x11 取消帧失败");
            }
        }

        /* 处理接收任务递过来的事件（这里才碰 Flash 与 MQTT） */
        if (s_evq != NULL) {
            ev_item_t it;
            while (xQueueReceive(s_evq, &it, 0) == pdTRUE) {
                handle_event(&it);
            }
        }

        /* 补传：限速一次一条，避免长时间占用主循环与 Broker 的 inflight 窗口 */
        if (s_cache_ok && mqtt_conn_is_connected(&s_mqtt) &&
            (uint32_t)(t - last_replay_ms) >= REPLAY_INTERVAL_MS) {
            if (uplink_pump_replay(&s_uplink)) {
                last_replay_ms = t;
            }
            if (cache_should_compact(&s_cache)) {
                if (!cache_compact(&s_cache)) {
                    ESP_LOGE(TAG, "缓存压缩失败（不影响补传，下次再试）");
                }
            }
        }

        /* state 心跳：30 s 到期，且至少间隔 5 s，避免事件抖动时刷屏。
         * 顺序不能反：heartbeat_due 会就地更新 last_heartbeat_ms，
         * 若先调它再被间隔判定挡下，这一轮心跳就白丢了。 */
        if ((uint32_t)(t - last_state_ms) >= STATE_MIN_INTERVAL_MS &&
            mqtt_conn_heartbeat_due(&s_mqtt)) {
            publish_state();
            last_state_ms = t;
        }

        /* ---- 诊断日志 ---- */
        if ((uint32_t)(t - last_report) >= 5000u) {
            last_report = t;
            uint32_t rok = 0, rerr = 0, sok = 0, serr = 0;
            radar_uart_get_stats(&rok, &rerr);
            stm32_uart_get_stats(&sok, &serr);

            wifi_mgr_stats_t ws;
            wifi_mgr_get_stats(&ws);
            mqtt_conn_stats_t ms;
            mqtt_conn_get_stats(&s_mqtt, &ms);
            uplink_stats_t us;
            uplink_get_stats(&s_uplink, &us);

            ESP_LOGI(TAG, "cfg=%s radar(ok=%u err=%u) stm32(ok=%u err=%u link=%d) "
                          "wifi=%d(%d) mqtt=%d pub=%u/%u cache=%u(%s) up(live=%u cached=%u replayed=%u)",
                     rcfg_state_name(s_cfg.state), (unsigned)rok, (unsigned)rerr,
                     (unsigned)sok, (unsigned)serr, (int)s_app.link_ok,
                     (int)wifi_mgr_state(), (int)ws.last_rssi,
                     (int)mqtt_conn_is_connected(&s_mqtt),
                     (unsigned)ms.pubs_ok, (unsigned)ms.pubs_fail,
                     (unsigned)(s_cache_ok ? cache_count(&s_cache) : 0u),
                     s_cache_ok ? "lfs" : "off",
                     (unsigned)us.sent_live, (unsigned)us.cached,
                     (unsigned)us.replayed);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
