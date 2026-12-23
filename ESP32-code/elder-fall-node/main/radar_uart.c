#include "radar_uart.h"
#include "ld6002c_tf.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

static const char *TAG = "radar_uart";

/* 事件队列深度：一次 UART_DATA 事件最多带一个 FIFO 批次，
 * 115200 波特率下约 11.5 kB/s，20 深度足够吸收调度抖动。 */
#define RADAR_UART_EVT_QUEUE 20
/* RX 2048 > 单帧上限 1033：点云（0x0A08，开 Userlog 后才有）可能一次铺满
 * 一整帧再触发一次事件，缓冲必须能装下完整最大帧，否则 BUFFER_FULL 丢字节。 */
#define RADAR_UART_RX_BUF 2048
#define RADAR_UART_TX_BUF 1024
/* 栈 4 KB：tf_feed 的 HEAD_CKSUM 重同步回吐是浅层递归（≤7 层、每层很小），
 * 4 KB 覆盖递归 + 局部 chunk[256] 绰绰有余；优先级 10 高于主循环，
 * 保证雷达帧一到就解析，is_fall 边沿尽快置 dirty（README §0x01 转发一节）。 */
#define RADAR_UART_TASK_STACK 4096
#define RADAR_UART_TASK_PRIO 10

static tf_decoder_t s_dec;
static radar_frame_cb_t s_cb;
static void *s_cb_user;
static QueueHandle_t s_evt_queue;
static SemaphoreHandle_t s_tx_lock;
static volatile uint32_t s_last_frame_ms;

esp_err_t radar_uart_init(radar_frame_cb_t cb, void *user)
{
    esp_err_t err;

    s_cb = cb;
    s_cb_user = user;
    s_last_frame_ms = 0;
    tf_decoder_init(&s_dec);

    s_tx_lock = xSemaphoreCreateMutex();
    if (s_tx_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    const uart_config_t cfg = {
        .baud_rate = RADAR_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    /* 驱动安装参数：RX/TX 各留 1024 环形缓冲，事件队列 20 深。 */
    err = uart_driver_install(RADAR_UART_PORT, RADAR_UART_RX_BUF, RADAR_UART_TX_BUF,
                              RADAR_UART_EVT_QUEUE, &s_evt_queue, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install 失败: %s", esp_err_to_name(err));
        return err;
    }

    err = uart_param_config(RADAR_UART_PORT, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config 失败: %s", esp_err_to_name(err));
        return err;
    }

    /* 不做流控（A2 §9：无流控），RTS/CTS 置 -1。 */
    err = uart_set_pin(RADAR_UART_PORT, RADAR_UART_TX_GPIO, RADAR_UART_RX_GPIO,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin 失败: %s", esp_err_to_name(err));
        return err;
    }

    /* TX2 是雷达的硬线跌倒输出，配置成输入。
     * 下拉使能：雷达未上电/线缆脱落时读到确定低电平（非跌倒），避免浮空
     * 输入随机翻转制造假「TX2=跌倒」（A2 §8：跌倒=高电平）。 */
    {
        const gpio_config_t io = {
            .pin_bit_mask = (1ULL << RADAR_UART_TX2_GPIO),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        err = gpio_config(&io);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "TX2(GPIO%d) 配置失败: %s，硬线兜底不可用",
                     RADAR_UART_TX2_GPIO, esp_err_to_name(err));
        }
    }

    ESP_LOGI(TAG, "UART%d 就绪: %d bps 8N1 无流控, TX=GPIO%d RX=GPIO%d, TX2=GPIO%d",
             RADAR_UART_PORT, RADAR_UART_BAUD, RADAR_UART_TX_GPIO, RADAR_UART_RX_GPIO,
             RADAR_UART_TX2_GPIO);
    return ESP_OK;
}

esp_err_t radar_uart_send(const uint8_t *buf, uint32_t len)
{
    if ((buf == NULL) || (len == 0u)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_tx_lock == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(s_tx_lock, pdMS_TO_TICKS(1000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    int written = uart_write_bytes(RADAR_UART_PORT, (const char *)buf, (size_t)len);
    xSemaphoreGive(s_tx_lock);
    if (written != (int)len) {
        ESP_LOGW(TAG, "UART 写入不足: 期望 %u 实写 %d", (unsigned)len, written);
        return ESP_FAIL;
    }
    return ESP_OK;
}

bool radar_uart_tx2_is_fall(void)
{
    return gpio_get_level((gpio_num_t)RADAR_UART_TX2_GPIO) != 0;
}

void radar_uart_get_stats(uint32_t *frames_ok, uint32_t *frames_err)
{
    if (frames_ok != NULL) {
        *frames_ok = s_dec.frames_ok;
    }
    if (frames_err != NULL) {
        *frames_err = s_dec.frames_err;
    }
}

uint32_t radar_uart_last_frame_ms(void)
{
    return s_last_frame_ms;
}

/**
 * 雷达接收任务。
 *
 * 关键点：UART 事件只告诉我们「有数据」，真正的字节必须自己从 FIFO 读出来。
 * 一次事件可能带几百字节，必须循环读空，否则 FIFO 溢出会丢帧——
 * 而 TF 帧一旦丢字节，头部校验就会失败，整段重同步开销很大。
 */
void radar_uart_rx_task(void *arg)
{
    (void)arg;
    uint8_t chunk[256];

    for (;;) {
        uart_event_t evt;
        if (xQueueReceive(s_evt_queue, &evt, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        if (evt.type == UART_DATA) {
            size_t remaining = evt.size;
            while (remaining > 0u) {
                size_t want = (remaining < sizeof(chunk)) ? remaining : sizeof(chunk);
                int got = uart_read_bytes(RADAR_UART_PORT, chunk, want, pdMS_TO_TICKS(50));
                if (got <= 0) {
                    break;
                }
                remaining = (got >= (int)want) ? (remaining - want) : 0u;
                for (int i = 0; i < got; i++) {
                    tf_frame_t fr;
                    tf_status_t st = TF_OK;
                    tf_byte_result_t r = tf_feed(&s_dec, chunk[i], &fr, &st);
                    if (r == TF_BYTE_FRAME) {
                        s_last_frame_ms = (uint32_t)(esp_timer_get_time() / 1000);
                        if (s_cb != NULL) {
                            s_cb(&fr, s_cb_user);
                        }
                    } else if (r == TF_BYTE_ERROR) {
                        /* 校验失败会走到这里；解码器内部已完成重同步，
                         * 这里只累计统计，不打断接收。 */
                        if (st == TF_ERR_TOO_LONG) {
                            ESP_LOGW(TAG, "LEN 越界，已丢弃");
                        }
                    }
                }
            }
        } else if (evt.type == UART_FIFO_OVF || evt.type == UART_BUFFER_FULL) {
            /* 硬件 FIFO 或环形缓冲溢出：已丢字节，必须清空重建同步 */
            ESP_LOGW(TAG, "UART 溢出(%s)，清空缓冲重新同步",
                     (evt.type == UART_FIFO_OVF) ? "FIFO_OVF" : "BUFFER_FULL");
            uart_flush_input(RADAR_UART_PORT);
            tf_decoder_init(&s_dec);
        } else if (evt.type == UART_PARITY_ERR || evt.type == UART_FRAME_ERR) {
            ESP_LOGW(TAG, "UART 帧/校验错误，丢弃该段");
            tf_decoder_init(&s_dec);
        }
    }
}

esp_err_t radar_uart_start_task(void)
{
    if (s_evt_queue == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    BaseType_t ok = xTaskCreate(radar_uart_rx_task, "radar_rx", RADAR_UART_TASK_STACK,
                                NULL, RADAR_UART_TASK_PRIO, NULL);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}
