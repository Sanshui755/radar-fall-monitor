/**
 * 链路 B：STM32 <-> ESP32 的 UART 驱动实现
 *
 * 与 radar_uart.c 同一套结构：事件队列 + 独立接收任务，
 * 不用阻塞读，避免饿死 MQTT/主循环。
 */

#include "stm32_uart.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "stm32-link";

/* 内部帧负载最长 256 B、整帧 270 B，128 B 分块足够小且栈友好；
 * 事件队列 20 深：115200 bps ≈ 11.5 kB/s，链路 B 帧短（最长 270 B），
 * 20 深能吸收主循环偶发的调度抖动。栈 4 KB 覆盖 sl_feed + 回吐 pump
 * （迭代非递归，A1 §7.1②）+ 回调 on_stm32_frame（会在里面直接发 0x12）。
 * 优先级 9：略低于 radar_rx(10)，但必须高于主循环——0x12 确认要在
 * 接收任务里当场发出，STM32 只等 200 ms（README §链路 B 确认机制、A1 §7.1①）。 */
#define RX_CHUNK 128
#define EVT_QUEUE_LEN 20
#define RX_TASK_STACK 4096

static QueueHandle_t s_evt_queue;
static SemaphoreHandle_t s_tx_lock;
static sl_decoder_t s_dec;
static stm32_frame_cb_t s_cb;
static void *s_cb_user;
static volatile uint32_t s_last_frame_ms;
static volatile bool s_ever_got_frame;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static void rx_task(void *arg)
{
    (void)arg;
    uint8_t chunk[RX_CHUNK];

    for (;;) {
        uart_event_t evt;
        if (xQueueReceive(s_evt_queue, &evt, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        if (evt.type == UART_DATA) {
            /* 读空 FIFO，逐字节喂状态机。
             * t 只在每块开头取一次：同一批字节共用时间戳足够（帧间分辨率
             * 10 ms 级），避免每字节调 esp_timer_get_time 的开销。 */
            for (;;) {
                int n = uart_read_bytes(STM32_UART_PORT, chunk, sizeof(chunk), 0);
                if (n <= 0) {
                    break;
                }
                uint32_t t = now_ms();
                for (int i = 0; i < n; i++) {
                    sl_frame_t fr;
                    sl_status_t st = SL_OK;
                    memset(&fr, 0, sizeof(fr));
                    if (sl_feed(&s_dec, chunk[i], t, &fr, &st) == SL_BYTE_FRAME) {
                        s_last_frame_ms = t;
                        s_ever_got_frame = true;
                        if (s_cb != NULL) {
                            s_cb(&fr, s_cb_user);
                        }
                    }
                }

                /* 把重同步回吐的字节跑完：CRC 失败回吐的字节里可能藏着
                 * 紧随其后的真帧头，不跑完就会永久错位（A1 §7.1②）。
                 * 从回吐里解出的帧与正常路径完全同权：同样刷新静默时钟
                 * 并进回调（里面会回 0x12，重发的 0x10 同样需要确认）。 */
                while (sl_replay_pending(&s_dec)) {
                    sl_frame_t fr;
                    memset(&fr, 0, sizeof(fr));
                    if (sl_replay_pump(&s_dec, t, &fr) > 0u) {
                        s_last_frame_ms = t;
                        s_ever_got_frame = true;
                        if (s_cb != NULL) {
                            s_cb(&fr, s_cb_user);
                        }
                    }
                }
            }
        } else if (evt.type == UART_FIFO_OVF || evt.type == UART_BUFFER_FULL) {
            ESP_LOGW(TAG, "UART 溢出，重建帧同步");
            uart_flush_input(STM32_UART_PORT);
            sl_decoder_reset_state(&s_dec);
        } else if (evt.type == UART_PARITY_ERR || evt.type == UART_FRAME_ERR) {
            ESP_LOGW(TAG, "UART 帧错误，丢弃该段");
            sl_decoder_reset_state(&s_dec);
        }
    }
}

esp_err_t stm32_uart_init(stm32_frame_cb_t cb, void *user)
{
    s_cb = cb;
    s_cb_user = user;
    s_last_frame_ms = now_ms();
    s_ever_got_frame = false;
    sl_decoder_init(&s_dec);

    const uart_config_t cfg = {
        .baud_rate = STM32_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_RETURN_ON_ERROR(uart_driver_install(STM32_UART_PORT, RX_CHUNK * 4, 0,
                                            EVT_QUEUE_LEN, &s_evt_queue, 0),
                        TAG, "install");
    ESP_RETURN_ON_ERROR(uart_param_config(STM32_UART_PORT, &cfg), TAG, "param");
    ESP_RETURN_ON_ERROR(uart_set_pin(STM32_UART_PORT, STM32_UART_TX_GPIO,
                                     STM32_UART_RX_GPIO,
                                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE),
                        TAG, "pin");

    s_tx_lock = xSemaphoreCreateMutex();
    if (s_tx_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(rx_task, "stm32_rx", RX_TASK_STACK, NULL, 9, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "UART%d 就绪 TX=GPIO%d RX=GPIO%d %d 8N1",
             STM32_UART_PORT, STM32_UART_TX_GPIO, STM32_UART_RX_GPIO, STM32_UART_BAUD);
    return ESP_OK;
}

esp_err_t stm32_uart_send(const uint8_t *buf, size_t len)
{
    if (buf == NULL || len == 0u || s_tx_lock == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xSemaphoreTake(s_tx_lock, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    int n = uart_write_bytes(STM32_UART_PORT, buf, len);
    (void)xSemaphoreGive(s_tx_lock);
    return (n == (int)len) ? ESP_OK : ESP_FAIL;
}

void stm32_uart_get_stats(uint32_t *frames_ok, uint32_t *frames_err)
{
    if (frames_ok != NULL) {
        *frames_ok = s_dec.frames_ok;
    }
    if (frames_err != NULL) {
        *frames_err = s_dec.frames_err;
    }
}

uint32_t stm32_uart_silence_ms(void)
{
    /*
     * s_last_frame_ms 初值为 0，所以「从未收到过帧」时这里返回的是开机至今，
     * 上层用 > SL_LINK_SILENCE_MS 判断即可同时覆盖「从未连通」与「后来断了」，
     * 不需要额外分支。s_ever_got_frame 只用于诊断日志。
     */
    return now_ms() - s_last_frame_ms;
}
