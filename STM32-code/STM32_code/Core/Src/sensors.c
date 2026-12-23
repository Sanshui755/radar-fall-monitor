/**
  * sensors.c —— 传感器采样实现
  *
  * @module 运行上下文：sensors_poll() 在 1 ms 主循环第 1 步调用（非阻塞，
  *   只读 DMA 循环快照 + 做回差判定）；sensors_init() 在 app_init() 调用一次。
  *
  * @warning ADC DMA 的缓冲必须是 16 位元素，且启动 DMA 时 Length 按「转换次数」传（README §3.9）。
  * HAL_ADC_Start_DMA 把 Length 原样交给 DMA 的 CNDTR（stm32f1xx_hal_dma.c 里
  * hdma->Instance->CNDTR = DataLength，不按数据宽度换算），而 MSIZE/PSIZE 已由
  * adc.c 配成 HALFWORD，所以 3 次转换只写 3 个半字 = 6 字节。若缓冲声明成
  * uint32_t[3]，rank2 会落在 s_dma[0] 高半字（被掩码丢掉）、rank3 落在 s_dma[1]
  * 低半字，于是 MQ-4 读到的是 V5 母线、V5 恒 0 —— 数值看似合理却整体错位，
  * 编译器与单测都发现不了（这正是 §3.12「接线缺口」之一）。
  * 正确写法：uint16_t[3] + 启动时强转成 HAL 形参要求的 uint32_t*。
  * 教训：注释里「HAL 会替我做某种换算」这类断言必须回到 HAL 源码逐层验证
  * （HAL_ADC_Start_DMA → HAL_DMA_Start_IT → DMA_SetConfig → CNDTR）。
  */
#include "sensors.h"

#include "app_config.h"
#include "board.h"
#include "main.h"

extern ADC_HandleTypeDef hadc1;

static uint16_t s_dma[APP_ADC_BUF_LEN];
static sensor_mq_t s_mq2;
static sensor_mq_t s_mq4;
static bool s_v5;
static uint32_t s_boot_ms;

static uint16_t clamp12(uint32_t v)
{
    if (v > APP_ADC_FULL_SCALE) {
        return (uint16_t)APP_ADC_FULL_SCALE;
    }
    return (uint16_t)v;
}

/** @brief 带回差的越限判定：raw 高于阈值置位，低于 阈值-回差 清位，中间保持。
 *  @note   没有回差的话，读数在阈值附近抖动会让 over 标志每拍翻转，
 *          0x03 帧与告警都会被刷爆。*/
static void apply_hyst(sensor_mq_t *m, uint16_t raw, uint16_t on_th, uint16_t hyst)
{
    m->raw = raw;
    if (raw >= on_th) {
        m->over = true;
    } else if (raw + hyst <= on_th) {
        m->over = false;
    }
}

/** @brief 初始化并启动 ADC 循环 DMA。
 *  @param now_ms 上电毫秒时刻，作为 MQ 加热稳定期（APP_MQ_WARMUP_MS）的起点。*/
void sensors_init(uint32_t now_ms)
{
    s_boot_ms = now_ms;
    s_mq2.raw = 0u;
    s_mq2.over = false;
    s_mq4.raw = 0u;
    s_mq4.over = false;
    s_v5 = false;

    /* 启动循环 DMA：失败常见原因是 DMA/ADC 初始化顺序错了 */
    if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(uintptr_t)s_dma, APP_ADC_BUF_LEN) != HAL_OK) {
        /* 不在这里死循环：让上电自检日志把错误暴露出来 */
    }
}

/** @brief 每拍采样：读 DMA 快照 → 回差判定 → 5 V 母线判存 → 加热期屏蔽。
 *  @param now_ms 当前毫秒时刻（当前未用于判定，保留给未来的时间相关判据）。*/
void sensors_poll(uint32_t now_ms)
{
    (void)now_ms;
    uint16_t raw2 = clamp12(s_dma[APP_ADC_IDX_MQ2]);
    uint16_t raw4 = clamp12(s_dma[APP_ADC_IDX_MQ4]);
    uint16_t raw5 = clamp12(s_dma[APP_ADC_IDX_V5]);

    apply_hyst(&s_mq2, raw2, (uint16_t)APP_MQ_OVER_RAW, (uint16_t)APP_MQ_CLEAR_HYST_RAW);
    apply_hyst(&s_mq4, raw4, (uint16_t)APP_MQ_OVER_RAW, (uint16_t)APP_MQ_CLEAR_HYST_RAW);

    if (raw5 >= APP_V5_PRESENT_RAW) {
        s_v5 = true;
    } else if ((uint32_t)raw5 + APP_V5_HYSTERESIS_RAW <= APP_V5_PRESENT_RAW) {
        s_v5 = false;
    }

    /* 稳定期内一律不上报越限（传感器加热丝未稳，读数无意义）*/
    if (!sensors_warm()) {
        s_mq2.over = false;
        s_mq4.over = false;
    }
}

/** @brief MQ-2 最新读数快照（raw 12 位 ADC 值 + over 越限标志，带回差）。 */
const sensor_mq_t *sensors_mq2(void)
{
    return &s_mq2;
}

/** @brief MQ-4 最新读数快照（同上）。 */
const sensor_mq_t *sensors_mq4(void)
{
    return &s_mq4;
}

/** @brief 5 V 母线是否存在（PA4 = 5V/2 分压，带回差）；供 OLED 诊断显示。 */
bool sensors_v5_present(void)
{
    return s_v5;
}

/** @brief MQ 加热稳定期是否已过（上电 APP_MQ_WARMUP_MS 内读数无意义，不报越限）。 */
bool sensors_warm(void)
{
    return (uint32_t)(board_millis() - s_boot_ms) >= APP_MQ_WARMUP_MS;
}

/** @brief PIR 是否检测到活动（透传 board_pir_active，供组 sm_in_t 用）。 */
bool sensors_pir_active(void)
{
    return board_pir_active();
}

/** @brief 雷达 TX2 硬线电平（透传 board_radar_tx2）。 */
bool sensors_radar_tx2(void)
{
    return board_radar_tx2();
}
