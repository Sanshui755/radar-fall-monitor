/**
  * sensors.h —— 传感器采样：ADC(DMA) 原始值、PIR 电平、雷达 TX2 电平
  *
  * ADC1 三通道由 DMA 循环搬运（CubeMX 已配 ScanConv + Continuous + Circular），
  * 业务层只需要启动一次，之后随时读最新快照。
  * 阈值判定的回差（迟滞）也在这里做，避免在判定状态机里散落阈值比较。
  */
#ifndef SENSORS_H
#define SENSORS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t raw;   /**< 12 bit ADC 原始值 */
    bool over;      /**< 是否越过相对阈值（带回差）*/
} sensor_mq_t;

/** 启动 ADC DMA。**必须在 MX_ADC1_Init / MX_DMA_Init 之后调用**。*/
void sensors_init(uint32_t now_ms);

/** 主循环里周期性调用：刷新快照并做回差判定。*/
void sensors_poll(uint32_t now_ms);

const sensor_mq_t *sensors_mq2(void);
const sensor_mq_t *sensors_mq4(void);

/** 5 V 母线是否在位（PA4 经 1/2 分压），用于判断 MQ 模块有没有供电。*/
bool sensors_v5_present(void);

/** 传感器加热稳定期是否已过（稳定期内的越限不上报，避免上电就报警）。*/
bool sensors_warm(void);

/** PIR / TX2 直读（走 board 层的引脚封装）。*/
bool sensors_pir_active(void);
bool sensors_radar_tx2(void);

#endif /* SENSORS_H */
