/**
 * event_id 的 NVS 持久化端口（链路 C，§4.1 / §6）
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §4.1 / §6
 *   event_id = {device_id}-{8 位十进制}，**单调递增且掉电保持**
 *
 * 为什么单独一层：
 *   event_id.c 只依赖 event_id_port_t 的 load/save 两个函数，
 *   因此「号段预占、跨段落盘、重启不回退」全部能在主机上单测。
 *   这一层只把 load/save 接到 NVS，不做任何业务判断。
 *
 * 存的是**号段上界（reserved）**而不是当前号：
 *   重启后从 reserved 继续，跳号但不回退。协议只要求单调递增，
 *   后端按 event_id 幂等去重，跳号不影响正确性。
 */
#ifndef EVID_NVS_H
#define EVID_NVS_H

#include <stdbool.h>
#include <stdint.h>

#include "event_id.h"

/** NVS 命名空间与键名。改这两个值会让老设备丢失已有编号，不要随意改。*/
#define EVID_NVS_NAMESPACE "elder"
#define EVID_NVS_KEY       "evid_hi"

/** 端口上下文。handle 是 nvs_handle_t，用 void* 避免头文件泄漏 nvs。*/
typedef struct {
    void *handle;
    bool  opened;
} evid_nvs_t;

/**
 * 打开 NVS 命名空间。
 *
 * 注意：nvs_flash_init() 由调用方（main.c）负责，本函数只做 nvs_open。
 *
 * @return true 成功；false 失败（调用方应降级：编号从 1 开始，掉电会回退）
 */
bool evid_nvs_init(evid_nvs_t *n);

/** 取出可交给 event_id_init() 的端口。必须先 evid_nvs_init 成功。*/
void evid_nvs_port(evid_nvs_t *n, event_id_port_t *out);

/** 关闭命名空间。*/
void evid_nvs_deinit(evid_nvs_t *n);

#endif /* EVID_NVS_H */
