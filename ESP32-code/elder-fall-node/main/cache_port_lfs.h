/**
 * cache_port_lfs —— 把 cache_store 的 4 个抽象端口接到 LittleFS 上的一个文件
 *
 * 为什么单独一层：cache_store 的全部逻辑（500 条上限、溢出、掉电截断、重同步）
 * 都在主机上跑单测，不碰文件系统。这一层只负责 read/write/truncate/size，
 * 出错就把 false 交回去，不做任何业务判断。
 *
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §6（本地缓存 500 条、掉电不丢）
 */
#ifndef CACHE_PORT_LFS_H
#define CACHE_PORT_LFS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "cache_store.h"

/** 缓存文件路径（LittleFS 挂载点内的相对路径）*/
#define CACHE_LFS_MOUNT_POINT "/littlefs"
#define CACHE_LFS_FILE        CACHE_LFS_MOUNT_POINT "/events.log"

/** 端口上下文：持有打开的文件句柄 */
typedef struct {
    void *file;          /* FILE *，用 void * 避免头文件泄漏 stdio */
    bool  mounted;
} cache_lfs_t;

/**
 * 挂载 LittleFS 并把端口接到 events.log。
 *
 * 首次启动时分区是空白（不是有效 littlefs 镜像），esp_littlefs 挂载会失败；
 * 这里按 esp_littlefs 的标准做法：挂载失败且分区为空 → 格式化一次再挂载。
 *
 * @return true 成功；false 失败（调用方应降级为「不缓存」但仍允许上报）
 */
bool cache_lfs_init(cache_lfs_t *lfs);

/** 取出可传给 cache_open() 的端口。必须先 cache_lfs_init 成功。*/
cache_port_t cache_lfs_port(cache_lfs_t *lfs);

/** 关闭文件并卸载。 */
void cache_lfs_deinit(cache_lfs_t *lfs);

/** 剩余可用空间（字节），用于 cache_should_compact 之外的容量诊断。*/
uint32_t cache_lfs_free_bytes(cache_lfs_t *lfs);

#endif /* CACHE_PORT_LFS_H */
