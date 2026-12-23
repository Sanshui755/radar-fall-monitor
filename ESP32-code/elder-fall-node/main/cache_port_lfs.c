/**
 * cache_port_lfs 实现
 * 真源：docs/通信协议_内部帧与MQTT主题表.md §6
 */
#include "cache_port_lfs.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>   /* ftruncate / fileno */

#include "esp_littlefs.h"
#include "esp_log.h"

static const char *TAG = "cache_lfs";

/* ---------- 端口实现 ---------- */

static uint32_t port_size(void *ctx)
{
    cache_lfs_t *l = (cache_lfs_t *)ctx;
    FILE *f = (FILE *)l->file;
    if (f == NULL) {
        return 0u;
    }
    long cur = ftell(f);
    if (cur < 0) {
        return 0u;
    }
    if (fseek(f, 0, SEEK_END) != 0) {
        return 0u;
    }
    long end = ftell(f);
    if (fseek(f, cur, SEEK_SET) != 0) {
        return 0u;
    }
    return (end < 0) ? 0u : (uint32_t)end;
}

/* read 端口返回「实际读到的字节数」（cache_store.h 约定），不是 bool：
 * 短读时调用方会据此判定记录不完整。 */
static uint32_t port_read(void *ctx, uint32_t off, void *buf, uint32_t n)
{
    cache_lfs_t *l = (cache_lfs_t *)ctx;
    FILE *f = (FILE *)l->file;
    if (f == NULL || buf == NULL) {
        return 0u;
    }
    if (fseek(f, (long)off, SEEK_SET) != 0) {
        return 0u;
    }
    size_t got = fread(buf, 1u, (size_t)n, f);
    return (uint32_t)got;
}

static bool port_write(void *ctx, uint32_t off, const void *buf, uint32_t n)
{
    cache_lfs_t *l = (cache_lfs_t *)ctx;
    FILE *f = (FILE *)l->file;
    if (f == NULL || (buf == NULL && n > 0u)) {
        return false;
    }
    if (fseek(f, (long)off, SEEK_SET) != 0) {
        return false;
    }
    size_t put = fwrite(buf, 1u, (size_t)n, f);
    if (put != (size_t)n) {
        return false;
    }
    /* 掉电一致性：追加的记录必须落盘后才认为成功，
     * 否则掉电会留下「文件长度够了但内容是旧数据」的半条记录。 */
    if (fflush(f) != 0) {
        return false;
    }
    return true;
}

static bool port_truncate(void *ctx, uint32_t size)
{
    cache_lfs_t *l = (cache_lfs_t *)ctx;
    FILE *f = (FILE *)l->file;
    if (f == NULL) {
        return false;
    }
    /* esp_littlefs 的 VFS 注册了 ftruncate_p（底层 lfs_file_truncate），
     * 所以直接截断即可。不要用「读全量到缓冲再以 w 重写」的做法：
     * 缓存文件最大 500 × 538 B ≈ 269 KB，任何固定栈缓冲都会被撑爆，
     * 而堆缓冲在压缩时正是内存最紧张的时刻。 */
    if (fflush(f) != 0) {
        return false;
    }
    if (ftruncate(fileno(f), (off_t)size) != 0) {
        return false;
    }
    /* 截断后文件位置可能越过新末尾，归位避免后续 fseek 偏移异常 */
    if (fseek(f, 0, SEEK_SET) != 0) {
        return false;
    }
    return true;
}

/* ---------- 挂载 ---------- */

static bool mount_or_format(void)
{
    esp_vfs_littlefs_conf_t conf = {
        .base_path = CACHE_LFS_MOUNT_POINT,
        .partition_label = "littlefs",
        .format_if_mount_failed = true,   /* 空白分区首次启动必须格式化 */
        .dont_mount = false,
        .read_only = false,
    };
    esp_err_t err = esp_vfs_littlefs_register(&conf);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "littlefs 挂载失败: %s", esp_err_to_name(err));
        return false;
    }
    size_t total = 0u;
    size_t used = 0u;
    if (esp_littlefs_info(conf.partition_label, &total, &used) == ESP_OK) {
        ESP_LOGI(TAG, "littlefs 已挂载: 总 %u B, 已用 %u B", (unsigned)total, (unsigned)used);
    }
    return true;
}

bool cache_lfs_init(cache_lfs_t *lfs)
{
    if (lfs == NULL) {
        return false;
    }
    memset(lfs, 0, sizeof(*lfs));
    if (!mount_or_format()) {
        return false;
    }
    lfs->mounted = true;
    FILE *f = fopen(CACHE_LFS_FILE, "r+b");
    if (f == NULL) {
        f = fopen(CACHE_LFS_FILE, "w+b");
    }
    if (f == NULL) {
        ESP_LOGE(TAG, "打不开缓存文件 %s", CACHE_LFS_FILE);
        return false;
    }
    lfs->file = f;
    return true;
}

cache_port_t cache_lfs_port(cache_lfs_t *lfs)
{
    cache_port_t p;
    p.ctx = lfs;
    p.read = port_read;
    p.write = port_write;
    p.truncate = port_truncate;
    p.size = port_size;
    return p;
}

void cache_lfs_deinit(cache_lfs_t *lfs)
{
    if (lfs == NULL) {
        return;
    }
    if (lfs->file != NULL) {
        fclose((FILE *)lfs->file);
        lfs->file = NULL;
    }
    if (lfs->mounted) {
        esp_vfs_littlefs_unregister("littlefs");
        lfs->mounted = false;
    }
}

uint32_t cache_lfs_free_bytes(cache_lfs_t *lfs)
{
    if (lfs == NULL || !lfs->mounted) {
        return 0u;
    }
    size_t total = 0u;
    size_t used = 0u;
    if (esp_littlefs_info("littlefs", &total, &used) != ESP_OK) {
        return 0u;
    }
    return (used >= total) ? 0u : (uint32_t)(total - used);
}
