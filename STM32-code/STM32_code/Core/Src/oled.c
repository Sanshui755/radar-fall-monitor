/**
  * oled.c —— SSD1306 状态显示实现
  *
  * @module 运行上下文：全部函数只在 1 ms 主循环调用（oled.c 不进中断）。
 *   oled_poll 是唯一的刷新入口：限频 APP_OLED_REFRESH_MS=200ms 重组文本、
 *   行比较得脏页、每次最多刷 OLED_PAGES_PER_POLL=2 页（README §3.8 的
 *   「限频 + 分页 + 失败停试」三件套，防止 I2C 卡死拖垮 1 ms 节拍）。
 *
 * 设计取舍见 oled.h 头注释。这里补充两点实现细节：
  *   1) 文本按「行」映射到「页」：一行 8 像素高 = SSD1306 的一页，
  *      所以只要比较文本行就能得到脏页，不必逐字节比对 1024 B。
  *   2) 字体是 5x7 点阵装在 6 像素宽的格子里（第 6 列留作字间距），
  *      只收录 0x20..0x5F 共 64 个字形；小写字母按大写显示，
  *      更省 RAM 也更适合 21 字符/行的窄屏。
  */
#include "oled.h"

#include <stdio.h>
#include <string.h>

#include "app_config.h"
#include "i2c.h"

extern I2C_HandleTypeDef hi2c1;

/* 注意：宏名不能叫 OLED_H —— 那会和 oled.h 的 include guard
 * (#ifndef OLED_H) 撞名：先 include oled.h 时宏已被定义，本文件再
 * #define OLED_H 就变成"重定义"，反过来还会把声明整体挡掉。
 * 编译器只报一条 "OLED_H redefined" 警告，头文件里的圆弧声明静默消失。*/
#define OLED_SCR_W 128u
#define OLED_SCR_H 64u
#define OLED_PAGES (OLED_SCR_H / 8u)   /* 8 页 */
#define OLED_COLS_PER_CHAR 6u
#define OLED_LINE_CHARS 21u        /* 128 / 6 = 21 字符 */
#define OLED_LINE_MAX 24u          /* 含结尾 0，留余量 */
#define OLED_MAX_ERR 3u            /* 连续失败多少次后停试 */
#define OLED_RETRY_MS 30000u       /* 停试后多久重试一次 */
#define OLED_PAGES_PER_POLL 2u     /* 单次 poll 最多刷几页，限制阻塞时间 */

/* 0x20..0x5F 的 5x7 点阵，每字 6 列（第 6 列恒 0 做字间距），列内 bit0 在最上 */
static const uint8_t s_font[64][6] = {
    {0x00, 0x00, 0x00, 0x00, 0x00, 0x00}, /* space */
    {0x00, 0x00, 0x5F, 0x00, 0x00, 0x00}, /* ! */
    {0x03, 0x00, 0x03, 0x00, 0x00, 0x00}, /* " */
    {0x7F, 0x14, 0x7F, 0x14, 0x14, 0x00}, /* # */
    {0x24, 0x20, 0x6F, 0x1A, 0x02, 0x00}, /* $ */
    {0x43, 0x33, 0x08, 0x66, 0x61, 0x00}, /* % */
    {0x36, 0x09, 0x55, 0x62, 0x10, 0x00}, /* & */
    {0x00, 0x00, 0x03, 0x00, 0x00, 0x00}, /* ' */
    {0x00, 0x1C, 0x22, 0x41, 0x00, 0x00}, /* ( */
    {0x00, 0x00, 0x41, 0x22, 0x1C, 0x00}, /* ) */
    {0x14, 0x08, 0x3E, 0x08, 0x14, 0x00}, /* * */
    {0x08, 0x08, 0x3E, 0x08, 0x08, 0x00}, /* + */
    {0x00, 0x40, 0x30, 0x10, 0x00, 0x00}, /* , */
    {0x08, 0x08, 0x08, 0x08, 0x08, 0x00}, /* - */
    {0x00, 0x00, 0x60, 0x60, 0x00, 0x00}, /* . */
    {0x40, 0x30, 0x08, 0x06, 0x01, 0x00}, /* / */
    {0x3E, 0x51, 0x49, 0x45, 0x3E, 0x00}, /* 0 */
    {0x00, 0x42, 0x7F, 0x40, 0x00, 0x00}, /* 1 */
    {0x42, 0x61, 0x51, 0x49, 0x46, 0x00}, /* 2 */
    {0x21, 0x41, 0x45, 0x4B, 0x31, 0x00}, /* 3 */
    {0x18, 0x14, 0x12, 0x7F, 0x10, 0x00}, /* 4 */
    {0x27, 0x45, 0x45, 0x45, 0x39, 0x00}, /* 5 */
    {0x3C, 0x4A, 0x49, 0x49, 0x30, 0x00}, /* 6 */
    {0x01, 0x71, 0x09, 0x05, 0x03, 0x00}, /* 7 */
    {0x36, 0x49, 0x49, 0x49, 0x36, 0x00}, /* 8 */
    {0x06, 0x09, 0x49, 0x69, 0x1E, 0x00}, /* 9 */
    {0x00, 0x00, 0x36, 0x36, 0x00, 0x00}, /* : */
    {0x00, 0x40, 0x36, 0x16, 0x00, 0x00}, /* ; */
    {0x08, 0x14, 0x22, 0x41, 0x00, 0x00}, /* < */
    {0x14, 0x14, 0x14, 0x14, 0x14, 0x00}, /* = */
    {0x00, 0x41, 0x22, 0x14, 0x08, 0x00}, /* > */
    {0x02, 0x01, 0x51, 0x09, 0x06, 0x00}, /* ? */
    {0x32, 0x49, 0x79, 0x41, 0x3E, 0x00}, /* @ */
    {0x7E, 0x09, 0x09, 0x09, 0x7E, 0x00}, /* A */
    {0x7F, 0x49, 0x49, 0x49, 0x36, 0x00}, /* B */
    {0x3E, 0x41, 0x41, 0x41, 0x22, 0x00}, /* C */
    {0x7F, 0x41, 0x41, 0x22, 0x1C, 0x00}, /* D */
    {0x7F, 0x49, 0x49, 0x49, 0x41, 0x00}, /* E */
    {0x7F, 0x09, 0x09, 0x09, 0x01, 0x00}, /* F */
    {0x3E, 0x41, 0x49, 0x49, 0x7A, 0x00}, /* G */
    {0x7F, 0x08, 0x08, 0x08, 0x7F, 0x00}, /* H */
    {0x00, 0x41, 0x7F, 0x41, 0x00, 0x00}, /* I */
    {0x20, 0x40, 0x41, 0x3F, 0x01, 0x00}, /* J */
    {0x7F, 0x08, 0x14, 0x22, 0x41, 0x00}, /* K */
    {0x7F, 0x40, 0x40, 0x40, 0x40, 0x00}, /* L */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F, 0x00}, /* M */
    {0x7F, 0x04, 0x08, 0x10, 0x7F, 0x00}, /* N */
    {0x3E, 0x41, 0x41, 0x41, 0x3E, 0x00}, /* O */
    {0x7F, 0x09, 0x09, 0x09, 0x06, 0x00}, /* P */
    {0x3E, 0x41, 0x51, 0x21, 0x5E, 0x00}, /* Q */
    {0x7F, 0x09, 0x19, 0x29, 0x46, 0x00}, /* R */
    {0x46, 0x49, 0x49, 0x49, 0x31, 0x00}, /* S */
    {0x01, 0x01, 0x7F, 0x01, 0x01, 0x00}, /* T */
    {0x3F, 0x40, 0x40, 0x40, 0x3F, 0x00}, /* U */
    {0x1F, 0x20, 0x40, 0x20, 0x1F, 0x00}, /* V */
    {0x7F, 0x20, 0x18, 0x20, 0x7F, 0x00}, /* W */
    {0x63, 0x14, 0x08, 0x14, 0x63, 0x00}, /* X */
    {0x03, 0x04, 0x78, 0x04, 0x03, 0x00}, /* Y */
    {0x61, 0x51, 0x49, 0x45, 0x43, 0x00}, /* Z */
    {0x00, 0x00, 0x7F, 0x41, 0x41, 0x00}, /* [ */
    {0x01, 0x06, 0x08, 0x30, 0x40, 0x00}, /* \ */
    {0x41, 0x41, 0x7F, 0x00, 0x00, 0x00}, /* ] */
    {0x04, 0x02, 0x01, 0x02, 0x04, 0x00}, /* ^ */
    {0x40, 0x40, 0x40, 0x40, 0x40, 0x00}, /* _ */
};

static uint8_t s_fb[OLED_PAGES][OLED_SCR_W];  /* 影子显存 */
static char s_line[OLED_PAGES][OLED_LINE_MAX];
static uint32_t s_last_ms;
static uint32_t s_retry_ms;
static uint8_t s_addr;                    /* 8 位写地址 */
static uint8_t s_dirty;                   /* bit n = 第 n 页脏 */
static uint8_t s_err_streak;
static uint32_t s_errors;
static bool s_ok;

/* ---------------- 小工具 ---------------- */

static void fb_clear_page(uint8_t page)
{
    memset(s_fb[page], 0, OLED_SCR_W);
}

/* 把一行文本画进影子显存的对应页；字符超出 21 列则截断 */
static void render_line(uint8_t page, const char *text)
{
    fb_clear_page(page);

    uint16_t x = 0u;
    for (const char *p = text; (*p != '\0') && (x + OLED_COLS_PER_CHAR <= OLED_SCR_W); p++) {
        unsigned char c = (unsigned char)*p;
        if ((c >= 'a') && (c <= 'z')) {
            c = (unsigned char)(c - 'a' + 'A'); /* 小写按大写显示 */
        }
        uint8_t idx;
        if ((c >= 0x20u) && (c <= 0x5Fu)) {
            idx = (uint8_t)(c - 0x20u);
        } else {
            idx = (uint8_t)('?' - 0x20);
        }
        for (uint8_t col = 0u; col < OLED_COLS_PER_CHAR; col++) {
            /* 点阵的 bit0 在屏幕上方，与 SSD1306 页内 bit0 一致，直接拷贝 */
            s_fb[page][x + col] = s_font[idx][col];
        }
        x = (uint16_t)(x + OLED_COLS_PER_CHAR);
    }
}

/* 写入一段命令（可一次带多条）。失败返回 false。
 * 缓冲 32 B＝1 字节控制字 + 31 字节命令：SSD1306 上电初始化序列一共 26 B，
 * 必须一次送完（0x8D 后跟 0x14 这类多字节对不能跨 I2C 事务拆开）。*/
static bool oled_cmd(const uint8_t *cmd, uint16_t len)
{
    uint8_t buf[32];
    if ((uint32_t)len + 1u > sizeof(buf)) {
        return false;
    }
    buf[0] = 0x00u; /* Co=0, D/C#=0：后面是命令流 */
    memcpy(&buf[1], cmd, len);
    return HAL_I2C_Master_Transmit(&hi2c1, s_addr, buf, (uint16_t)(len + 1u),
                                   APP_OLED_I2C_TIMEOUT_MS) == HAL_OK;
}

/* 探测 0x3C / 0x3D 两个常见地址，返回 8 位写地址；0 表示没有应答 */
static uint8_t oled_probe(void)
{
    static const uint8_t cand[2] = { APP_OLED_ADDR_PRIMARY, APP_OLED_ADDR_ALT };
    for (uint8_t i = 0u; i < 2u; i++) {
        if (HAL_I2C_IsDeviceReady(&hi2c1, cand[i], 2u, APP_OLED_I2C_TIMEOUT_MS) == HAL_OK) {
            return cand[i];
        }
    }
    return 0u;
}

/* I2C 总线卡死后的恢复：复位外设并重新初始化。
 * 只用 CubeMX 生成的 MX_I2C1_Init，避免手写寄存器与生成代码冲突。*/
static void oled_bus_recover(void)
{
    (void)HAL_I2C_DeInit(&hi2c1);
    MX_I2C1_Init();
}

/* 发初始化序列并准备好显存。
 *
 * 刻意**不**在这里整屏清 0：8 页 × (1 控制字 + 128 数据) 在 100 kHz 下
 * 要 90 ms 以上，开机或重试时会把 1 ms 主循环顶住。改成把 8 页全部标脏、
 * 文本行全部作废，让 oled_poll 的分页限幅刷新慢慢擦——每拍最多 2 页。*/
static bool oled_hw_start(void)
{
    static const uint8_t init_seq[] = {
        0xAEu,              /* display off */
        0xD5u, 0x80u,       /* clock div */
        0xA8u, 0x3Fu,       /* multiplex = 63 (64 行) */
        0xD3u, 0x00u,       /* display offset 0 */
        0x40u,              /* start line 0 */
        0x8Du, 0x14u,       /* charge pump on（模块无外部高压必须开）*/
        0x20u, 0x00u,       /* 水平寻址模式 */
        0xA1u,              /* 段重映射：列 127 -> SEG0 */
        0xC8u,              /* COM 反向扫描 */
        0xDAu, 0x12u,       /* COM 引脚配置：128x64 用 0x12 */
        0x81u, 0xCFu,       /* 对比度 */
        0xD9u, 0xF1u,       /* 预充电周期 */
        0xDBu, 0x40u,       /* VCOMH */
        0xA4u,              /* 显示跟随 RAM */
        0xA6u,              /* 正常显示（非反色）*/
        0x2Eu,              /* 停滚动 */
        0xAFu               /* display on */
    };
    if (!oled_cmd(init_seq, (uint16_t)sizeof(init_seq))) {
        return false;
    }
    for (uint8_t page = 0u; page < OLED_PAGES; page++) {
        memset(s_line[page], 0, OLED_LINE_MAX); /* 文本行作废 -> 下一拍必然重画 */
    }
    s_dirty = (uint8_t)((1u << OLED_PAGES) - 1u); /* 8 页全脏，交给分页刷新 */
    return true;
}

/* 刷一页：先设列/页地址，再发 128 B 数据 */
static bool oled_flush_page(uint8_t page)
{
    uint8_t addr_cmd[3] = { 0x21u, 0x00u, (uint8_t)(OLED_SCR_W - 1u) };
    uint8_t page_cmd[3] = { 0x22u, page, page };
    static uint8_t data[OLED_SCR_W + 1u];

    if (!oled_cmd(addr_cmd, 3u)) {
        return false;
    }
    if (!oled_cmd(page_cmd, 3u)) {
        return false;
    }
    data[0] = 0x40u; /* Co=0, D/C#=1：后面是数据流 */
    memcpy(&data[1], s_fb[page], OLED_SCR_W);
    return HAL_I2C_Master_Transmit(&hi2c1, s_addr, data, OLED_SCR_W + 1u,
                                   APP_OLED_I2C_TIMEOUT_MS) == HAL_OK;
}

/* ---------------- 对外接口 ---------------- */

/** @brief 探测 0x3C/0x3D 并发初始化序列；失败安静退出（主循环照跑，
 *         oled_poll 每 30 s 重试，支持屏后上电/热插）。*/
void oled_init(void)
{
    s_ok = false;
    s_addr = 0u;
    s_dirty = 0u;
    s_err_streak = 0u;
    s_errors = 0u;
    s_last_ms = 0u;
    s_retry_ms = 0u;
    memset(s_line, 0, sizeof(s_line));
    for (uint8_t page = 0u; page < OLED_PAGES; page++) {
        fb_clear_page(page);
    }

    s_addr = oled_probe();
    if (s_addr == 0u) {
        s_errors++;
        return; /* 没插屏 / 地址不对 / 没上拉：安静退出，主循环照跑 */
    }
    if (!oled_hw_start()) {
        s_errors++;
        oled_bus_recover();
        s_addr = 0u; /* 回到「未就绪」态，让 oled_poll 的重试路径接手 */
        return;
    }
    s_ok = true;
}

/** @brief 屏当前是否可用（供 [stat] 日志与 ESP32 侧诊断帧用）。 */
bool oled_ok(void)
{
    return s_ok;
}

/** @brief 累计 I2C 失败次数（探测失败 + 刷页失败，[stat] 诊断用）。 */
uint32_t oled_errors(void)
{
    return s_errors;
}

/**
 * @brief  周期刷新入口（主循环第 9 步）。
 * @param  now_ms  当前毫秒（HAL_GetTick）。
 * @param  v       8 行显示内容快照（app.c 组装；字段含义见 oled.h）。
 * @note    未就绪时按 OLED_RETRY_MS 节流重试；就绪时每 200 ms 重组文本、
 *          行有变化才置脏页，单次最多刷 2 页；连续 OLED_MAX_ERR 次失败
 *          则 fail-stop（复位总线 + 停试 30 s），保证主循环不被拖死。*/
void oled_poll(uint32_t now_ms, const oled_view_t *v)
{
    if (v == NULL) {
        return;
    }
    /* 未就绪（从没探到 / 连续失败后停试）：只在重试时刻再试一次。
     * 注意这里**不能**用 (s_addr == 0u) 提前返回——那样重试分支永远到不了，
     * 屏热插或上电慢于 STM32 时就再也没机会显示。*/
    if (!s_ok) {
        if ((int32_t)(now_ms - s_retry_ms) < 0) {
            return;
        }
        s_retry_ms = now_ms + OLED_RETRY_MS;
        s_addr = oled_probe();
        if (s_addr == 0u) {
            s_errors++;
            return;
        }
        if (!oled_hw_start()) {
            s_errors++;
            oled_bus_recover();
            s_addr = 0u;
            return;
        }
        s_ok = true;
    }

    if ((uint32_t)(now_ms - s_last_ms) < APP_OLED_REFRESH_MS) {
        return;
    }
    s_last_ms = now_ms;

    /* 组 8 行文本；行内容与上次不同 -> 该页置脏 */
    char buf[OLED_PAGES][OLED_LINE_MAX];
    memset(buf, 0, sizeof(buf));

    (void)snprintf(buf[0], OLED_LINE_MAX, "FALL:%s", (v->fall_name != NULL) ? v->fall_name : "?");
    (void)snprintf(buf[1], OLED_LINE_MAX, "STAY:%s", (v->stay_name != NULL) ? v->stay_name : "?");
    (void)snprintf(buf[2], OLED_LINE_MAX, "M2:%4u%s M4:%4u%s",
                   (unsigned)v->mq2_raw, v->mq2_over ? "!" : " ",
                   (unsigned)v->mq4_raw, v->mq4_over ? "!" : " ");
    (void)snprintf(buf[3], OLED_LINE_MAX, "PIR:%s V5:%s WARM:%s",
                   v->pir_active ? "ON" : "--",
                   v->v5_present ? "ON " : "OFF", v->warm ? "Y" : "N");
    (void)snprintf(buf[4], OLED_LINE_MAX, "LINK:%s NET:%s PEND:%u",
                   v->link_ok ? "OK " : "BAD",
                   v->net_ok ? "ON " : "OFF", (unsigned)v->pending);
    if (v->height_valid) {
        (void)snprintf(buf[5], OLED_LINE_MAX, "H:%ld.%02ldm RDR:%s",
                       (long)(v->height_mm / 1000), (long)((v->height_mm % 1000) / 10),
                       v->radar_valid ? "OK" : "--");
    } else {
        (void)snprintf(buf[5], OLED_LINE_MAX, "H:--.--m RDR:%s",
                       v->radar_valid ? "OK" : "--");
    }
    (void)snprintf(buf[6], OLED_LINE_MAX, "ERR:%lu UP:%lus",
                   (unsigned long)v->rx_errors, (unsigned long)v->uptime_s);
    (void)snprintf(buf[7], OLED_LINE_MAX, "V%s", (v->ver != NULL) ? v->ver : "?");

    uint8_t budget = OLED_PAGES_PER_POLL;
    for (uint8_t page = 0u; page < OLED_PAGES; page++) {
        buf[page][OLED_LINE_MAX - 1u] = '\0'; /* snprintf 已保证，双保险 */
        if (strcmp(buf[page], s_line[page]) == 0) {
            continue;
        }
        memcpy(s_line[page], buf[page], OLED_LINE_MAX);
        render_line(page, buf[page]);
        s_dirty = (uint8_t)(s_dirty | (uint8_t)(1u << page));
    }

    /* 分页限幅刷写：单次最多 2 页，剩下的留给后面的 poll */
    for (uint8_t page = 0u; (page < OLED_PAGES) && (budget > 0u); page++) {
        if ((s_dirty & (uint8_t)(1u << page)) == 0u) {
            continue;
        }
        budget--;
        if (oled_flush_page(page)) {
            s_dirty = (uint8_t)(s_dirty & (uint8_t)~(1u << page));
            s_err_streak = 0u;
        } else {
            s_errors++;
            s_err_streak++;
            if (s_err_streak >= OLED_MAX_ERR) {
                /* 连续失败：认为屏已掉线，停试并复位一次总线 */
                s_ok = false;
                s_err_streak = 0u;
                s_retry_ms = now_ms + OLED_RETRY_MS;
                oled_bus_recover();
                return;
            }
        }
    }
}
