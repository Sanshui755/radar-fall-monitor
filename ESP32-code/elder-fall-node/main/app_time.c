/**
 * 时间格式化实现（纯整数运算，见头文件说明）。
 */

#include "app_time.h"

#include <stdio.h>
#include <string.h>

/** 2020-01-01T00:00:00Z 的 epoch 毫秒。*/
#define APP_TIME_VALID_FLOOR_MS 1577836800000LL

/** 毫秒进一天。*/
#define MS_PER_DAY 86400000LL

/**
 * 把「1970 起的天数」转成公历年月日。
 * 算法来自 Howard Hinnant 的 days_from_civil 反函数，全部整数运算。
 */
static void civil_from_days(int64_t z, int *year, int *month, int *day)
{
    z += 719468;
    int64_t era = (z >= 0 ? z : z - 146096) / 146097;
    int64_t doe = z - era * 146097;                                     /* [0, 146096] */
    int64_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365; /* [0, 399] */
    int64_t y = yoe + era * 400;
    int64_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);               /* [0, 365] */
    int64_t mp = (5 * doy + 2) / 153;                                    /* [0, 11] */
    int64_t d = doy - (153 * mp + 2) / 5 + 1;                            /* [1, 31] */
    int64_t m = mp + (mp < 10 ? 3 : -9);                                 /* [1, 12] */

    *year = (int)(y + (m <= 2 ? 1 : 0));
    *month = (int)m;
    *day = (int)d;
}

bool app_time_iso8601(int64_t epoch_ms, int tz_offset_min, char *out, size_t cap)
{
    if (out == NULL || cap < APP_TIME_STR_MAX) {
        return false;
    }

    /* 先叠加时区偏移，之后按 UTC 拆分即可 */
    int64_t local_ms = epoch_ms + (int64_t)tz_offset_min * 60000LL;

    int64_t days = local_ms / MS_PER_DAY;
    int64_t rem = local_ms % MS_PER_DAY;
    if (rem < 0) {
        /* 负时间（1970 之前）向零取整会让余数为负，这里修正 */
        rem += MS_PER_DAY;
        days -= 1;
    }

    int year = 0;
    int month = 0;
    int day = 0;
    civil_from_days(days, &year, &month, &day);

    int hour = (int)(rem / 3600000LL);
    rem %= 3600000LL;
    int minute = (int)(rem / 60000LL);
    rem %= 60000LL;
    int second = (int)(rem / 1000LL);
    int milli = (int)(rem % 1000LL);

    /* 时区后缀：+08:00 / -05:00 / Z */
    /* 8 字节时 gcc 的 -Werror=format-truncation 会告警：%02d 最坏 8 字符
     * （abs_min/60 理论上可到 4 位数），留 16 字节彻底消除截断可能。 */
    char tz[16];
    if (tz_offset_min == 0) {
        (void)snprintf(tz, sizeof(tz), "Z");
    } else {
        int abs_min = (tz_offset_min < 0) ? -tz_offset_min : tz_offset_min;
        (void)snprintf(tz, sizeof(tz), "%c%02d:%02d",
                       (tz_offset_min < 0) ? '-' : '+',
                       abs_min / 60, abs_min % 60);
    }

    int n = snprintf(out, cap, "%04d-%02d-%02dT%02d:%02d:%02d.%03d%s",
                     year, month, day, hour, minute, second, milli, tz);
    return (n > 0) && ((size_t)n < cap);
}

bool app_time_is_valid(int64_t epoch_ms)
{
    return epoch_ms >= APP_TIME_VALID_FLOOR_MS;
}
