/*========================================================================
 * rtc.cpp - ESP32-C3 内部 RTC 内存时间保持
 *   ESP32-C3 无电池供电的日历 RTC, 但 RTC_NOINIT_ATTR 段在软件重启 /
 *   看门狗复位 / 深睡时只要不断电就保留, 用于保存手机首次同步的时间.
 *========================================================================*/
#include "rtc.h"
#include <esp_attr.h>

typedef struct {
    u32 magic;
    u32 ver;
    u64 base_epoch_ms;
    u64 last_epoch_ms;
    u32 checksum;
} RtcTimeStore;

static RTC_NOINIT_ATTR RtcTimeStore g_rtc_time;

static u32 rtc_calc_checksum(const RtcTimeStore *s)
{
    u64 v = s->base_epoch_ms ^ s->last_epoch_ms;

    return (u32)(v ^ (v >> 32)) ^ s->magic ^ s->ver;
}

u64 rtc_restore(void)
{
    if (g_rtc_time.magic != RTC_TIME_MAGIC)
    {
        return 0;
    }
    if (g_rtc_time.ver != RTC_TIME_VER)
    {
        return 0;
    }
    if (g_rtc_time.checksum != rtc_calc_checksum(&g_rtc_time))
    {
        return 0;
    }
    if (g_rtc_time.last_epoch_ms < 1000000000000ULL)
    {
        return 0;
    }
    return g_rtc_time.last_epoch_ms;
}

void rtc_save(u64 base_epoch_ms, u64 now_epoch_ms)
{
    g_rtc_time.magic = RTC_TIME_MAGIC;
    g_rtc_time.ver = RTC_TIME_VER;
    g_rtc_time.base_epoch_ms = base_epoch_ms;
    g_rtc_time.last_epoch_ms = now_epoch_ms;
    g_rtc_time.checksum = rtc_calc_checksum(&g_rtc_time);
}
