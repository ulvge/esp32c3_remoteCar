/*========================================================================
 * logger.cpp - 环形日志缓冲实现
 *========================================================================*/
#include "logger.h"
#include "rtc.h"
#include <stdarg.h>
#include <string.h>

static LogLine g_logs[LOG_BUF_LINES];
static int g_log_head = 0;
static int g_log_count = 0;
static u32 g_log_seq = 0;
static u64 g_log_epoch_base_ms = 0;   /* 手机 epoch 减去 millis() 的基准 */
static bool g_is_time_synced = false;

void logger_init_time(void)
{
    u64 restored = rtc_restore();

    if (restored > 0)
    {
        g_log_epoch_base_ms = restored;
        g_is_time_synced = true;
    }
}

void logger_set_time(u64 phone_epoch_ms)
{
    u64 now = (u64)millis();

    if (phone_epoch_ms < now)
    {
        return;
    }
    g_log_epoch_base_ms = phone_epoch_ms - now;
    g_is_time_synced = true;
    rtc_save(g_log_epoch_base_ms, phone_epoch_ms);
}

void logger_tick(void)
{
    static u32 last_save_ms = 0;
    u32 now = millis();

    if (!g_is_time_synced)
    {
        return;
    }
    if (now - last_save_ms >= RTC_TIME_SAVE_MS)
    {
        last_save_ms = now;
        rtc_save(g_log_epoch_base_ms, g_log_epoch_base_ms + (u64)now);
    }
}

bool logger_is_time_synced(void)
{
    return g_is_time_synced;
}

void log_printf(const char *fmt, ...)
{
    char buf[LOG_LINE_LEN];
    va_list args;
    u32 idx;
    u64 now = (u64)millis();
    bool synced = g_is_time_synced;
    u64 stamp = now;

    if (synced)
    {
        stamp = g_log_epoch_base_ms + now;
    }

    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

#if DEBUG_SERIAL_ENABLE
    Serial.printf("[%llu] %s\r\n", (unsigned long long)stamp, buf);
#endif

    g_log_seq++;
    idx = (u32)((g_log_head + g_log_count) % LOG_BUF_LINES);
    g_logs[idx].seq = g_log_seq;
    g_logs[idx].epoch_ms = stamp;
    g_logs[idx].is_synced = synced;
    strncpy(g_logs[idx].text, buf, LOG_LINE_LEN - 1);
    g_logs[idx].text[LOG_LINE_LEN - 1] = '\0';

    if (g_log_count < LOG_BUF_LINES)
    {
        g_log_count++;
    }
    else
    {
        g_log_head = (g_log_head + 1) % LOG_BUF_LINES;
    }
}

u32 logger_get_seq(void)
{
    return g_log_seq;
}

/* 按写入顺序回调所有 seq > after_seq 的日志 */
void logger_foreach_after(u32 after_seq, LogCallback cb)
{
    int start;
    int i;

    if (g_log_count < LOG_BUF_LINES)
    {
        start = 0;
    }
    else
    {
        start = g_log_head;
    }

    for (i = 0; i < g_log_count; i++)
    {
        int idx = (start + i) % LOG_BUF_LINES;
        if (g_logs[idx].seq > after_seq)
        {
            cb(g_logs[idx]);
        }
    }
}
