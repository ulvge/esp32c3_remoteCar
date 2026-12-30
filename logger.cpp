/*========================================================================
 * logger.cpp - 环形日志缓冲实现
 *========================================================================*/
#include "logger.h"
#include <stdarg.h>
#include <string.h>

static LogLine g_logs[LOG_BUF_LINES];
static int g_log_head = 0;
static int g_log_count = 0;
static u32 g_log_seq = 0;

void log_printf(const char *fmt, ...)
{
    char buf[LOG_LINE_LEN];
    va_list args;
    u32 idx;

    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);

#if DEBUG_SERIAL_ENABLE
    Serial.printf("[%lu] %s\r\n", (unsigned long)millis(), buf);
#endif

    g_log_seq++;
    idx = (u32)((g_log_head + g_log_count) % LOG_BUF_LINES);
    g_logs[idx].seq = g_log_seq;
    g_logs[idx].ts  = millis();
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
