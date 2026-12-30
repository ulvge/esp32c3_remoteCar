/*========================================================================
 * logger.h - 环形日志缓冲, 同时输出到串口与网页 SSE
 *========================================================================*/
#ifndef LOGGER_H
#define LOGGER_H

#include "config.h"

typedef struct {
    u32  seq;
    u64  epoch_ms;   /* 已同步: Unix 毫秒; 未同步: millis() 相对毫秒 */
    bool is_synced;  /* 写入该条日志时是否已有手机时间基准 */
    char text[LOG_LINE_LEN];
} LogLine;

typedef void (*LogCallback)(const LogLine &line);

void log_printf(const char *fmt, ...);
void logger_init_time(void);
void logger_set_time(u64 phone_epoch_ms);
void logger_tick(void);
bool logger_is_time_synced(void);
u32  logger_get_seq(void);
void logger_foreach_after(u32 after_seq, LogCallback cb);

#endif
