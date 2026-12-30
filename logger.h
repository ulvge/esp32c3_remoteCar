/*========================================================================
 * logger.h - 环形日志缓冲, 同时输出到串口与网页 SSE
 *========================================================================*/
#ifndef LOGGER_H
#define LOGGER_H

#include "config.h"

typedef struct {
    u32 seq;
    u32 ts;
    char text[LOG_LINE_LEN];
} LogLine;

typedef void (*LogCallback)(const LogLine &line);

void log_printf(const char *fmt, ...);
u32  logger_get_seq(void);
void logger_foreach_after(u32 after_seq, LogCallback cb);

#endif
