/*========================================================================
 * monitor.h - WiFi AP、网页监控与 SSE 日志推送
 *========================================================================*/
#ifndef MONITOR_H
#define MONITOR_H

#include "config.h"

void monitor_init(void);
void monitor_tick(void);

/* 供 ota.cpp 复用同一套单密码会话鉴权 */
bool web_auth_check(void);
void web_auth_deny(bool is_wrong_password);

#endif
