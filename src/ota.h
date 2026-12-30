/*========================================================================
 * ota.h - OTA 在线升级路由 (由 monitor_init() 调用)
 *========================================================================*/
#ifndef OTA_H
#define OTA_H

#include <WebServer.h>

void ota_init(WebServer &srv);

#endif
