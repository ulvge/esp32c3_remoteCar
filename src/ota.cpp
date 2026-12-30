/*========================================================================
 * ota.cpp - OTA 在线升级页面、上传与停机保护
 *   /api/ota 与 /update 的 GET/POST 全部经过同一套单密码会话鉴权
 *========================================================================*/
#include "ota.h"
#include "monitor.h"
#include "motor.h"
#include "logger.h"
#include <Update.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_ota_ops.h>

static const char OTA_PAGE_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OTA 在线升级</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#0f141b;color:#e6edf5;font:14px/1.5 -apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;padding:16px}
.card{max-width:420px;margin:0 auto;background:#18202a;border:1px solid #2a3645;border-radius:10px;padding:18px}
h1{font-size:17px;margin:0 0 8px;color:#4fc3f7}
.tip{color:#8b9bb0;font-size:12px;margin-bottom:14px}
input{width:100%;background:#0f1620;border:1px solid #344254;border-radius:6px;color:#e6edf5;padding:8px;font-size:14px}
button{width:100%;background:#b45309;color:#fff;border:0;border-radius:6px;padding:10px;font-size:15px;cursor:pointer;margin-top:14px}
</style>
</head>
<body>
<div class="card">
<h1>OTA 在线升级</h1>
<div class="tip">上传 Arduino IDE 导出的 .bin 固件，完成后自动重启。升级期间电机已停机锁定。</div>
<form method="post" action="/update" enctype="multipart/form-data">
<input type="file" name="firmware" accept=".bin" required>
<button type="submit">上传并升级</button>
</form>
</div>
</body>
</html>
)rawliteral";

typedef struct {
    bool is_upload_auth;
    bool is_upload_ok;
} OtaUploadState;

static WebServer *g_ota_server = NULL;
static OtaUploadState g_ota_upload = { false, false };

static void handle_ota_prepare(void)
{
    if (!web_auth_check())
    {
        web_auth_deny(false);
        return;
    }
    motor_ota_lock();
    log_printf("OTA mode entered, motor locked");
    g_ota_server->send(200, "text/plain; charset=utf-8", "电机已停机，即将跳转升级页面");
}

static void handle_ota_page(void)
{
    String html = FPSTR(OTA_PAGE_HTML);

    if (!web_auth_check())
    {
        web_auth_deny(false);
        return;
    }
    g_ota_server->send(200, "text/html; charset=utf-8", html);
}

static void handle_ota_upload(void)
{
    HTTPUpload &upload = g_ota_server->upload();

    if (upload.status == UPLOAD_FILE_START)
    {
        g_ota_upload.is_upload_auth = web_auth_check();
        g_ota_upload.is_upload_ok = false;
        if (!g_ota_upload.is_upload_auth)
        {
            return;
        }
        motor_ota_lock();
        esp_task_wdt_reset();
        log_printf("OTA upload start, size=%u", (unsigned)upload.totalSize);
        if (!Update.begin(UPDATE_SIZE_UNKNOWN))
        {
            g_ota_upload.is_upload_ok = false;
            Update.printError(Serial);
        }
        else
        {
            g_ota_upload.is_upload_ok = true;
        }
    }
    else if (upload.status == UPLOAD_FILE_WRITE)
    {
        if (!g_ota_upload.is_upload_auth || !g_ota_upload.is_upload_ok)
        {
            return;
        }
        esp_task_wdt_reset();
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize)
        {
            g_ota_upload.is_upload_ok = false;
            Update.printError(Serial);
        }
    }
    else if (upload.status == UPLOAD_FILE_END)
    {
        if (!g_ota_upload.is_upload_auth || !g_ota_upload.is_upload_ok)
        {
            return;
        }
        esp_task_wdt_reset();
        if (Update.end(true))
        {
            /* 确认新固件有效, 避免启用 app rollback 时反复回退 */
            esp_ota_mark_app_valid_cancel_rollback();
            log_printf("OTA upload OK, app marked valid, rebooting");
        }
        else
        {
            g_ota_upload.is_upload_ok = false;
            Update.printError(Serial);
        }
    }
}

static void handle_ota_post(void)
{
    if (!web_auth_check() || !g_ota_upload.is_upload_auth)
    {
        web_auth_deny(false);
        return;
    }
    if (g_ota_upload.is_upload_ok && Update.isFinished())
    {
        g_ota_server->send(200, "text/plain; charset=utf-8", "升级成功，正在重启");
        delay(200);
        ESP.restart();
    }
    else
    {
        g_ota_server->send(500, "text/plain; charset=utf-8", "升级失败，请重新上传固件 .bin");
    }
}

void ota_init(WebServer &srv)
{
    g_ota_server = &srv;
    srv.on("/api/ota", HTTP_POST, handle_ota_prepare);
    srv.on(OTA_PATH, HTTP_GET, handle_ota_page);
    srv.on(OTA_PATH, HTTP_POST, handle_ota_post, handle_ota_upload);
}
