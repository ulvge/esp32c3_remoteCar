/*========================================================================
 * monitor.cpp - WiFi AP、WebServer、SSE 实时推送、HTTP OTA 升级
 *========================================================================*/
#include "monitor.h"
#include "motor.h"
#include "battery.h"
#include "gear.h"
#include "logger.h"
#include "web_page.h"
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <DNSServer.h>
#include <esp_system.h>

static WebServer server(HTTP_PORT);
static DNSServer dnsServer;
static WiFiServer sseServer(SSE_PORT);
static WiFiClient sseClient;
static u32 sse_last_seq = 0;
static u32 sse_last_push_ms = 0;
static bool sse_write_ok = true;

/* 单密码登录: 会话令牌同时用于 Cookie 与 SSE 鉴权 (设备重启后失效) */
static char web_session_token[33];
static u8  web_ota_upload_auth = 0;
static u8  web_ota_upload_ok = 0;

static void generate_session_token(void)
{
    static const char hex[] = "0123456789abcdef";
    u32 rnd[4];
    int i;
    int j;

    for (i = 0; i < 4; i++)
    {
        rnd[i] = esp_random();
    }
    for (i = 0; i < 4; i++)
    {
        for (j = 0; j < 8; j++)
        {
            web_session_token[i * 8 + j] = hex[(rnd[i] >> (j * 4)) & 0x0F];
        }
    }
    web_session_token[32] = '\0';
}

static u8 web_auth_check(void)
{
    String cookie;

    if (web_session_token[0] == '\0')
    {
        return 0;
    }
    cookie = server.header(WEB_SESSION_COOKIE);
    if (cookie.length() == 32 && cookie.equals(web_session_token))
    {
        return 1;
    }
    return 0;
}

static void web_send_session_cookie(void)
{
    String header = String(WEB_SESSION_COOKIE) + "=" + web_session_token
                    + "; Path=/; Max-Age=" + String(WEB_SESSION_MAX_AGE);

    server.sendHeader("Set-Cookie", header);
}

static void web_auth_deny(u8 wrong_password)
{
    String html = FPSTR(LOGIN_PAGE_HTML);
    String tip = "请输入访问密码";

    if (wrong_password)
    {
        tip = "密码错误，请重新输入";
    }
    html.replace("__LOGIN_TIP__", tip);
    server.sendHeader("Cache-Control", "no-store");
    server.send(401, "text/html; charset=utf-8", html);
}

static u8 sse_token_matches(const String &req)
{
    int pos = req.indexOf("token=");
    String token;

    if (pos < 0 || web_session_token[0] == '\0')
    {
        return 0;
    }
    token = req.substring(pos + 6, pos + 6 + 32);
    if (token.length() != 32)
    {
        return 0;
    }
    if (token.equals(web_session_token))
    {
        return 1;
    }
    return 0;
}

/*========================================================================
 * 一、SSE 实时状态与日志推送 (独立端口 81)
 *========================================================================*/
static size_t sse_send_log(WiFiClient &client, const LogLine &line)
{
    return client.printf("id: %lu\nevent: log\ndata: %lu|%s\n\n",
                         (unsigned long)line.seq,
                         (unsigned long)line.ts,
                         line.text);
}

static void sse_send_log_cb(const LogLine &line)
{
    size_t n = sse_send_log(sseClient, line);
    if (n == 0)
    {
        sse_write_ok = false;
    }
    else
    {
        sse_last_seq = line.seq;
    }
}

static size_t sse_send_status(WiFiClient &client)
{
    u32 duty_int = g_duty / 100;
    u32 duty_frac = g_duty % 100;
    u32 target_int = g_target / 100;
    u32 target_frac = g_target % 100;
    u32 src_int = g_gear_src_duty / 100;
    u32 src_frac = g_gear_src_duty % 100;
    const char *dir_name = "STOP";

    if (g_cmd_stable == CMD_FWD)
    {
        dir_name = "FWD";
    }
    else if (g_cmd_stable == CMD_REV)
    {
        dir_name = "REV";
    }

    return client.printf("event: status\ndata: "
                         "{\"run_ms\":%lu,\"state\":%u,\"state_name\":\"%s\","
                         "\"dir\":%u,\"dir_name\":\"%s\",\"duty\":%lu.%02lu,"
                         "\"target\":%lu.%02lu,\"adc_fwd\":%u,\"adc_rev\":%u,"
                         "\"adc_fwd_mv\":%u,\"adc_rev_mv\":%u,"
                         "\"rel\":%u,\"is\":%u,\"is_mv\":%u,\"adc_batt\":%u,"
                         "\"batt_mv\":%u,\"soc\":%u.%u,\"ocv_mv\":%u,\"sag_mv\":%u,"
                         "\"cur_ma\":%lu,\"r_mohm\":%u,\"rest_ms\":%u,"
                         "\"batt_loaded\":%u,\"batt_charging\":%u,"
                         "\"gear\":%u,\"src_duty\":%lu.%02lu,"
                         "\"gear_accel_ms\":%u,\"gear_decel_ms\":%u,"
                         "\"gear_learn_active\":%u,\"gear_learn_count\":%u,"
                         "\"heap\":%u,\"clients\":%u,\"ota_lock\":%u,"
                         "\"brake_req\":%u,\"accel_ms\":%u,\"decel_ms\":%u}\n\n",
                         (unsigned long)millis(),
                         (unsigned)g_state, state_name[g_state],
                         (unsigned)g_dir, dir_name,
                         (unsigned long)duty_int, (unsigned long)duty_frac,
                         (unsigned long)target_int, (unsigned long)target_frac,
                         (unsigned)g_adc_fwd, (unsigned)g_adc_rev,
                         (unsigned)g_adc_channels[ADC_CH_RECEIVER_M_PLUS].human,
                         (unsigned)g_adc_channels[ADC_CH_RECEIVER_M_MINUS].human,
                         (unsigned)g_release_level, (unsigned)g_adc_is,
                         (unsigned)g_adc_channels[ADC_CH_BTS7960_CURRENT_SENSE].human,
                         (unsigned)g_adc_batt,
                         (unsigned)g_batt_mv,
                         (unsigned)(g_batt_soc_x10 / 10), (unsigned)(g_batt_soc_x10 % 10),
                         (unsigned)g_batt_ocv_mv, (unsigned)g_batt_sag_mv,
                         (unsigned long)g_batt_current_ma,
                         (unsigned)g_batt_r_mohm, (unsigned)g_batt_rest_ms,
                         (unsigned)g_batt_loaded, (unsigned)g_batt_charging,
                         (unsigned)g_gear_current,
                         (unsigned long)src_int, (unsigned long)src_frac,
                         (unsigned)gear_get_accel_ms(), (unsigned)gear_get_decel_ms(),
                         (unsigned)g_gear_learn_active, (unsigned)g_gear_learn_count,
                         (unsigned)ESP.getFreeHeap(),
                         (unsigned)WiFi.softAPgetStationNum(),
                         (unsigned)g_ota_lock,
                         (unsigned)g_brake_request,
                         (unsigned)cfg.accel_ms, (unsigned)cfg.decel_ms);
}

static void sse_accept_client(void)
{
    String req;
    u32 last = 0;
    u8 auth_ok = 0;
    int pos;
    int i;

    sseClient = sseServer.available();
    if (!sseClient)
    {
        return;
    }

    sseClient.setTimeout(150);
    req = sseClient.readStringUntil('\n');
    pos = req.indexOf("last=");
    if (pos >= 0)
    {
        last = (u32)atol(req.c_str() + pos + 5);
    }
    if (sse_token_matches(req))
    {
        auth_ok = 1;
    }

    /* 读取剩余请求头, 支持浏览器自动带上的 Last-Event-ID */
    for (i = 0; i < 30; i++)
    {
        String line = sseClient.readStringUntil('\n');
        if (line.length() == 0)
        {
            break;
        }
        line.trim();
        if (line.toLowerCase().startsWith("last-event-id:"))
        {
            last = (u32)atol(line.c_str() + 14);
        }
    }

    if (!auth_ok)
    {
        sseClient.println("HTTP/1.1 401 Unauthorized");
        sseClient.println("Content-Length: 0");
        sseClient.println("Connection: close");
        sseClient.println();
        sseClient.stop();
        return;
    }

    sseClient.println("HTTP/1.1 200 OK");
    sseClient.println("Content-Type: text/event-stream; charset=utf-8");
    sseClient.println("Cache-Control: no-cache");
    sseClient.println("Connection: keep-alive");
    sseClient.println("Access-Control-Allow-Origin: *");
    sseClient.println();

    sse_last_seq = last;
    sse_write_ok = true;
    logger_foreach_after(last, sse_send_log_cb);
    if (last >= logger_get_seq())
    {
        sse_last_seq = last;
    }

    sse_last_push_ms = 0;
    log_printf("Web monitor connected");
}

static void sse_tick(void)
{
    u32 now = millis();

    if (!sseClient || !sseClient.connected())
    {
        sseClient.stop();
        sse_accept_client();
        return;
    }

    if (sse_last_seq < logger_get_seq())
    {
        sse_write_ok = true;
        logger_foreach_after(sse_last_seq, sse_send_log_cb);
        if (!sse_write_ok)
        {
            sseClient.stop();
            return;
        }
    }

    if (now - sse_last_push_ms >= STATUS_PUSH_MS)
    {
        sse_last_push_ms = now;
        if (sse_send_status(sseClient) == 0)
        {
            sseClient.stop();
            log_printf("Web monitor disconnected");
        }
    }
}

/*========================================================================
 * 二、HTTP 路由
 *========================================================================*/
static void handle_login(void)
{
    String pwd = server.arg("password");

    if (pwd.equals(WEB_LOGIN_PASSWORD))
    {
        web_send_session_cookie();
        server.sendHeader("Location", "/");
        server.send(302, "text/plain; charset=utf-8", "登录成功");
        log_printf("Web login OK");
        return;
    }
    web_auth_deny(1);
    log_printf("Web login failed");
}

static void handle_logout(void)
{
    String header = String(WEB_SESSION_COOKIE) + "=; Path=/; Max-Age=0";

    server.sendHeader("Set-Cookie", header);
    server.sendHeader("Location", "/");
    server.send(302, "text/plain; charset=utf-8", "已退出登录");
}

static void handle_auth_token(void)
{
    if (!web_auth_check())
    {
        web_auth_deny(0);
        return;
    }
    server.send(200, "text/plain; charset=utf-8", web_session_token);
}

static void handle_root(void)
{
    String html = FPSTR(INDEX_HTML);

    if (!web_auth_check())
    {
        web_auth_deny(0);
        return;
    }

    html.replace("__SSE_PORT__", String(SSE_PORT));
    html.replace("__GEAR_COUNT__", String(GEAR_COUNT));
    server.send(200, "text/html; charset=utf-8", html);
}

static void handle_status(void)
{
    u32 duty_int = g_duty / 100;
    u32 duty_frac = g_duty % 100;
    String out;

    if (!web_auth_check())
    {
        web_auth_deny(0);
        return;
    }

    out = "{";
    out += "\"state\":" + String(g_state) + ",";
    out += "\"dir\":" + String(g_dir) + ",";
    out += "\"duty\":" + String(duty_int) + "." + String(duty_frac) + ",";
    out += "\"adc_fwd\":" + String(g_adc_fwd) + ",";
    out += "\"adc_rev\":" + String(g_adc_rev) + ",";
    out += "\"adc_fwd_mv\":" + String(g_adc_channels[ADC_CH_RECEIVER_M_PLUS].human) + ",";
    out += "\"adc_rev_mv\":" + String(g_adc_channels[ADC_CH_RECEIVER_M_MINUS].human) + ",";
    out += "\"rel\":" + String(g_release_level) + ",";
    out += "\"is\":" + String(g_adc_is) + ",";
    out += "\"is_mv\":" + String(g_adc_channels[ADC_CH_BTS7960_CURRENT_SENSE].human) + ",";
    out += "\"adc_batt\":" + String(g_adc_batt) + ",";
    out += "\"batt_mv\":" + String(g_batt_mv) + ",";
    out += "\"soc\":" + String(g_batt_soc_x10 / 10) + "." + String(g_batt_soc_x10 % 10) + ",";
    out += "\"ocv_mv\":" + String(g_batt_ocv_mv) + ",";
    out += "\"batt_loaded\":" + String(g_batt_loaded) + ",";
    out += "\"batt_charging\":" + String(g_batt_charging) + ",";
    out += "\"gear\":" + String(g_gear_current) + ",";
    out += "\"src_duty\":" + String(g_gear_src_duty / 100) + "." + String(g_gear_src_duty % 100) + ",";
    out += "\"ota_lock\":" + String(g_ota_lock);
    out += "}";

    server.send(200, "application/json; charset=utf-8", out);
}

static void handle_config_get(void)
{
    String out;

    if (!web_auth_check())
    {
        web_auth_deny(0);
        return;
    }

    out = "{";
    out += "\"accel_ms\":" + String(cfg.accel_ms) + ",";
    out += "\"decel_ms\":" + String(cfg.decel_ms) + ",";
    out += "\"brake_decel_ms\":" + String(cfg.brake_decel_ms) + ",";
    out += "\"rev_wait_ms\":" + String(cfg.rev_wait_ms) + ",";
    out += "\"duty_limit\":" + String(cfg.duty_limit) + ",";
    out += "\"symmetry_diff\":" + String(cfg.symmetry_diff) + ",";
    out += "\"jog_up_ms\":" + String(cfg.jog_up_ms) + ",";
    out += "\"jog_down_ms\":" + String(cfg.jog_down_ms) + ",";
    out += "\"jog_duty_max\":" + String(cfg.jog_duty_max) + ",";
    out += "\"current_protect\":" + String(cfg.current_protect) + ",";
    out += "\"is_overload_code\":" + String(cfg.is_overload_code);
    out += "}";

    server.send(200, "application/json; charset=utf-8", out);
}

static void handle_config_save(void)
{
    String body = server.arg("plain");
    int idx;

    if (!web_auth_check())
    {
        web_auth_deny(0);
        return;
    }

    /* 简易 JSON 数值解析, 避免引入额外库 */
    idx = body.indexOf("\"accel_ms\"");
    if (idx >= 0) cfg.accel_ms = (u16)atol(body.c_str() + idx + 11);

    idx = body.indexOf("\"decel_ms\"");
    if (idx >= 0) cfg.decel_ms = (u16)atol(body.c_str() + idx + 11);

    idx = body.indexOf("\"brake_decel_ms\"");
    if (idx >= 0) cfg.brake_decel_ms = (u16)atol(body.c_str() + idx + 17);

    idx = body.indexOf("\"rev_wait_ms\"");
    if (idx >= 0) cfg.rev_wait_ms = (u16)atol(body.c_str() + idx + 14);

    idx = body.indexOf("\"duty_limit\"");
    if (idx >= 0) cfg.duty_limit = (u16)atol(body.c_str() + idx + 13);

    idx = body.indexOf("\"symmetry_diff\"");
    if (idx >= 0) cfg.symmetry_diff = (u16)atol(body.c_str() + idx + 16);

    idx = body.indexOf("\"jog_up_ms\"");
    if (idx >= 0) cfg.jog_up_ms = (u16)atol(body.c_str() + idx + 12);

    idx = body.indexOf("\"jog_down_ms\"");
    if (idx >= 0) cfg.jog_down_ms = (u16)atol(body.c_str() + idx + 14);

    idx = body.indexOf("\"jog_duty_max\"");
    if (idx >= 0) cfg.jog_duty_max = (u16)atol(body.c_str() + idx + 15);

    idx = body.indexOf("\"current_protect\"");
    if (idx >= 0) cfg.current_protect = (u8)atoi(body.c_str() + idx + 18);

    idx = body.indexOf("\"is_overload_code\"");
    if (idx >= 0) cfg.is_overload_code = (u16)atol(body.c_str() + idx + 19);

    config_save();
    log_printf("Config saved: acc=%u dec=%u brk=%u wait=%u lim=%u sym=%u jog=%u/%u/%u cp=%u is=%u",
               cfg.accel_ms, cfg.decel_ms, cfg.brake_decel_ms, cfg.rev_wait_ms,
               cfg.duty_limit, cfg.symmetry_diff, cfg.jog_up_ms, cfg.jog_down_ms,
               cfg.jog_duty_max, cfg.current_protect, cfg.is_overload_code);
    server.send(200, "text/plain; charset=utf-8", "参数已保存并生效");
}

static void handle_config_reset(void)
{
    if (!web_auth_check())
    {
        web_auth_deny(0);
        return;
    }
    config_set_default();
    config_save();
    log_printf("Config reset to default");
    server.send(200, "text/plain; charset=utf-8", "已恢复默认参数");
}

static void handle_ota_prepare(void)
{
    if (!web_auth_check())
    {
        web_auth_deny(0);
        return;
    }
    motor_ota_lock();
    log_printf("OTA mode entered, motor locked");
    server.send(200, "text/plain; charset=utf-8", "电机已停机，即将跳转升级页面");
}

static void handle_gear_learn(void)
{
    if (!web_auth_check())
    {
        web_auth_deny(0);
        return;
    }
    gear_start_learn();
    server.send(200, "text/plain; charset=utf-8", "开始学习档位：请依次按住每个档位至少0.5秒");
}

/* 自行实现 OTA 上传, 使 /update 的 GET 与 POST 都经过同一套密码判定 */
static void handle_ota_page(void)
{
    String html = FPSTR(OTA_PAGE_HTML);

    if (!web_auth_check())
    {
        web_auth_deny(0);
        return;
    }
    server.send(200, "text/html; charset=utf-8", html);
}

static void handle_ota_upload(void)
{
    HTTPUpload &upload = server.upload();

    if (upload.status == UPLOAD_FILE_START)
    {
        web_ota_upload_auth = web_auth_check();
        web_ota_upload_ok = 0;
        if (!web_ota_upload_auth)
        {
            return;
        }
        motor_ota_lock();
        log_printf("OTA upload start, size=%u", (unsigned)upload.totalSize);
        if (!Update.begin(UPDATE_SIZE_UNKNOWN))
        {
            web_ota_upload_ok = 0;
            Update.printError(Serial);
        }
        else
        {
            web_ota_upload_ok = 1;
        }
    }
    else if (upload.status == UPLOAD_FILE_WRITE)
    {
        if (!web_ota_upload_auth || !web_ota_upload_ok)
        {
            return;
        }
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize)
        {
            web_ota_upload_ok = 0;
            Update.printError(Serial);
        }
    }
    else if (upload.status == UPLOAD_FILE_END)
    {
        if (!web_ota_upload_auth || !web_ota_upload_ok)
        {
            return;
        }
        if (Update.end(true))
        {
            log_printf("OTA upload OK, rebooting");
        }
        else
        {
            web_ota_upload_ok = 0;
            Update.printError(Serial);
        }
    }
}

static void handle_ota_post(void)
{
    if (!web_auth_check() || !web_ota_upload_auth)
    {
        web_auth_deny(0);
        return;
    }
    if (web_ota_upload_ok && Update.isFinished())
    {
        server.send(200, "text/plain; charset=utf-8", "升级成功，正在重启");
        delay(200);
        ESP.restart();
    }
    else
    {
        server.send(500, "text/plain; charset=utf-8", "升级失败，请重新上传固件 .bin");
    }
}

/*========================================================================
 * 三、对外接口
 *========================================================================*/
void monitor_init(void)
{
    WiFi.mode(WIFI_AP);
    WiFi.softAPConfig(WIFI_AP_IP, WIFI_AP_GATEWAY, WIFI_AP_MASK);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASS, WIFI_AP_CHANNEL, 0, WIFI_AP_MAX_CLIENT);

#if CAPTIVE_PORTAL_ENABLE
    dnsServer.start(53, "*", WiFi.softAPIP());
#endif

    generate_session_token();

    server.on("/", HTTP_GET, handle_root);
    server.on("/api/login", HTTP_POST, handle_login);
    server.on("/api/logout", HTTP_POST, handle_logout);
    server.on("/api/auth_token", HTTP_GET, handle_auth_token);
    server.on("/api/status", HTTP_GET, handle_status);
    server.on("/api/config", HTTP_GET, handle_config_get);
    server.on("/api/config", HTTP_POST, handle_config_save);
    server.on("/api/reset", HTTP_GET, handle_config_reset);
    server.on("/api/ota", HTTP_POST, handle_ota_prepare);
    server.on("/api/gear_learn", HTTP_POST, handle_gear_learn);
    server.on(OTA_PATH, HTTP_GET, handle_ota_page);
    server.on(OTA_PATH, HTTP_POST, handle_ota_post, handle_ota_upload);
    server.onNotFound(handle_root);
    server.begin();
    sseServer.begin();
}

void monitor_tick(void)
{
#if CAPTIVE_PORTAL_ENABLE
    dnsServer.processNextRequest();
#endif
    server.handleClient();
    sse_tick();
}
