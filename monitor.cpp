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
#include <HTTPUpdateServer.h>
#include <DNSServer.h>

static WebServer server(HTTP_PORT);
static HTTPUpdateServer httpUpdater;
static DNSServer dnsServer;
static WiFiServer sseServer(SSE_PORT);
static WiFiClient sseClient;
static u32 sse_last_seq = 0;
static u32 sse_last_push_ms = 0;
static bool sse_write_ok = true;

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
                         "\"rel\":%u,\"is\":%u,"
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
                         (unsigned)g_release_level, (unsigned)g_adc_is,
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
static void handle_root(void)
{
    String html = FPSTR(INDEX_HTML);

    html.replace("__SSE_PORT__", String(SSE_PORT));
    html.replace("__GEAR_COUNT__", String(GEAR_COUNT));
    server.send(200, "text/html; charset=utf-8", html);
}

static void handle_status(void)
{
    u32 duty_int = g_duty / 100;
    u32 duty_frac = g_duty % 100;
    String out;

    out = "{";
    out += "\"state\":" + String(g_state) + ",";
    out += "\"dir\":" + String(g_dir) + ",";
    out += "\"duty\":" + String(duty_int) + "." + String(duty_frac) + ",";
    out += "\"adc_fwd\":" + String(g_adc_fwd) + ",";
    out += "\"adc_rev\":" + String(g_adc_rev) + ",";
    out += "\"rel\":" + String(g_release_level) + ",";
    out += "\"is\":" + String(g_adc_is) + ",";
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

    out = "{";
    out += "\"accel_ms\":" + String(cfg.accel_ms) + ",";
    out += "\"decel_ms\":" + String(cfg.decel_ms) + ",";
    out += "\"brake_decel_ms\":" + String(cfg.brake_decel_ms) + ",";
    out += "\"rev_wait_ms\":" + String(cfg.rev_wait_ms) + ",";
    out += "\"duty_limit\":" + String(cfg.duty_limit) + ",";
    out += "\"symmetry_diff\":" + String(cfg.symmetry_diff) + ",";
    out += "\"current_protect\":" + String(cfg.current_protect) + ",";
    out += "\"is_overload_code\":" + String(cfg.is_overload_code);
    out += "}";

    server.send(200, "application/json; charset=utf-8", out);
}

static void handle_config_save(void)
{
    String body = server.arg("plain");
    int idx;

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

    idx = body.indexOf("\"current_protect\"");
    if (idx >= 0) cfg.current_protect = (u8)atoi(body.c_str() + idx + 18);

    idx = body.indexOf("\"is_overload_code\"");
    if (idx >= 0) cfg.is_overload_code = (u16)atol(body.c_str() + idx + 19);

    config_save();
    log_printf("Config saved: acc=%u dec=%u brk=%u wait=%u lim=%u sym=%u cp=%u is=%u",
               cfg.accel_ms, cfg.decel_ms, cfg.brake_decel_ms, cfg.rev_wait_ms,
               cfg.duty_limit, cfg.symmetry_diff, cfg.current_protect, cfg.is_overload_code);
    server.send(200, "text/plain; charset=utf-8", "参数已保存并生效");
}

static void handle_config_reset(void)
{
    config_set_default();
    config_save();
    log_printf("Config reset to default");
    server.send(200, "text/plain; charset=utf-8", "已恢复默认参数");
}

static void handle_ota_prepare(void)
{
    motor_ota_lock();
    log_printf("OTA mode entered, motor locked");
    server.send(200, "text/plain; charset=utf-8", "电机已停机，即将跳转升级页面");
}

static void handle_gear_learn(void)
{
    gear_start_learn();
    server.send(200, "text/plain; charset=utf-8", "开始学习档位：请依次按住每个档位至少0.5秒");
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

    server.on("/", HTTP_GET, handle_root);
    server.on("/api/status", HTTP_GET, handle_status);
    server.on("/api/config", HTTP_GET, handle_config_get);
    server.on("/api/config", HTTP_POST, handle_config_save);
    server.on("/api/reset", HTTP_GET, handle_config_reset);
    server.on("/api/ota", HTTP_POST, handle_ota_prepare);
    server.on("/api/gear_learn", HTTP_POST, handle_gear_learn);
    httpUpdater.setup(&server, OTA_PATH, OTA_USER, OTA_PASS);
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
