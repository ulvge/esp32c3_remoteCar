/*========================================================================
 * 儿童遥控车 缓加速 / 缓减速 控制器  ESP32-C3 版 v2.0 (多文件结构)
 *
 * 本文件仅负责初始化顺序与主循环调度, 具体功能按文件拆分:
 *   config.h / config.cpp   全部宏定义、引脚、NVS 参数存储
 *   logger.h / logger.cpp   环形日志缓冲 (串口 + 网页 SSE)
 *   rtc.h    / rtc.cpp      ESP32-C3 内部 RTC 内存时间保持 (不断电跨重启)
 *   motor.h  / motor.cpp    LEDC PWM、ADC1 采集、缓加减速状态机
 *   battery.h / battery.cpp 4S 铁锂电池 OCV-SOC 估算 (静置 + 带载压降补偿)
 *   gear.h   / gear.cpp     遥控档位识别与分档加减速斜率 (支持网页学习标定)
 *   rock.h   / rock.cpp     摇摇车模式检测与原板周期同步
 *   monitor.h / monitor.cpp WiFi AP、网页监控、SSE 推送、单密码鉴权
 *   ota.h    / ota.cpp     OTA 在线升级页面、上传与停机保护
 *   web_page.h              手机监控页面 HTML 模板
 *
 * ------------------------------------------------------------------------
 * 硬件接线 (ESP32-C3, 以 ESP32-C3FH4 / DevKitM-1 / SuperMini 为准)
 * ------------------------------------------------------------------------
 *   GPIO6   -> BTS7960 RPWM   (正转 PWM, LEDC_CH0)
 *   GPIO7   -> BTS7960 LPWM   (反转 PWM, LEDC_CH1)
 *   GPIO10  -> BTS7960 R_EN / L_EN (两脚并接)
 *   GPIO0   <- 原板 M+ 经 100k/10k 分压 + 10uF 低通 ((100k || 10k) × 10uF ≈ 91ms)  (ADC1_CH0)
 *   GPIO1   <- 原板 M- 经同样分压与低通                       (ADC1_CH1)
 *   GPIO3   <- BTS7960 IS  经同样分压 (可选, 电流保护)         (ADC1_CH2)
 *   GPIO4   <- 4S 铁锂电池经 100k/10k 分压 (电量估算)          (ADC1_CH3)
 *   GPIO20/21 <- UART0 TX/RX (板载 USB 串口, 不占用)
 *
 *   BTS7960 B+ / B- -> 3.2V x 4 = 12.8V 铁锂电池 (经 20A 保险丝 + SMBJ18A + 1000uF)
 *   BTS7960 M+ / M- -> 电机
 *   BTS7960 VCC     -> 5V (LM2596-5.0), GND 与 ESP32-C3 共地
 *
 *   ADC 说明: ESP32-C3 使用 ADC1 (GPIO0~GPIO5), WiFi 开启时不受影响;
 *             11dB 衰减标称满量程 3.3V, 实测约 3.1V, 可用 ADC_VREF_MV 校准
 *             100k 上臂 + 10k 下臂: 12.8V -> 1.16V, 14.6V -> 1.33V
 *             分压中点只并 10uF 到 GND, 不要再串 47k/并 22k (会改变分压比并拖慢点按响应)
 *   避开 strapping 引脚 GPIO2 / GPIO8 / GPIO9, 以及 flash 占用 GPIO11~GPIO17
 *
 * ------------------------------------------------------------------------
 * Arduino IDE 编译设置 (esp32 core 3.x, 使用新版 LEDC API)
 *   工具 -> 开发板: "ESP32C3 Dev Module"
 *   工具 -> Flash Size: "4MB (32Mb)"
 *   工具 -> Partition Scheme: "Default 4MB with spiffs" (含 2 个 OTA app 分区)
 *   工具 -> Upload Speed: 115200
 *   工具 -> USB CDC On Boot: "Disabled"
 *   注意: Arduino IDE 要求 sketch 文件夹名与主 .ino 文件名一致
 *   手机连热点 "jiajia" (config.h 中 WIFI_AP_SSID) 后打开 http://192.168.4.1
 *   输入 WEB_LOGIN_PASSWORD 解锁 (无账号名); 会话令牌重启后失效
 *========================================================================*/

#include <WiFi.h>
#include <esp_system.h>
#include "config.h"
#include "logger.h"
#include "motor.h"
#include "battery.h"
#include "gear.h"
#include "monitor.h"

void setup(void)
{
    motor_init();                     /* 最先执行, 确保电机不会上电猛冲 */

#if DEBUG_SERIAL_ENABLE
    Serial.begin(UART_BAUD);
    delay(50);
#endif

    config_load();
    logger_init_time();               /* 从内部 RTC 内存恢复真实时间 (不断电跨重启) */
    gear_init();                      /* 读取 NVS 中学习到的档位阈值 */
    battery_init();                   /* 建立初始 OCV 锚点 */
    monitor_init();

    log_printf("Firmware v%s, built %s %s", FW_VERSION, FW_BUILD_DATE, FW_BUILD_TIME);
    log_printf("Boot reset reason=%d", (int)esp_reset_reason());
    log_printf("Boot OK: ESP32-C3, AP=%s, IP=%s", WIFI_AP_SSID, WiFi.softAPIP().toString().c_str());
    log_printf("PWM=%luHz/%dbit, ADC_FULL=%lu mV, gear=%s, dynamic_full=%u",
               PWM_FREQ_HZ, PWM_RESOLUTION_BITS, (unsigned long)ADC_FULL_DUTY_MV,
               gear_label(g_gear.current), DYNAMIC_FULL_DUTY_ENABLE);

    motor_enable_driver();            /* 最后才使能 BTS7960 */
}

void loop(void)
{
    motor_tick();                     /* 1ms 电机节拍优先, 避免被 HTTP/SSE 阻塞 */
    monitor_tick();
    logger_tick();                    /* 周期性刷新内部 RTC 时间快照 */
}
