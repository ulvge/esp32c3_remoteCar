/*========================================================================
 * 儿童遥控车 缓加速 / 缓减速 控制器  ESP32-C3 版 v2.0
 *
 * 功能:
 *   1. 接管原车接收板输出 M+ / M-, 兼容松手 0/0 与 12/12 两种形态
 *   2. 缓加速起步 + 松手缓降占空比 + 全关自由滑行 (无主动急刹)
 *   3. 换向先归零再延时反向, 软件互锁防直通
 *   4. 板载 WiFi AP 热点, 手机连接后网页实时查看状态与日志 (SSE 推送)
 *   5. 网页在线调参并保存 EEPROM, 掉电不丢
 *   6. 网页 OTA 上传 .bin 在线升级, 无需拆板烧录
 *   7. 日志同时输出到 UART0 (115200) 和 WiFi 页面
 *
 * ------------------------------------------------------------------------
 * 硬件接线 (ESP32-C3, 以 ESP32-C3FH4 / DevKitM-1 / SuperMini 为准)
 * ------------------------------------------------------------------------
 *   ESP32-C3      连接到
 *   ---------------------------------------------------------------
 *   GPIO6   -> BTS7960 RPWM   (正转 PWM, LEDC_CH0)
 *   GPIO7   -> BTS7960 LPWM   (反转 PWM, LEDC_CH1)
 *   GPIO10  -> BTS7960 R_EN / L_EN (两脚并接)
 *   GPIO0   <- 原板 M+ 经 100k/10k 分压 + 47k/22k + 10uF 低通 (ADC1_CH0)
 *   GPIO1   <- 原板 M- 经同样分压与低通                       (ADC1_CH1)
 *   GPIO3   <- BTS7960 IS  经同样分压 (可选, 电流保护)         (ADC1_CH2)
 *   GPIO4   <- 12V 电池经 100k/10k 分压 (可选, 电池电压显示)   (ADC1_CH3)
 *   GPIO20/21 <- UART0 TX/RX (板载 USB 串口, 不占用)
 *
 *   BTS7960 B+ / B- -> 12V 电池 (经 20A 保险丝 + SMBJ18A + 1000uF)
 *   BTS7960 M+ / M- -> 电机
 *   BTS7960 VCC     -> 5V (LM2596-5.0), GND 与 ESP32-C3 共地
 *
 *   ADC 说明: ESP32-C3 使用 ADC1 (GPIO0~GPIO5), WiFi 开启时不受影响;
 *             不要用 ADC2 引脚, WiFi 工作时 ADC2 会被占用
 *             11dB 衰减标称满量程 3.3V, 实测约 3.1V, 可用 ADC_VREF_MV 校准
 *             100k 上臂 + 10k 下臂: 12V -> 1.09V, 12.6V -> 1.145V, 余量充足
 *
 *   ESP32-C3 供电: 5V -> AMS1117-3.3 / ME6211, >=500mA
 *   避开 strapping 引脚 GPIO2 / GPIO8 / GPIO9, 以及 flash 占用 GPIO11~GPIO17
 *
 * ------------------------------------------------------------------------
 * Arduino IDE 编译设置 (esp32 core 2.0.14+ / 3.x)
 *   工具 -> 开发板: "ESP32C3 Dev Module"
 *   工具 -> Flash Size: "4MB (32Mb)"
 *   工具 -> Partition Scheme: "Default 4MB with spiffs" (含 2 个 OTA app 分区)
 *   工具 -> Upload Speed: 115200
 *   工具 -> USB CDC On Boot: "Disabled" (用 UART0 看日志)
 *   首次烧录用板载 USB 口即可 (ESP32-C3 内置 USB-Serial/JTAG);
 *   之后全部走网页 OTA, 不用再插线
 *   手机连热点 "RC-CAR-SOFTSTART" 后打开 http://192.168.4.1
 *========================================================================*/

#include <WiFi.h>
#include <WebServer.h>
#include <HTTPUpdateServer.h>
#include <DNSServer.h>
#include <EEPROM.h>
#include <stdarg.h>
#include <string.h>

#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

typedef unsigned char  u8;
typedef unsigned int   u16;
typedef unsigned long  u32;

/*========================================================================
 * 一、WiFi / OTA / 网页服务参数
 *========================================================================*/
#define WIFI_AP_SSID            "RC-CAR-SOFTSTART"
#define WIFI_AP_PASS            "12345678"       /* 至少 8 位; 留空则为开放网络 */
#define WIFI_AP_CHANNEL         1
#define WIFI_AP_MAX_CLIENT      4
#define WIFI_AP_IP              IPAddress(192, 168, 4, 1)
#define WIFI_AP_GATEWAY         IPAddress(192, 168, 4, 1)
#define WIFI_AP_MASK            IPAddress(255, 255, 255, 0)
#define HTTP_PORT               80
#define SSE_PORT                81               /* 独立端口推送状态与日志, 不阻塞网页和 OTA */
#define CAPTIVE_PORTAL_ENABLE   1                /* 1=手机连热点自动弹出配置页 */
#define OTA_PATH                "/update"
#define OTA_USER                ""               /* 留空免认证; 如需密码填此处与下项 */
#define OTA_PASS                ""
#define OTA_PREPARE_LOCK_MS     60000UL          /* 进入升级模式后保持停机的保护时间 */

/*========================================================================
 * 二、引脚定义 (ESP32-C3)
 *========================================================================*/
#define PIN_RPWM                6
#define PIN_LPWM                7
#define PIN_EN                  10
#define PIN_ADC_MPLUS           0                /* ADC1_CH0 */
#define PIN_ADC_MMINUS          1                /* ADC1_CH1 */
#define PIN_ADC_IS              3                /* ADC1_CH2 */
#define PIN_ADC_BATT            4                /* ADC1_CH3 */
#define STATUS_LED_ENABLE       0                /* 1=启用 GPIO5 状态灯, 按实际板子改 */
#define PIN_LED                 5

/*========================================================================
 * 三、LEDC 硬件 PWM 参数
 *   80MHz / 16000Hz / 1024 = 4.88, 分频器可实现, 10 位分辨率
 *========================================================================*/
#define LEDC_CH_RPWM            0
#define LEDC_CH_LPWM            1
#define PWM_FREQ_HZ             16000UL          /* 16kHz, 高于人耳听觉 */
#define PWM_RESOLUTION_BITS     10
#define PWM_MAX_DUTY            ((1UL << PWM_RESOLUTION_BITS) - 1UL)

#define DUTY_SCALE              10000UL          /* 内部占空比刻度: 10000 = 100.00% */
#define DUTY_LIMIT_DEFAULT      10000UL          /* BTS7960 高边为 P 管, 可到 100% */
#define DUTY_START_KICK         0UL              /* 起步最小台阶, 0=纯线性最柔和 */
#define DUTY_TO_LEDC(d)         ((u32)(d) * PWM_MAX_DUTY / DUTY_SCALE)

/*========================================================================
 * 四、加减速斜坡默认参数 (单位 ms, 网页可在线调整并保存)
 *========================================================================*/
#define ACCEL_TIME_MS_DEFAULT   2000UL           /* 0 -> 100% 缓加速时间 */
#define DECEL_TIME_MS_DEFAULT   1800UL           /* 松手后 100% -> 0 缓减速时间 */
#define REVERSE_DECEL_MS_DEFAULT 400UL           /* 换向前的快速归零时间 */
#define REVERSE_ZERO_WAIT_MS_DEFAULT 300UL       /* 归零后等待时间, 再反向 */
#define CMD_DEBOUNCE_MS         30               /* 指令防抖, 防遥控抖动 */

/*========================================================================
 * 五、指令采集与松手识别参数
 *   松手判定用 "M+ 与 M- 对称", 同时兼容 0/0 与 12/12
 *========================================================================*/
#define ADC_VREF_MV             3300UL           /* 11dB 衰减标称满量程, 实测偏高可改 3100 */
#define BOARD_VOLT_MV           12000UL          /* 原车电池标称电压 */
#define DIVIDER_TOP_K           100UL            /* 分压上臂 100k */
#define DIVIDER_BOT_K           10UL             /* 分压下臂 10k */
#define ADC_MAX_CODE            4095UL           /* 12 位 ADC 满码 */
#define ADC_FULL_DUTY_CODE      ((u32)ADC_MAX_CODE * BOARD_VOLT_MV * DIVIDER_BOT_K \
                                 / (DIVIDER_TOP_K + DIVIDER_BOT_K) / ADC_VREF_MV)  /* 约 1354 */

#define SYMMETRY_DIFF_DEFAULT   40               /* M+/M- 差值小于此值判松手, 约 3% 占空比 */
#define ADC_SAMPLE_INTERVAL_MS  20               /* 4 通道轮询周期 */
#define ADC_SAMPLE_AVG          4                /* 每通道连续采样次数取平均 */
#define ADC_FILTER_SHIFT        2                /* 一阶滤波: new = (old*3 + raw)/4 */
#define TARGET_FROM_ADC(code)   ((u32)(code) * DUTY_SCALE / ADC_FULL_DUTY_CODE)

/*========================================================================
 * 六、电流保护默认参数 (BTS7960 IS 脚, 未接线时保持关闭)
 *   IS 经 100k/10k 分压后送 GPIO3; 典型 RIS=1k 时 V_IS ≈ I/8.5
 *   20A -> 2.35V -> 分压后 0.214V -> ADC 约 265
 *   首次使用请串表标定 IS_OVERLOAD_CODE_DEFAULT
 *========================================================================*/
#define CURRENT_PROTECT_ENABLE_DEFAULT  0
#define IS_OVERLOAD_CODE_DEFAULT        265
#define IS_DEBOUNCE_MS                  20
#define FAULT_LOCK_MS                   2000UL

/*========================================================================
 * 七、调试与存储参数
 *========================================================================*/
#define DEBUG_SERIAL_ENABLE     1
#define UART_BAUD               115200UL
#define STATUS_PUSH_MS          200              /* 网页状态刷新周期 */
#define LOG_BUF_LINES           60               /* 网页可回溯的历史日志条数 */
#define LOG_LINE_LEN            128
#define EEPROM_SIZE             256
#define EEPROM_MAGIC            0x52434333UL     /* "RCC3", 用于判断参数是否已初始化 */
#define CONFIG_VERSION          3

/*========================================================================
 * 八、命令与状态枚举
 *========================================================================*/
#define CMD_STOP                0
#define CMD_FWD                 1
#define CMD_REV                 2

#define ST_STOP                 0
#define ST_ACCEL                1
#define ST_RUN                  2
#define ST_DECEL                3
#define ST_REV_PREPARE          4
#define ST_REV_WAIT             5
#define ST_FAULT                6

static const char *state_name[] = {
    "STOP", "ACCEL", "RUN", "DECEL", "REV_PREPARE", "REV_WAIT", "FAULT"
};

/*========================================================================
 * 九、数据结构
 *========================================================================*/
typedef struct {
    u32 magic;
    u16 version;
    u16 accel_ms;
    u16 decel_ms;
    u16 rev_decel_ms;
    u16 rev_wait_ms;
    u16 duty_limit;
    u16 symmetry_diff;
    u16 is_overload_code;
    u8  current_protect;
    u8  reserved;
} Config;

typedef struct {
    u32 seq;
    u32 ts;
    char text[LOG_LINE_LEN];
} LogLine;

/*========================================================================
 * 十、全局变量
 *========================================================================*/
static Config cfg;

static volatile u16 g_adc_fwd  = 0;
static volatile u16 g_adc_rev  = 0;
static volatile u16 g_adc_is   = 0;
static volatile u16 g_adc_batt = 0;

static volatile u8  g_cmd_now    = CMD_STOP;
static volatile u8  g_cmd_stable = CMD_STOP;
static volatile u16 g_cmd_count  = 0;
static volatile u8  g_dir        = CMD_FWD;
static volatile u8  g_state      = ST_STOP;
static volatile u32 g_duty       = 0;
static volatile u32 g_target     = 0;
static volatile u16 g_wait_ms    = 0;
static volatile u16 g_fault_ms   = 0;
static volatile u8  g_release_level = 0;
static volatile u8  g_ota_lock   = 0;

static u32 g_accel_step = DUTY_SCALE / ACCEL_TIME_MS_DEFAULT;
static u32 g_decel_step = DUTY_SCALE / DECEL_TIME_MS_DEFAULT;
static u32 g_rev_decel_step = DUTY_SCALE / REVERSE_DECEL_MS_DEFAULT;
static u32 g_ota_lock_until = 0;

static u32 g_sm_last_ms = 0;
static u32 g_adc_last_ms = 0;
static u32 g_status_last_ms = 0;
static u32 g_log_seq = 0;

static LogLine g_logs[LOG_BUF_LINES];
static int g_log_head = 0;
static int g_log_count = 0;

static WebServer server(HTTP_PORT);
static HTTPUpdateServer httpUpdater;
static DNSServer dnsServer;
static WiFiServer sseServer(SSE_PORT);
static WiFiClient sseClient;
static u32 sse_last_seq = 0;
static u32 sse_last_push_ms = 0;

/*========================================================================
 * 十一、日志: 同时写串口与环形缓冲, 由 SSE 推送到手机网页
 *========================================================================*/
static void log_printf(const char *fmt, ...)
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

/*========================================================================
 * 十二、配置保存 / 读取 (EEPROM)
 *========================================================================*/
static void config_apply_steps(void)
{
    if (cfg.accel_ms < 100)
    {
        cfg.accel_ms = 100;
    }
    if (cfg.decel_ms < 100)
    {
        cfg.decel_ms = 100;
    }
    if (cfg.rev_decel_ms < 50)
    {
        cfg.rev_decel_ms = 50;
    }
    if (cfg.rev_wait_ms < 50)
    {
        cfg.rev_wait_ms = 50;
    }
    if (cfg.duty_limit < 100)
    {
        cfg.duty_limit = 100;
    }
    if (cfg.duty_limit > DUTY_LIMIT_DEFAULT)
    {
        cfg.duty_limit = DUTY_LIMIT_DEFAULT;
    }
    if (cfg.symmetry_diff < 1)
    {
        cfg.symmetry_diff = 1;
    }
    if (cfg.symmetry_diff > 500)
    {
        cfg.symmetry_diff = 500;
    }
    if (cfg.current_protect > 1)
    {
        cfg.current_protect = 0;
    }

    g_accel_step = DUTY_SCALE / cfg.accel_ms;
    g_decel_step = DUTY_SCALE / cfg.decel_ms;
    g_rev_decel_step = DUTY_SCALE / cfg.rev_decel_ms;
}

static void config_set_default(void)
{
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic = EEPROM_MAGIC;
    cfg.version = CONFIG_VERSION;
    cfg.accel_ms = ACCEL_TIME_MS_DEFAULT;
    cfg.decel_ms = DECEL_TIME_MS_DEFAULT;
    cfg.rev_decel_ms = REVERSE_DECEL_MS_DEFAULT;
    cfg.rev_wait_ms = REVERSE_ZERO_WAIT_MS_DEFAULT;
    cfg.duty_limit = DUTY_LIMIT_DEFAULT;
    cfg.symmetry_diff = SYMMETRY_DIFF_DEFAULT;
    cfg.is_overload_code = IS_OVERLOAD_CODE_DEFAULT;
    cfg.current_protect = CURRENT_PROTECT_ENABLE_DEFAULT;
    config_apply_steps();
}

static void config_load(void)
{
    Config tmp;

    EEPROM.begin(EEPROM_SIZE);
    EEPROM.get(0, tmp);

    if (tmp.magic == EEPROM_MAGIC && tmp.version == CONFIG_VERSION)
    {
        cfg = tmp;
        config_apply_steps();
        log_printf("EEPROM config loaded");
    }
    else
    {
        config_set_default();
        EEPROM.put(0, cfg);
        EEPROM.commit();
        log_printf("EEPROM init default config");
    }
}

static void config_save(void)
{
    cfg.magic = EEPROM_MAGIC;
    cfg.version = CONFIG_VERSION;
    config_apply_steps();
    EEPROM.put(0, cfg);
    EEPROM.commit();
}

/*========================================================================
 * 十三、底层初始化与 LEDC PWM 输出
 *========================================================================*/
static void gpio_init(void)
{
    /* 上电第一时间把驱动关断, 防止启动瞬间电机猛冲 */
    pinMode(PIN_EN, OUTPUT);
    digitalWrite(PIN_EN, LOW);

    pinMode(PIN_RPWM, OUTPUT);
    digitalWrite(PIN_RPWM, LOW);

    pinMode(PIN_LPWM, OUTPUT);
    digitalWrite(PIN_LPWM, LOW);

#if STATUS_LED_ENABLE
    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, HIGH);
#endif

    pinMode(PIN_ADC_MPLUS, INPUT);
    pinMode(PIN_ADC_MMINUS, INPUT);
    pinMode(PIN_ADC_IS, INPUT);
    pinMode(PIN_ADC_BATT, INPUT);
}

static void pwm_init(void)
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(PIN_RPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttach(PIN_LPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcWrite(PIN_RPWM, 0);
    ledcWrite(PIN_LPWM, 0);
#else
    ledcSetup(LEDC_CH_RPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcSetup(LEDC_CH_LPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttachPin(PIN_RPWM, LEDC_CH_RPWM);
    ledcAttachPin(PIN_LPWM, LEDC_CH_LPWM);
    ledcWrite(LEDC_CH_RPWM, 0);
    ledcWrite(LEDC_CH_LPWM, 0);
#endif
}

static void pwm_write_pin(u8 pin, u32 level)
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWrite(pin, level);
#else
    if (pin == PIN_RPWM)
    {
        ledcWrite(LEDC_CH_RPWM, level);
    }
    else
    {
        ledcWrite(LEDC_CH_LPWM, level);
    }
#endif
}

static void pwm_stop_output(void)
{
    pwm_write_pin(PIN_RPWM, 0);
    pwm_write_pin(PIN_LPWM, 0);
}

static void pwm_apply_output(void)
{
    u32 level;

    if (g_state == ST_STOP || g_state == ST_REV_WAIT || g_state == ST_FAULT || g_ota_lock)
    {
        pwm_stop_output();
        return;
    }

    level = DUTY_TO_LEDC(g_duty);

    if (g_dir == CMD_FWD)
    {
        pwm_write_pin(PIN_RPWM, level);
        pwm_write_pin(PIN_LPWM, 0);
    }
    else
    {
        pwm_write_pin(PIN_RPWM, 0);
        pwm_write_pin(PIN_LPWM, level);
    }
}

/*========================================================================
 * 十四、ADC 采样 (ADC1, 与 WiFi 不冲突)
 *========================================================================*/
static void adc_init(void)
{
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_ADC_MPLUS, ADC_11db);
    analogSetPinAttenuation(PIN_ADC_MMINUS, ADC_11db);
    analogSetPinAttenuation(PIN_ADC_IS, ADC_11db);
    analogSetPinAttenuation(PIN_ADC_BATT, ADC_11db);
}

static u16 adc_read_avg(u8 pin)
{
    u32 sum = 0;
    int i;

    analogRead(pin);                  /* 丢弃第一次, 让多路开关与采样电容稳定 */
    for (i = 0; i < ADC_SAMPLE_AVG; i++)
    {
        sum += analogRead(pin);
    }
    return (u16)(sum / ADC_SAMPLE_AVG);
}

static u16 adc_filter(u16 old_val, u16 raw_val)
{
    u32 sum;

    sum = (u32)old_val * 3 + raw_val;
    return (u16)(sum >> ADC_FILTER_SHIFT);
}

static void adc_sample_all(void)
{
    g_adc_fwd = adc_filter(g_adc_fwd, adc_read_avg(PIN_ADC_MPLUS));
    g_adc_rev = adc_filter(g_adc_rev, adc_read_avg(PIN_ADC_MMINUS));
    g_adc_is  = adc_filter(g_adc_is,  adc_read_avg(PIN_ADC_IS));
    g_adc_batt = adc_filter(g_adc_batt, adc_read_avg(PIN_ADC_BATT));
}

/*========================================================================
 * 十五、指令解析 (在 1ms 中断里调用)
 *   判据: M+ 与 M- 差值小于 cfg.symmetry_diff 视为松手/对称态
 *   这样 0/0 和 12/12 两种松手形态都能自动兼容
 *========================================================================*/
static void parse_command(void)
{
    u16 diff;
    u16 high;
    u32 target;
    u8  new_cmd;

    if (g_adc_fwd > g_adc_rev)
    {
        diff = (u16)(g_adc_fwd - g_adc_rev);
    }
    else
    {
        diff = (u16)(g_adc_rev - g_adc_fwd);
    }

    if (diff < cfg.symmetry_diff)
    {
        new_cmd = CMD_STOP;
        target = 0;

        /* 记录松手时的实际对称电平, 供网页确认现场是 0/0 还是 12/12 */
        if (g_adc_fwd > g_adc_rev)
        {
            g_release_level = g_adc_fwd;
        }
        else
        {
            g_release_level = g_adc_rev;
        }
    }
    else if (g_adc_fwd > g_adc_rev)
    {
        new_cmd = CMD_FWD;
        high = g_adc_fwd;
        target = TARGET_FROM_ADC(high);
        if (target > cfg.duty_limit)
        {
            target = cfg.duty_limit;
        }
    }
    else
    {
        new_cmd = CMD_REV;
        high = g_adc_rev;
        target = TARGET_FROM_ADC(high);
        if (target > cfg.duty_limit)
        {
            target = cfg.duty_limit;
        }
    }

    if (new_cmd == g_cmd_now)
    {
        if (g_cmd_count < CMD_DEBOUNCE_MS)
        {
            g_cmd_count++;
        }
    }
    else
    {
        g_cmd_now = new_cmd;
        g_cmd_count = 0;
    }

    if (g_cmd_count >= CMD_DEBOUNCE_MS)
    {
        g_cmd_stable = new_cmd;
        g_target = target;
    }
}

/*========================================================================
 * 十六、状态机 (每 1ms 执行一次, 由 millis() 增量驱动)
 *========================================================================*/
static void state_machine_1ms(void)
{
    u8 old_state;

    /* 1. OTA 升级期间强制停机 */
    if (g_ota_lock)
    {
        pwm_stop_output();
        return;
    }

    /* 2. 故障锁存处理 */
    if (g_state == ST_FAULT)
    {
        pwm_stop_output();
        if (g_wait_ms > 0)
        {
            g_wait_ms--;
        }
        else
        {
            g_state = ST_STOP;
            g_duty = 0;
            g_fault_ms = 0;
            digitalWrite(PIN_EN, HIGH);
            log_printf("Fault cleared, driver enabled");
        }
        return;
    }

    /* 3. 硬件过流保护 (IS 脚, 可选) */
    if (cfg.current_protect)
    {
        if (g_adc_is > cfg.is_overload_code)
        {
            if (g_fault_ms < IS_DEBOUNCE_MS)
            {
                g_fault_ms++;
            }
            else
            {
                g_state = ST_FAULT;
                g_wait_ms = FAULT_LOCK_MS;
                digitalWrite(PIN_EN, LOW);
                pwm_stop_output();
                log_printf("Overcurrent! IS=%u limit=%u", g_adc_is, cfg.is_overload_code);
                return;
            }
        }
        else
        {
            g_fault_ms = 0;
        }
    }

    /* 4. 解析指令与防抖 */
    parse_command();

    old_state = g_state;

    /* 5. 换向等待: 归零后保持关断, 计时到再切换方向 */
    if (g_state == ST_REV_WAIT)
    {
        if (g_cmd_stable == CMD_STOP)
        {
            g_state = ST_STOP;
            g_duty = 0;
            pwm_stop_output();
            return;
        }

        if (g_wait_ms > 0)
        {
            g_wait_ms--;
            pwm_stop_output();
            return;
        }

        g_dir = g_cmd_stable;
        g_duty = DUTY_START_KICK;
        g_state = ST_ACCEL;
        pwm_apply_output();
        return;
    }

    /* 6. 松手: 缓降到 0, 之后两路 PWM=0 自由滑行 */
    if (g_cmd_stable == CMD_STOP)
    {
        if (g_duty > 0)
        {
            if (g_duty > g_decel_step)
            {
                g_duty = g_duty - g_decel_step;
            }
            else
            {
                g_duty = 0;
            }
            g_state = ST_DECEL;
        }
        else
        {
            g_duty = 0;
            g_state = ST_STOP;
        }
        pwm_apply_output();
        if (old_state != g_state && g_state == ST_STOP)
        {
            log_printf("Coast stop, REL=%u", g_release_level);
        }
        return;
    }

    /* 7. 从静止起步: 不需要换向等待 */
    if (g_state == ST_STOP)
    {
        g_dir = g_cmd_stable;
        g_duty = DUTY_START_KICK;
        g_state = ST_ACCEL;
        pwm_apply_output();
        if (g_dir == CMD_FWD)
        {
            log_printf("Start FWD, target=%u%%", (unsigned)(g_target / 100));
        }
        else
        {
            log_printf("Start REV, target=%u%%", (unsigned)(g_target / 100));
        }
        return;
    }

    /* 8. 方向与当前输出相反: 先按较快斜率归零, 再进入换向等待 */
    if (g_cmd_stable != g_dir)
    {
        if (g_duty > 0)
        {
            if (g_duty > g_rev_decel_step)
            {
                g_duty = g_duty - g_rev_decel_step;
            }
            else
            {
                g_duty = 0;
            }
            g_state = ST_REV_PREPARE;
        }
        else
        {
            g_state = ST_REV_PREPARE;
        }

        if (g_duty == 0)
        {
            g_wait_ms = cfg.rev_wait_ms;
            g_state = ST_REV_WAIT;
            pwm_stop_output();
        }
        else
        {
            pwm_apply_output();
        }
        return;
    }

    /* 9. 同向运行: 按斜坡趋近目标占空比 */
    if (g_duty < g_target)
    {
        g_duty = g_duty + g_accel_step;
        if (g_duty > g_target)
        {
            g_duty = g_target;
        }
        g_state = ST_ACCEL;
    }
    else if (g_duty > g_target)
    {
        if (g_duty > g_decel_step)
        {
            g_duty = g_duty - g_decel_step;
        }
        else
        {
            g_duty = g_target;
        }
        g_state = ST_DECEL;
    }
    else
    {
        g_state = ST_RUN;
    }

    pwm_apply_output();
}

static void state_machine_tick(void)
{
    u32 now = millis();
    u32 dt = now - g_sm_last_ms;

    g_sm_last_ms = now;
    if (dt > 50)
    {
        dt = 50;                      /* WiFi 阻塞时限制单帧步进, 防止斜坡跳变 */
    }
    while (dt > 0)
    {
        state_machine_1ms();
        dt--;
    }
}

/*========================================================================
 * 十七、SSE 实时状态与日志推送 (独立端口 81)
 *========================================================================*/
static void sse_send_log(WiFiClient &client, const LogLine &line)
{
    client.printf("id: %lu\nevent: log\ndata: %lu|%s\n\n",
                  (unsigned long)line.seq,
                  (unsigned long)line.ts,
                  line.text);
}

static void sse_send_status(WiFiClient &client)
{
    u32 duty_int = g_duty / 100;
    u32 duty_frac = g_duty % 100;
    u32 target_int = g_target / 100;
    u32 target_frac = g_target % 100;
    u32 batt_mv = (u32)g_adc_batt * ADC_VREF_MV * (DIVIDER_TOP_K + DIVIDER_BOT_K)
                  / DIVIDER_BOT_K / ADC_MAX_CODE;
    const char *dir_name = "STOP";

    if (g_cmd_stable == CMD_FWD)
    {
        dir_name = "FWD";
    }
    else if (g_cmd_stable == CMD_REV)
    {
        dir_name = "REV";
    }

    client.printf("event: status\ndata: "
                  "{\"run_ms\":%lu,\"state\":%u,\"state_name\":\"%s\","
                  "\"dir\":%u,\"dir_name\":\"%s\",\"duty\":%lu.%02lu,"
                  "\"target\":%lu.%02lu,\"adc_fwd\":%u,\"adc_rev\":%u,"
                  "\"rel\":%u,\"is\":%u,\"batt_mv\":%lu,"
                  "\"heap\":%u,\"clients\":%u,\"ota_lock\":%u,"
                  "\"accel_ms\":%u,\"decel_ms\":%u}\n\n",
                  (unsigned long)millis(),
                  (unsigned)g_state, state_name[g_state],
                  (unsigned)g_dir, dir_name,
                  (unsigned long)duty_int, (unsigned long)duty_frac,
                  (unsigned long)target_int, (unsigned long)target_frac,
                  (unsigned)g_adc_fwd, (unsigned)g_adc_rev,
                  (unsigned)g_release_level, (unsigned)g_adc_is,
                  (unsigned long)batt_mv,
                  (unsigned)ESP.getFreeHeap(),
                  (unsigned)WiFi.softAPgetStationNum(),
                  (unsigned)g_ota_lock,
                  (unsigned)cfg.accel_ms, (unsigned)cfg.decel_ms);
}

static void sse_accept_client(void)
{
    String req;
    u32 last = 0;
    int pos;
    int start;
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
        if (g_logs[idx].seq > last)
        {
            sse_send_log(sseClient, g_logs[idx]);
            sse_last_seq = g_logs[idx].seq;
        }
    }
    if (last >= g_log_seq)
    {
        sse_last_seq = last;
    }

    sse_last_push_ms = 0;
    log_printf("Web monitor connected");
}

static void sse_tick(void)
{
    u32 now = millis();
    int start;
    int i;

    if (!sseClient || !sseClient.connected())
    {
        sseClient.stop();
        sse_accept_client();
        return;
    }

    /* 增量推送新日志 */
    if (sse_last_seq < g_log_seq)
    {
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
            if (g_logs[idx].seq > sse_last_seq)
            {
                if (sse_send_log(sseClient, g_logs[idx]) == 0)
                {
                    sseClient.stop();
                    return;
                }
                sse_last_seq = g_logs[idx].seq;
            }
        }
    }

    /* 定时推送状态 */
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
 * 十八、网页 HTML (PROGMEM)
 *========================================================================*/
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>遥控车缓启动控制器 ESP32-C3</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#0f141b;color:#e6edf5;font:14px/1.5 -apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;padding:14px}
h1{font-size:18px;margin:0 0 4px;color:#4fc3f7}
.sub{color:#8b9bb0;font-size:12px;margin-bottom:14px}
.card{background:#18202a;border:1px solid #2a3645;border-radius:10px;padding:12px;margin-bottom:12px}
.card h2{font-size:14px;margin:0 0 10px;color:#7dd3fc;border-bottom:1px solid #2a3645;padding-bottom:6px}
.grid{display:grid;grid-template-columns:repeat(2,1fr);gap:8px}
.item{background:#111824;border-radius:6px;padding:7px 9px}
.k{color:#8b9bb0;font-size:11px}
.v{font-size:16px;font-weight:600;color:#f0f6fc;word-break:break-all}
.badge{display:inline-block;padding:1px 7px;border-radius:4px;background:#1e3a5f;color:#7dd3fc;font-size:12px}
label{display:block;font-size:12px;color:#9fb0c4;margin-top:8px}
input{width:100%;background:#0f1620;border:1px solid #344254;border-radius:5px;color:#e6edf5;padding:6px 8px;font-size:14px}
.row{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
button{background:#1d6fbd;color:#fff;border:0;border-radius:6px;padding:9px 12px;font-size:14px;cursor:pointer;margin-top:12px;width:100%}
button:hover{background:#2680d6}
button.sec{background:#334155}
button.warn{background:#b45309}
#log{height:230px;overflow-y:auto;background:#0a0f16;border:1px solid #263241;border-radius:6px;padding:8px;font:12px/1.45 Consolas,Monaco,monospace;white-space:pre-wrap;word-break:break-all}
#log div{border-bottom:1px solid #16202b;padding:2px 0}
.t{color:#64748b}
.ok{color:#4ade80}
.err{color:#f87171}
.tip{font-size:12px;color:#8b9bb0;margin-top:8px}
</style>
</head>
<body>
<h1>遥控车缓启动控制器</h1>
<div class="sub">ESP32-C3 &nbsp;|&nbsp; AP: RC-CAR-SOFTSTART &nbsp;|&nbsp; <span id="ip"></span> &nbsp;|&nbsp; 在线 <span id="uptime">0s</span></div>

<div class="card">
<h2>实时运行状态</h2>
<div class="grid">
<div class="item"><div class="k">方向 / 状态</div><div class="v"><span class="badge" id="dir">-</span> <span class="badge" id="state">-</span></div></div>
<div class="item"><div class="k">输出占空比</div><div class="v" id="duty">0.00%</div></div>
<div class="item"><div class="k">目标占空比</div><div class="v" id="target">0.00%</div></div>
<div class="item"><div class="k">电池电压</div><div class="v" id="batt">- V</div></div>
<div class="item"><div class="k">M+ / M- ADC</div><div class="v" id="adc">- / -</div></div>
<div class="item"><div class="k">松手电平 REL</div><div class="v" id="rel">-</div></div>
<div class="item"><div class="k">IS 电流 ADC</div><div class="v" id="is">-</div></div>
<div class="item"><div class="k">客户端 / 空闲内存</div><div class="v" id="mem">- / -</div></div>
</div>
<div class="tip" id="relhint">REL 接近 0 表示原车松手为 0/0；接近满码 1354 表示 12/12</div>
</div>

<div class="card">
<h2>运行参数 (保存到 EEPROM)</h2>
<div class="row">
<div><label>缓加速时间 ms (起步)</label><input id="accel_ms" type="number" min="100" max="10000"></div>
<div><label>缓减速时间 ms (松手)</label><input id="decel_ms" type="number" min="100" max="10000"></div>
<div><label>换向归零时间 ms</label><input id="rev_decel_ms" type="number" min="50" max="5000"></div>
<div><label>换向等待时间 ms</label><input id="rev_wait_ms" type="number" min="50" max="5000"></div>
<div><label>最大占空比 %</label><input id="duty_limit_pct" type="number" min="1" max="100"></div>
<div><label>松手对称判据 ADC 码</label><input id="symmetry_diff" type="number" min="1" max="500"></div>
<div><label>过流保护 0=关 1=开</label><input id="current_protect" type="number" min="0" max="1"></div>
<div><label>过流阈值 IS ADC 码</label><input id="is_overload_code" type="number" min="1" max="4095"></div>
</div>
<button id="btn_save">保存参数并生效</button>
<div class="row">
<button id="btn_reset" class="sec">恢复默认参数</button>
<button id="btn_ota" class="warn">进入 OTA 升级模式</button>
</div>
</div>

<div class="card">
<h2>实时日志</h2>
<div id="log"></div>
<div class="tip">日志同时输出到板子 USB 串口 115200；OTA 上传 .bin 后自动重启生效</div>
</div>

<script>
var lastSeq = 0;
var el = function(id){ return document.getElementById(id); };
el('ip').textContent = location.host;

function fmtTime(ms){
  var s = Math.floor(ms/1000);
  if (s < 60) return s + 's';
  var m = Math.floor(s/60);
  if (m < 60) return m + 'm' + (s%60) + 's';
  return Math.floor(m/60) + 'h' + (m%60) + 'm';
}

function addLog(text){
  var parts = text.split('|');
  var ts = parts[0];
  var msg = parts.slice(1).join('|');
  var d = document.createElement('div');
  var t = document.createElement('span');
  t.className = 't';
  t.textContent = '[' + fmtTime(Number(ts) || 0) + '] ';
  d.appendChild(t);
  d.appendChild(document.createTextNode(msg));
  var box = el('log');
  box.appendChild(d);
  while (box.childNodes.length > 120) box.removeChild(box.firstChild);
  box.scrollTop = box.scrollHeight;
}

function applyCfg(c){
  el('accel_ms').value = c.accel_ms;
  el('decel_ms').value = c.decel_ms;
  el('rev_decel_ms').value = c.rev_decel_ms;
  el('rev_wait_ms').value = c.rev_wait_ms;
  el('duty_limit_pct').value = Math.round(c.duty_limit / 100);
  el('symmetry_diff').value = c.symmetry_diff;
  el('current_protect').value = c.current_protect;
  el('is_overload_code').value = c.is_overload_code;
}

function connect(){
  var es = new EventSource('http://' + location.hostname + ':81/?last=' + lastSeq);
  es.addEventListener('status', function(e){
    var s = JSON.parse(e.data);
    el('uptime').textContent = fmtTime(s.run_ms);
    el('dir').textContent = s.dir_name;
    el('state').textContent = s.state_name;
    el('duty').textContent = s.duty.toFixed(2) + '%';
    el('target').textContent = s.target.toFixed(2) + '%';
    el('batt').textContent = (s.batt_mv / 1000).toFixed(2) + ' V';
    el('adc').textContent = s.adc_fwd + ' / ' + s.adc_rev;
    el('rel').textContent = s.rel;
    el('is').textContent = s.is;
    el('mem').textContent = s.clients + ' / ' + Math.round(s.heap/1024) + ' KB';
  });
  es.addEventListener('log', function(e){
    lastSeq = Number(e.lastEventId);
    addLog(e.data);
  });
}

function loadCfg(){
  fetch('/api/config').then(function(r){ return r.json(); }).then(applyCfg);
}

loadCfg();
connect();

el('btn_save').onclick = function(){
  var c = {
    accel_ms: Number(el('accel_ms').value),
    decel_ms: Number(el('decel_ms').value),
    rev_decel_ms: Number(el('rev_decel_ms').value),
    rev_wait_ms: Number(el('rev_wait_ms').value),
    duty_limit: Number(el('duty_limit_pct').value) * 100,
    symmetry_diff: Number(el('symmetry_diff').value),
    current_protect: Number(el('current_protect').value),
    is_overload_code: Number(el('is_overload_code').value)
  };
  fetch('/api/config', {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(c)})
    .then(function(r){ return r.text(); })
    .then(function(t){ alert(t); });
};

el('btn_reset').onclick = function(){
  if (!confirm('确定恢复默认参数？')) return;
  fetch('/api/reset').then(function(r){ return r.text(); }).then(function(t){
    loadCfg();
    alert(t);
  });
};

el('btn_ota').onclick = function(){
  if (!confirm('进入升级模式后电机将停机。确定继续？')) return;
  fetch('/api/ota', {method:'POST'}).then(function(r){ return r.text(); }).then(function(){
    location.href = '/update';
  });
};
</script>
</body>
</html>
)rawliteral";

/*========================================================================
 * 十九、HTTP 路由
 *========================================================================*/
static void handle_root(void)
{
    server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

static void handle_status(void)
{
    u32 duty_int = g_duty / 100;
    u32 duty_frac = g_duty % 100;
    u32 batt_mv = (u32)g_adc_batt * ADC_VREF_MV * (DIVIDER_TOP_K + DIVIDER_BOT_K)
                  / DIVIDER_BOT_K / ADC_MAX_CODE;
    String out;

    out = "{";
    out += "\"state\":" + String(g_state) + ",";
    out += "\"dir\":" + String(g_dir) + ",";
    out += "\"duty\":" + String(duty_int) + "." + String(duty_frac) + ",";
    out += "\"adc_fwd\":" + String(g_adc_fwd) + ",";
    out += "\"adc_rev\":" + String(g_adc_rev) + ",";
    out += "\"rel\":" + String(g_release_level) + ",";
    out += "\"is\":" + String(g_adc_is) + ",";
    out += "\"batt_mv\":" + String(batt_mv) + ",";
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
    out += "\"rev_decel_ms\":" + String(cfg.rev_decel_ms) + ",";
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

    idx = body.indexOf("\"rev_decel_ms\"");
    if (idx >= 0) cfg.rev_decel_ms = (u16)atol(body.c_str() + idx + 15);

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
    log_printf("Config saved: acc=%u dec=%u lim=%u sym=%u cp=%u is=%u",
               cfg.accel_ms, cfg.decel_ms, cfg.duty_limit,
               cfg.symmetry_diff, cfg.current_protect, cfg.is_overload_code);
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
    g_ota_lock = 1;
    g_ota_lock_until = millis() + OTA_PREPARE_LOCK_MS;
    pwm_stop_output();
    log_printf("OTA mode entered, motor locked");
    server.send(200, "text/plain; charset=utf-8", "电机已停机，即将跳转升级页面");
}

/*========================================================================
 * 二十、初始化与主循环
 *========================================================================*/
void setup(void)
{
    gpio_init();                      /* 最先执行, 确保电机不会上电猛冲 */
    pwm_init();
    adc_init();

#if DEBUG_SERIAL_ENABLE
    Serial.begin(UART_BAUD);
    delay(50);
#endif

    config_load();
    g_sm_last_ms = millis();
    g_adc_last_ms = g_sm_last_ms;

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
    httpUpdater.setup(&server, OTA_PATH, OTA_USER, OTA_PASS);
    server.begin();
    sseServer.begin();

    log_printf("Boot OK: ESP32-C3, AP=%s, IP=%s", WIFI_AP_SSID, WiFi.softAPIP().toString().c_str());
    log_printf("PWM=%luHz/%dbit, ADC_FULL=%lu, REL will show release level",
               PWM_FREQ_HZ, PWM_RESOLUTION_BITS, (unsigned long)ADC_FULL_DUTY_CODE);

    digitalWrite(PIN_EN, HIGH);       /* 最后才使能 BTS7960 */

#if STATUS_LED_ENABLE
    digitalWrite(PIN_LED, LOW);
#endif
}

void loop(void)
{
    u32 now = millis();

#if CAPTIVE_PORTAL_ENABLE
    dnsServer.processNextRequest();
#endif
    server.handleClient();
    state_machine_tick();

    if (now - g_adc_last_ms >= ADC_SAMPLE_INTERVAL_MS)
    {
        g_adc_last_ms = now;
        adc_sample_all();
    }

    if (g_ota_lock && now > g_ota_lock_until)
    {
        g_ota_lock = 0;
        log_printf("OTA lock timeout, driver resumed");
    }

    sse_tick();
}
