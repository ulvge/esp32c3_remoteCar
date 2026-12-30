/*========================================================================
 * config.h - 全部硬件引脚、默认参数与编译开关
 * 调试时只需要改本文件里的宏定义
 *========================================================================*/
#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

typedef unsigned char        u8;
typedef unsigned int         u16;
typedef unsigned long        u32;
typedef unsigned long long   u64;

/*========================================================================
 * 一、WiFi / OTA / 网页服务参数
 *========================================================================*/
#define FW_VERSION              "2.1.0"          /* 固件版本号, OTA 后用于核对当前烧录版本 */
#define FW_BUILD_DATE           __DATE__         /* 编译日期, 由编译器自动生成 */
#define FW_BUILD_TIME           __TIME__         /* 编译时间, 由编译器自动生成 */

#define WIFI_AP_SSID            "jiajia"
#define WIFI_AP_PASS            "123456780"       /* 至少 8 位; 留空则为开放网络 */
#define WIFI_AP_CHANNEL         1
#define WIFI_AP_MAX_CLIENT      4
#define WIFI_AP_IP              IPAddress(192, 168, 4, 1)
#define WIFI_AP_GATEWAY         IPAddress(192, 168, 4, 1)
#define WIFI_AP_MASK            IPAddress(255, 255, 255, 0)
#define HTTP_PORT               80
#define SSE_PORT                81               /* 独立端口推送状态与日志, 不阻塞网页和 OTA */
#define CAPTIVE_PORTAL_ENABLE   1                /* 1=手机连热点自动弹出配置页 */
#define OTA_PATH                "/update"
#define OTA_PREPARE_LOCK_MS     60000UL          /* 进入升级模式后保持停机的保护时间 */
#define WEB_LOGIN_PASSWORD      "123456780"      /* 网页登录固定密码 (无需账号名) */
#define WEB_SESSION_COOKIE      "rc_car_session" /* 登录会话 Cookie 名 */
#define WEB_SESSION_MAX_AGE     86400            /* 登录保持时间, 秒; 重启后会话失效 */

/*========================================================================
 * 二、引脚定义 (ESP32-C3, 避开 strapping GPIO2/8/9 与 flash GPIO11~17)
 *========================================================================*/
#define PIN_BTS7960_RPWM                6         /* GPIO6  -> BTS7960 RPWM (正转 PWM) */
#define PIN_BTS7960_LPWM                7         /* GPIO7  -> BTS7960 LPWM (反转 PWM) */
#define PIN_BTS7960_ENABLE              10        /* GPIO10 -> BTS7960 R_EN / L_EN (两脚并接) */
#define PIN_ADC_RECEIVER_M_PLUS         0         /* GPIO0  <- 原车接收板 M+ (ADC1_CH0) */
#define PIN_ADC_RECEIVER_M_MINUS        1         /* GPIO1  <- 原车接收板 M- (ADC1_CH1) */
#define PIN_ADC_BTS7960_CURRENT_SENSE   3         /* GPIO3  <- BTS7960 IS 电流检测 (ADC1_CH2) */
#define PIN_ADC_BATTERY_VOLTAGE         4         /* GPIO4  <- 4S 铁锂电池分压采样 (ADC1_CH3) */
#define STATUS_LED_ENABLE               0         /* 1=启用状态指示灯, 按实际板子改 */
#define PIN_STATUS_LED                  5         /* GPIO5  -> 可选状态指示灯 */

/*========================================================================
 * 三、LEDC 硬件 PWM 参数
 *   80MHz / 16000Hz / 1024 = 4.88, 分频器可实现, 10 位分辨率
 *========================================================================*/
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
#define ACCEL_TIME_MS_DEFAULT       2000UL       /* 静止 -> 100% 缓加速时间 */
#define DECEL_TIME_MS_DEFAULT       1800UL       /* 松手后 100% -> 0 缓减速时间 */
#define BRAKE_DECEL_MS_DEFAULT      300UL        /* 前进中按后退(前方危险) 100% -> 0 急减速归零时间 */
#define REVERSE_ZERO_WAIT_MS_DEFAULT 300UL       /* 归零后等待时间, 再反向起步 */
#define REVERSE_ZERO_WAIT_MIN_MS    200UL        /* 换向死区安全下限 ms, 防止过短引发直通或过流故障 */
#define ACCEL_TIME_MS_MAX           10000UL      /* 加速时间上限 ms, 防止斜坡步进整数除法为 0 */
#define DECEL_TIME_MS_MAX           10000UL      /* 缓减速时间上限 ms */
#define BRAKE_DECEL_MS_MAX          5000UL       /* 急减速归零时间上限 ms */
#define REVERSE_ZERO_WAIT_MS_MAX    5000UL       /* 换向死区上限 ms */
#define CMD_DEBOUNCE_MS             10           /* 指令防抖, 防遥控抖动; 兼顾极短点按 */

/* 极短点按(点动)补偿: 缓加速下短按占空比太低无法起步, 松手时补一个最小可动脉冲 */
#define JOG_COMPENSATE_ENABLE       1            /* 1=启用点动微调: 短按后低速走约 2 秒再停 */
#define JOG_MAX_HOLD_MS             180          /* 按住短于此值视为点动 */
#define JOG_RAMP_UP_MS_DEFAULT      1000UL       /* 点动 0 -> 最高速 缓上升时间 ms */
#define JOG_RAMP_DOWN_MS_DEFAULT    1000UL       /* 点动 最高速 -> 0 缓下降时间 ms */
#define JOG_DUTY_MAX_DEFAULT        2500UL       /* 点动最高占空比 25% (约最低速 1 档典型值的 3/4), 固定不随档位变化 */

/* 摇摇车模式: 原板 M+/M- 主动 FWD<->REV 交替且无松手, 周期稳定时自动识别.
   识别后周期完全跟原板同步, 加减速斜率调大, 输出幅度钳位到网页设定的上限;
   换向归零与死区仍沿用常规参数, 不做缩短, 避免安全裕度不足 */
#define ROCK_MODE_ENABLE_DEFAULT    1            /* 1=启用摇摇车模式检测 */
#define ROCK_DUTY_LIMIT_DEFAULT     5000UL       /* 摇摇模式最高占空比 50%, 网页可调并持久化 */
#define ROCK_ACCEL_TIME_MS_DEFAULT  400UL        /* 摇摇模式 0 -> 100% 时间 ms */
#define ROCK_DECEL_TIME_MS_DEFAULT  400UL        /* 摇摇模式 100% -> 0 时间 ms */
#define ROCK_SAMPLE_COUNT           8            /* 半周期环形窗口长度 (至少 5) */
#define ROCK_SWITCH_MIN_MS          80UL         /* 半周期下限 ms, 低于此值视为抖动 */
#define ROCK_SWITCH_MAX_MS          2000UL       /* 半周期上限 ms, 超时视为非连续交替 */
#define ROCK_TOL_PCT                20           /* 2 周期一致性判据: 比例容差 % */
#define ROCK_TOL_ABS_MS             30           /* 2 周期一致性判据: 绝对容差 ms */
#define ROCK_EXIT_MISS_MS           2            /* 连续 N 次半周期不一致则退出摇摇模式 */

/* 特殊场景开关: 默认关闭的项需现场实测确认后再启用 */
#define FAULT_REQUIRE_RELEASE_ENABLE 1           /* 过流故障恢复后须松手一次才允许起步 */
#define DUAL_HIGH_FAULT_ENABLE       0           /* 1=检测到 M+/M- 同时为高时判输入异常 (仅松手为 0/0 时启用) */
#define DUAL_HIGH_MV                 8000UL      /* 双高异常判据电压 mV (约 900 码) */
#define DYNAMIC_FULL_DUTY_ENABLE     1           /* 1=用实时电池电压归一化 M+/M- 占空比 (推荐, 适应 11~14.6V) */
#define RECEIVER_OUTPUT_LOSS_PCT     97          /* 接收板输出相对电池电压的折算系数 %, 满档压降修正 */
#define BATTERY_PROTECT_ENABLE       0           /* 1=启用电池欠压/过压保护 (需先标定分压) */
#define BATTERY_LOW_MV               11000UL     /* 4S 铁锂欠压保护阈值, 11.0V (2.75V/串) */
#define BATTERY_HIGH_MV              15000UL     /* 4S 铁锂过压保护阈值, 15.0V (3.75V/串) */

/*========================================================================
 * 五、指令采集与松手识别参数
 *   松手判定用 "M+ 与 M- 对称", 同时兼容 0/0 与 12/12
 *   100k 上臂 + 10k 下臂: 12.8V -> 1.16V, 14.6V -> 1.33V
 *   低通只保留分压中点并 10uF 到 GND ((100k || 10k) × 10uF ≈ 91ms), 不要再串 47k/并 22k,
 *   否则既改变分压比又让 τ 增大到 66~150ms, 极短点按会采不到
 *========================================================================*/
#define ADC_VREF_MV             3300UL           /* 11dB 衰减标称满量程, 实测偏高可改 3100 */
#define BOARD_VOLT_MV           12800UL          /* 4S 铁锂标称电压 3.2V x 4 = 12.8V */
#define DIVIDER_TOP_K           100UL            /* 分压上臂 100k */
#define DIVIDER_BOT_K           10UL             /* 分压下臂 10k */
#define ADC_MAX_CODE            4095UL           /* 12 位 ADC 满码 */
#define ADC_FULL_DUTY_MV        BOARD_VOLT_MV    /* 满占空比对应电压 mV, 约 1445 码 */
#define BATT_ADC_VALID_MV       3000UL           /* 电池 ADC 有效门槛 mV, 仅判断采样是否建立, 不是欠压阈值 */

#define SYMMETRY_DIFF_DEFAULT   350              /* M+/M- 差值小于此值(mV)判松手, 约 3% 占空比 */
#define ADC_SAMPLE_INTERVAL_MS  5                /* 电池估算刷新周期 ms */
#define ADC_SAMPLE_COUNT        2                /* 每通道采样次数, 也是 raw[] 数组长度; 结构体数组长度必须用编译期宏 */
#define ADC_FILTER_SHIFT        1                /* 配置数组默认: 一阶滤波 new = (old + avg)/2 */
#define TARGET_FROM_MV(mv, full_mv) ((u32)(mv) * DUTY_SCALE / (full_mv))

/*========================================================================
 * 五之二、ADC 通道结构体与配置
 *   raw[] = 每次大循环采 1 次后环形顺序写入的最近 N 次原始 ADC 码, 长度由 ADC_SAMPLE_COUNT 宏定义;
 *           写入位置由 adc_sample_all() 内的静态索引循环推进, 不做数组移位
 *   human = raw[] 窗口平均 + 一阶滤波 + 分压换算后的电压 mV (整数, 无小数)
 *   filter_shift 可按通道分别配置滤波次数
 *========================================================================*/
#define ADC_ATTENUATION_DEFAULT ADC_11db

typedef enum {
    ADC_CH_RECEIVER_M_PLUS = 0,
    ADC_CH_RECEIVER_M_MINUS,
    ADC_CH_BTS7960_CURRENT_SENSE,
    ADC_CH_BATTERY_VOLTAGE,
    ADC_CH_COUNT
} AdcChannelId;

typedef struct {
    u8  pin;                            /* GPIO 引脚 */
    volatile u16 raw[ADC_SAMPLE_COUNT]; /* 每次大循环采 1 次环形写入的原始 ADC 码 */
    volatile u16 human;                 /* 窗口平均 + 一阶滤波 + 换算后的电压 mV, 整数无小数 */
    u8  filter_shift;                   /* 一阶低通滤波次数: new=(old*(2^n-1)+avg)>>n */
    u16 divider_top_k;                  /* 分压上臂 kΩ */
    u16 divider_bot_k;                  /* 分压下臂 kΩ */
    u16 calib_pct;                      /* 电压读数校准 %, 默认 100 */
} AdcChannel;

/*========================================================================
 * 六、电流保护默认参数 (BTS7960 IS 脚, 未接线时保持关闭)
 *   IS 经 100k/10k 分压后送 GPIO3; 典型 RIS=1k 时 V_IS ≈ I/8.5
 *   20A -> 2.35V -> 分压后 0.214V -> ADC 约 265
 *   首次使用请串表标定 IS_OVERLOAD_MV_DEFAULT
 *========================================================================*/
#define CURRENT_PROTECT_ENABLE_DEFAULT  0
#define IS_OVERLOAD_MV_DEFAULT          2350UL   /* 过流判据 IS 电压 mV (约 265 码, 对应 20A) */
#define IS_DEBOUNCE_MS                  20
#define FAULT_LOCK_MS                   2000UL

/*========================================================================
 * 六之二、4S 铁锂电池电压估算电量 (SOC) 参数
 *   3.2V x 4 = 12.8V 标称, 满充静置约 13.6~13.8V, 充电末 14.6V,
 *   放电平台极平 (13.2~12.5V 覆盖约 30%~85%), 所以必须区分:
 *     1) 静置电压 (真实 OCV) 2) 带载电压 (OCV - I*R) 3) 压降补偿后的 OCV
 *   OCV-SOC 表按电压从低到高排列, 中间用线性插值, 需按实测充放电曲线微调
 *========================================================================*/
#define BATT_CELL_COUNT                 4
#define BATT_VOLT_CALIB_PCT             100      /* 电压读数校准 %, 与万用表对比后微调 */
/* 29 点 OCV-SOC 表, 平坦区 (12.4~13.3V) 每 40~120mV 一个分档,
 * 点越密, 分段线性插值越贴近真实 4S 铁锂放电曲线; 两表点数和顺序必须一一对应 */
#define BATT_OCV_MV_TABLE               {10000, 10800, 11200, 11600, 12000, 12200, \
                                         12400, 12520, 12640, 12720, 12780, 12840, \
                                         12880, 12920, 12960, 13000, 13040, 13080, \
                                         13120, 13160, 13200, 13240, 13280, 13320, \
                                         13400, 13500, 13600, 13700, 13800}
#define BATT_OCV_SOC_TABLE              {0,     1,     2,     4,     6,     9,     \
                                         12,    16,    20,    25,    30,    35,    \
                                         40,    45,    50,    55,    60,    64,    \
                                         68,    72,    76,    80,    84,    88,    \
                                         92,    95,    98,    99,    100}
#define BATT_OCV_EMPTY_MV               10000UL  /* 0% 对应的静置电压, 防止锚点无下限跟随 */
#define BATT_CHARGE_DETECT_MV           14200UL  /* 静置且高于此值判为正在充电 */
#define BATT_CHARGE_HYST_MV             200UL    /* 充电判断回差 */
#define BATT_SETTLE_MS                  5000UL   /* 卸负载后等待电池去极化再采 OCV */
#define BATT_VOLT_FAST_SHIFT            2        /* 电压快滤: 每 5ms 一次, τ≈15ms */
#define BATT_VOLT_REST_SHIFT            3        /* 静置电压慢滤: τ≈280ms */
#define BATT_SOC_SMOOTH_SHIFT           3        /* SOC 平滑: 抑制平台区抖动 */

#define BATT_SAG_COMPENSATE_ENABLE      1        /* 1=带载时做压降补偿估算真实 OCV */
#define BATT_SAG_COEFF_DEFAULT          320UL    /* 满占空比时的等效压降 mV, 在线自学习 */
#define BATT_SAG_COEFF_MIN              60UL
#define BATT_SAG_COEFF_MAX              1200UL
#define BATT_SAG_LEARN_MIN_DUTY         1500UL   /* 占空比 >15% 才学习压降 */
#define BATT_SAG_LEARN_DUTY_TOL         300UL    /* 学习期间占空比波动 <3% */
#define BATT_SAG_LEARN_MIN_MS           600UL    /* 稳定负载持续时间 */
#define BATT_SAG_LEARN_SHIFT            3        /* 压降系数慢速收敛 */
#define BATT_LONG_LOAD_TRACK_ENABLE     1        /* 1=长时间带载时缓慢跟随 OCV 下降 */
#define BATT_LONG_LOAD_MS               30000UL  /* 连续带载超过 30s 开始跟随 */

#define BATT_CURRENT_SENSE_ENABLE       0        /* 1=启用 BTS7960 IS 电流估算 (需先标定) */
#define BATT_IS_ZERO_MV                 180UL    /* IS 零点电压 mV (约 20 码) */
#define BATT_IS_IDLE_MARGIN_MV          130UL    /* IS 超过零点+此值(mV)判为带载 */
#define BATT_IS_MA_PER_10MV             45UL     /* 每 10mV 对应 mA, 串表标定 */
#define BATT_R_INT_DEFAULT_MOHM         40UL     /* 估算电池内阻 mΩ */
#define BATT_R_INT_MIN_MOHM             10UL
#define BATT_R_INT_MAX_MOHM             200UL

/*========================================================================
 * 六之三、遥控档位识别参数
 *   假设: 遥控器档位通过改变接收板 M+/M- 的 PWM 占空比体现
 *   例如 1档≈35%, 2档≈65%, 3档≈100%; 从归一化源占空比划分档位
 *   默认 3 档, 分界阈值 50% / 83%; 可用网页「学习档位」自动标定
 *   每档对应不同的加减速时间倍率 (%, 相对基础 accel_ms / decel_ms)
 *========================================================================*/
#define GEAR_COUNT                      3
#define GEAR_DEFAULT                    2        /* 未识别前的默认档位 */
#define GEAR_THRESHOLD_TABLE            {5000, 8300}   /* 1/2 档 50%, 2/3 档 83% (0~10000) */
#define GEAR_MIN_DUTY                   500      /* 源占空比 <5% 不判档 */
#define GEAR_CONFIRM_MS                 120      /* 档位确认时间, 避开接收板 PWM 建立瞬间 */
#define GEAR_LEVEL_MIN_GAP              400      /* 学习时两档至少差 4% */
#define GEAR_LEARN_HOLD_MS              500      /* 学习时每个档位需按住 ≥0.5s */
#define GEAR_LEARN_NVS_NAMESPACE        "rc_car_gear"

#define GEAR_ACCEL_SCALE_TABLE          {150, 100, 65} /* 1档慢1.5倍, 2档基准, 3档快0.65倍 */
#define GEAR_DECEL_SCALE_TABLE          {130, 100, 75}

/*========================================================================
 * 七、调试与存储参数
 *========================================================================*/
#define DEBUG_SERIAL_ENABLE     1
#define UART_BAUD               115200UL
#define STATUS_PUSH_MS          200              /* 网页状态刷新周期 */
#define LOG_BUF_LINES           200              /* 板子环形缓冲条数, 断线重连可补发的历史日志 */
#define LOG_LINE_LEN            128
#define RTC_TIME_SAVE_MS        1000             /* 内部 RTC 内存刷新周期, 重启后可恢复真实时间 */
#define RTC_TIME_MAGIC          0x52434354UL     /* "RCCT", 校验内部 RTC 时间是否有效 */
#define RTC_TIME_VER            1U               /* RTC 存储结构版本, 布局变更时递增 */
#define CONFIG_NVS_NAMESPACE    "rc_car_cfg"     /* NVS 命名空间 (最多 15 字符) */
#define CONFIG_VERSION          10               /* 参数结构版本, 变更时递增并重新初始化 */

/*========================================================================
 * 八、命令与状态枚举 (强类型, 不允许用任意整数赋值)
 *========================================================================*/
typedef enum {
    CMD_STOP = 0,
    CMD_FWD,
    CMD_REV
} MotorCommand;

typedef enum {
    ST_STOP = 0,
    ST_ACCEL,
    ST_RUN,
    ST_DECEL,
    ST_REV_WAIT,
    ST_FAULT,
    ST_BRAKE_DECEL,
    ST_JOG
} MotorState;

typedef enum {
    ROCK_IDLE = 0,
    ROCK_ACTIVE
} RockMode;

/*========================================================================
 * 九、运行参数配置结构 (持久化到 NVS)
 *========================================================================*/
typedef struct {
    u16 accel_ms;
    u16 decel_ms;
    u16 brake_decel_ms;
    u16 rev_wait_ms;
    u16 duty_limit;
    u16 symmetry_diff_mv;
    u16 is_overload_mv;
    u16 jog_up_ms;
    u16 jog_down_ms;
    u16 jog_duty_max;
    u16 rock_duty_limit;
    u16 rock_accel_ms;
    u16 rock_decel_ms;
    bool is_rock_enable;
    bool is_current_protect;
} Config;

extern Config cfg;
extern const char *state_name[];

void config_load(void);
void config_save(void);
void config_set_default(void);

#endif
