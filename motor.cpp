/*========================================================================
 * motor.cpp - LEDC PWM、ADC1 采集、指令解析与缓加减速状态机
 *========================================================================*/
#include "motor.h"
#include "logger.h"
#include "gear.h"
#include "battery.h"

/* ADC 通道配置数组: 每个通道独立配置引脚、滤波次数与分压换算, raw[] 长度由 ADC_SAMPLE_COUNT 宏决定 */
AdcChannel g_adc_channels[ADC_CH_COUNT] =
{
    /* pin,                          raw,   human, filter_shift,          top_k,         bot_k,         calib_pct */
    { PIN_ADC_RECEIVER_M_PLUS,        {0},   0,     ADC_FILTER_SHIFT,      DIVIDER_TOP_K, DIVIDER_BOT_K, 100 },
    { PIN_ADC_RECEIVER_M_MINUS,       {0},   0,     ADC_FILTER_SHIFT,      DIVIDER_TOP_K, DIVIDER_BOT_K, 100 },
    { PIN_ADC_BTS7960_CURRENT_SENSE,  {0},   0,     ADC_FILTER_SHIFT,      DIVIDER_TOP_K, DIVIDER_BOT_K, 100 },
    { PIN_ADC_BATTERY_VOLTAGE,        {0},   0,     ADC_FILTER_SHIFT,      DIVIDER_TOP_K, DIVIDER_BOT_K, BATT_VOLT_CALIB_PCT }
};

volatile u8  g_cmd_now    = CMD_STOP;
volatile u8  g_cmd_stable = CMD_STOP;
volatile u16 g_cmd_count  = 0;
volatile u8  g_dir        = CMD_FWD;
volatile u8  g_state      = ST_STOP;
volatile u32 g_duty       = 0;
volatile u32 g_target     = 0;
volatile u16 g_wait_ms    = 0;
volatile u16 g_fault_ms   = 0;
volatile u8  g_release_level = 0;
volatile u8  g_ota_lock   = 0;
volatile u8  g_brake_request = 0;
volatile u8  g_fault_need_release = 0;
volatile u16 g_cmd_src_duty = 0;

u32 g_ota_lock_until = 0;

static u32 g_accel_step = DUTY_SCALE / ACCEL_TIME_MS_DEFAULT;
static u32 g_decel_step = DUTY_SCALE / DECEL_TIME_MS_DEFAULT;
static u32 g_brake_decel_step = DUTY_SCALE / BRAKE_DECEL_MS_DEFAULT;
#if DUAL_HIGH_FAULT_ENABLE
static u8  g_input_fault = 0;
static u8  g_release_seen = 0;
#endif
static u16 g_cmd_hold_ms = 0;
static u8  g_jog_pending = 0;
static u16 g_jog_elapsed_ms = 0;      /* 点动微调已持续时间 ms */
static u32 g_sm_last_ms = 0;
static u32 g_adc_last_ms = 0;

/*========================================================================
 * 一、底层 GPIO 与 LEDC PWM
 *========================================================================*/
static void gpio_init(void)
{
    /* 上电第一时间把驱动关断, 防止启动瞬间电机猛冲 */
    pinMode(PIN_BTS7960_ENABLE, OUTPUT);
    digitalWrite(PIN_BTS7960_ENABLE, LOW);

    pinMode(PIN_BTS7960_RPWM, OUTPUT);
    digitalWrite(PIN_BTS7960_RPWM, LOW);

    pinMode(PIN_BTS7960_LPWM, OUTPUT);
    digitalWrite(PIN_BTS7960_LPWM, LOW);

#if STATUS_LED_ENABLE
    pinMode(PIN_STATUS_LED, OUTPUT);
    digitalWrite(PIN_STATUS_LED, HIGH);
#endif
}

static void pwm_init(void)
{
    ledcAttach(PIN_BTS7960_RPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcAttach(PIN_BTS7960_LPWM, PWM_FREQ_HZ, PWM_RESOLUTION_BITS);
    ledcWrite(PIN_BTS7960_RPWM, 0);
    ledcWrite(PIN_BTS7960_LPWM, 0);
}

void motor_stop_output(void)
{
    ledcWrite(PIN_BTS7960_RPWM, 0);
    ledcWrite(PIN_BTS7960_LPWM, 0);
}

static void pwm_apply_output(void)
{
    u32 level;

    if (g_state == ST_STOP || g_state == ST_REV_WAIT || g_state == ST_FAULT || g_ota_lock)
    {
        motor_stop_output();
        return;
    }

    level = DUTY_TO_LEDC(g_duty);

    if (g_dir == CMD_FWD)
    {
        ledcWrite(PIN_BTS7960_RPWM, level);
        ledcWrite(PIN_BTS7960_LPWM, 0);
    }
    else
    {
        ledcWrite(PIN_BTS7960_RPWM, 0);
        ledcWrite(PIN_BTS7960_LPWM, level);
    }
}

void motor_enable_driver(void)
{
    digitalWrite(PIN_BTS7960_ENABLE, HIGH);
#if STATUS_LED_ENABLE
    digitalWrite(PIN_STATUS_LED, LOW);
#endif
}

/*========================================================================
 * 二、ADC1 采样 (与 WiFi 不冲突)
 *   按配置数组逐通道初始化、采样、滤波与换算
 *========================================================================*/
u16 adc_raw_to_mv(u16 raw, u16 top_k, u16 bot_k, u16 calib_pct)
{
    u32 mv;

    mv = (u32)raw * ADC_VREF_MV * (top_k + bot_k) / bot_k / ADC_MAX_CODE;
    mv = mv * calib_pct / 100;
    return (u16)mv;
}

static void adc_init(void)
{
    u8 i;
    u8 j;

    analogReadResolution(12);
    for (i = 0; i < ADC_CH_COUNT; i++)
    {
        for (j = 0; j < ADC_SAMPLE_COUNT; j++)
        {
            g_adc_channels[i].raw[j] = 0;
        }
        g_adc_channels[i].human = 0;
        pinMode(g_adc_channels[i].pin, INPUT);
        analogSetPinAttenuation(g_adc_channels[i].pin, ADC_ATTENUATION_DEFAULT);
        analogRead(g_adc_channels[i].pin);   /* 上电预读一次, 让多路开关与采样电容稳定 */
    }
}

static u16 adc_filter(u16 old_val, u16 avg_val, u8 filter_shift)
{
    u32 sum;

    /* 一阶低通: new = (old * (2^shift - 1) + avg) >> shift, shift=1 时即 (old + avg) / 2 */
    sum = (u32)old_val * ((1UL << filter_shift) - 1) + avg_val;
    return (u16)(sum >> filter_shift);
}

static void adc_sample_all(void)
{
    u8 i;
    u8 j;
    u32 sum;
    u16 old;
    u16 avg;
    AdcChannel *ch;

    /* 每个大循环对每个通道只采 1 次, 移位保存到 raw[];
       raw[0] 存平均+一阶滤波后的当前有效码值, 不额外设中间变量 */
    for (i = 0; i < ADC_CH_COUNT; i++)
    {
        ch = &g_adc_channels[i];
        old = ch->raw[0];
        for (j = ADC_SAMPLE_COUNT - 1; j > 0; j--)
        {
            ch->raw[j] = ch->raw[j - 1];
        }
        ch->raw[0] = (u16)analogRead(ch->pin);

        sum = 0;
        for (j = 0; j < ADC_SAMPLE_COUNT; j++)
        {
            sum += ch->raw[j];
        }
        avg = (u16)(sum / ADC_SAMPLE_COUNT);

        ch->raw[0] = adc_filter(old, avg, ch->filter_shift);
        ch->human = adc_raw_to_mv(ch->raw[0], ch->divider_top_k,
                                  ch->divider_bot_k, ch->calib_pct);
    }
}

/*========================================================================
 * 三、指令解析
 *   判据: M+ 与 M- 差值小于 cfg.symmetry_diff 视为松手/对称态
 *   这样 0/0 和 12/12 两种松手形态都能自动兼容
 *========================================================================*/
static void parse_command(void)
{
    u16 diff;
    u16 high;
    u32 target;
    u32 full_code;
    u16 src_duty = 0;
    u8  new_cmd;

#if DUAL_HIGH_FAULT_ENABLE
    /* 已确认松手为低电平后, 两路同时为高可判为接收板异常或接线错误 */
    if (g_release_seen && g_release_level < DUAL_HIGH_ADC_CODE
        && g_adc_fwd > DUAL_HIGH_ADC_CODE && g_adc_rev > DUAL_HIGH_ADC_CODE)
    {
        g_input_fault = 1;
        return;
    }
#endif

    full_code = ADC_FULL_DUTY_CODE;
#if DYNAMIC_FULL_DUTY_ENABLE
    /* M+/M- 与电池走相同分压, 满占空比时高边码值接近电池采样码值;
       电池带载下垂时两者同比例下降, 比值仍然准确.
       BATT_ADC_VALID_CODE 约 3.0V, 只用来确认 ADC 已采到有效电池电压, 不是欠压阈值 */
    if (g_adc_batt >= BATT_ADC_VALID_CODE)
    {
        full_code = (u32)g_adc_batt * RECEIVER_OUTPUT_LOSS_PCT / 100;
    }
#endif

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
#if DUAL_HIGH_FAULT_ENABLE
        g_release_seen = 1;
#endif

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
        target = TARGET_FROM_ADC(high, full_code);
        src_duty = (u16)target;
        if (target > cfg.duty_limit)
        {
            target = cfg.duty_limit;
        }
    }
    else
    {
        new_cmd = CMD_REV;
        high = g_adc_rev;
        target = TARGET_FROM_ADC(high, full_code);
        src_duty = (u16)target;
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
#if JOG_COMPENSATE_ENABLE
        /* 短按松手: 启动一次低速点动微调, 从 0 缓升到固定低速上限再缓降回 0 */
        if (g_cmd_stable != CMD_STOP && new_cmd == CMD_STOP)
        {
            if (g_cmd_hold_ms > 0 && g_cmd_hold_ms <= JOG_MAX_HOLD_MS)
            {
                g_jog_pending = 1;
                g_jog_elapsed_ms = 0;
            }
        }
#endif
        if (g_cmd_stable == CMD_STOP && new_cmd != CMD_STOP)
        {
            g_cmd_hold_ms = 0;        /* 新一次按下, 重新开始计时 */
        }
        if (new_cmd != CMD_STOP)
        {
            g_jog_pending = 0;        /* 又按方向键, 取消未完成的点动补偿 */
        }
        g_cmd_stable = new_cmd;
        g_target = target;
        g_cmd_src_duty = src_duty;
    }
}

/*========================================================================
 * 四、事件驱动状态机 (参照 dev_fsm.c, 每 1ms 执行一次)
 *   sm_event_generate() 把连续量(占空比/计时/ADC)翻译成离散事件;
 *   fsm_findTrans() 按 (curState, eventId) 精确查迁移表;
 *   fsm_Handler() 调用 action(), 返回 true 才切换到 nextState
 *========================================================================*/
typedef enum {
    FSM_EVT_NULL = 0,
    FSM_EVT_OTA_LOCK,          /* OTA 停机锁定 */
    FSM_EVT_FAULT,             /* 过流 / 输入异常 / 电池异常 */
    FSM_EVT_FAULT_WAIT,        /* 故障锁存倒计时 */
    FSM_EVT_FAULT_HOLD,        /* 故障后遥控仍按住 */
    FSM_EVT_FAULT_CLEAR,       /* 故障恢复 */
    FSM_EVT_REV_WAIT_TICK,     /* 换向等待倒计时 */
    FSM_EVT_REV_WAIT_CANCEL,   /* 换向等待中松手 */
    FSM_EVT_REV_WAIT_DONE,     /* 换向等待结束 */
    FSM_EVT_JOG,               /* 点动微调 1ms 斜坡 */
    FSM_EVT_JOG_DONE,          /* 点动微调走完约 1 秒 */
    FSM_EVT_RELEASE_DECEL,     /* 松手慢减速 */
    FSM_EVT_RELEASE_STOP,      /* 松手归零停机 */
    FSM_EVT_STOP_IDLE,         /* 已停机且仍松手 */
    FSM_EVT_CMD_ACTIVE,        /* 静止起步 */
    FSM_EVT_REVERSE_DECEL,     /* 危险反向急减速(首次) */
    FSM_EVT_BRAKE_STEP,        /* 急减速继续步进 */
    FSM_EVT_REVERSE_ZERO,      /* 危险反向且占空比已归零 */
    FSM_EVT_RAMP_ZERO,
    FSM_EVT_RAMP_UP,
    FSM_EVT_RAMP_DOWN,
    FSM_EVT_RAMP_HOLD,
    FSM_EVT_COUNT
} FSM_EventID;

#define FSM_ST_STOP            ST_STOP
#define FSM_ST_ACCEL           ST_ACCEL
#define FSM_ST_RUN             ST_RUN
#define FSM_ST_DECEL           ST_DECEL
#define FSM_ST_REV_WAIT        ST_REV_WAIT
#define FSM_ST_FAULT           ST_FAULT
#define FSM_ST_BRAKE_DECEL     ST_BRAKE_DECEL
#define FSM_ST_JOG             ST_JOG

#define FSM_FAULT_OVERCURRENT  1
#define FSM_FAULT_INPUT        2
#define FSM_FAULT_BATTERY      3

typedef bool (*FSM_Action)(void *pSM, FSM_EventID eventId);

typedef struct {
    u8 curState;             /* 当前状态 */
    FSM_EventID eventId;     /* 事件 ID */
    u8 nextState;            /* 下个状态 */
    FSM_Action action;       /* 具体表现 */
} FSM_StateTransform;

typedef struct {
    u8 curState;
    u8 transNum;
    const FSM_StateTransform *transform;
    void (*printState)(u8 curState);
    u32 lastHandlerTimeStamp;
} FSM_StateMachine;

static FSM_EventID g_fsm_next_evt = FSM_EVT_NULL;
static u8 g_fault_reason = 0;

/* 小工具: 斜坡减速/急减速扣减步进, 防止下溢 */
static u32 sm_sub_step(u32 duty, u32 step)
{
    u32 result;

    if (duty > step)
    {
        result = duty - step;
    }
    else
    {
        result = 0;
    }
    return result;
}

/*---- 输入层: 把连续量与指令翻译成离散事件 (对应 dev_fsm.c 的按键扫描层) ----*/
static FSM_EventID sm_event_generate(void)
{
#if BATTERY_PROTECT_ENABLE
    u16 batt_mv;
#endif

    if (g_ota_lock)
    {
        g_jog_pending = 0;
        g_cmd_hold_ms = 0;
        return FSM_EVT_OTA_LOCK;
    }

    if (g_state == ST_FAULT)
    {
#if FAULT_REQUIRE_RELEASE_ENABLE
        if (g_fault_need_release)
        {
            parse_command();
        }
#endif
        if (g_wait_ms > 0)
        {
            return FSM_EVT_FAULT_WAIT;
        }
#if FAULT_REQUIRE_RELEASE_ENABLE
        if (g_fault_need_release && (g_cmd_stable != CMD_STOP || g_brake_request))
        {
            return FSM_EVT_FAULT_HOLD;
        }
#endif
        return FSM_EVT_FAULT_CLEAR;
    }

    /* IS 过流防抖计数, 连续超限 IS_DEBOUNCE_MS 次后触发故障 */
    if (cfg.current_protect && (g_adc_is > cfg.is_overload_code))
    {
        if (g_fault_ms >= IS_DEBOUNCE_MS)
        {
            g_fault_reason = FSM_FAULT_OVERCURRENT;
            return FSM_EVT_FAULT;
        }
        g_fault_ms++;
    }
    else
    {
        g_fault_ms = 0;
    }

    parse_command();
    gear_update(g_cmd_stable, g_cmd_src_duty);

    /* 统计方向键按住时长, 用于识别极短点按 */
    if (g_cmd_stable != CMD_STOP && g_cmd_hold_ms < 1000)
    {
        g_cmd_hold_ms++;
    }

#if DUAL_HIGH_FAULT_ENABLE
    if (g_input_fault)
    {
        g_fault_reason = FSM_FAULT_INPUT;
        return FSM_EVT_FAULT;
    }
#endif

#if BATTERY_PROTECT_ENABLE
    batt_mv = battery_adc_to_mv(g_adc_batt);
    /* 先确认 ADC 有效 (BATT_ADC_VALID_CODE 约 3.0V), 再用 OCV 判断欠压, 避免带载压降误触发 */
    if (g_adc_batt >= BATT_ADC_VALID_CODE
        && (g_batt_ocv_mv < BATTERY_LOW_MV || batt_mv > BATTERY_HIGH_MV))
    {
        g_fault_reason = FSM_FAULT_BATTERY;
        return FSM_EVT_FAULT;
    }
#endif

    if (g_state == ST_REV_WAIT)
    {
        if (g_cmd_stable == CMD_STOP)
        {
            return FSM_EVT_REV_WAIT_CANCEL;
        }
        if (g_wait_ms == 0)
        {
            return FSM_EVT_REV_WAIT_DONE;
        }
        return FSM_EVT_REV_WAIT_TICK;
    }

    if (g_state == ST_JOG)
    {
#if JOG_COMPENSATE_ENABLE
        /* 点动期间再次按下方向键: 结束点动, 交回常规控制(含危险反向急减速) */
        if (g_cmd_stable != CMD_STOP)
        {
            g_jog_pending = 0;
        }
        else if (g_jog_pending)
        {
            return FSM_EVT_JOG;
        }
        else
        {
            return FSM_EVT_JOG_DONE;
        }
#endif
        if (g_duty > 0)
        {
            return FSM_EVT_RELEASE_DECEL;
        }
        return FSM_EVT_RELEASE_STOP;
    }

#if JOG_COMPENSATE_ENABLE
    if (g_jog_pending)
    {
        return FSM_EVT_JOG;
    }
#endif

    if (g_cmd_stable == CMD_STOP)
    {
        if (g_state == ST_STOP && g_duty == 0)
        {
            return FSM_EVT_STOP_IDLE;
        }
        if (g_duty > 0)
        {
            return FSM_EVT_RELEASE_DECEL;
        }
        return FSM_EVT_RELEASE_STOP;
    }

    if (g_state == ST_STOP)
    {
        return FSM_EVT_CMD_ACTIVE;
    }

    if (g_cmd_stable != g_dir)
    {
        if (g_duty > 0)
        {
            if (g_state == ST_BRAKE_DECEL)
            {
                return FSM_EVT_BRAKE_STEP;
            }
            return FSM_EVT_REVERSE_DECEL;
        }
        return FSM_EVT_REVERSE_ZERO;
    }

    if (g_duty == 0 && g_target == 0)
    {
        return FSM_EVT_RAMP_ZERO;
    }
    if (g_duty < g_target)
    {
        return FSM_EVT_RAMP_UP;
    }
    if (g_duty > g_target)
    {
        return FSM_EVT_RAMP_DOWN;
    }
    return FSM_EVT_RAMP_HOLD;
}

/*---- 状态动作 (对应 dev_fsm.c 的 FSM_Action, 返回 true 表示完成本次迁移) ----*/
static bool act_ota_lock(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_jog_pending = 0;
    g_cmd_hold_ms = 0;
    motor_stop_output();
    return true;
}

static bool act_fault_enter(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    digitalWrite(PIN_BTS7960_ENABLE, LOW);
    g_brake_request = 0;
    motor_stop_output();
    g_wait_ms = FAULT_LOCK_MS;
    g_fault_need_release = 0;
#if DUAL_HIGH_FAULT_ENABLE
    if (g_fault_reason == FSM_FAULT_INPUT)
    {
        g_input_fault = 0;
        log_printf("Input fault: M+ and M- both high");
        return true;
    }
#endif
    g_fault_need_release = 1;
    if (g_fault_reason == FSM_FAULT_OVERCURRENT)
    {
        log_printf("Overcurrent! IS=%u limit=%u", g_adc_is, cfg.is_overload_code);
    }
#if BATTERY_PROTECT_ENABLE
    else
    {
        log_printf("Battery out of range: batt=%u mV ocv=%u mV",
                   (unsigned)battery_adc_to_mv(g_adc_batt), (unsigned)g_batt_ocv_mv);
    }
#endif
    return true;
}

static bool act_fault_wait(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    motor_stop_output();
    if (g_wait_ms > 0)
    {
        g_wait_ms--;
    }
    return true;
}

static bool act_fault_hold(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    motor_stop_output();
    return true;
}

static bool act_fault_clear(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_duty = 0;
    g_target = 0;
    g_brake_request = 0;
    g_jog_pending = 0;
    g_cmd_hold_ms = 0;
    g_fault_ms = 0;
    g_fault_need_release = 0;
    motor_enable_driver();
    log_printf("Fault cleared, driver enabled");
    return true;
}

static bool act_rev_wait_cancel(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    g_duty = 0;
    motor_stop_output();
    return true;
}

static bool act_rev_wait_tick(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    if (g_wait_ms > 0)
    {
        g_wait_ms--;
    }
    motor_stop_output();
    return true;
}

static bool act_rev_start(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    g_dir = g_cmd_stable;
    g_duty = DUTY_START_KICK;
    pwm_apply_output();
    return true;
}

#if JOG_COMPENSATE_ENABLE
static bool act_jog(void *pSM, FSM_EventID evt)
{
    u32 jog_total_ms;
    u32 remain_ms;
    u32 duty;

    (void)pSM;
    (void)evt;
    g_brake_request = 0;

    /* 0 -> 固定低速上限 -> 0 的三角形斜坡, 上升/下降时间各由独立参数控制, 上限不随档位变化 */
    jog_total_ms = (u32)cfg.jog_up_ms + cfg.jog_down_ms;
    if (g_jog_elapsed_ms < cfg.jog_up_ms)
    {
        duty = (u32)cfg.jog_duty_max * g_jog_elapsed_ms / cfg.jog_up_ms;
    }
    else if (g_jog_elapsed_ms < jog_total_ms)
    {
        remain_ms = jog_total_ms - g_jog_elapsed_ms;
        duty = (u32)cfg.jog_duty_max * remain_ms / cfg.jog_down_ms;
    }
    else
    {
        duty = 0;
    }

    g_duty = (u16)duty;
    if (g_duty > cfg.duty_limit)
    {
        g_duty = cfg.duty_limit;
    }
    g_jog_elapsed_ms++;
    pwm_apply_output();
    if (g_jog_elapsed_ms >= jog_total_ms)
    {
        g_jog_pending = 0;
    }
    return true;
}
#endif

static bool act_coast_decel(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    g_duty = sm_sub_step(g_duty, g_decel_step);
    pwm_apply_output();
    return true;
}

static bool act_coast_stop(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    g_duty = 0;
    pwm_apply_output();
    log_printf("Coast stop, REL=%u", g_release_level);
    return true;
}

static bool act_keep_stop(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    g_duty = 0;
    pwm_apply_output();
    return true;
}

static bool act_start(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    g_dir = g_cmd_stable;
    g_duty = DUTY_START_KICK;
    pwm_apply_output();
    if (g_dir == CMD_FWD)
    {
        log_printf("Start FWD, target=%u%%", (unsigned)(g_target / 100));
    }
    else
    {
        log_printf("Start REV, target=%u%%", (unsigned)(g_target / 100));
    }
    return true;
}

static bool act_brake_decel(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 1;
    g_duty = sm_sub_step(g_duty, g_brake_decel_step);
    pwm_apply_output();
    if (g_cmd_stable == CMD_REV)
    {
        log_printf("Brake decel FWD->REV, duty=%u%%", (unsigned)(g_duty / 100));
    }
    else
    {
        log_printf("Brake decel REV->FWD, duty=%u%%", (unsigned)(g_duty / 100));
    }
    if (g_duty == 0)
    {
        g_fsm_next_evt = FSM_EVT_REVERSE_ZERO;
    }
    return true;
}

static bool act_brake_step(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 1;
    g_duty = sm_sub_step(g_duty, g_brake_decel_step);
    pwm_apply_output();
    if (g_duty == 0)
    {
        g_fsm_next_evt = FSM_EVT_REVERSE_ZERO;
    }
    return true;
}

static bool act_brake_zero(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 1;
    g_duty = 0;
    g_wait_ms = cfg.rev_wait_ms;
    motor_stop_output();
    return true;
}

static bool act_ramp_stop(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    g_duty = 0;
    pwm_apply_output();
    return true;
}

static bool act_ramp_up(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    g_duty = g_duty + g_accel_step;
    if (g_duty > g_target)
    {
        g_duty = g_target;
    }
    pwm_apply_output();
    return true;
}

static bool act_ramp_down(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    if (g_duty > g_decel_step)
    {
        g_duty = g_duty - g_decel_step;
    }
    else
    {
        g_duty = g_target;
    }
    pwm_apply_output();
    return true;
}

static bool act_ramp_hold(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_brake_request = 0;
    pwm_apply_output();
    return true;
}

/*---- 状态迁移表: (当前状态, 事件ID) 精确匹配, 与表项顺序无关 ----*/
#define FSM_GLOBAL_ROWS(st) \
    { st, FSM_EVT_OTA_LOCK, FSM_ST_STOP,  act_ota_lock }, \
    { st, FSM_EVT_FAULT,    FSM_ST_FAULT, act_fault_enter },

#define FSM_RUNNING_ROWS(st) \
    FSM_GLOBAL_ROWS(st) \
    { st, FSM_EVT_RELEASE_DECEL, FSM_ST_DECEL,       act_coast_decel }, \
    { st, FSM_EVT_RELEASE_STOP,  FSM_ST_STOP,        act_coast_stop }, \
    { st, FSM_EVT_REVERSE_DECEL, FSM_ST_BRAKE_DECEL, act_brake_decel }, \
    { st, FSM_EVT_REVERSE_ZERO,  FSM_ST_REV_WAIT,    act_brake_zero }, \
    { st, FSM_EVT_RAMP_ZERO,     FSM_ST_STOP,        act_ramp_stop }, \
    { st, FSM_EVT_RAMP_UP,       FSM_ST_ACCEL,       act_ramp_up }, \
    { st, FSM_EVT_RAMP_DOWN,     FSM_ST_DECEL,       act_ramp_down }, \
    { st, FSM_EVT_RAMP_HOLD,     FSM_ST_RUN,         act_ramp_hold },

static const FSM_StateTransform g_fsm_transforms[] =
{
    /* 静止 */
    FSM_GLOBAL_ROWS(FSM_ST_STOP)
    { FSM_ST_STOP, FSM_EVT_STOP_IDLE,  FSM_ST_STOP,  act_keep_stop },
    { FSM_ST_STOP, FSM_EVT_CMD_ACTIVE, FSM_ST_ACCEL, act_start },

    /* 同向斜坡 */
    FSM_RUNNING_ROWS(FSM_ST_ACCEL)
    FSM_RUNNING_ROWS(FSM_ST_RUN)
    FSM_RUNNING_ROWS(FSM_ST_DECEL)

    /* 危险反向急减速 */
    FSM_RUNNING_ROWS(FSM_ST_BRAKE_DECEL)
    { FSM_ST_BRAKE_DECEL, FSM_EVT_BRAKE_STEP, FSM_ST_BRAKE_DECEL, act_brake_step },

#if JOG_COMPENSATE_ENABLE
    /* 点动微调: 短按后 0 -> 固定低速上限 -> 0, 约 1 秒; 期间危险反向仍可急减速 */
    { FSM_ST_ACCEL,       FSM_EVT_JOG, FSM_ST_JOG, act_jog },
    { FSM_ST_RUN,         FSM_EVT_JOG, FSM_ST_JOG, act_jog },
    { FSM_ST_DECEL,       FSM_EVT_JOG, FSM_ST_JOG, act_jog },
    { FSM_ST_BRAKE_DECEL, FSM_EVT_JOG, FSM_ST_JOG, act_jog },
    FSM_RUNNING_ROWS(FSM_ST_JOG)
    { FSM_ST_JOG, FSM_EVT_JOG,      FSM_ST_JOG, act_jog },
    { FSM_ST_JOG, FSM_EVT_JOG_DONE, FSM_ST_STOP, act_coast_stop },
#endif

    /* 换向等待 */
    FSM_GLOBAL_ROWS(FSM_ST_REV_WAIT)
    { FSM_ST_REV_WAIT, FSM_EVT_REV_WAIT_CANCEL, FSM_ST_STOP,     act_rev_wait_cancel },
    { FSM_ST_REV_WAIT, FSM_EVT_REV_WAIT_DONE,   FSM_ST_ACCEL,    act_rev_start },
    { FSM_ST_REV_WAIT, FSM_EVT_REV_WAIT_TICK,   FSM_ST_REV_WAIT, act_rev_wait_tick },

    /* 故障锁存 */
    FSM_GLOBAL_ROWS(FSM_ST_FAULT)
    { FSM_ST_FAULT, FSM_EVT_FAULT_WAIT,  FSM_ST_FAULT, act_fault_wait },
#if FAULT_REQUIRE_RELEASE_ENABLE
    { FSM_ST_FAULT, FSM_EVT_FAULT_HOLD,  FSM_ST_FAULT, act_fault_hold },
#endif
    { FSM_ST_FAULT, FSM_EVT_FAULT_CLEAR, FSM_ST_STOP,  act_fault_clear },
};

static FSM_StateMachine g_fsm = {
    ST_STOP,
    sizeof(g_fsm_transforms) / sizeof(g_fsm_transforms[0]),
    g_fsm_transforms,
    NULL,
    0
};

static const FSM_StateTransform *fsm_findTrans(FSM_StateMachine *pSM, const FSM_EventID evt)
{
    int i;

    for (i = 0; i < pSM->transNum; i++)
    {
        if ((pSM->transform[i].curState == pSM->curState)
            && (pSM->transform[i].eventId == evt))
        {
            return &pSM->transform[i];
        }
    }
    return NULL;
}

static void fsm_Handler(FSM_StateMachine *pSM, const FSM_EventID evt)
{
    const FSM_StateTransform *pTrans;
    FSM_Action act;

    pSM->curState = g_state;      /* 与监控全局状态保持同步 */
    pTrans = fsm_findTrans(pSM, evt);
    if (pTrans == NULL)
    {
        return;
    }
    act = pTrans->action;
    if (act == NULL)
    {
        return;
    }
    if (act(pSM, evt) == true)    /* 动作完成才切换状态 */
    {
        pSM->curState = pTrans->nextState;
        g_state = pSM->curState;
        if (pSM->printState != NULL)
        {
            pSM->printState(pSM->curState);
        }
        pSM->lastHandlerTimeStamp = millis();
    }
}

static void state_machine_1ms(void)
{
    FSM_EventID evt;

    evt = sm_event_generate();
    g_fsm_next_evt = FSM_EVT_NULL;
    fsm_Handler(&g_fsm, evt);

    /* 急减速归零等瞬态完成事件, 同一 1ms 拍内连续处理 */
    if (g_fsm_next_evt != FSM_EVT_NULL)
    {
        evt = g_fsm_next_evt;
        g_fsm_next_evt = FSM_EVT_NULL;
        fsm_Handler(&g_fsm, evt);
    }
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
 * 五、对外接口
 *========================================================================*/
void motor_refresh_steps(void)
{
    u16 accel_ms = gear_get_accel_ms();
    u16 decel_ms = gear_get_decel_ms();

    g_accel_step = DUTY_SCALE / accel_ms;
    g_decel_step = DUTY_SCALE / decel_ms;
    g_brake_decel_step = DUTY_SCALE / cfg.brake_decel_ms;
}

void motor_ota_lock(void)
{
    g_ota_lock = 1;
    g_ota_lock_until = millis() + OTA_PREPARE_LOCK_MS;
    g_duty = 0;
    g_target = 0;
    g_state = ST_STOP;
    g_brake_request = 0;
    g_jog_pending = 0;
    g_cmd_hold_ms = 0;
    g_fault_need_release = 0;
    motor_stop_output();
}

void motor_init(void)
{
    /* 静态步进变量已由 config.h 默认宏初始化, 等 config_load() 后再重算 */
    gpio_init();                      /* 最先执行, 确保电机不会上电猛冲 */
    pwm_init();
    adc_init();
    g_sm_last_ms = millis();
    g_adc_last_ms = g_sm_last_ms;
}

void motor_tick(void)
{
    u32 now = millis();

    state_machine_tick();

    adc_sample_all();                 /* 每个大循环每通道只采 1 次, 保存到 raw[] */

    if (now - g_adc_last_ms >= ADC_SAMPLE_INTERVAL_MS)
    {
        g_adc_last_ms = now;
        battery_tick();
    }

    if (g_ota_lock && now > g_ota_lock_until)
    {
        g_ota_lock = 0;
        log_printf("OTA lock timeout, driver resumed");
    }
}
