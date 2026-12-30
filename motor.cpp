/*========================================================================
 * motor.cpp - LEDC PWM、ADC1 采集、指令解析与缓加减速状态机
 *========================================================================*/
#include "motor.h"
#include "logger.h"
#include "gear.h"
#include "battery.h"
#include "rock.h"

/* ADC 通道配置数组: 每个通道独立配置引脚、滤波次数与分压换算, raw[] 长度由 ADC_SAMPLE_COUNT 宏决定 */
AdcChannel g_adc_channels[ADC_CH_COUNT] =
{
    /* pin,                          raw,   human, filter_shift,          top_k,         bot_k,         calib_pct */
    { PIN_ADC_RECEIVER_M_PLUS,        {0},   0,     ADC_FILTER_SHIFT,      DIVIDER_TOP_K, DIVIDER_BOT_K, 100 },
    { PIN_ADC_RECEIVER_M_MINUS,       {0},   0,     ADC_FILTER_SHIFT,      DIVIDER_TOP_K, DIVIDER_BOT_K, 100 },
    { PIN_ADC_BTS7960_CURRENT_SENSE,  {0},   0,     ADC_FILTER_SHIFT,      DIVIDER_TOP_K, DIVIDER_BOT_K, 100 },
    { PIN_ADC_BATTERY_VOLTAGE,        {0},   0,     ADC_FILTER_SHIFT,      DIVIDER_TOP_K, DIVIDER_BOT_K, BATT_VOLT_CALIB_PCT }
};

CommandState g_cmd = { CMD_STOP, CMD_STOP, 0, 0, 0 };
MotorRuntime g_motor = { ST_STOP, CMD_FWD, 0, 0, 0, 0, false, false, false, 0 };
RampSteps g_ramp = {
    DUTY_SCALE / ACCEL_TIME_MS_DEFAULT,
    DUTY_SCALE / DECEL_TIME_MS_DEFAULT,
    DUTY_SCALE / BRAKE_DECEL_MS_DEFAULT
};

typedef enum {
    FSM_FAULT_NONE = 0,
    FSM_FAULT_OVERCURRENT,
    FSM_FAULT_INPUT,
    FSM_FAULT_BATTERY
} FSM_FaultReason;

/* 内部故障属性 */
typedef struct {
    u16 ms;
    FSM_FaultReason reason;
    bool is_input_fault;
    bool is_release_seen;
} FaultState;

/* 内部点动属性 */
typedef struct {
    bool is_pending;
    u16 elapsed_ms;
} JogState;

/* 内部调度计时 */
typedef struct {
    u32 sm_ms;
    u32 adc_ms;
} TickState;

static FaultState g_fault = { 0, FSM_FAULT_NONE, false, false };
static JogState g_jog = { false, 0 };
static TickState g_tick = { 0, 0 };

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

    if (g_motor.state == ST_STOP || g_motor.state == ST_REV_WAIT || g_motor.state == ST_FAULT || g_motor.is_ota_lock)
    {
        motor_stop_output();
        return;
    }

    level = DUTY_TO_LEDC(g_motor.duty);

    if (g_motor.dir == CMD_FWD)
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

static u16 adc_filter(u16 old_mv, u16 avg_mv, u8 filter_shift)
{
    u32 sum;

    /* 一阶低通: new = (old * (2^shift - 1) + avg) >> shift, shift=1 时即 (old + avg) / 2 */
    sum = (u32)old_mv * ((1UL << filter_shift) - 1) + avg_mv;
    return (u16)(sum >> filter_shift);
}

static void adc_sample_all(void)
{
    u8 i;
    u8 j;
    u32 sum;
    u16 avg;
    u16 avg_mv;
    AdcChannel *ch;
    static u8 idx = 0;     /* 四通道共用的环形写入位置, 仅本函数可见 */

    /* 每个大循环对每个通道只采 1 次, 按 idx 环形写入 raw[], 不做移位;
       human 存窗口平均 + 一阶滤波 + 分压换算后的电压 mV */
    for (i = 0; i < ADC_CH_COUNT; i++)
    {
        ch = &g_adc_channels[i];
        ch->raw[idx] = (u16)analogRead(ch->pin);

        sum = 0;
        for (j = 0; j < ADC_SAMPLE_COUNT; j++)
        {
            sum += ch->raw[j];
        }
        avg = (u16)(sum / ADC_SAMPLE_COUNT);

        avg_mv = adc_raw_to_mv(avg, ch->divider_top_k,
                               ch->divider_bot_k, ch->calib_pct);
        ch->human = adc_filter(ch->human, avg_mv, ch->filter_shift);
    }

    idx++;
    if (idx >= ADC_SAMPLE_COUNT)
    {
        idx = 0;
    }
}

/*========================================================================
 * 三、指令解析
 *   判据: M+ 与 M- 电压差小于 cfg.symmetry_diff_mv 视为松手/对称态
 *   这样 0/0 和 12/12 两种松手形态都能自动兼容
 *========================================================================*/
static void parse_command(void)
{
    u16 diff;
    u16 high;
    u32 target;
    u32 full_mv;
    u16 src_duty = 0;
    u16 rock_limit;
    MotorCommand new_cmd;

#if DUAL_HIGH_FAULT_ENABLE
    /* 已确认松手为低电平后, 两路同时为高可判为接收板异常或接线错误 */
    if (g_fault.is_release_seen && g_motor.release_level < DUAL_HIGH_MV
        && g_adc_fwd > DUAL_HIGH_MV && g_adc_rev > DUAL_HIGH_MV)
    {
        g_fault.is_input_fault = true;
        return;
    }
#endif

    full_mv = ADC_FULL_DUTY_MV;
#if DYNAMIC_FULL_DUTY_ENABLE
    /* M+/M- 与电池走相同分压, 满占空比时高边电压接近电池采样电压;
       电池带载下垂时两者同比例下降, 比值仍然准确.
       BATT_ADC_VALID_MV 约 3.0V, 只用来确认 ADC 已采到有效电池电压, 不是欠压阈值 */
    if (g_adc_batt >= BATT_ADC_VALID_MV)
    {
        full_mv = (u32)g_adc_batt * RECEIVER_OUTPUT_LOSS_PCT / 100;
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

    if (diff < cfg.symmetry_diff_mv)
    {
        new_cmd = CMD_STOP;
        target = 0;
#if DUAL_HIGH_FAULT_ENABLE
        g_fault.is_release_seen = true;
#endif

        /* 记录松手时的实际对称电平, 供网页确认现场是 0/0 还是 12/12 */
        if (g_adc_fwd > g_adc_rev)
        {
            g_motor.release_level = g_adc_fwd;
        }
        else
        {
            g_motor.release_level = g_adc_rev;
        }
    }
    else if (g_adc_fwd > g_adc_rev)
    {
        new_cmd = CMD_FWD;
        high = g_adc_fwd;
        target = TARGET_FROM_MV(high, full_mv);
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
        target = TARGET_FROM_MV(high, full_mv);
        src_duty = (u16)target;
        if (target > cfg.duty_limit)
        {
            target = cfg.duty_limit;
        }
    }

    /* 摇摇车模式: 幅度钳位到网页设定上限, 周期仍完全跟随原板指令 */
    if (rock_is_active() && new_cmd != CMD_STOP)
    {
        rock_limit = cfg.rock_duty_limit;
        if (rock_limit > cfg.duty_limit)
        {
            rock_limit = cfg.duty_limit;
        }
        if (target > rock_limit)
        {
            target = rock_limit;
        }
    }

    if (new_cmd == g_cmd.now)
    {
        if (g_cmd.count < CMD_DEBOUNCE_MS)
        {
            g_cmd.count++;
        }
    }
    else
    {
        g_cmd.now = new_cmd;
        g_cmd.count = 0;
    }

    if (g_cmd.count >= CMD_DEBOUNCE_MS)
    {
#if JOG_COMPENSATE_ENABLE
        /* 短按松手: 启动一次低速点动微调, 从 0 缓升到固定低速上限再缓降回 0 */
        if (g_cmd.stable != CMD_STOP && new_cmd == CMD_STOP)
        {
            if (g_cmd.hold_ms > 0 && g_cmd.hold_ms <= JOG_MAX_HOLD_MS)
            {
                g_jog.is_pending = true;
                g_jog.elapsed_ms = 0;
            }
        }
#endif
        if (g_cmd.stable == CMD_STOP && new_cmd != CMD_STOP)
        {
            g_cmd.hold_ms = 0;        /* 新一次按下, 重新开始计时 */
        }
        if (new_cmd != CMD_STOP)
        {
            g_jog.is_pending = false;        /* 又按方向键, 取消未完成的点动补偿 */
        }
        g_cmd.stable = new_cmd;
        g_motor.target = target;
        g_cmd.src_duty = src_duty;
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

typedef bool (*FSM_Action)(void *pSM, FSM_EventID eventId);

typedef struct {
    MotorState curState;     /* 当前状态 */
    FSM_EventID eventId;     /* 事件 ID */
    MotorState nextState;    /* 下个状态 */
    FSM_Action action;       /* 具体表现 */
} FSM_StateTransform;

typedef struct {
    MotorState curState;
    u8 transNum;
    const FSM_StateTransform *transform;
    void (*printState)(MotorState curState);
    u32 lastHandlerTimeStamp;
} FSM_StateMachine;

static FSM_EventID g_fsm_next_evt = FSM_EVT_NULL;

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

    if (g_motor.is_ota_lock)
    {
        g_jog.is_pending = false;
        g_cmd.hold_ms = 0;
        return FSM_EVT_OTA_LOCK;
    }

    if (g_motor.state == ST_FAULT)
    {
#if FAULT_REQUIRE_RELEASE_ENABLE
        if (g_motor.is_fault_need_release)
        {
            parse_command();
        }
#endif
        if (g_motor.wait_ms > 0)
        {
            return FSM_EVT_FAULT_WAIT;
        }
#if FAULT_REQUIRE_RELEASE_ENABLE
        if (g_motor.is_fault_need_release && (g_cmd.stable != CMD_STOP || g_motor.is_brake_request))
        {
            return FSM_EVT_FAULT_HOLD;
        }
#endif
        return FSM_EVT_FAULT_CLEAR;
    }

    /* IS 过流防抖计数, 连续超限 IS_DEBOUNCE_MS 次后触发故障 */
    if (cfg.is_current_protect && (g_adc_is > cfg.is_overload_mv))
    {
        if (g_fault.ms >= IS_DEBOUNCE_MS)
        {
            g_fault.reason = FSM_FAULT_OVERCURRENT;
            return FSM_EVT_FAULT;
        }
        g_fault.ms++;
    }
    else
    {
        g_fault.ms = 0;
    }

    parse_command();
    gear_update(g_cmd.stable, g_cmd.src_duty);

    /* 统计方向键按住时长, 用于识别极短点按 */
    if (g_cmd.stable != CMD_STOP && g_cmd.hold_ms < 1000)
    {
        g_cmd.hold_ms++;
    }

#if DUAL_HIGH_FAULT_ENABLE
    if (g_fault.is_input_fault)
    {
        g_fault.reason = FSM_FAULT_INPUT;
        return FSM_EVT_FAULT;
    }
#endif

#if BATTERY_PROTECT_ENABLE
    batt_mv = g_adc_batt;
    /* 先确认 ADC 有效 (BATT_ADC_VALID_MV 约 3.0V), 再用 OCV 判断欠压, 避免带载压降误触发 */
    if (batt_mv >= BATT_ADC_VALID_MV
        && (g_battery.ocv_mv < BATTERY_LOW_MV || batt_mv > BATTERY_HIGH_MV))
    {
        g_fault.reason = FSM_FAULT_BATTERY;
        return FSM_EVT_FAULT;
    }
#endif

    if (g_motor.state == ST_REV_WAIT)
    {
        if (g_cmd.stable == CMD_STOP)
        {
            return FSM_EVT_REV_WAIT_CANCEL;
        }
        if (g_motor.wait_ms == 0)
        {
            return FSM_EVT_REV_WAIT_DONE;
        }
        return FSM_EVT_REV_WAIT_TICK;
    }

    if (g_motor.state == ST_JOG)
    {
#if JOG_COMPENSATE_ENABLE
        /* 点动期间再次按下方向键: 结束点动, 交回常规控制(含危险反向急减速) */
        if (g_cmd.stable != CMD_STOP)
        {
            g_jog.is_pending = false;
        }
        else if (g_jog.is_pending)
        {
            return FSM_EVT_JOG;
        }
        else
        {
            return FSM_EVT_JOG_DONE;
        }
#endif
        if (g_motor.duty > 0)
        {
            return FSM_EVT_RELEASE_DECEL;
        }
        return FSM_EVT_RELEASE_STOP;
    }

#if JOG_COMPENSATE_ENABLE
    if (g_jog.is_pending)
    {
        return FSM_EVT_JOG;
    }
#endif

    if (g_cmd.stable == CMD_STOP)
    {
        if (g_motor.state == ST_STOP && g_motor.duty == 0)
        {
            return FSM_EVT_STOP_IDLE;
        }
        if (g_motor.duty > 0)
        {
            return FSM_EVT_RELEASE_DECEL;
        }
        return FSM_EVT_RELEASE_STOP;
    }

    if (g_motor.state == ST_STOP)
    {
        return FSM_EVT_CMD_ACTIVE;
    }

    if (g_cmd.stable != g_motor.dir)
    {
        if (g_motor.duty > 0)
        {
            if (g_motor.state == ST_BRAKE_DECEL)
            {
                return FSM_EVT_BRAKE_STEP;
            }
            return FSM_EVT_REVERSE_DECEL;
        }
        return FSM_EVT_REVERSE_ZERO;
    }

    if (g_motor.duty == 0 && g_motor.target == 0)
    {
        return FSM_EVT_RAMP_ZERO;
    }
    if (g_motor.duty < g_motor.target)
    {
        return FSM_EVT_RAMP_UP;
    }
    if (g_motor.duty > g_motor.target)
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
    g_jog.is_pending = false;
    g_cmd.hold_ms = 0;
    motor_stop_output();
    return true;
}

static bool act_fault_enter(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    digitalWrite(PIN_BTS7960_ENABLE, LOW);
    g_motor.is_brake_request = false;
    motor_stop_output();
    g_motor.wait_ms = FAULT_LOCK_MS;
    g_motor.is_fault_need_release = false;
#if DUAL_HIGH_FAULT_ENABLE
    if (g_fault.reason == FSM_FAULT_INPUT)
    {
        g_fault.is_input_fault = false;
        log_printf("Input fault: M+ and M- both high");
        return true;
    }
#endif
    g_motor.is_fault_need_release = true;
    if (g_fault.reason == FSM_FAULT_OVERCURRENT)
    {
        log_printf("Overcurrent! IS=%u mV limit=%u mV", (unsigned)g_adc_is, (unsigned)cfg.is_overload_mv);
    }
#if BATTERY_PROTECT_ENABLE
    else
    {
        log_printf("Battery out of range: batt=%u mV ocv=%u mV",
                   (unsigned)g_adc_batt, (unsigned)g_battery.ocv_mv);
    }
#endif
    return true;
}

static bool act_fault_wait(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    motor_stop_output();
    if (g_motor.wait_ms > 0)
    {
        g_motor.wait_ms--;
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
    g_motor.duty = 0;
    g_motor.target = 0;
    g_motor.is_brake_request = false;
    g_jog.is_pending = false;
    g_cmd.hold_ms = 0;
    g_fault.ms = 0;
    g_motor.is_fault_need_release = false;
    motor_enable_driver();
    log_printf("Fault cleared, driver enabled");
    return true;
}

static bool act_rev_wait_cancel(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    g_motor.duty = 0;
    motor_stop_output();
    return true;
}

static bool act_rev_wait_tick(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    if (g_motor.wait_ms > 0)
    {
        g_motor.wait_ms--;
    }
    motor_stop_output();
    return true;
}

static bool act_rev_start(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    g_motor.dir = g_cmd.stable;
    g_motor.duty = DUTY_START_KICK;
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
    g_motor.is_brake_request = false;

    /* 0 -> 固定低速上限 -> 0 的三角形斜坡, 上升/下降时间各由独立参数控制, 上限不随档位变化 */
    jog_total_ms = (u32)cfg.jog_up_ms + cfg.jog_down_ms;
    if (g_jog.elapsed_ms < cfg.jog_up_ms)
    {
        duty = (u32)cfg.jog_duty_max * g_jog.elapsed_ms / cfg.jog_up_ms;
    }
    else if (g_jog.elapsed_ms < jog_total_ms)
    {
        remain_ms = jog_total_ms - g_jog.elapsed_ms;
        duty = (u32)cfg.jog_duty_max * remain_ms / cfg.jog_down_ms;
    }
    else
    {
        duty = 0;
    }

    g_motor.duty = (u16)duty;
    if (g_motor.duty > cfg.duty_limit)
    {
        g_motor.duty = cfg.duty_limit;
    }
    g_jog.elapsed_ms++;
    pwm_apply_output();
    if (g_jog.elapsed_ms >= jog_total_ms)
    {
        g_jog.is_pending = false;
    }
    return true;
}
#endif

static bool act_coast_decel(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    g_motor.duty = sm_sub_step(g_motor.duty, g_ramp.decel);
    pwm_apply_output();
    return true;
}

static bool act_coast_stop(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    g_motor.duty = 0;
    pwm_apply_output();
    log_printf("Coast stop, REL=%u", g_motor.release_level);
    return true;
}

static bool act_keep_stop(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    g_motor.duty = 0;
    pwm_apply_output();
    return true;
}

static bool act_start(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    g_motor.dir = g_cmd.stable;
    g_motor.duty = DUTY_START_KICK;
    pwm_apply_output();
    if (g_motor.dir == CMD_FWD)
    {
        log_printf("Start FWD, target=%u%%", (unsigned)(g_motor.target / 100));
    }
    else
    {
        log_printf("Start REV, target=%u%%", (unsigned)(g_motor.target / 100));
    }
    return true;
}

static bool act_brake_decel(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = true;
    g_motor.duty = sm_sub_step(g_motor.duty, g_ramp.brake_decel);
    pwm_apply_output();
    if (g_cmd.stable == CMD_REV)
    {
        log_printf("Brake decel FWD->REV, duty=%u%%", (unsigned)(g_motor.duty / 100));
    }
    else
    {
        log_printf("Brake decel REV->FWD, duty=%u%%", (unsigned)(g_motor.duty / 100));
    }
    if (g_motor.duty == 0)
    {
        g_fsm_next_evt = FSM_EVT_REVERSE_ZERO;
    }
    return true;
}

static bool act_brake_step(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = true;
    g_motor.duty = sm_sub_step(g_motor.duty, g_ramp.brake_decel);
    pwm_apply_output();
    if (g_motor.duty == 0)
    {
        g_fsm_next_evt = FSM_EVT_REVERSE_ZERO;
    }
    return true;
}

static bool act_brake_zero(void *pSM, FSM_EventID evt)
{
    u16 wait_ms;

    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = true;
    g_motor.duty = 0;
    wait_ms = cfg.rev_wait_ms;
    if (wait_ms < REVERSE_ZERO_WAIT_MIN_MS)
    {
        wait_ms = REVERSE_ZERO_WAIT_MIN_MS;   /* 死区安全下限, 防止换向过流故障 */
    }
    g_motor.wait_ms = wait_ms;
    motor_stop_output();
    return true;
}

static bool act_ramp_stop(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    g_motor.duty = 0;
    pwm_apply_output();
    return true;
}

static bool act_ramp_up(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    g_motor.duty = g_motor.duty + g_ramp.accel;
    if (g_motor.duty > g_motor.target)
    {
        g_motor.duty = g_motor.target;
    }
    pwm_apply_output();
    return true;
}

static bool act_ramp_down(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    if (g_motor.duty > g_ramp.decel)
    {
        g_motor.duty = g_motor.duty - g_ramp.decel;
    }
    else
    {
        g_motor.duty = g_motor.target;
    }
    pwm_apply_output();
    return true;
}

static bool act_ramp_hold(void *pSM, FSM_EventID evt)
{
    (void)pSM;
    (void)evt;
    g_motor.is_brake_request = false;
    pwm_apply_output();
    return true;
}

/*---- 状态迁移表: (当前状态, 事件ID) 精确匹配, 与表项顺序无关 ----*/
#define FSM_GLOBAL_ROWS(st) \
    { st, FSM_EVT_OTA_LOCK, ST_STOP,  act_ota_lock }, \
    { st, FSM_EVT_FAULT,    ST_FAULT, act_fault_enter },

#define FSM_RUNNING_ROWS(st) \
    FSM_GLOBAL_ROWS(st) \
    { st, FSM_EVT_RELEASE_DECEL, ST_DECEL,       act_coast_decel }, \
    { st, FSM_EVT_RELEASE_STOP,  ST_STOP,        act_coast_stop }, \
    { st, FSM_EVT_REVERSE_DECEL, ST_BRAKE_DECEL, act_brake_decel }, \
    { st, FSM_EVT_REVERSE_ZERO,  ST_REV_WAIT,    act_brake_zero }, \
    { st, FSM_EVT_RAMP_ZERO,     ST_STOP,        act_ramp_stop }, \
    { st, FSM_EVT_RAMP_UP,       ST_ACCEL,       act_ramp_up }, \
    { st, FSM_EVT_RAMP_DOWN,     ST_DECEL,       act_ramp_down }, \
    { st, FSM_EVT_RAMP_HOLD,     ST_RUN,         act_ramp_hold },

static const FSM_StateTransform g_fsm_transforms[] =
{
    /* 静止 */
    FSM_GLOBAL_ROWS(ST_STOP)
    { ST_STOP, FSM_EVT_STOP_IDLE,  ST_STOP,  act_keep_stop },
    { ST_STOP, FSM_EVT_CMD_ACTIVE, ST_ACCEL, act_start },

    /* 同向斜坡 */
    FSM_RUNNING_ROWS(ST_ACCEL)
    FSM_RUNNING_ROWS(ST_RUN)
    FSM_RUNNING_ROWS(ST_DECEL)

    /* 危险反向急减速 */
    FSM_RUNNING_ROWS(ST_BRAKE_DECEL)
    { ST_BRAKE_DECEL, FSM_EVT_BRAKE_STEP, ST_BRAKE_DECEL, act_brake_step },

#if JOG_COMPENSATE_ENABLE
    /* 点动微调: 短按后 0 -> 固定低速上限 -> 0, 约 1 秒; 期间危险反向仍可急减速 */
    { ST_ACCEL,       FSM_EVT_JOG, ST_JOG, act_jog },
    { ST_RUN,         FSM_EVT_JOG, ST_JOG, act_jog },
    { ST_DECEL,       FSM_EVT_JOG, ST_JOG, act_jog },
    { ST_BRAKE_DECEL, FSM_EVT_JOG, ST_JOG, act_jog },
    FSM_RUNNING_ROWS(ST_JOG)
    { ST_JOG, FSM_EVT_JOG,      ST_JOG, act_jog },
    { ST_JOG, FSM_EVT_JOG_DONE, ST_STOP, act_coast_stop },
#endif

    /* 换向等待 */
    FSM_GLOBAL_ROWS(ST_REV_WAIT)
    { ST_REV_WAIT, FSM_EVT_REV_WAIT_CANCEL, ST_STOP,     act_rev_wait_cancel },
    { ST_REV_WAIT, FSM_EVT_REV_WAIT_DONE,   ST_ACCEL,    act_rev_start },
    { ST_REV_WAIT, FSM_EVT_REV_WAIT_TICK,   ST_REV_WAIT, act_rev_wait_tick },

    /* 故障锁存 */
    FSM_GLOBAL_ROWS(ST_FAULT)
    { ST_FAULT, FSM_EVT_FAULT_WAIT,  ST_FAULT, act_fault_wait },
#if FAULT_REQUIRE_RELEASE_ENABLE
    { ST_FAULT, FSM_EVT_FAULT_HOLD,  ST_FAULT, act_fault_hold },
#endif
    { ST_FAULT, FSM_EVT_FAULT_CLEAR, ST_STOP,  act_fault_clear },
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

    pSM->curState = g_motor.state;      /* 与监控全局状态保持同步 */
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
        g_motor.state = pSM->curState;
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

    /* 摇摇车模式每 1ms 跟随稳定指令计时, 换向等待期间也照常累计 */
    rock_tick_1ms(g_cmd.stable);
    if (rock_is_active())
    {
        g_jog.is_pending = false;
    }
}

static void state_machine_tick(void)
{
    u32 now = millis();
    u32 dt = now - g_tick.sm_ms;

    g_tick.sm_ms = now;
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

    /* 摇摇车模式用较陡的加减速跟上原板节奏; 换向归零斜率保持不变 */
    if (rock_is_active() && cfg.is_rock_enable)
    {
        accel_ms = cfg.rock_accel_ms;
        decel_ms = cfg.rock_decel_ms;
    }
    g_ramp.accel = DUTY_SCALE / accel_ms;
    if (g_ramp.accel < 1)
    {
        g_ramp.accel = 1;
    }
    g_ramp.decel = DUTY_SCALE / decel_ms;
    if (g_ramp.decel < 1)
    {
        g_ramp.decel = 1;
    }
    g_ramp.brake_decel = DUTY_SCALE / cfg.brake_decel_ms;
    if (g_ramp.brake_decel < 1)
    {
        g_ramp.brake_decel = 1;
    }
}

void motor_ota_lock(void)
{
    g_motor.is_ota_lock = true;
    g_motor.ota_lock_until = millis() + OTA_PREPARE_LOCK_MS;
    g_motor.duty = 0;
    g_motor.target = 0;
    g_motor.state = ST_STOP;
    g_motor.is_brake_request = false;
    g_jog.is_pending = false;
    g_cmd.hold_ms = 0;
    g_motor.is_fault_need_release = false;
    rock_init();
    motor_stop_output();
}

void motor_init(void)
{
    /* 静态步进变量已由 config.h 默认宏初始化, 等 config_load() 后再重算 */
    gpio_init();                      /* 最先执行, 确保电机不会上电猛冲 */
    pwm_init();
    adc_init();
    rock_init();
    g_tick.sm_ms = millis();
    g_tick.adc_ms = g_tick.sm_ms;
}

void motor_tick(void)
{
    u32 now = millis();

    state_machine_tick();

    adc_sample_all();                 /* 每个大循环每通道只采 1 次, 保存到 raw[] */

    if (now - g_tick.adc_ms >= ADC_SAMPLE_INTERVAL_MS)
    {
        g_tick.adc_ms = now;
        battery_tick();
    }

    if (g_motor.is_ota_lock && now > g_motor.ota_lock_until)
    {
        g_motor.is_ota_lock = false;
        log_printf("OTA lock timeout, driver resumed");
    }
}
