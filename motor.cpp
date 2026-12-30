/*========================================================================
 * motor.cpp - LEDC PWM、ADC1 采集、指令解析与缓加减速状态机
 *========================================================================*/
#include "motor.h"
#include "logger.h"
#include "gear.h"
#include "battery.h"

volatile u16 g_adc_fwd  = 0;
volatile u16 g_adc_rev  = 0;
volatile u16 g_adc_is   = 0;
volatile u16 g_adc_batt = 0;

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
static u16 g_jog_hold_ms = 0;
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

    pinMode(PIN_ADC_RECEIVER_M_PLUS, INPUT);
    pinMode(PIN_ADC_RECEIVER_M_MINUS, INPUT);
    pinMode(PIN_ADC_BTS7960_CURRENT_SENSE, INPUT);
    pinMode(PIN_ADC_BATTERY_VOLTAGE, INPUT);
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
 *========================================================================*/
static void adc_init(void)
{
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_ADC_RECEIVER_M_PLUS, ADC_11db);
    analogSetPinAttenuation(PIN_ADC_RECEIVER_M_MINUS, ADC_11db);
    analogSetPinAttenuation(PIN_ADC_BTS7960_CURRENT_SENSE, ADC_11db);
    analogSetPinAttenuation(PIN_ADC_BATTERY_VOLTAGE, ADC_11db);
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
    g_adc_fwd = adc_filter(g_adc_fwd, adc_read_avg(PIN_ADC_RECEIVER_M_PLUS));
    g_adc_rev = adc_filter(g_adc_rev, adc_read_avg(PIN_ADC_RECEIVER_M_MINUS));
    g_adc_is  = adc_filter(g_adc_is,  adc_read_avg(PIN_ADC_BTS7960_CURRENT_SENSE));
    g_adc_batt = adc_filter(g_adc_batt, adc_read_avg(PIN_ADC_BATTERY_VOLTAGE));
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
       电池带载下垂时两者同比例下降, 比值仍然准确 */
    if (g_adc_batt > 300)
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
        /* 短按松手: 缓加速下占空比还太低, 标记补一个最小可动脉冲 */
        if (g_cmd_stable != CMD_STOP && new_cmd == CMD_STOP)
        {
            if (g_cmd_hold_ms > 0 && g_cmd_hold_ms <= JOG_MAX_HOLD_MS
                && g_duty < JOG_MIN_DUTY)
            {
                g_jog_pending = 1;
                g_jog_hold_ms = 0;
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
 * 四、状态机 (每 1ms 执行一次, 由 millis() 增量驱动)
 *========================================================================*/
static void state_machine_1ms(void)
{
    u8 old_state;

    if (g_ota_lock)
    {
        g_jog_pending = 0;
        g_cmd_hold_ms = 0;
        motor_stop_output();
        return;
    }

    /* 1. 故障锁存处理 */
    if (g_state == ST_FAULT)
    {
        motor_stop_output();
        if (g_wait_ms > 0)
        {
            g_wait_ms--;
            return;
        }
#if FAULT_REQUIRE_RELEASE_ENABLE
        /* 故障后若遥控仍按住, 等松手一次再恢复, 避免反复堵转冲击 */
        if (g_fault_need_release)
        {
            parse_command();
            if (g_cmd_stable != CMD_STOP || g_brake_request)
            {
                return;
            }
            g_fault_need_release = 0;
        }
#endif
        g_state = ST_STOP;
        g_duty = 0;
        g_target = 0;
        g_brake_request = 0;
        g_jog_pending = 0;
        g_cmd_hold_ms = 0;
        g_fault_ms = 0;
        motor_enable_driver();
        log_printf("Fault cleared, driver enabled");
        return;
    }

    /* 2. 硬件过流保护 (IS 脚, 可选) */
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
                g_fault_need_release = 1;
                g_brake_request = 0;
                digitalWrite(PIN_BTS7960_ENABLE, LOW);
                motor_stop_output();
                log_printf("Overcurrent! IS=%u limit=%u", g_adc_is, cfg.is_overload_code);
                return;
            }
        }
        else
        {
            g_fault_ms = 0;
        }
    }

    /* 3. 解析指令与防抖, 并同步遥控档位 */
    parse_command();
    gear_update(g_cmd_stable, g_cmd_src_duty);
    old_state = g_state;

    /* 统计方向键按住时长, 用于识别极短点按 */
    if (g_cmd_stable != CMD_STOP)
    {
        if (g_cmd_hold_ms < 1000)
        {
            g_cmd_hold_ms++;
        }
    }

#if DUAL_HIGH_FAULT_ENABLE
    if (g_input_fault)
    {
        g_input_fault = 0;
        g_state = ST_FAULT;
        g_wait_ms = FAULT_LOCK_MS;
        g_brake_request = 0;
        digitalWrite(PIN_BTS7960_ENABLE, LOW);
        motor_stop_output();
        log_printf("Input fault: M+ and M- both high");
        return;
    }
#endif

#if BATTERY_PROTECT_ENABLE
    {
        u16 batt_mv = battery_adc_to_mv(g_adc_batt);
        /* 用 OCV 判断欠压更稳, 避免带载压降误触发 */
        if (g_adc_batt > 300 && (g_batt_ocv_mv < BATTERY_LOW_MV || batt_mv > BATTERY_HIGH_MV))
        {
            g_state = ST_FAULT;
            g_wait_ms = FAULT_LOCK_MS;
            g_fault_need_release = 1;
            g_brake_request = 0;
            digitalWrite(PIN_BTS7960_ENABLE, LOW);
            motor_stop_output();
            log_printf("Battery out of range: batt=%u mV ocv=%u mV",
                       (unsigned)batt_mv, (unsigned)g_batt_ocv_mv);
            return;
        }
    }
#endif

    /* 4. 换向等待: 归零后保持关断, 计时到再切换方向 */
    if (g_state == ST_REV_WAIT)
    {
        g_brake_request = 0;

        if (g_cmd_stable == CMD_STOP)
        {
            g_state = ST_STOP;
            g_duty = 0;
            motor_stop_output();
            return;
        }

        if (g_wait_ms > 0)
        {
            g_wait_ms--;
            motor_stop_output();
            return;
        }

        g_dir = g_cmd_stable;
        g_duty = DUTY_START_KICK;
        g_state = ST_ACCEL;
        pwm_apply_output();
        return;
    }

    /* 5. 点动补偿: 短按松手后抬到最小可动占空比保持片刻, 再转慢减速 */
    if (g_jog_pending)
    {
        if (g_duty < JOG_MIN_DUTY)
        {
            if (cfg.duty_limit < JOG_MIN_DUTY)
            {
                g_duty = cfg.duty_limit;
            }
            else
            {
                g_duty = JOG_MIN_DUTY;
            }
        }
        if (g_jog_hold_ms < JOG_HOLD_MS)
        {
            g_jog_hold_ms++;
            g_state = ST_JOG;
            pwm_apply_output();
            return;
        }
        g_jog_pending = 0;
    }

    /* 6. 松手: 缓降到 0, 之后两路 PWM=0 自由滑行 */
    if (g_cmd_stable == CMD_STOP)
    {
        g_brake_request = 0;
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
        g_brake_request = 0;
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

    /* 8. 运动中按后退(前方危险): 急减速归零, 绝不反接制动; 归零等待后再反向 */
    if (g_cmd_stable != g_dir)
    {
        g_brake_request = 1;

        if (g_duty > 0)
        {
            if (g_duty > g_brake_decel_step)
            {
                g_duty = g_duty - g_brake_decel_step;
            }
            else
            {
                g_duty = 0;
            }
            g_state = ST_BRAKE_DECEL;
        }
        else
        {
            g_state = ST_REV_PREPARE;
        }

        if (g_duty == 0)
        {
            g_wait_ms = cfg.rev_wait_ms;
            g_state = ST_REV_WAIT;
            motor_stop_output();
        }
        else
        {
            pwm_apply_output();
            if (old_state != ST_BRAKE_DECEL)
            {
                if (g_cmd_stable == CMD_REV)
                {
                    log_printf("Brake decel FWD->REV, duty=%u%%", (unsigned)(g_duty / 100));
                }
                else
                {
                    log_printf("Brake decel REV->FWD, duty=%u%%", (unsigned)(g_duty / 100));
                }
            }
        }
        return;
    }

    /* 9. 同向运行: 按斜坡趋近目标占空比 */
    g_brake_request = 0;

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

    if (g_duty == 0 && g_target == 0)
    {
        g_state = ST_STOP;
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

    if (now - g_adc_last_ms >= ADC_SAMPLE_INTERVAL_MS)
    {
        g_adc_last_ms = now;
        adc_sample_all();
        battery_tick();
    }

    if (g_ota_lock && now > g_ota_lock_until)
    {
        g_ota_lock = 0;
        log_printf("OTA lock timeout, driver resumed");
    }
}
