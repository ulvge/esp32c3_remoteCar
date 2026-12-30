/*========================================================================
 * battery.cpp - 4S 铁锂电池 OCV-SOC 估算
 *
 * 算法思路:
 *   1. 静置且去极化完成后 (BATT_SETTLE_MS) 的电压视为真实 OCV, 作为锚点
 *   2. 带载时端电压 = OCV - 压降, 压降由占空比 (或 IS 电流) 与等效内阻估算
 *      等效压降系数 / 内阻在线自学习, 因此不需要预先知道电池内阻
 *   3. 用补偿后的 OCV 查 4S 铁锂 OCV-SOC 表 (线性插值), 再做平滑输出
 *   4. 静置电压高于充电阈值时判为充电中, SOC 置 100%
 *
 * 精度说明: 铁锂放电平台极平, 单靠电压在 30%~80% 区间误差约 ±10~15%;
 *           本版本只做电压+压降补偿与加密插值, 不做安时积分
 *========================================================================*/
#include "battery.h"
#include "motor.h"
#include "logger.h"

static const u16 ocv_mv_table[] = BATT_OCV_MV_TABLE;
static const u8  ocv_soc_table[] = BATT_OCV_SOC_TABLE;
#define BATT_OCV_TABLE_SIZE ((u16)(sizeof(ocv_mv_table) / sizeof(ocv_mv_table[0])))

volatile u16 g_batt_mv = 0;
volatile u16 g_batt_ocv_mv = 0;
volatile u16 g_batt_soc_x10 = 0;
volatile u16 g_batt_sag_mv = 0;
volatile u32 g_batt_current_ma = 0;
volatile u16 g_batt_r_mohm = BATT_R_INT_DEFAULT_MOHM;
volatile u16 g_batt_rest_ms = 0;
volatile u8  g_batt_loaded = 0;
volatile u8  g_batt_charging = 0;

static u16 g_volt_fast = 0;
static u16 g_volt_rest = 0;
static u16 g_ocv_anchor = 0;
static u16 g_sag_coeff_mv = BATT_SAG_COEFF_DEFAULT;
static u16 g_sag_learn_duty = 0;
static u16 g_sag_learn_ms = 0;
static u32 g_load_start_ms = 0;
static u32 g_last_ms = 0;
static u8  g_init = 0;
static u8  g_anchor_logged = 0;

/* ADC 码 -> 电池电压 mV, 全项目统一使用此函数, 换算参数取自电池通道配置 */
u16 battery_adc_to_mv(u16 code)
{
    AdcChannel *ch = &g_adc_channels[ADC_CH_BATTERY_VOLTAGE];

    return adc_raw_to_mv(code, ch->divider_top_k, ch->divider_bot_k, ch->calib_pct);
}

/* OCV -> 电量 0~1000 (0.0%~100.0%), 分段线性插值 */
static u16 battery_ocv_to_soc_x10(u16 ocv_mv)
{
    u16 i;
    u32 num;
    u32 den;
    u32 soc;

    if (ocv_mv <= ocv_mv_table[0])
    {
        return 0;
    }
    if (ocv_mv >= ocv_mv_table[BATT_OCV_TABLE_SIZE - 1])
    {
        return 1000;
    }

    for (i = 1; i < BATT_OCV_TABLE_SIZE; i++)
    {
        if (ocv_mv <= ocv_mv_table[i])
        {
            den = ocv_mv_table[i] - ocv_mv_table[i - 1];
            num = ocv_mv - ocv_mv_table[i - 1];
            soc = (u32)ocv_soc_table[i - 1] * 10;
            soc += (u32)(ocv_soc_table[i] - ocv_soc_table[i - 1]) * 10 * num / den;
            return (u16)soc;
        }
    }
    return 1000;
}

static u16 battery_ema(u16 old_val, u16 new_val, u8 shift)
{
    u32 weight = (1UL << shift) - 1UL;

    return (u16)(((u32)old_val * weight + new_val) >> shift);
}

static u8 battery_is_loaded(void)
{
    if (g_duty > 0)
    {
        return 1;
    }
#if BATT_CURRENT_SENSE_ENABLE
    if (g_adc_is > (BATT_IS_ZERO_CODE + BATT_IS_IDLE_MARGIN))
    {
        return 1;
    }
#endif
    return 0;
}

#if BATT_SAG_COMPENSATE_ENABLE && !BATT_CURRENT_SENSE_ENABLE
/* 无 IS 时, 用占空比作为负载强度的代理量, 在线学习满占空比压降系数 */
static void battery_learn_sag_by_duty(u32 dt)
{
    u16 diff;
    u16 sag;
    u32 coeff;

    if (g_duty < BATT_SAG_LEARN_MIN_DUTY)
    {
        g_sag_learn_ms = 0;
        return;
    }

    if (g_duty > g_sag_learn_duty)
    {
        diff = (u16)(g_duty - g_sag_learn_duty);
    }
    else
    {
        diff = (u16)(g_sag_learn_duty - g_duty);
    }

    if (diff > BATT_SAG_LEARN_DUTY_TOL)
    {
        g_sag_learn_duty = g_duty;
        g_sag_learn_ms = 0;
        return;
    }

    g_sag_learn_ms += (u16)dt;
    if (g_sag_learn_ms < BATT_SAG_LEARN_MIN_MS)
    {
        return;
    }
    g_sag_learn_ms = 0;

    if (g_batt_charging || g_ocv_anchor <= g_volt_fast)
    {
        return;
    }

    sag = (u16)(g_ocv_anchor - g_volt_fast);
    coeff = (u32)sag * DUTY_SCALE / g_duty;
    if (coeff < BATT_SAG_COEFF_MIN)
    {
        coeff = BATT_SAG_COEFF_MIN;
    }
    if (coeff > BATT_SAG_COEFF_MAX)
    {
        coeff = BATT_SAG_COEFF_MAX;
    }
    g_sag_coeff_mv = battery_ema(g_sag_coeff_mv, (u16)coeff, BATT_SAG_LEARN_SHIFT);
}
#endif

#if BATT_CURRENT_SENSE_ENABLE
/* 有 IS 时, 用电流和端电压差在线学习内阻 (mΩ) */
static void battery_learn_r_by_current(u32 cur_ma)
{
    u32 r_new;
    u16 sag;

    if (g_batt_charging || cur_ma < 1000 || g_ocv_anchor <= g_volt_fast)
    {
        return;
    }

    sag = (u16)(g_ocv_anchor - g_volt_fast);
    r_new = (u32)sag * 1000 / cur_ma;
    if (r_new < BATT_R_INT_MIN_MOHM)
    {
        r_new = BATT_R_INT_MIN_MOHM;
    }
    if (r_new > BATT_R_INT_MAX_MOHM)
    {
        r_new = BATT_R_INT_MAX_MOHM;
    }
    g_batt_r_mohm = battery_ema(g_batt_r_mohm, (u16)r_new, BATT_SAG_LEARN_SHIFT);
}
#endif

/* 首帧有效 ADC 到达后才建立初始 OCV 锚点 */
static void battery_init_from_adc(void)
{
    g_last_ms = millis();
    g_load_start_ms = g_last_ms;
    g_volt_fast = battery_adc_to_mv(g_adc_batt);
    g_volt_rest = g_volt_fast;
    g_ocv_anchor = g_volt_fast;
    g_batt_mv = g_volt_fast;
    g_batt_ocv_mv = g_volt_fast;
    g_batt_soc_x10 = battery_ocv_to_soc_x10(g_volt_fast);
    g_batt_rest_ms = BATT_SETTLE_MS;   /* 上电默认静置, 若遥控已按住会立即清零 */
    g_batt_loaded = 0;
    g_batt_charging = 0;
    g_init = 1;
}

void battery_init(void)
{
    g_init = 0;
    g_anchor_logged = 0;
    g_batt_mv = 0;
    g_batt_ocv_mv = 0;
    g_batt_soc_x10 = 0;
    g_batt_sag_mv = 0;
    g_batt_current_ma = 0;
    g_batt_rest_ms = 0;
    g_batt_loaded = 0;
    g_batt_charging = 0;
}

void battery_tick(void)
{
    u32 now = millis();
    u32 dt = now - g_last_ms;
    u16 v_mv;
    u8 loaded;
    u16 ocv_est;
    u16 soc_raw;
    u32 cur_ma;

    if (g_adc_batt < BATT_ADC_VALID_CODE)
    {
        return;                       /* ADC 尚未采到有效值 (约 3.0V) */
    }
    if (!g_init)
    {
        battery_init_from_adc();
        return;
    }

    g_last_ms = now;
    if (dt > 100)
    {
        dt = 100;
    }

    v_mv = battery_adc_to_mv(g_adc_batt);
    g_volt_fast = battery_ema(g_volt_fast, v_mv, BATT_VOLT_FAST_SHIFT);
    g_batt_mv = g_volt_fast;

    loaded = battery_is_loaded();

    /* 充放电状态切换时重置计时器 */
    if (loaded && !g_batt_loaded)
    {
        g_load_start_ms = now;
        g_sag_learn_ms = 0;
        g_sag_learn_duty = g_duty;
        g_batt_rest_ms = 0;
    }
    if (!loaded && g_batt_loaded)
    {
        g_sag_learn_ms = 0;
        g_batt_rest_ms = 0;
    }
    g_batt_loaded = loaded;

    /* 充电判断 (带 200mV 回差) */
    if (!loaded && g_volt_fast > BATT_CHARGE_DETECT_MV)
    {
        g_batt_charging = 1;
    }
    else if (g_volt_fast < BATT_CHARGE_DETECT_MV - BATT_CHARGE_HYST_MV)
    {
        g_batt_charging = 0;
    }
    else if (loaded)
    {
        g_batt_charging = 0;
    }

    if (!loaded)
    {
        /* 静置: 等待去极化后更新真实 OCV 锚点 */
        if (g_batt_rest_ms < 60000)
        {
            g_batt_rest_ms += (u16)dt;
        }
        if (g_batt_rest_ms >= BATT_SETTLE_MS)
        {
            g_volt_rest = battery_ema(g_volt_rest, g_volt_fast, BATT_VOLT_REST_SHIFT);
            g_ocv_anchor = g_volt_rest;
            g_batt_ocv_mv = g_ocv_anchor;
            g_batt_sag_mv = 0;
            g_batt_current_ma = 0;
            if (!g_anchor_logged)
            {
                g_anchor_logged = 1;
                log_printf("Battery OCV=%u mV, SOC=%u.%u%%",
                           (unsigned)g_ocv_anchor,
                           (unsigned)(g_batt_soc_x10 / 10),
                           (unsigned)(g_batt_soc_x10 % 10));
            }
        }
        else
        {
            /* 刚松手还在恢复, 暂用恢复中的电压估计 */
            g_batt_ocv_mv = g_volt_fast;
            g_batt_sag_mv = 0;
            g_batt_current_ma = 0;
        }
    }
    else
    {
        /* 带载: 扣除压降后估算 OCV */
        g_batt_rest_ms = 0;
        ocv_est = g_volt_fast;

#if BATT_CURRENT_SENSE_ENABLE
        if (g_adc_is > BATT_IS_ZERO_CODE)
        {
            cur_ma = (u32)(g_adc_is - BATT_IS_ZERO_CODE) * BATT_IS_MA_PER_CODE;
        }
        else
        {
            cur_ma = 0;
        }
        g_batt_current_ma = cur_ma;

#if BATT_SAG_COMPENSATE_ENABLE
        if (g_ocv_anchor > 0)
        {
            g_batt_sag_mv = (u16)(cur_ma * g_batt_r_mohm / 1000);
            ocv_est = g_volt_fast + g_batt_sag_mv;
            battery_learn_r_by_current(cur_ma);
        }
        else
        {
            g_batt_sag_mv = 0;
        }
#else
        g_batt_sag_mv = 0;
#endif
#else
        cur_ma = 0;
#if BATT_SAG_COMPENSATE_ENABLE
        if (g_ocv_anchor > 0)
        {
            g_batt_sag_mv = (u16)((u32)g_sag_coeff_mv * g_duty / DUTY_SCALE);
            ocv_est = g_volt_fast + g_batt_sag_mv;
            battery_learn_sag_by_duty(dt);
            if (g_batt_r_mohm > 0)
            {
                cur_ma = (u32)g_batt_sag_mv * 1000 / g_batt_r_mohm;
            }
        }
        else
        {
            g_batt_sag_mv = 0;
        }
#endif
        g_batt_current_ma = cur_ma;
#endif

        g_batt_ocv_mv = ocv_est;

#if BATT_LONG_LOAD_TRACK_ENABLE
        /* 长时间连续带载时 OCV 锚点缓慢跟随, 避免电量一直停在出发前的值 */
        if (g_ocv_anchor > BATT_OCV_EMPTY_MV
            && (now - g_load_start_ms) > BATT_LONG_LOAD_MS)
        {
            g_ocv_anchor = (u16)(((u32)g_ocv_anchor * 15 + ocv_est) / 16);
        }
#endif
    }

    if (g_batt_charging)
    {
        soc_raw = 1000;
    }
    else
    {
        soc_raw = battery_ocv_to_soc_x10(g_batt_ocv_mv);
    }
    g_batt_soc_x10 = battery_ema(g_batt_soc_x10, soc_raw, BATT_SOC_SMOOTH_SHIFT);
}
