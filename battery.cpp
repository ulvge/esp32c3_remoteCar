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

/* 内部估算状态 */
typedef struct {
    u16 volt_fast;
    u16 volt_rest;
    u16 ocv_anchor;
    u16 sag_coeff_mv;
    u16 sag_learn_duty;
    u16 sag_learn_ms;
    u32 load_start_ms;
    u32 last_ms;
    bool is_init;
    bool is_anchor_logged;
} BatteryEstimator;

BatteryStatus g_battery = { 0, 0, 0, 0, 0, BATT_R_INT_DEFAULT_MOHM, 0, false, false };
static BatteryEstimator g_est = {
    0, 0, 0, BATT_SAG_COEFF_DEFAULT, 0, 0, 0, 0, 0, 0
};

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

static bool battery_is_loaded(void)
{
    if (g_motor.duty > 0)
    {
        return true;
    }
#if BATT_CURRENT_SENSE_ENABLE
    if (g_adc_is > (BATT_IS_ZERO_MV + BATT_IS_IDLE_MARGIN_MV))
    {
        return true;
    }
#endif
    return false;
}

#if BATT_SAG_COMPENSATE_ENABLE && !BATT_CURRENT_SENSE_ENABLE
/* 无 IS 时, 用占空比作为负载强度的代理量, 在线学习满占空比压降系数 */
static void battery_learn_sag_by_duty(u32 dt)
{
    u16 diff;
    u16 sag;
    u32 coeff;

    if (g_motor.duty < BATT_SAG_LEARN_MIN_DUTY)
    {
        g_est.sag_learn_ms = 0;
        return;
    }

    if (g_motor.duty > g_est.sag_learn_duty)
    {
        diff = (u16)(g_motor.duty - g_est.sag_learn_duty);
    }
    else
    {
        diff = (u16)(g_est.sag_learn_duty - g_motor.duty);
    }

    if (diff > BATT_SAG_LEARN_DUTY_TOL)
    {
        g_est.sag_learn_duty = g_motor.duty;
        g_est.sag_learn_ms = 0;
        return;
    }

    g_est.sag_learn_ms += (u16)dt;
    if (g_est.sag_learn_ms < BATT_SAG_LEARN_MIN_MS)
    {
        return;
    }
    g_est.sag_learn_ms = 0;

    if (g_battery.is_charging || g_est.ocv_anchor <= g_est.volt_fast)
    {
        return;
    }

    sag = (u16)(g_est.ocv_anchor - g_est.volt_fast);
    coeff = (u32)sag * DUTY_SCALE / g_motor.duty;
    if (coeff < BATT_SAG_COEFF_MIN)
    {
        coeff = BATT_SAG_COEFF_MIN;
    }
    if (coeff > BATT_SAG_COEFF_MAX)
    {
        coeff = BATT_SAG_COEFF_MAX;
    }
    g_est.sag_coeff_mv = battery_ema(g_est.sag_coeff_mv, (u16)coeff, BATT_SAG_LEARN_SHIFT);
}
#endif

#if BATT_CURRENT_SENSE_ENABLE
/* 有 IS 时, 用电流和端电压差在线学习内阻 (mΩ) */
static void battery_learn_r_by_current(u32 cur_ma)
{
    u32 r_new;
    u16 sag;

    if (g_battery.is_charging || cur_ma < 1000 || g_est.ocv_anchor <= g_est.volt_fast)
    {
        return;
    }

    sag = (u16)(g_est.ocv_anchor - g_est.volt_fast);
    r_new = (u32)sag * 1000 / cur_ma;
    if (r_new < BATT_R_INT_MIN_MOHM)
    {
        r_new = BATT_R_INT_MIN_MOHM;
    }
    if (r_new > BATT_R_INT_MAX_MOHM)
    {
        r_new = BATT_R_INT_MAX_MOHM;
    }
    g_battery.r_mohm = battery_ema(g_battery.r_mohm, (u16)r_new, BATT_SAG_LEARN_SHIFT);
}
#endif

/* 首帧有效 ADC 到达后才建立初始 OCV 锚点 */
static void battery_init_from_adc(void)
{
    g_est.last_ms = millis();
    g_est.load_start_ms = g_est.last_ms;
    g_est.volt_fast = g_adc_batt;
    g_est.volt_rest = g_est.volt_fast;
    g_est.ocv_anchor = g_est.volt_fast;
    g_battery.mv = g_est.volt_fast;
    g_battery.ocv_mv = g_est.volt_fast;
    g_battery.soc_x10 = battery_ocv_to_soc_x10(g_est.volt_fast);
    g_battery.rest_ms = BATT_SETTLE_MS;   /* 上电默认静置, 若遥控已按住会立即清零 */
    g_battery.is_loaded = false;
    g_battery.is_charging = false;
    g_est.is_init = true;
}

void battery_init(void)
{
    g_est.is_init = false;
    g_est.is_anchor_logged = false;
    g_battery.mv = 0;
    g_battery.ocv_mv = 0;
    g_battery.soc_x10 = 0;
    g_battery.sag_mv = 0;
    g_battery.current_ma = 0;
    g_battery.rest_ms = 0;
    g_battery.is_loaded = false;
    g_battery.is_charging = false;
}

void battery_tick(void)
{
    u32 now = millis();
    u32 dt = now - g_est.last_ms;
    u16 v_mv;
    bool is_loaded;
    u16 ocv_est;
    u16 soc_raw;
    u32 cur_ma;

    if (g_adc_batt < BATT_ADC_VALID_MV)
    {
        return;                       /* ADC 尚未采到有效值 (约 3.0V) */
    }
    if (!g_est.is_init)
    {
        battery_init_from_adc();
        return;
    }

    g_est.last_ms = now;
    if (dt > 100)
    {
        dt = 100;
    }

    v_mv = g_adc_batt;
    g_est.volt_fast = battery_ema(g_est.volt_fast, v_mv, BATT_VOLT_FAST_SHIFT);
    g_battery.mv = g_est.volt_fast;

    is_loaded = battery_is_loaded();

    /* 充放电状态切换时重置计时器 */
    if (is_loaded && !g_battery.is_loaded)
    {
        g_est.load_start_ms = now;
        g_est.sag_learn_ms = 0;
        g_est.sag_learn_duty = g_motor.duty;
        g_battery.rest_ms = 0;
    }
    if (!is_loaded && g_battery.is_loaded)
    {
        g_est.sag_learn_ms = 0;
        g_battery.rest_ms = 0;
    }
    g_battery.is_loaded = is_loaded;

    /* 充电判断 (带 200mV 回差) */
    if (!is_loaded && g_est.volt_fast > BATT_CHARGE_DETECT_MV)
    {
        g_battery.is_charging = true;
    }
    else if (g_est.volt_fast < BATT_CHARGE_DETECT_MV - BATT_CHARGE_HYST_MV)
    {
        g_battery.is_charging = false;
    }
    else if (is_loaded)
    {
        g_battery.is_charging = false;
    }

    if (!is_loaded)
    {
        /* 静置: 等待去极化后更新真实 OCV 锚点 */
        if (g_battery.rest_ms < 60000)
        {
            g_battery.rest_ms += (u16)dt;
        }
        if (g_battery.rest_ms >= BATT_SETTLE_MS)
        {
            g_est.volt_rest = battery_ema(g_est.volt_rest, g_est.volt_fast, BATT_VOLT_REST_SHIFT);
            g_est.ocv_anchor = g_est.volt_rest;
            g_battery.ocv_mv = g_est.ocv_anchor;
            g_battery.sag_mv = 0;
            g_battery.current_ma = 0;
            if (!g_est.is_anchor_logged)
            {
                g_est.is_anchor_logged = true;
                log_printf("Battery OCV=%u mV, SOC=%u.%u%%",
                           (unsigned)g_est.ocv_anchor,
                           (unsigned)(g_battery.soc_x10 / 10),
                           (unsigned)(g_battery.soc_x10 % 10));
            }
        }
        else
        {
            /* 刚松手还在恢复, 暂用恢复中的电压估计 */
            g_battery.ocv_mv = g_est.volt_fast;
            g_battery.sag_mv = 0;
            g_battery.current_ma = 0;
        }
    }
    else
    {
        /* 带载: 扣除压降后估算 OCV */
        g_battery.rest_ms = 0;
        ocv_est = g_est.volt_fast;

#if BATT_CURRENT_SENSE_ENABLE
        if (g_adc_is > BATT_IS_ZERO_MV)
        {
            cur_ma = (u32)(g_adc_is - BATT_IS_ZERO_MV) * BATT_IS_MA_PER_10MV / 10;
        }
        else
        {
            cur_ma = 0;
        }
        g_battery.current_ma = cur_ma;

#if BATT_SAG_COMPENSATE_ENABLE
        if (g_est.ocv_anchor > 0)
        {
            g_battery.sag_mv = (u16)(cur_ma * g_battery.r_mohm / 1000);
            ocv_est = g_est.volt_fast + g_battery.sag_mv;
            battery_learn_r_by_current(cur_ma);
        }
        else
        {
            g_battery.sag_mv = 0;
        }
#else
        g_battery.sag_mv = 0;
#endif
#else
        cur_ma = 0;
#if BATT_SAG_COMPENSATE_ENABLE
        if (g_est.ocv_anchor > 0)
        {
            g_battery.sag_mv = (u16)((u32)g_est.sag_coeff_mv * g_motor.duty / DUTY_SCALE);
            ocv_est = g_est.volt_fast + g_battery.sag_mv;
            battery_learn_sag_by_duty(dt);
            if (g_battery.r_mohm > 0)
            {
                cur_ma = (u32)g_battery.sag_mv * 1000 / g_battery.r_mohm;
            }
        }
        else
        {
            g_battery.sag_mv = 0;
        }
#endif
        g_battery.current_ma = cur_ma;
#endif

        g_battery.ocv_mv = ocv_est;

#if BATT_LONG_LOAD_TRACK_ENABLE
        /* 长时间连续带载时 OCV 锚点缓慢跟随, 避免电量一直停在出发前的值 */
        if (g_est.ocv_anchor > BATT_OCV_EMPTY_MV
            && (now - g_est.load_start_ms) > BATT_LONG_LOAD_MS)
        {
            g_est.ocv_anchor = (u16)(((u32)g_est.ocv_anchor * 15 + ocv_est) / 16);
        }
#endif
    }

    if (g_battery.is_charging)
    {
        soc_raw = 1000;
    }
    else
    {
        soc_raw = battery_ocv_to_soc_x10(g_battery.ocv_mv);
    }
    g_battery.soc_x10 = battery_ema(g_battery.soc_x10, soc_raw, BATT_SOC_SMOOTH_SHIFT);
}
