/*========================================================================
 * gear.cpp - 从 M+/M- 源占空比识别遥控档位, 并映射到分档加减速时间
 *
 * 原理: 遥控器档位改变接收板输出 PWM 的占空比, 因此 M+/M- 高边的
 *       归一化电压 (相对电池电压) 就代表当前档位的目标占空比。
 *       把测得源占空比与分界阈值比较即可得出档位, 再按每档倍率
 *       缩放基础 accel_ms / decel_ms (1 档更缓, 3 档更跟手)。
 *
 * 标定: 默认阈值写在 GEAR_THRESHOLD_TABLE; 不知道实际档位电平时,
 *       在网页点「学习档位」, 依次按住每个档位 ≥0.5s, 系统自动记录
 *       各档稳定电平、排序并取中点作为分界阈值, 保存到 NVS。
 *========================================================================*/
#include "gear.h"
#include "motor.h"
#include "logger.h"
#include <Preferences.h>

static const u8 accel_scale[GEAR_COUNT] = GEAR_ACCEL_SCALE_TABLE;
static const u8 decel_scale[GEAR_COUNT] = GEAR_DECEL_SCALE_TABLE;

/* 内部档位识别与学习状态 */
typedef struct {
    u16 thresholds[GEAR_COUNT - 1];
    u16 learned_levels[GEAR_COUNT];
    u16 learn_start_duty;
    u16 learn_hold_ms;
    bool is_learn_captured;
    u16 src_ema;
    u16 confirm_ms;
} GearState;

GearStatus g_gear = { GEAR_DEFAULT, 0, false, false, 0 };
static GearState g_gear_state = { {0}, {0}, 0, 0, 0, 0, 0 };

/* 档位显示名: 1=低, 2=中, 3=高 (供网页、日志与启动信息统一使用) */
const char *gear_label(u8 gear)
{
    static const char *labels[GEAR_COUNT] = { "低", "中", "高" };

    if (gear < 1 || gear > GEAR_COUNT)
    {
        return "-";
    }
    return labels[gear - 1];
}

static void gear_default_thresholds(void)
{
    const u16 defaults[GEAR_COUNT - 1] = GEAR_THRESHOLD_TABLE;
    u8 i;

    for (i = 0; i < GEAR_COUNT - 1; i++)
    {
        g_gear_state.thresholds[i] = defaults[i];
    }
}

static void gear_save_thresholds(void)
{
    Preferences prefs;
    u8 i;

    if (!prefs.begin(GEAR_LEARN_NVS_NAMESPACE, false))
    {
        log_printf("Gear NVS open failed, thresholds not saved");
        return;
    }

    prefs.putUChar("learned", 1);
    for (i = 0; i < GEAR_COUNT - 1; i++)
    {
        String key = "th" + String(i);
        prefs.putUShort(key.c_str(), g_gear_state.thresholds[i]);
    }
    prefs.end();
}

void gear_init(void)
{
    Preferences prefs;
    u8 i;
    bool is_learned;

    gear_default_thresholds();
    g_gear.current = GEAR_DEFAULT;
    g_gear.src_duty = 0;
    g_gear_state.src_ema = 0;
    g_gear_state.confirm_ms = 0;
    g_gear.is_learn_active = false;
    g_gear.is_learn_done = false;
    g_gear.learn_count = 0;

    if (!prefs.begin(GEAR_LEARN_NVS_NAMESPACE, false))
    {
        log_printf("Gear NVS open failed, use default thresholds");
        return;
    }

    is_learned = (prefs.getUChar("learned", 0) == 1);
    if (is_learned)
    {
        for (i = 0; i < GEAR_COUNT - 1; i++)
        {
            String key = "th" + String(i);
            u16 val = prefs.getUShort(key.c_str(), g_gear_state.thresholds[i]);
            if (val >= GEAR_MIN_DUTY && val <= DUTY_SCALE)
            {
                g_gear_state.thresholds[i] = val;
            }
        }
        log_printf("Gear learned thresholds loaded");
    }
    prefs.end();
}

static u8 gear_classify(u16 duty)
{
    u8 g = 1;
    u8 i;

    for (i = 0; i < GEAR_COUNT - 1; i++)
    {
        if (duty >= g_gear_state.thresholds[i])
        {
            g++;
        }
    }
    return g;
}

static bool gear_is_distinct(u16 duty)
{
    u8 i;
    u16 diff;

    for (i = 0; i < g_gear.learn_count; i++)
    {
        if (duty > g_gear_state.learned_levels[i])
        {
            diff = (u16)(duty - g_gear_state.learned_levels[i]);
        }
        else
        {
            diff = (u16)(g_gear_state.learned_levels[i] - duty);
        }
        if (diff < GEAR_LEVEL_MIN_GAP)
        {
            return false;
        }
    }
    return true;
}

static void gear_sort_levels(void)
{
    u8 i;
    u8 j;
    u16 tmp;

    for (i = 0; i < g_gear.learn_count; i++)
    {
        for (j = i + 1; j < g_gear.learn_count; j++)
        {
            if (g_gear_state.learned_levels[j] < g_gear_state.learned_levels[i])
            {
                tmp = g_gear_state.learned_levels[i];
                g_gear_state.learned_levels[i] = g_gear_state.learned_levels[j];
                g_gear_state.learned_levels[j] = tmp;
            }
        }
    }
}

static void gear_finish_learn(void)
{
    u8 i;

    gear_sort_levels();
    for (i = 0; i < GEAR_COUNT - 1; i++)
    {
        g_gear_state.thresholds[i] = (u16)((g_gear_state.learned_levels[i] + g_gear_state.learned_levels[i + 1]) / 2);
    }
    gear_save_thresholds();
    g_gear.is_learn_active = false;
    g_gear.is_learn_done = true;

    log_printf("Gear learn done: %u levels, th0=%u%%",
               (unsigned)g_gear.learn_count,
               (unsigned)(g_gear_state.thresholds[0] / 100));
}

static void gear_learn_update(MotorCommand cmd, u16 duty)
{
    u16 diff;

    if (cmd == CMD_STOP)
    {
        g_gear_state.learn_hold_ms = 0;
        g_gear_state.is_learn_captured = false;
        return;
    }
    if (g_gear_state.is_learn_captured || duty < GEAR_MIN_DUTY)
    {
        return;
    }

    if (g_gear_state.learn_hold_ms == 0)
    {
        g_gear_state.learn_start_duty = duty;
    }
    if (duty > g_gear_state.learn_start_duty)
    {
        diff = (u16)(duty - g_gear_state.learn_start_duty);
    }
    else
    {
        diff = (u16)(g_gear_state.learn_start_duty - duty);
    }
    if (diff > GEAR_LEVEL_MIN_GAP)
    {
        g_gear_state.learn_start_duty = duty;
        g_gear_state.learn_hold_ms = 0;
        return;
    }

    g_gear_state.learn_hold_ms++;
    if (g_gear_state.learn_hold_ms < GEAR_LEARN_HOLD_MS)
    {
        return;
    }

    g_gear_state.is_learn_captured = true;
    if (!gear_is_distinct(duty))
    {
        log_printf("Gear level duplicate: %u%%", (unsigned)(duty / 100));
        return;
    }
    if (g_gear.learn_count < GEAR_COUNT)
    {
        g_gear_state.learned_levels[g_gear.learn_count] = duty;
        g_gear.learn_count++;
        log_printf("Gear learn: captured level %u at %u%%",
                   (unsigned)g_gear.learn_count, (unsigned)(duty / 100));
    }
    if (g_gear.learn_count >= GEAR_COUNT)
    {
        gear_finish_learn();
    }
}

void gear_start_learn(void)
{
    g_gear.learn_count = 0;
    g_gear.is_learn_active = true;
    g_gear.is_learn_done = false;
    g_gear_state.is_learn_captured = false;
    g_gear_state.learn_hold_ms = 0;
    g_gear_state.learn_start_duty = 0;
    log_printf("Gear learn started: hold each gear >=%ums", GEAR_LEARN_HOLD_MS);
}

void gear_update(MotorCommand cmd, u16 src_duty)
{
    u8 new_gear;

    g_gear.src_duty = src_duty;

    if (g_gear.is_learn_active)
    {
        gear_learn_update(cmd, src_duty);
    }

    if (cmd == CMD_STOP)
    {
        g_gear_state.confirm_ms = 0;
        return;
    }

    g_gear_state.src_ema = (u16)(((u32)g_gear_state.src_ema * 3 + src_duty) >> 2);
    if (g_gear_state.src_ema < GEAR_MIN_DUTY)
    {
        g_gear_state.confirm_ms = 0;
        return;
    }

    if (g_gear_state.confirm_ms < GEAR_CONFIRM_MS)
    {
        g_gear_state.confirm_ms++;
        return;
    }

    new_gear = gear_classify(g_gear_state.src_ema);
    if (new_gear != g_gear.current)
    {
        log_printf("Gear %s -> %s (src=%u%%, accel=%ums, decel=%ums)",
                   gear_label(g_gear.current), gear_label(new_gear),
                   (unsigned)(g_gear_state.src_ema / 100),
                   (unsigned)(cfg.accel_ms * accel_scale[new_gear - 1] / 100),
                   (unsigned)(cfg.decel_ms * decel_scale[new_gear - 1] / 100));
        g_gear.current = new_gear;
        motor_refresh_steps();
    }
}

u16 gear_get_accel_ms(void)
{
    u8 idx = g_gear.current;
    u32 ms;

    if (idx < 1)
    {
        idx = 1;
    }
    if (idx > GEAR_COUNT)
    {
        idx = GEAR_COUNT;
    }
    ms = (u32)cfg.accel_ms * accel_scale[idx - 1] / 100;
    if (ms < 100)
    {
        ms = 100;
    }
    return (u16)ms;
}

u16 gear_get_decel_ms(void)
{
    u8 idx = g_gear.current;
    u32 ms;

    if (idx < 1)
    {
        idx = 1;
    }
    if (idx > GEAR_COUNT)
    {
        idx = GEAR_COUNT;
    }
    ms = (u32)cfg.decel_ms * decel_scale[idx - 1] / 100;
    if (ms < 100)
    {
        ms = 100;
    }
    return (u16)ms;
}
