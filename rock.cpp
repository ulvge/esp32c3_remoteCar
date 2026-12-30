/*========================================================================
 * rock.cpp - 摇摇车模式检测与前/后往复周期同步
 *
 * 原板在摇摇车模式下主动发出 FWD<->REV 直接交替、无松手的稳定周期指令,
 * 本模块只从 M+/M- 解析出的稳定指令序列做检测, 不自行生成往复指令:
 *   1) 记录每个半周期的方向与持续时长 (环形窗口);
 *   2) 连续 2 个完整周期 (4 个半周期) 的方向严格交替、对应段时长都在
 *      容差内、且每段都在合理范围内, 才判为摇摇车模式, 避免手动连按误触发;
 *   3) 生效后周期完全由原板指令决定, 加减速斜率与幅度上限由 config 中
 *      摇摇车参数决定; 换向归零与死区仍沿用常规参数, 不做缩短。
 *========================================================================*/
#include "rock.h"
#include "motor.h"
#include "logger.h"

RockStatus g_rock = { ROCK_IDLE, 0, 0, 0 };

/* 内部检测状态 */
typedef struct {
    u16 half_ms[ROCK_SAMPLE_COUNT];   /* 已完成半周期时长 */
    u8  half_dir[ROCK_SAMPLE_COUNT];  /* 每段方向 CMD_FWD / CMD_REV */
    u8  head;                         /* 当前正在计时的段索引 */
    u8  count;                        /* 已登记段数(含当前段) */
    u16 cur_ms;                       /* 当前段已持续 ms */
    u8  miss_count;                   /* 连续不一致次数 */
} RockState;

static RockState g_rock_state = { {0}, {0}, 0, 0, 0, 0 };

static void rock_reset(void)
{
    u8 i;
    u16 period;
    bool is_was_active;

    is_was_active = (g_rock.mode == ROCK_ACTIVE);
    period = g_rock.period_ms;
    g_rock.mode = ROCK_IDLE;
    for (i = 0; i < ROCK_SAMPLE_COUNT; i++)
    {
        g_rock_state.half_ms[i] = 0;
        g_rock_state.half_dir[i] = 0;
    }
    g_rock_state.head = 0;
    g_rock_state.count = 0;
    g_rock_state.cur_ms = 0;
    g_rock_state.miss_count = 0;
    g_rock.period_ms = 0;
    g_rock.half_ms = 0;
    g_rock.switch_count = 0;

    if (is_was_active)
    {
        motor_refresh_steps();
        log_printf("Rock mode exited, period=%u ms", (unsigned)period);
    }
}

static void rock_reset_to_current(MotorCommand cmd)
{
    u8 i;
    u16 period;
    bool is_was_active;

    is_was_active = (g_rock.mode == ROCK_ACTIVE);
    period = g_rock.period_ms;
    g_rock.mode = ROCK_IDLE;
    for (i = 0; i < ROCK_SAMPLE_COUNT; i++)
    {
        g_rock_state.half_ms[i] = 0;
        g_rock_state.half_dir[i] = 0;
    }
    g_rock_state.head = 0;
    g_rock_state.count = 1;
    g_rock_state.half_dir[0] = (u8)cmd;
    g_rock_state.cur_ms = 0;
    g_rock_state.miss_count = 0;
    g_rock.period_ms = 0;
    g_rock.half_ms = 0;
    g_rock.switch_count = 0;

    if (is_was_active)
    {
        motor_refresh_steps();
        log_printf("Rock mode exited, period=%u ms", (unsigned)period);
    }
}

static bool rock_is_near(u16 a, u16 b)
{
    u16 hi;
    u16 lo;
    u32 tol;

    if (a > b)
    {
        hi = a;
        lo = b;
    }
    else
    {
        hi = b;
        lo = a;
    }
    tol = (u32)hi * ROCK_TOL_PCT / 100;
    if (tol < ROCK_TOL_ABS_MS)
    {
        tol = ROCK_TOL_ABS_MS;
    }
    return ((u32)(hi - lo) <= tol);
}

/* 严格 2 周期判据: 最近 4 个已完成半周期方向严格交替、对应段时长一致 */
static bool rock_check_2cycles(void)
{
    u8 i0;
    u8 i1;
    u8 i2;
    u8 i3;
    bool is_match;

    i0 = (u8)((g_rock_state.head + ROCK_SAMPLE_COUNT - 4) % ROCK_SAMPLE_COUNT);
    i1 = (u8)((i0 + 1) % ROCK_SAMPLE_COUNT);
    i2 = (u8)((i0 + 2) % ROCK_SAMPLE_COUNT);
    i3 = (u8)((i0 + 3) % ROCK_SAMPLE_COUNT);

    is_match = (g_rock_state.half_dir[i0] != g_rock_state.half_dir[i1])
               && (g_rock_state.half_dir[i1] != g_rock_state.half_dir[i2])
               && (g_rock_state.half_dir[i2] != g_rock_state.half_dir[i3])
               && (g_rock_state.half_dir[i0] == g_rock_state.half_dir[i2])
               && (g_rock_state.half_dir[i1] == g_rock_state.half_dir[i3])
               && rock_is_near(g_rock_state.half_ms[i0], g_rock_state.half_ms[i2])
               && rock_is_near(g_rock_state.half_ms[i1], g_rock_state.half_ms[i3]);

    if (is_match)
    {
        g_rock.period_ms = g_rock_state.half_ms[i0] + g_rock_state.half_ms[i1];
        g_rock.half_ms = g_rock_state.half_ms[i2];
    }
    return is_match;
}

void rock_init(void)
{
    rock_reset();
}

bool rock_is_active(void)
{
    return (g_rock.mode == ROCK_ACTIVE);
}

void rock_tick_1ms(MotorCommand cmd)
{
    u8 last_idx;
    u16 seg;

    if (!cfg.is_rock_enable || g_motor.is_ota_lock || g_motor.state == ST_FAULT
        || cmd == CMD_STOP)
    {
        rock_reset();
        return;
    }

    if (g_rock_state.count == 0)
    {
        rock_reset_to_current(cmd);
        g_rock_state.cur_ms = 1;
        return;
    }

    /* head 始终指向当前正在计时的段 */
    last_idx = g_rock_state.head;
    if ((MotorCommand)g_rock_state.half_dir[last_idx] == cmd)
    {
        g_rock_state.cur_ms++;
        if (g_rock_state.cur_ms > ROCK_SWITCH_MAX_MS)
        {
            rock_reset_to_current(cmd);
        }
        return;
    }

    /* 方向切换: 上一个半周期结束, 新方向作为下一段起点 */
    seg = g_rock_state.cur_ms;
    g_rock_state.half_ms[last_idx] = seg;
    g_rock_state.head = (u8)((last_idx + 1) % ROCK_SAMPLE_COUNT);
    g_rock_state.half_dir[g_rock_state.head] = (u8)cmd;
    if (g_rock_state.count < ROCK_SAMPLE_COUNT)
    {
        g_rock_state.count++;
    }
    g_rock_state.cur_ms = 0;

    if (seg < ROCK_SWITCH_MIN_MS || seg > ROCK_SWITCH_MAX_MS)
    {
        rock_reset_to_current(cmd);
        return;
    }

    /* 至少需要 4 个完整半周期 + 当前方向 (count >= 5) */
    if (g_rock_state.count < 5)
    {
        return;
    }

    if (!rock_check_2cycles())
    {
        g_rock_state.miss_count++;
        if (g_rock.mode == ROCK_ACTIVE && g_rock_state.miss_count >= ROCK_EXIT_MISS_MS)
        {
            rock_reset_to_current(cmd);
        }
        return;
    }

    g_rock_state.miss_count = 0;
    if (g_rock.mode != ROCK_ACTIVE)
    {
        g_rock.mode = ROCK_ACTIVE;
        g_rock.switch_count = 4;
        motor_refresh_steps();
        log_printf("Rock mode detected: period=%u ms, half=%u ms, limit=%u%%",
                   (unsigned)g_rock.period_ms, (unsigned)g_rock.half_ms,
                   (unsigned)(cfg.rock_duty_limit / 100));
    }
    else
    {
        g_rock.switch_count++;
    }
}
