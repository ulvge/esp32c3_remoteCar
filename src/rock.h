/*========================================================================
 * rock.h - 摇摇车模式检测与原板周期同步
 *========================================================================*/
#ifndef ROCK_H
#define ROCK_H

#include "config.h"

/* 供网页监控读取的摇摇车模式状态 */
typedef struct {
    volatile RockMode mode;      /* ROCK_IDLE / ROCK_ACTIVE */
    volatile u16 period_ms;      /* 最近一个完整往复周期 ms */
    volatile u16 half_ms;        /* 最近一个半周期 ms */
    volatile u16 switch_count;   /* 已连续对齐的半周期数 */
} RockStatus;

extern RockStatus g_rock;

void rock_init(void);
void rock_tick_1ms(MotorCommand cmd);
bool rock_is_active(void);

#endif
