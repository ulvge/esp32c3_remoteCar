/*========================================================================
 * gear.h - 遥控档位识别与分档加减速斜率
 *========================================================================*/
#ifndef GEAR_H
#define GEAR_H

#include "config.h"

/* 供网页监控读取的档位与学习状态 */
typedef struct {
    volatile u8  current;        /* 当前档位 1..GEAR_COUNT */
    volatile u16 src_duty;       /* 原板 M+/M- 归一化源占空比 0..10000 */
    volatile bool is_learn_active; /* true=正在学习各档位电平 */
    volatile bool is_learn_done;   /* true=本次学习完成 */
    volatile u8  learn_count;    /* 已学习到的档位电平数 */
} GearStatus;

extern GearStatus g_gear;

const char *gear_label(u8 gear);
void gear_init(void);
void gear_update(MotorCommand cmd, u16 src_duty);
u16 gear_get_accel_ms(void);
u16 gear_get_decel_ms(void);
void gear_start_learn(void);

#endif
