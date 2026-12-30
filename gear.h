/*========================================================================
 * gear.h - 遥控档位识别与分档加减速斜率
 *========================================================================*/
#ifndef GEAR_H
#define GEAR_H

#include "config.h"

extern volatile u8  g_gear_current;      /* 当前档位 1..GEAR_COUNT */
extern volatile u16 g_gear_src_duty;     /* 原板 M+/M- 归一化源占空比 0..10000 */
extern volatile u8  g_gear_learn_active; /* 1=正在学习各档位电平 */
extern volatile u8  g_gear_learn_done;   /* 1=本次学习完成 */
extern volatile u8  g_gear_learn_count;  /* 已学习到的档位电平数 */

void gear_init(void);
void gear_update(u8 cmd, u16 src_duty);
u16 gear_get_accel_ms(void);
u16 gear_get_decel_ms(void);
void gear_start_learn(void);

#endif
