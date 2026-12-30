/*========================================================================
 * motor.h - 电机驱动、ADC 采集与缓加减速状态机
 *========================================================================*/
#ifndef MOTOR_H
#define MOTOR_H

#include "config.h"

/* 供网页监控读取的运行时状态 */
extern volatile u16 g_adc_fwd;
extern volatile u16 g_adc_rev;
extern volatile u16 g_adc_is;
extern volatile u16 g_adc_batt;
extern volatile u8  g_cmd_stable;
extern volatile u8  g_dir;
extern volatile u8  g_state;
extern volatile u8  g_release_level;
extern volatile u8  g_ota_lock;
extern volatile u8  g_brake_request;
extern volatile u8  g_fault_need_release;
extern volatile u16 g_cmd_src_duty;     /* 原板 M+/M- 归一化源占空比, 供档位识别 */
extern volatile u32 g_duty;
extern volatile u32 g_target;
extern u32 g_ota_lock_until;

void motor_init(void);
void motor_tick(void);
void motor_enable_driver(void);
void motor_stop_output(void);
void motor_ota_lock(void);
void motor_refresh_steps(void);

#endif
