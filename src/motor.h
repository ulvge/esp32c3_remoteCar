/*========================================================================
 * motor.h - 电机驱动、ADC 采集与缓加减速状态机
 *========================================================================*/
#ifndef MOTOR_H
#define MOTOR_H

#include "config.h"

/* 四个 ADC 通道: 配置 + raw[] 原始采样码 + human 滤波换算电压 mV */
extern AdcChannel g_adc_channels[ADC_CH_COUNT];

#define g_adc_fwd  (g_adc_channels[ADC_CH_RECEIVER_M_PLUS].human)
#define g_adc_rev  (g_adc_channels[ADC_CH_RECEIVER_M_MINUS].human)
#define g_adc_is   (g_adc_channels[ADC_CH_BTS7960_CURRENT_SENSE].human)
#define g_adc_batt (g_adc_channels[ADC_CH_BATTERY_VOLTAGE].human)

u16 adc_raw_to_mv(u16 raw, u16 top_k, u16 bot_k, u16 calib_pct);

/* 指令采集属性: 原始/稳定指令、防抖计数、按住时长、归一化源占空比 */
typedef struct {
    volatile MotorCommand now;
    volatile MotorCommand stable;
    volatile u16 count;
    volatile u16 hold_ms;
    volatile u16 src_duty;
} CommandState;

/* 电机运行属性: 状态、方向、占空比、等待/锁存计时与保护标志 */
typedef struct {
    volatile MotorState state;
    volatile MotorCommand dir;
    volatile u32 duty;
    volatile u32 target;
    volatile u16 wait_ms;
    volatile u16 release_level;       /* 松手对称电平 mV */
    volatile bool is_ota_lock;
    volatile bool is_brake_request;
    volatile bool is_fault_need_release;
    u32 ota_lock_until;
} MotorRuntime;

/* 1ms 斜坡步进量, 参数或档位变化时重算 */
typedef struct {
    u32 accel;
    u32 decel;
    u32 brake_decel;
} RampSteps;

extern CommandState g_cmd;
extern MotorRuntime g_motor;
extern RampSteps g_ramp;

void motor_init(void);
void motor_tick(void);
void motor_enable_driver(void);
void motor_stop_output(void);
void motor_ota_lock(void);
void motor_refresh_steps(void);

#endif
