/*========================================================================
 * motor.h - 电机驱动、ADC 采集与缓加减速状态机
 *========================================================================*/
#ifndef MOTOR_H
#define MOTOR_H

#include "config.h"

/* 四个 ADC 通道: 配置 + raw[] 采样数组 (raw[0]=当前有效码值) + human 电压 mV */
extern AdcChannel g_adc_channels[ADC_CH_COUNT];

#define g_adc_fwd  (g_adc_channels[ADC_CH_RECEIVER_M_PLUS].raw[0])
#define g_adc_rev  (g_adc_channels[ADC_CH_RECEIVER_M_MINUS].raw[0])
#define g_adc_is   (g_adc_channels[ADC_CH_BTS7960_CURRENT_SENSE].raw[0])
#define g_adc_batt (g_adc_channels[ADC_CH_BATTERY_VOLTAGE].raw[0])

u16 adc_raw_to_mv(u16 raw, u16 top_k, u16 bot_k, u16 calib_pct);

/* 供网页监控读取的运行时状态 */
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
