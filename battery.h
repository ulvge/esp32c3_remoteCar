/*========================================================================
 * battery.h - 4S 铁锂电池电压采集与 SOC 估算
 *========================================================================*/
#ifndef BATTERY_H
#define BATTERY_H

#include "config.h"

/* 供网页监控读取的实时电量数据 */
extern volatile u16 g_batt_mv;          /* 瞬时滤波端电压 mV (带载时会下垂) */
extern volatile u16 g_batt_ocv_mv;      /* 估算开路电压 mV (压降补偿后) */
extern volatile u16 g_batt_soc_x10;     /* 电量 0~1000 = 0.0%~100.0% */
extern volatile u16 g_batt_sag_mv;      /* 当前估算压降 mV */
extern volatile u32 g_batt_current_ma;  /* 实测/估算放电电流 mA */
extern volatile u16 g_batt_r_mohm;      /* 估算内阻 mΩ */
extern volatile u16 g_batt_rest_ms;     /* 已静置时长 ms, 到 BATT_SETTLE_MS 才锁定 OCV */
extern volatile u8  g_batt_loaded;      /* 0=静置, 1=带载 */
extern volatile u8  g_batt_charging;    /* 1=检测到充电 */

u16 battery_adc_to_mv(u16 code);
void battery_init(void);
void battery_tick(void);

#endif
