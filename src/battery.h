/*========================================================================
 * battery.h - 4S 铁锂电池电压采集与 SOC 估算
 *========================================================================*/
#ifndef BATTERY_H
#define BATTERY_H

#include "config.h"

/* 供网页监控读取的实时电量数据 */
typedef struct {
    volatile u16 mv;            /* 瞬时滤波端电压 mV (带载时会下垂) */
    volatile u16 ocv_mv;        /* 估算开路电压 mV (压降补偿后) */
    volatile u16 soc_x10;       /* 电量 0~1000 = 0.0%~100.0% */
    volatile u16 sag_mv;        /* 当前估算压降 mV */
    volatile u32 current_ma;    /* 实测/估算放电电流 mA */
    volatile u16 r_mohm;        /* 估算内阻 mΩ */
    volatile u16 rest_ms;       /* 已静置时长 ms, 到 BATT_SETTLE_MS 才锁定 OCV */
    volatile bool is_loaded;    /* false=静置, true=带载 */
    volatile bool is_charging;  /* true=检测到充电 */
} BatteryStatus;

extern BatteryStatus g_battery;

void battery_init(void);
void battery_tick(void);

#endif
