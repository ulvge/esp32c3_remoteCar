/*========================================================================
 * config.cpp - NVS (Flash) 参数读写、默认值与斜坡步进重算
 *   ESP32-C3 无硬件 EEPROM, 使用 Preferences 库直接读写 NVS 分区
 *========================================================================*/
#include "config.h"
#include "logger.h"
#include "motor.h"
#include <Preferences.h>
#include <string.h>

Config cfg;

const char *state_name[] = {
    "STOP", "ACCEL", "RUN", "DECEL", "REV_PREPARE", "REV_WAIT", "FAULT", "BRAKE_DECEL", "JOG"
};

/* 把参数限制在合理范围, 并重算 1ms 斜坡步进量 */
static void config_apply_steps(void)
{
    if (cfg.accel_ms < 100)
    {
        cfg.accel_ms = 100;
    }
    if (cfg.decel_ms < 100)
    {
        cfg.decel_ms = 100;
    }
    if (cfg.brake_decel_ms < 50)
    {
        cfg.brake_decel_ms = 50;
    }
    if (cfg.rev_wait_ms < 50)
    {
        cfg.rev_wait_ms = 50;
    }
    if (cfg.duty_limit < 100)
    {
        cfg.duty_limit = 100;
    }
    if (cfg.duty_limit > DUTY_LIMIT_DEFAULT)
    {
        cfg.duty_limit = DUTY_LIMIT_DEFAULT;
    }
    if (cfg.symmetry_diff < 1)
    {
        cfg.symmetry_diff = 1;
    }
    if (cfg.symmetry_diff > 500)
    {
        cfg.symmetry_diff = 500;
    }
    if (cfg.jog_up_ms < 100)
    {
        cfg.jog_up_ms = 100;
    }
    if (cfg.jog_up_ms > 3000)
    {
        cfg.jog_up_ms = 3000;
    }
    if (cfg.jog_down_ms < 100)
    {
        cfg.jog_down_ms = 100;
    }
    if (cfg.jog_down_ms > 3000)
    {
        cfg.jog_down_ms = 3000;
    }
    if (cfg.jog_duty_max < 500)
    {
        cfg.jog_duty_max = 500;
    }
    if (cfg.jog_duty_max > 5000)
    {
        cfg.jog_duty_max = 5000;
    }
    if (cfg.current_protect > 1)
    {
        cfg.current_protect = 0;
    }

    motor_refresh_steps();
}

void config_set_default(void)
{
    memset(&cfg, 0, sizeof(cfg));
    cfg.accel_ms = ACCEL_TIME_MS_DEFAULT;
    cfg.decel_ms = DECEL_TIME_MS_DEFAULT;
    cfg.brake_decel_ms = BRAKE_DECEL_MS_DEFAULT;
    cfg.rev_wait_ms = REVERSE_ZERO_WAIT_MS_DEFAULT;
    cfg.duty_limit = DUTY_LIMIT_DEFAULT;
    cfg.symmetry_diff = SYMMETRY_DIFF_DEFAULT;
    cfg.is_overload_code = IS_OVERLOAD_CODE_DEFAULT;
    cfg.jog_up_ms = JOG_RAMP_UP_MS_DEFAULT;
    cfg.jog_down_ms = JOG_RAMP_DOWN_MS_DEFAULT;
    cfg.jog_duty_max = JOG_DUTY_MAX_DEFAULT;
    cfg.current_protect = CURRENT_PROTECT_ENABLE_DEFAULT;
    config_apply_steps();
}

void config_load(void)
{
    Preferences prefs;

    if (!prefs.begin(CONFIG_NVS_NAMESPACE, false))
    {
        log_printf("NVS open failed, use defaults");
        config_set_default();
        return;
    }

    if (prefs.isKey("ver") && prefs.getUShort("ver") == CONFIG_VERSION)
    {
        cfg.accel_ms = prefs.getUShort("accel_ms", ACCEL_TIME_MS_DEFAULT);
        cfg.decel_ms = prefs.getUShort("decel_ms", DECEL_TIME_MS_DEFAULT);
        cfg.brake_decel_ms = prefs.getUShort("brake_decel_ms", BRAKE_DECEL_MS_DEFAULT);
        cfg.rev_wait_ms = prefs.getUShort("rev_wait_ms", REVERSE_ZERO_WAIT_MS_DEFAULT);
        cfg.duty_limit = prefs.getUShort("duty_limit", DUTY_LIMIT_DEFAULT);
        cfg.symmetry_diff = prefs.getUShort("symmetry_diff", SYMMETRY_DIFF_DEFAULT);
        cfg.is_overload_code = prefs.getUShort("is_overload_code", IS_OVERLOAD_CODE_DEFAULT);
        cfg.jog_up_ms = prefs.getUShort("jog_up_ms", JOG_RAMP_UP_MS_DEFAULT);
        cfg.jog_down_ms = prefs.getUShort("jog_down_ms", JOG_RAMP_DOWN_MS_DEFAULT);
        cfg.jog_duty_max = prefs.getUShort("jog_duty_max", JOG_DUTY_MAX_DEFAULT);
        cfg.current_protect = prefs.getUChar("current_protect", CURRENT_PROTECT_ENABLE_DEFAULT);
        prefs.end();
        config_apply_steps();
        log_printf("NVS config loaded");
    }
    else
    {
        prefs.end();
        config_set_default();
        config_save();
        log_printf("NVS init default config");
    }
}

void config_save(void)
{
    Preferences prefs;

    config_apply_steps();

    if (!prefs.begin(CONFIG_NVS_NAMESPACE, false))
    {
        log_printf("NVS open failed, config not saved");
        return;
    }

    prefs.putUShort("ver", CONFIG_VERSION);
    prefs.putUShort("accel_ms", cfg.accel_ms);
    prefs.putUShort("decel_ms", cfg.decel_ms);
    prefs.putUShort("brake_decel_ms", cfg.brake_decel_ms);
    prefs.putUShort("rev_wait_ms", cfg.rev_wait_ms);
    prefs.putUShort("duty_limit", cfg.duty_limit);
    prefs.putUShort("symmetry_diff", cfg.symmetry_diff);
    prefs.putUShort("is_overload_code", cfg.is_overload_code);
    prefs.putUShort("jog_up_ms", cfg.jog_up_ms);
    prefs.putUShort("jog_down_ms", cfg.jog_down_ms);
    prefs.putUShort("jog_duty_max", cfg.jog_duty_max);
    prefs.putUChar("current_protect", cfg.current_protect);
    prefs.end();
}
