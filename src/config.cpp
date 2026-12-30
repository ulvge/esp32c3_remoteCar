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
    "STOP", "ACCEL", "RUN", "DECEL", "REV_WAIT", "FAULT", "BRAKE_DECEL", "JOG"
};

/* 把参数限制在合理范围, 并重算 1ms 斜坡步进量 */
static void config_apply_steps(void)
{
    if (cfg.accel_ms < 100)
    {
        cfg.accel_ms = 100;
    }
    if (cfg.accel_ms > ACCEL_TIME_MS_MAX)
    {
        cfg.accel_ms = ACCEL_TIME_MS_MAX;
    }
    if (cfg.decel_ms < 100)
    {
        cfg.decel_ms = 100;
    }
    if (cfg.decel_ms > DECEL_TIME_MS_MAX)
    {
        cfg.decel_ms = DECEL_TIME_MS_MAX;
    }
    if (cfg.brake_decel_ms < 50)
    {
        cfg.brake_decel_ms = 50;
    }
    if (cfg.brake_decel_ms > BRAKE_DECEL_MS_MAX)
    {
        cfg.brake_decel_ms = BRAKE_DECEL_MS_MAX;
    }
    if (cfg.rev_wait_ms < REVERSE_ZERO_WAIT_MIN_MS)
    {
        cfg.rev_wait_ms = REVERSE_ZERO_WAIT_MIN_MS;
    }
    if (cfg.rev_wait_ms > REVERSE_ZERO_WAIT_MS_MAX)
    {
        cfg.rev_wait_ms = REVERSE_ZERO_WAIT_MS_MAX;
    }
    if (cfg.duty_limit < 100)
    {
        cfg.duty_limit = 100;
    }
    if (cfg.duty_limit > DUTY_LIMIT_DEFAULT)
    {
        cfg.duty_limit = DUTY_LIMIT_DEFAULT;
    }
    if (cfg.symmetry_diff_mv < 10)
    {
        cfg.symmetry_diff_mv = 10;
    }
    if (cfg.symmetry_diff_mv > 4000)
    {
        cfg.symmetry_diff_mv = 4000;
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
    if (cfg.rock_duty_limit < 500)
    {
        cfg.rock_duty_limit = 500;
    }
    if (cfg.rock_duty_limit > DUTY_LIMIT_DEFAULT)
    {
        cfg.rock_duty_limit = DUTY_LIMIT_DEFAULT;
    }
    if (cfg.rock_accel_ms < 100)
    {
        cfg.rock_accel_ms = 100;
    }
    if (cfg.rock_accel_ms > 3000)
    {
        cfg.rock_accel_ms = 3000;
    }
    if (cfg.rock_decel_ms < 100)
    {
        cfg.rock_decel_ms = 100;
    }
    if (cfg.rock_decel_ms > 3000)
    {
        cfg.rock_decel_ms = 3000;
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
    cfg.symmetry_diff_mv = SYMMETRY_DIFF_DEFAULT;
    cfg.is_overload_mv = IS_OVERLOAD_MV_DEFAULT;
    cfg.jog_up_ms = JOG_RAMP_UP_MS_DEFAULT;
    cfg.jog_down_ms = JOG_RAMP_DOWN_MS_DEFAULT;
    cfg.jog_duty_max = JOG_DUTY_MAX_DEFAULT;
    cfg.rock_duty_limit = ROCK_DUTY_LIMIT_DEFAULT;
    cfg.rock_accel_ms = ROCK_ACCEL_TIME_MS_DEFAULT;
    cfg.rock_decel_ms = ROCK_DECEL_TIME_MS_DEFAULT;
    cfg.is_rock_enable = (bool)ROCK_MODE_ENABLE_DEFAULT;
    cfg.is_current_protect = (bool)CURRENT_PROTECT_ENABLE_DEFAULT;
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
        cfg.symmetry_diff_mv = prefs.getUShort("symmetry_diff_mv", SYMMETRY_DIFF_DEFAULT);
        cfg.is_overload_mv = prefs.getUShort("is_overload_mv", IS_OVERLOAD_MV_DEFAULT);
        cfg.jog_up_ms = prefs.getUShort("jog_up_ms", JOG_RAMP_UP_MS_DEFAULT);
        cfg.jog_down_ms = prefs.getUShort("jog_down_ms", JOG_RAMP_DOWN_MS_DEFAULT);
        cfg.jog_duty_max = prefs.getUShort("jog_duty_max", JOG_DUTY_MAX_DEFAULT);
        cfg.rock_duty_limit = prefs.getUShort("rock_duty_limit", ROCK_DUTY_LIMIT_DEFAULT);
        cfg.rock_accel_ms = prefs.getUShort("rock_accel_ms", ROCK_ACCEL_TIME_MS_DEFAULT);
        cfg.rock_decel_ms = prefs.getUShort("rock_decel_ms", ROCK_DECEL_TIME_MS_DEFAULT);
        cfg.is_rock_enable = prefs.getBool("rock_enable", (bool)ROCK_MODE_ENABLE_DEFAULT);
        cfg.is_current_protect = prefs.getBool("current_protect", (bool)CURRENT_PROTECT_ENABLE_DEFAULT);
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
    prefs.putUShort("symmetry_diff_mv", cfg.symmetry_diff_mv);
    prefs.putUShort("is_overload_mv", cfg.is_overload_mv);
    prefs.putUShort("jog_up_ms", cfg.jog_up_ms);
    prefs.putUShort("jog_down_ms", cfg.jog_down_ms);
    prefs.putUShort("jog_duty_max", cfg.jog_duty_max);
    prefs.putUShort("rock_duty_limit", cfg.rock_duty_limit);
    prefs.putUShort("rock_accel_ms", cfg.rock_accel_ms);
    prefs.putUShort("rock_decel_ms", cfg.rock_decel_ms);
    prefs.putBool("rock_enable", cfg.is_rock_enable);
    prefs.putBool("current_protect", cfg.is_current_protect);
    prefs.end();
}
