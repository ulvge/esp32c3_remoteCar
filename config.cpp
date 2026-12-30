/*========================================================================
 * config.cpp - EEPROM 参数读写、默认值与斜坡步进重算
 *========================================================================*/
#include "config.h"
#include "logger.h"
#include "motor.h"
#include <EEPROM.h>
#include <string.h>

Config cfg;

const char *state_name[] = {
    "STOP", "ACCEL", "RUN", "DECEL", "REV_PREPARE", "REV_WAIT", "FAULT"
};

/* 把网页传入的参数限制在合理范围, 并重算 1ms 斜坡步进量 */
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
    if (cfg.rev_decel_ms < 50)
    {
        cfg.rev_decel_ms = 50;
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
    if (cfg.current_protect > 1)
    {
        cfg.current_protect = 0;
    }

    motor_refresh_steps();
}

void config_set_default(void)
{
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic = EEPROM_MAGIC;
    cfg.version = CONFIG_VERSION;
    cfg.accel_ms = ACCEL_TIME_MS_DEFAULT;
    cfg.decel_ms = DECEL_TIME_MS_DEFAULT;
    cfg.rev_decel_ms = REVERSE_DECEL_MS_DEFAULT;
    cfg.rev_wait_ms = REVERSE_ZERO_WAIT_MS_DEFAULT;
    cfg.duty_limit = DUTY_LIMIT_DEFAULT;
    cfg.symmetry_diff = SYMMETRY_DIFF_DEFAULT;
    cfg.is_overload_code = IS_OVERLOAD_CODE_DEFAULT;
    cfg.current_protect = CURRENT_PROTECT_ENABLE_DEFAULT;
    config_apply_steps();
}

void config_load(void)
{
    Config tmp;

    EEPROM.begin(EEPROM_SIZE);
    EEPROM.get(0, tmp);

    if (tmp.magic == EEPROM_MAGIC && tmp.version == CONFIG_VERSION)
    {
        cfg = tmp;
        config_apply_steps();
        log_printf("EEPROM config loaded");
    }
    else
    {
        config_set_default();
        EEPROM.put(0, cfg);
        EEPROM.commit();
        log_printf("EEPROM init default config");
    }
}

void config_save(void)
{
    cfg.magic = EEPROM_MAGIC;
    cfg.version = CONFIG_VERSION;
    config_apply_steps();
    EEPROM.put(0, cfg);
    EEPROM.commit();
}
