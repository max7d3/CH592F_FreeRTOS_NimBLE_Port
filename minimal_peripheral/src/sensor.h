#pragma once

/*
 * sensor: the chip's die temperature and supply voltage through the ADC.
 *
 * Both functions wait for the conversions, tens of microseconds each. Call them from one task (here
 * the NimBLE task), not from an interrupt. They leave the ADC and the temperature sensor off,
 * because both draw current.
 */

#include <stdint.h>

// Die temperature in 0.01 degC (2512 = 25.12 degC), accurate to a few degC
int16_t sensor_temperature_centi(void);

// Supply voltage in mV, averaged over 4 conversions
uint16_t sensor_supply_mv(void);

// Battery charge, 0..100 %: linear from SENSOR_BATT_EMPTY_MV to SENSOR_BATT_FULL_MV
uint8_t sensor_battery_percent(uint16_t mv);
