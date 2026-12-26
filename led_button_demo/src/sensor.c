/*
 * sensor.c: the die temperature and the supply voltage through the ADC. The register sequences are
 * WCH's (CH59x_adc.c, HAL/mcu.c); the functions are named at each one.
 */

#include "sensor.h"

#include "system_ch592.h"

// WCH's channel numbers (CH_INTE_VTEMP, CH_INTE_VBAT in CH59x_adc.h)
#define SENSOR_CH_VTEMP         15
#define SENSOR_CH_VBAT          14

/*
 * Temperature calibration in the information area: low 16 bits = ADC reading at the calibration
 * temperature, high 16 bits = that temperature in degC (0 = not programmed: 25).
 */
#define SENSOR_ROM_CFG_TMP_25C  0x7F014u

/*
 * Battery scale for a CR2032 or 2 x AA: 0 % and 100 %. Change it for another battery. Behind an LDO
 * the chip measures the LDO's output, so the result stays at 100 %.
 */
#define SENSOR_BATT_EMPTY_MV    2000
#define SENSOR_BATT_FULL_MV     3000

// The ADC registers that WCH's HAL_GetInterTempValue() saves and restores
typedef struct
{
    uint8_t tkey_cfg;
    uint8_t sensor;
    uint8_t channel;
    uint8_t config;
} sensor_saved_t;

static void sensor_save(sensor_saved_t *s)
{
    s->tkey_cfg = R8_TKEY_CFG;
    s->sensor = R8_TEM_SENSOR;
    s->channel = R8_ADC_CHANNEL;
    s->config = R8_ADC_CFG;
}

// In WCH's order. With the values from reset this turns the ADC and the temperature sensor off.
static void sensor_restore(const sensor_saved_t *s)
{
    R8_TEM_SENSOR = s->sensor;
    R8_ADC_CHANNEL = s->channel;
    R8_ADC_CFG = s->config;
    R8_TKEY_CFG = s->tkey_cfg;
}

// ADC_InterTSSampInit()
static void sensor_ts_init(void)
{
    R8_TKEY_CFG &= ~RB_TKEY_PWR_ON;
    R8_TEM_SENSOR = RB_TEM_SEN_PWR_ON;
    R8_ADC_CHANNEL = SENSOR_CH_VTEMP;
    R8_ADC_CFG = RB_ADC_POWER_ON | RB_ADC_DIFF_EN | (3 << 4);
    R8_ADC_CONVERT &= ~RB_ADC_PGA_GAIN2;
}

// ADC_InterBATSampInit(): -12 dB, single-ended, with the buffer
static void sensor_bat_init(void)
{
    R8_TKEY_CFG &= ~RB_TKEY_PWR_ON;
    R8_ADC_CHANNEL = SENSOR_CH_VBAT;
    R8_ADC_CFG = RB_ADC_POWER_ON | RB_ADC_BUF_EN | (0 << 4);
    R8_ADC_CONVERT &= ~RB_ADC_PGA_GAIN2;
}

// ADC_ExcutSingleConver()
static uint16_t sensor_convert(void)
{
    R8_ADC_CONVERT |= RB_ADC_START;

    while (R8_ADC_CONVERT & RB_ADC_START)
    {
    }

    return R16_ADC_DATA & RB_ADC_DATA;
}

/*
 * ADC_DataCalib_Rough(): the ADC's offset, from 16 conversions with the input shorted; one
 * conversion before them is discarded. Configure the ADC first; its configuration and channel are
 * restored.
 */
static int16_t sensor_calib_rough(void)
{
    uint8_t ch = R8_ADC_CHANNEL;
    uint8_t cfg = R8_ADC_CFG;
    uint32_t sum = 0;

    R8_ADC_CFG |= RB_ADC_OFS_TEST;
    R8_ADC_CFG &= ~RB_ADC_DIFF_EN;

    R8_ADC_CONVERT |= RB_ADC_START;

    while (R8_ADC_CONVERT & RB_ADC_START)
    {
    }

    for (uint16_t i = 0; i < 16; i++)
    {
        R8_ADC_CONVERT |= RB_ADC_START;

        while (R8_ADC_CONVERT & RB_ADC_START)
        {
        }

        sum += (~R16_ADC_DATA) & RB_ADC_DATA;
    }

    sum = (sum + 8) >> 4;

    R8_ADC_CFG = cfg;
    R8_ADC_CHANNEL = ch;

    return (int16_t)(2048 - sum);
}

int16_t sensor_temperature_centi(void)
{
    sensor_saved_t saved;
    uint32_t c25;
    int adc;
    int ref_c;

    // HAL_GetInterTempValue(): one conversion, without the offset calibration
    sensor_save(&saved);
    sensor_ts_init();
    adc = (int)sensor_convert();
    sensor_restore(&saved);

    c25 = *(const volatile uint32_t *)SENSOR_ROM_CFG_TMP_25C;
    ref_c = ((c25 >> 16) & 0xFFFF) ? (int)((c25 >> 16) & 0xFFFF) : 25;

    // adc_to_temperature_celsius(), in 0.01 degC instead of whole degC
    return (int16_t)(ref_c * 100 + (adc - (int)(c25 & 0xFFFF)) * 10000 / 283);
}

uint16_t sensor_supply_mv(void)
{
    sensor_saved_t saved;
    int32_t offset;
    int32_t sum = 0;
    int32_t adc;
    int32_t mv;

    sensor_save(&saved);
    sensor_bat_init();

    offset = sensor_calib_rough();

    // 4 conversions averaged, because one reading varies by a few counts (~2 mV each)
    for (int i = 0; i < 4; i++)
    {
        sum += (int32_t)sensor_convert() + offset;
    }

    sensor_restore(&saved);

    adc = (sum + 2) >> 2;

    /*
     * CH592DS1, PGA table, single-ended with buffer, -12 dB: V = (ADC / 512 - 3) * Vref. Vref is
     * 1.05 V typical (+-0.015 V).
     */
    mv = (adc * 1050) / 512 - 3150;

    if (mv < 0)
    {
        mv = 0;
    }

    return (uint16_t)mv;
}

uint8_t sensor_battery_percent(uint16_t mv)
{
    if (mv <= SENSOR_BATT_EMPTY_MV)
    {
        return 0;
    }

    if (mv >= SENSOR_BATT_FULL_MV)
    {
        return 100;
    }

    return (uint8_t)(((uint32_t)(mv - SENSOR_BATT_EMPTY_MV) * 100) / (SENSOR_BATT_FULL_MV - SENSOR_BATT_EMPTY_MV));
}
