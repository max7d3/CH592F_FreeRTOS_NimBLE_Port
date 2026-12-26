// soft_rtc: see soft_rtc.h

#include "soft_rtc.h"

#include "system_ch592.h"
#include "wch_rtc.h"

// Period of the day counter and the cycle counter together, ~44.9 years
#define SOFT_RTC_PERIOD     ((uint64_t)(WCH_RTC_DAY_MASK + 1u) * WCH_RTC_WRAP)

static uint64_t s_base_cycles;      // the counter at the last set or trim change
static uint64_t s_base_ms;          // the time at s_base_cycles; 0: never set
static int32_t s_trim_ppm;

static inline uint32_t soft_rtc_irq_off(void)
{
    uint32_t irq = read_csr(0x800);

    write_csr(0x800, irq & ~0x08u);
    __nop();
    __nop();

    return irq;
}

static inline void soft_rtc_irq_on(uint32_t irq)
{
    write_csr(0x800, read_csr(0x800) | (irq & 0x88u));
    __nop();
    __nop();
}

/*
 * The counter as one number: days * WCH_RTC_WRAP + cycles. The day is read twice, because it can
 * step between the reads. The first 2 cycles of a day (61 us) are waited out: it is not known
 * whether the day counter steps in the same 32 kHz cycle as the wrap.
 */
static uint64_t soft_rtc_cycles(void)
{
    uint16_t d;
    uint32_t c;

    do
    {
        d = wch_rtc_get_cnt_d();
        c = wch_rtc_get_cycles();
    } while (d != wch_rtc_get_cnt_d() || c < 2u);

    return (uint64_t)d * WCH_RTC_WRAP + c;
}

/*
 * ms from base to now, trimmed. 1 - e stands for 1 / (1 + e): the error e^2 is 1 ppm at a trim of
 * 1000 ppm.
 */
static uint64_t soft_rtc_elapsed_ms(uint64_t base, uint64_t now, int32_t ppm)
{
    uint64_t cycles = (now + SOFT_RTC_PERIOD - base) % SOFT_RTC_PERIOD;
    uint64_t ms;

    if (cycles > SOFT_RTC_PERIOD / 2u)
    {
        cycles = 0;         // the time was set after the counter was read: now is just before base
    }

    ms = cycles * 1000u / wch_rtc_get_freq();

    return (uint64_t)((int64_t)ms - (int64_t)ms * ppm / 1000000);
}

// Interrupts are off only for the access to the state, not for the counter read and the arithmetic.

void soft_rtc_set_ms(uint64_t unix_ms)
{
    uint64_t now = soft_rtc_cycles();
    uint32_t irq = soft_rtc_irq_off();

    s_base_cycles = now;
    s_base_ms = unix_ms != 0 ? unix_ms : 1u;    // 0 means "never set"
    soft_rtc_irq_on(irq);
}

uint64_t soft_rtc_get_ms(void)
{
    uint64_t now = soft_rtc_cycles();
    uint32_t irq = soft_rtc_irq_off();
    uint64_t base_ms = s_base_ms;
    uint64_t base = s_base_cycles;
    int32_t ppm = s_trim_ppm;

    soft_rtc_irq_on(irq);

    return base_ms != 0 ? base_ms + soft_rtc_elapsed_ms(base, now, ppm) : 0;
}

void soft_rtc_set_trim_ppm(int32_t ppm)
{
    uint64_t now = soft_rtc_cycles();
    uint64_t ms = soft_rtc_get_ms();            // with the old trim
    uint32_t irq = soft_rtc_irq_off();

    s_base_cycles = now;
    s_base_ms = ms;
    s_trim_ppm = ppm;
    soft_rtc_irq_on(irq);
}

/*
 * Howard Hinnant's civil_from_days / days_from_civil: days since 1970-01-01, with years that start
 * in March, so that the leap day is last.
 */
void soft_rtc_to_tm(uint32_t unix_s, soft_rtc_tm_t *tm)
{
    uint32_t days = unix_s / 86400u;
    uint32_t secs = unix_s % 86400u;
    uint32_t z = days + 719468u;
    uint32_t era = z / 146097u;
    uint32_t doe = z - era * 146097u;                                   // 0..146096
    uint32_t yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;  // 0..399
    uint32_t doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);           // 0..365
    uint32_t mp = (5u * doy + 2u) / 153u;                                // 0..11, March first
    uint32_t m = mp < 10u ? mp + 3u : mp - 9u;

    tm->year = (uint16_t)(yoe + era * 400u + (m <= 2u ? 1u : 0u));
    tm->month = (uint8_t)m;
    tm->day = (uint8_t)(doy - (153u * mp + 2u) / 5u + 1u);
    tm->hours = (uint8_t)(secs / 3600u);
    tm->minutes = (uint8_t)(secs / 60u % 60u);
    tm->seconds = (uint8_t)(secs % 60u);
    tm->weekday = (uint8_t)((days + 3u) % 7u + 1u);                     // 1970-01-01 is a Thursday
}

uint32_t soft_rtc_from_tm(const soft_rtc_tm_t *tm)
{
    uint32_t y = tm->year - (tm->month <= 2u ? 1u : 0u);
    uint32_t era = y / 400u;
    uint32_t yoe = y - era * 400u;
    uint32_t mp = tm->month > 2u ? tm->month - 3u : tm->month + 9u;
    uint32_t doy = (153u * mp + 2u) / 5u + tm->day - 1u;
    uint32_t doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    uint32_t days = era * 146097u + doe - 719468u;

    return days * 86400u + tm->hours * 3600u + tm->minutes * 60u + tm->seconds;
}
