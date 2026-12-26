#pragma once

/*
 * soft_rtc: wall-clock time, computed from the RTC counter when it is read. No timer, no interrupt.
 *
 * The time is what the application sets: UTC or local time (the Current Time Service sends local
 * time). The state is in RAM: a reset clears it.
 *
 * Accuracy is that of the 32 kHz clock (wch_rtc.h): 100 ppm is 8.6 s a day. Set the time again
 * regularly, or correct a known error with soft_rtc_set_trim_ppm().
 *
 * All functions can be called from tasks and interrupts. Set the time at least every 22 years
 * (half the range of the RTC's day counter). The calendar functions cover 1970 to 2106.
 */

#include <stdbool.h>
#include <stdint.h>

// Date and time with the fields of the Current Time Service (proleptic Gregorian calendar)
typedef struct
{
    uint16_t year;          // 1970..
    uint8_t month;          // 1..12
    uint8_t day;            // 1..31
    uint8_t hours;          // 0..23
    uint8_t minutes;        // 0..59
    uint8_t seconds;        // 0..59
    uint8_t weekday;        // 1 = Monday .. 7 = Sunday

}soft_rtc_tm_t;

// Set the time, in ms since 1970-01-01 00:00:00
void soft_rtc_set_ms(uint64_t unix_ms);

// The time in ms since 1970-01-01 00:00:00, or 0 if it was never set
uint64_t soft_rtc_get_ms(void);

/*
 * The 32 kHz clock's error in ppm, negative if it runs slow. 0 at boot. It applies from this call
 * on; the time so far is kept. A soft_rtc_set_ms() that interrupts this function can be lost.
 */
void soft_rtc_set_trim_ppm(int32_t ppm);

// Unix seconds <-> calendar. soft_rtc_from_tm() ignores tm->weekday and does not check the fields.
void soft_rtc_to_tm(uint32_t unix_s, soft_rtc_tm_t *tm);
uint32_t soft_rtc_from_tm(const soft_rtc_tm_t *tm);
