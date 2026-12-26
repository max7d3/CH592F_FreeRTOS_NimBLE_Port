#pragma once

/*
 * ble_phy_ch592.h: what the files of the CH592 radio port share, and two statistics an application
 * may read (g_ble_hw_ch592_aes, g_ble_hw_ch592_rng).
 */

#include <stdint.h>

// ---- AES-128 block encryption (ble_hw.c) ----

/*
 * The radio's AES engine encrypts while the radio is idle, software AES (tinycrypt) otherwise. The
 * self-test (FIPS-197 C.1) also finds the engine's byte order.
 */
struct ble_hw_ch592_aes_stats
{
    uint8_t kat_hw;                 // 1 engine passed, 2 passed byte-reversed, 0 failed (software only)
    uint8_t kat_sw;                 // 1 software AES passed, 0 failed
    uint16_t hw_blocks;             // blocks done by the engine
    uint16_t sw_blocks;             // blocks done by software
    uint16_t hw_stuck;              // times the engine did not finish (software did the block)
};

extern struct ble_hw_ch592_aes_stats g_ble_hw_ch592_aes;

// The AES self-test. Call with the radio idle, else the engine counts as failed.
void ble_hw_ch592_aes_selftest(void);

// LL privacy: index of rpa (6 bytes, as on air) in the resolving list, or -1. One AES per IRK.
int ble_hw_ch592_resolv(const uint8_t *rpa);

// ---- random numbers (rng_ch592.c) ----
#define BLE_HW_CH592_RNG_SEED_APP   1   // seeded by ch592_port_cfg_t.entropy
#define BLE_HW_CH592_RNG_SEED_TIME  2   // seeded from the time: no callback, or it failed

struct ble_hw_ch592_rng_stats
{
    uint8_t seeded;                 // BLE_HW_CH592_RNG_SEED_*, 0 = not yet
    uint8_t attempts;               // entropy callback calls at boot
    uint16_t aes_err;               // AES block errors inside the DRBG
    uint32_t seed_us;               // time for the seed and the DRBG's start at boot
    uint32_t generates;             // DRBG requests since boot
};

extern struct ble_hw_ch592_rng_stats g_ble_hw_ch592_rng;

// ---- the radio (ble_phy.c) ----

// Non-zero while a timed start is pending or the radio is in use.
int ble_phy_ch592_busy(void);

/*
 * Initialises and tunes the radio (WCH's BLE_RegInit); at boot and periodically (ch592_port_cal).
 * Busy-waits, so only while the radio is idle and no radio event is due for 20 ms.
 */
void ble_phy_ch592_calibrate(void);

/*
 * Around a sleep of the chip (ch592_sleep.c), with interrupts off and the radio idle: _enter before
 * it, _exit after it. slept = 1 after the Sleep mode (the BB and the LLE are initialised again), 0
 * after a WFI.
 */
void ble_phy_ch592_sleep_enter(void);
void ble_phy_ch592_sleep_exit(int slept);

// The public device address, LSB first. Call before nimble_port_init(), else NimBLE has none.
void ble_hw_ch592_set_public_addr(const uint8_t addr[6]);
