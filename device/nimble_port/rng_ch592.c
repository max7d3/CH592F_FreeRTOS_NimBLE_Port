/*
 * rng_ch592.c: random numbers for NimBLE (ble_hw_rng_*). The CH592 has no hardware generator.
 *
 * Every random byte comes from a CTR_DRBG (SP 800-90A, AES-128, ctr_drbg.c), seeded once at boot:
 *   - from ch592_port_cfg_t.entropy, if set: 32 bytes from the application. The numbers are as
 *     unpredictable as that source (requirements: ch592_port.h);
 *   - else, or after RNG_ATTEMPTS failures, from the time: SysTick, the RTC and the RAM above
 *     .bss. Treat it as predictable: the boot timing allows few values, and the RAM's content is
 *     no guaranteed source. WCH's library uses the time too (tmos_rand).
 * g_ble_hw_ch592_rng.seeded (ble_phy_ch592.h) says which one was used.
 *
 * In both cases the public address is the personalization string, so two boards that boot in the
 * same time differ, and every request adds the time again as additional input.
 *
 * Contexts: ble_hw_rng_init() runs in main(), before the scheduler. The link layer asks for bytes
 * there and on the NimBLE task. The generator has no lock: do not call it from an interrupt.
 */

#include <stdint.h>
#include <string.h>

#include "syscfg/syscfg.h"
#include "os/os.h"
#include "nimble/ble.h"
#include "controller/ble_hw.h"
#include "system_ch592.h"
#include "ctr_drbg.h"
#include "ble_phy_ch592.h"
#include "ch592_port.h"

#define RNG_ATTEMPTS            3       // entropy callback calls before falling back to the time
#define RNG_RAM_WORDS           64      // words of RAM above .bss folded into the time seed

struct ble_hw_ch592_rng_stats g_ble_hw_ch592_rng;

static struct ctr_drbg s_drbg;
static ble_rng_isr_cb_t s_rng_cb;      // NimBLE's ble_ll_rand_sample: takes one byte per call
static volatile uint8_t s_rng_started;
static uint8_t s_pool[16];              // one DRBG block, handed out byte by byte
static uint8_t s_pool_n;                // bytes of s_pool not handed out yet

// Not an atomic read: the high half may step between the two, which does not matter for a seed
static uint64_t rng_systick64(void)
{
    uint32_t lo = ((volatile uint32_t *)&SysTick->CNT)[0];
    uint32_t hi = ((volatile uint32_t *)&SysTick->CNT)[1];

    return ((uint64_t)hi << 32) | lo;
}

// Fills `seed` from the application's entropy callback. 0 = done.
static int rng_seed_from_app(uint8_t seed[CTR_DRBG_SEEDLEN])
{
    const ch592_port_cfg_t *cfg = ch592_port_get_cfg();

    if (cfg == NULL || cfg->entropy == NULL)
    {
        return -1;
    }

    for (int i = 0; i < RNG_ATTEMPTS; i++)
    {
        g_ble_hw_ch592_rng.attempts++;

        if (cfg->entropy(seed, CTR_DRBG_SEEDLEN, cfg->ctx) == 0)
        {
            return 0;
        }
    }

    return -1;
}

/*
 * The time seed: SysTick, the RTC, and the unused RAM above .bss, which is partly random after a
 * power-on and keeps its content over a reset.
 */
static void rng_seed_from_time(uint8_t seed[CTR_DRBG_SEEDLEN])
{
    extern uint32_t _ebss[];
    uint32_t w[CTR_DRBG_SEEDLEN / 4];
    uint64_t t = rng_systick64();

    memset(w, 0, sizeof(w));
    w[0] = (uint32_t)t;
    w[1] = (uint32_t)(t >> 32);
    w[2] = R32_RTC_CNT_32K;

    for (int i = 0; i < RNG_RAM_WORDS; i++)
    {
        w[3 + (i % 5)] ^= ((volatile uint32_t *)_ebss)[i];
    }

    memcpy(seed, w, CTR_DRBG_SEEDLEN);
    memset(w, 0, sizeof(w));
}

// Additional input of each request: the time and a counter
static void rng_fresh_input(uint8_t a[16])
{
    uint64_t t = rng_systick64();
    uint32_t w[4];

    w[0] = (uint32_t)t;
    w[1] = (uint32_t)(t >> 32);
    w[2] = R32_RTC_CNT_32K;
    w[3] = g_ble_hw_ch592_rng.generates;
    memcpy(a, w, sizeof(w));
}

static void rng_generate(uint8_t *out, unsigned int len)
{
    uint8_t a[16];

    rng_fresh_input(a);

    if (ctr_drbg_generate(&s_drbg, a, sizeof(a), out, len) != 0)
    {
        g_ble_hw_ch592_rng.aes_err++;
    }

    g_ble_hw_ch592_rng.generates++;
}

// ---- NimBLE's interface (controller/ble_hw.h) ----

int ble_hw_rng_init(ble_rng_isr_cb_t cb, int bias)
{
    const ch592_port_cfg_t *cfg = ch592_port_get_cfg();
    struct ble_hw_ch592_rng_stats *st = &g_ble_hw_ch592_rng;
    uint8_t seed[CTR_DRBG_SEEDLEN];
    uint8_t pers[8];
    uint32_t t0 = systick_now();

    (void)bias;
    s_rng_cb = cb;

    /*
     * The DRBG runs on the AES engine if its known-answer test passes, else on software AES.
     * ch592_port repeats the test after ble_phy_init().
     */
    ble_hw_ch592_aes_selftest();

    if (rng_seed_from_app(seed) == 0)
    {
        st->seeded = BLE_HW_CH592_RNG_SEED_APP;
    }
    else
    {
        rng_seed_from_time(seed);
        st->seeded = BLE_HW_CH592_RNG_SEED_TIME;
    }

    // personalization: the public address, zeros without one
    memset(pers, 0, sizeof(pers));

    if (cfg != NULL && cfg->public_addr != NULL)
    {
        memcpy(pers, cfg->public_addr, 6);
    }

    if (ctr_drbg_instantiate(&s_drbg, seed, pers, sizeof(pers)) != 0)
    {
        st->aes_err++;
    }

    memset(seed, 0, sizeof(seed));
    st->seed_us = (systick_now() - t0) / (SystemCoreClock / 1000000u);

    // always 0: NimBLE ignores the result
    return 0;
}

/*
 * Delivers bytes until NimBLE's callback calls ble_hw_rng_stop(), because its buffer is full, but
 * at most 64 per call.
 */
int ble_hw_rng_start(void)
{
    uint32_t sr;
    int guard = 64;

    OS_ENTER_CRITICAL(sr);

    if (s_rng_started != 0)
    {
        OS_EXIT_CRITICAL(sr);
        return 0;
    }

    s_rng_started = 1;
    OS_EXIT_CRITICAL(sr);

    while (s_rng_started != 0 && s_rng_cb != NULL && guard-- > 0)
    {
        if (s_pool_n == 0)
        {
            rng_generate(s_pool, sizeof(s_pool));
            s_pool_n = sizeof(s_pool);
        }

        s_rng_cb(s_pool[sizeof(s_pool) - s_pool_n]);
        s_pool[sizeof(s_pool) - s_pool_n] = 0;
        s_pool_n--;
    }

    s_rng_started = 0;

    return 0;
}

int ble_hw_rng_stop(void)
{
    s_rng_started = 0;

    return 0;
}

uint8_t ble_hw_rng_read(void)
{
    uint8_t b;

    if (s_pool_n == 0)
    {
        rng_generate(s_pool, sizeof(s_pool));
        s_pool_n = sizeof(s_pool);
    }

    b = s_pool[sizeof(s_pool) - s_pool_n];
    s_pool[sizeof(s_pool) - s_pool_n] = 0;
    s_pool_n--;

    return b;
}
