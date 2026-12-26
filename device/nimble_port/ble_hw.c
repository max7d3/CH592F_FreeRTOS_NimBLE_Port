/*
 * ble_hw.c: NimBLE's controller hardware helpers for the CH592: AES-128 block encryption, the
 * public address and the resolving list. Random numbers: rng_ch592.c. Encryption on air is the
 * packet engine's (ble_phy.c).
 *
 * AES-128 (ECB) users: the controller (ble_hw_encrypt_block()), the host's security manager (the
 * mbedTLS names, include/mbedtls/aes.h) and the DRBG. All go through ble_hw_ch592_aes_block():
 * WCH's AES engine (AES_DevAESEnc, radio_wch.c) when the radio is idle, else tinycrypt. The
 * engine's sequence writes LL20 and aborts whatever the radio is doing (phy_status_clear), so it
 * runs only while the PHY is idle, with interrupts off (a few us).
 */
#include <stdint.h>
#include <string.h>
#include "syscfg/syscfg.h"
#include "os/os.h"
#include "nimble/ble.h"
#include "controller/ble_hw.h"
#include "controller/ble_ll_resolv.h"
#include "system_ch592.h"
#include "mbedtls/aes.h"
#include <tinycrypt/aes.h>
#include <tinycrypt/constants.h>
#include "radio_wch.h"
#include "ble_phy_ch592.h"
#include "ctr_drbg.h"

/* ---- AES-128 (ECB) ---- */
struct ble_hw_ch592_aes_stats g_ble_hw_ch592_aes;
static uint8_t s_hw_order;      /* 0 hardware not used, 1 bytes as is, 2 byte-reversed */

/*
 * AES_DevAESEnc loads its byte arguments as little-endian words. The self-test settles whether the
 * engine takes them in standard AES order (NimBLE's) or reversed.
 */
static void
bytes_to_words(uint32_t w[4], const uint8_t *b, int rev)
{
    for (int i = 0; i < 16; i++) {
        uint32_t x = b[rev ? 15 - i : i];
        if ((i & 3) == 0) {
            w[i >> 2] = 0;
        }
        w[i >> 2] |= x << (8 * (i & 3));
    }
}

static void
words_to_bytes(uint8_t *b, const uint32_t w[4], int rev)
{
    for (int i = 0; i < 16; i++) {
        b[rev ? 15 - i : i] = (uint8_t)(w[i >> 2] >> (8 * (i & 3)));
    }
}

/* 0 done, 1 radio busy (not tried), -1 the engine never finished */
static int
aes_hw(const uint8_t *key, const uint8_t *in, uint8_t *out, int order)
{
    uint32_t k[4], d[4], o[4];
    uint32_t sr;
    int rc;

    bytes_to_words(k, key, order == 2);
    bytes_to_words(d, in, order == 2);
    OS_ENTER_CRITICAL(sr);
    if (ble_phy_ch592_busy() || (LL(0) & 3u)) {
        OS_EXIT_CRITICAL(sr);
        return 1;
    }
    rc = wch_aes_ecb_enc(k, d, o);
    OS_EXIT_CRITICAL(sr);
    if (rc) {
        g_ble_hw_ch592_aes.hw_stuck++;
        return -1;
    }
    words_to_bytes(out, o, order == 2);
    return 0;
}

/*
 * noinline: keeps the 176-byte key schedule out of the stack frame of the hardware path, which is
 * the deepest use of the LL's RNG refill.
 */
static __attribute__((noinline)) int
aes_sw(const uint8_t *key, const uint8_t *in, uint8_t *out)
{
    struct tc_aes_key_sched_struct ks;

    if (tc_aes128_set_encrypt_key(&ks, key) != TC_CRYPTO_SUCCESS ||
        tc_aes_encrypt(out, in, &ks) != TC_CRYPTO_SUCCESS) {
        return -1;
    }
    return 0;
}

/* key, in, out: 16 bytes in standard AES (MSB-first) order */
int
ble_hw_ch592_aes_block(const uint8_t key[16], const uint8_t in[16], uint8_t out[16])
{
    if (s_hw_order && aes_hw(key, in, out, s_hw_order) == 0) {
        g_ble_hw_ch592_aes.hw_blocks++;
        return 0;
    }
    g_ble_hw_ch592_aes.sw_blocks++;
    return aes_sw(key, in, out);
}

void
ble_hw_ch592_aes_selftest(void)
{
    /* FIPS-197 appendix C.1 */
    static const uint8_t key[16] = {
        0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07,
        0x08, 0x09, 0x0a, 0x0b, 0x0c, 0x0d, 0x0e, 0x0f };
    static const uint8_t pt[16] = {
        0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
        0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff };
    static const uint8_t ct[16] = {
        0x69, 0xc4, 0xe0, 0xd8, 0x6a, 0x7b, 0x04, 0x30,
        0xd8, 0xcd, 0xb7, 0x80, 0x70, 0xb4, 0xc5, 0x5a };
    uint8_t out[16];

    g_ble_hw_ch592_aes.kat_sw = aes_sw(key, pt, out) == 0 && memcmp(out, ct, 16) == 0;
    s_hw_order = 0;
    for (int order = 1; order <= 2; order++) {
        if (aes_hw(key, pt, out, order) == 0 && memcmp(out, ct, 16) == 0) {
            s_hw_order = (uint8_t)order;
            break;
        }
    }
    g_ble_hw_ch592_aes.kat_hw = s_hw_order;
}

int
ble_hw_encrypt_block(struct ble_encryption_block *ecb)
{
    return ble_hw_ch592_aes_block(ecb->key, ecb->plain_text, ecb->cipher_text);
}

/* ---- mbedTLS AES, the part NimBLE's host uses (ble_sm_alg.c, legacy pairing) ---- */
void
mbedtls_aes_init(mbedtls_aes_context *ctx)
{
    memset(ctx, 0, sizeof(*ctx));
}

void
mbedtls_aes_free(mbedtls_aes_context *ctx)
{
    memset(ctx, 0, sizeof(*ctx));
}

int
mbedtls_aes_setkey_enc(mbedtls_aes_context *ctx, const unsigned char *key, unsigned int keybits)
{
    if (keybits != 128) {
        return MBEDTLS_ERR_AES_INVALID_KEY_LENGTH;
    }
    memcpy(ctx->key, key, 16);
    return 0;
}

int
mbedtls_aes_crypt_ecb(mbedtls_aes_context *ctx, int mode,
                      const unsigned char input[16], unsigned char output[16])
{
    if (mode != MBEDTLS_AES_ENCRYPT) {
        return MBEDTLS_ERR_AES_BAD_INPUT_DATA;
    }
    return ble_hw_ch592_aes_block(ctx->key, input, output) ? MBEDTLS_ERR_AES_BAD_INPUT_DATA : 0;
}

/* ---- addresses ---- */

/* The application's to give (the chip's MAC address or its own). NimBLE's LL asks once, in ble_ll_init(). */
static uint8_t s_pub_addr[6];
static uint8_t s_pub_addr_set;

void
ble_hw_ch592_set_public_addr(const uint8_t addr[6])
{
    memcpy(s_pub_addr, addr, sizeof(s_pub_addr));
    s_pub_addr_set = 1;
}

int
ble_hw_get_public_addr(ble_addr_t *addr)
{
    if (!s_pub_addr_set) {
        return -1;  /* none given: the application uses a random address */
    }
    addr->type = BLE_ADDR_PUBLIC;
    memcpy(addr->val, s_pub_addr, sizeof(s_pub_addr));
    return 0;
}

int
ble_hw_get_static_addr(ble_addr_t *addr)
{
    (void)addr;
    return -1;
}

/* ---- whitelist: not in hardware (BLE_HW_WHITELIST_ENABLE 0) ---- */
void ble_hw_whitelist_clear(void) {}
int ble_hw_whitelist_add(const uint8_t *addr, uint8_t addr_type) { (void)addr; (void)addr_type; return -1; }
void ble_hw_whitelist_rmv(const uint8_t *addr, uint8_t addr_type) { (void)addr; (void)addr_type; }
uint8_t ble_hw_whitelist_size(void) { return 0; }
void ble_hw_whitelist_enable(void) {}
void ble_hw_whitelist_disable(void) {}
int ble_hw_whitelist_match(void) { return 0; }

/* ---- resolving list ---- */

/*
 * The CH592 has no hardware resolver: this is a copy of the peers' IRKs in the LL's order, matched
 * in software (ble_hw_ch592_resolv). The copy must be word aligned, because ble_ll_resolv_rpa()
 * loads the IRK as 32-bit words and the CH592 faults on a misaligned load (HardFault, mcause 4).
 * The LL's own entries are 54 bytes apart, so every other one is only 2-aligned.
 */
static uint32_t s_rl_irk[MYNEWT_VAL(BLE_LL_RESOLV_LIST_SIZE)][4];
static uint8_t s_rl_cnt;

void ble_hw_resolv_list_clear(void) { s_rl_cnt = 0; }

int
ble_hw_resolv_list_add(uint8_t *irk)
{
    if (s_rl_cnt >= MYNEWT_VAL(BLE_LL_RESOLV_LIST_SIZE)) {
        return BLE_ERR_MEM_CAPACITY;
    }
    memcpy(s_rl_irk[s_rl_cnt++], irk, 16);
    return BLE_ERR_SUCCESS;
}

void
ble_hw_resolv_list_rmv(int index)
{
    if (index >= 0 && index < s_rl_cnt) {
        s_rl_cnt--;
        memmove(s_rl_irk[index], s_rl_irk[index + 1], (size_t)(s_rl_cnt - index) * 16u);
    }
}

uint8_t ble_hw_resolv_list_size(void) { return MYNEWT_VAL(BLE_LL_RESOLV_LIST_SIZE); }

/* rpa: 6 bytes as on air (LSB first). Returns its index in the list, or -1. */
int
ble_hw_ch592_resolv(const uint8_t *rpa)
{
#if MYNEWT_VAL(BLE_LL_CFG_FEAT_LL_PRIVACY)
    for (int i = 0; i < s_rl_cnt; i++) {
        if (ble_ll_resolv_rpa(rpa, (const uint8_t *)s_rl_irk[i])) {
            return i;
        }
    }
#endif
    (void)rpa;
    return -1;
}
