/*
 * ctr_drbg.c: CTR_DRBG with AES-128, no derivation function (see ctr_drbg.h). Section and step
 * numbers are those of SP 800-90A rev. 1.
 */
#include <string.h>
#include "ctr_drbg.h"

/* V = (V + 1) mod 2^128, big endian */
static void
v_inc(uint8_t v[16])
{
    for (int i = 15; i >= 0; i--) {
        if (++v[i] != 0) {
            break;
        }
    }
}

/* 10.2.1.2 CTR_DRBG_Update */
static int
drbg_update(struct ctr_drbg *d, const uint8_t provided[CTR_DRBG_SEEDLEN])
{
    uint8_t temp[CTR_DRBG_SEEDLEN];
    int rc = 0;

    for (int i = 0; i < CTR_DRBG_SEEDLEN; i += 16) {
        v_inc(d->v);
        rc |= ble_hw_ch592_aes_block(d->key, d->v, temp + i);
    }
    for (int i = 0; i < CTR_DRBG_SEEDLEN; i++) {
        temp[i] ^= provided[i];
    }
    memcpy(d->key, temp, 16);
    memcpy(d->v, temp + 16, 16);
    memset(temp, 0, sizeof(temp));
    return rc;
}

/* seed ^= in, padded with zeros to seedlen; longer input is cut */
static void
xor_padded(uint8_t seed[CTR_DRBG_SEEDLEN], const uint8_t *in, unsigned int len)
{
    if (!in) {
        return;
    }
    if (len > CTR_DRBG_SEEDLEN) {
        len = CTR_DRBG_SEEDLEN;
    }
    for (unsigned int i = 0; i < len; i++) {
        seed[i] ^= in[i];
    }
}

int
ctr_drbg_instantiate(struct ctr_drbg *d, const uint8_t entropy[CTR_DRBG_SEEDLEN],
                     const uint8_t *pers, unsigned int pers_len)
{
    uint8_t seed[CTR_DRBG_SEEDLEN];
    int rc;

    memcpy(seed, entropy, CTR_DRBG_SEEDLEN);        /* steps 1-3 */
    xor_padded(seed, pers, pers_len);
    memset(d->key, 0, 16);                          /* step 4 */
    memset(d->v, 0, 16);                            /* step 5 */
    rc = drbg_update(d, seed);                      /* step 6 */
    d->reseed_counter = 1;                          /* step 7 */
    memset(seed, 0, sizeof(seed));
    return rc;
}

int
ctr_drbg_reseed(struct ctr_drbg *d, const uint8_t entropy[CTR_DRBG_SEEDLEN],
                const uint8_t *add, unsigned int add_len)
{
    uint8_t seed[CTR_DRBG_SEEDLEN];
    int rc;

    memcpy(seed, entropy, CTR_DRBG_SEEDLEN);        /* steps 1-3 */
    xor_padded(seed, add, add_len);
    rc = drbg_update(d, seed);                      /* step 4 */
    d->reseed_counter = 1;                          /* step 5 */
    memset(seed, 0, sizeof(seed));
    return rc;
}

int
ctr_drbg_generate(struct ctr_drbg *d, const uint8_t *add, unsigned int add_len,
                  uint8_t *out, unsigned int out_len)
{
    uint8_t a[CTR_DRBG_SEEDLEN] = { 0 };
    uint8_t blk[16];
    int rc = 0;

    /* step 1: the limit of 2^48 requests between reseeds is out of reach of a 32-bit counter */
    if (add && add_len) {                           /* step 2 */
        xor_padded(a, add, add_len);
        rc |= drbg_update(d, a);
    }
    while (out_len) {                               /* steps 3-5 */
        unsigned int n = out_len < 16 ? out_len : 16;

        v_inc(d->v);
        rc |= ble_hw_ch592_aes_block(d->key, d->v, blk);
        memcpy(out, blk, n);
        out += n;
        out_len -= n;
    }
    rc |= drbg_update(d, a);                        /* step 6 */
    d->reseed_counter++;                            /* step 7 */
    memset(blk, 0, sizeof(blk));
    memset(a, 0, sizeof(a));
    return rc;
}
