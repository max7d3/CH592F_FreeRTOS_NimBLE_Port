/*
 * ctr_drbg.h: CTR_DRBG (NIST SP 800-90A rev. 1, section 10.2.1) with AES-128 and no derivation
 * function. seedlen is 32 bytes (key 16 + V 16), and the entropy input must have full entropy.
 *
 * The same algorithm as tinycrypt's ctr_prng.c, but on ble_hw_ch592_aes_block(): the blocks run on
 * the radio's AES engine when it is available, and no key schedule is kept in RAM.
 * All functions return 0, or nonzero if an AES block failed.
 */
#ifndef CTR_DRBG_H
#define CTR_DRBG_H

#include <stdint.h>

#define CTR_DRBG_SEEDLEN 32

struct ctr_drbg {
    uint8_t  key[16];
    uint8_t  v[16];
    uint32_t reseed_counter;
};

/* AES-128 encryption of one block, standard (MSB-first) byte order. 0 = OK. In ble_hw.c. */
int ble_hw_ch592_aes_block(const uint8_t key[16], const uint8_t in[16], uint8_t out[16]);

/* 10.2.1.3.1. pers: personalization string, 0..32 bytes, may be NULL */
int ctr_drbg_instantiate(struct ctr_drbg *d, const uint8_t entropy[CTR_DRBG_SEEDLEN],
                         const uint8_t *pers, unsigned int pers_len);

/* 10.2.1.4.1. add: additional input, 0..32 bytes, may be NULL */
int ctr_drbg_reseed(struct ctr_drbg *d, const uint8_t entropy[CTR_DRBG_SEEDLEN],
                    const uint8_t *add, unsigned int add_len);

/* 10.2.1.5.1. add: additional input, 0..32 bytes, may be NULL */
int ctr_drbg_generate(struct ctr_drbg *d, const uint8_t *add, unsigned int add_len,
                      uint8_t *out, unsigned int out_len);

#endif
