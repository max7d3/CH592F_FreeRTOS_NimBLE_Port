/*
 * mbedtls/aes.h: the part of mbedTLS's AES API that NimBLE's host uses (ble_sm_alg.c, legacy
 * pairing). There is no mbedTLS in this tree: the functions are in device/nimble_port/ble_hw.c.
 * AES-128 encryption of one block at a time only; names and error codes as in mbedTLS.
 */
#ifndef CH592_MBEDTLS_AES_H
#define CH592_MBEDTLS_AES_H

#include <stdint.h>

#define MBEDTLS_AES_ENCRYPT                 1
#define MBEDTLS_AES_DECRYPT                 0
#define MBEDTLS_ERR_AES_INVALID_KEY_LENGTH  -0x0020
#define MBEDTLS_ERR_AES_BAD_INPUT_DATA      -0x0021

typedef struct mbedtls_aes_context {
    unsigned char key[16];
} mbedtls_aes_context;

void mbedtls_aes_init(mbedtls_aes_context *ctx);
void mbedtls_aes_free(mbedtls_aes_context *ctx);
int  mbedtls_aes_setkey_enc(mbedtls_aes_context *ctx, const unsigned char *key,
                            unsigned int keybits);
int  mbedtls_aes_crypt_ecb(mbedtls_aes_context *ctx, int mode,
                           const unsigned char input[16], unsigned char output[16]);

#endif /* CH592_MBEDTLS_AES_H */
