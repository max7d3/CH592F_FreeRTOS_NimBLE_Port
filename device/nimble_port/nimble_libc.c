/*
 * nimble_libc.c: libc functions NimBLE uses, without newlib's heap.
 *
 * jrand48(), called by NimBLE's ble_ll_rand(): newlib-nano's version allocates its parameter block
 * on the first call (_REENT_CHECK_RAND48), after nimble_arena_seal(), where malloc() asserts.
 *
 * POSIX: X(n+1) = (a * X(n) + c) mod 2^48, a = 0x5DEECE66D, c = 0xB, X in xsubi[0..2] least
 * significant first; the result is bits 47..16 of X(n+1) as a signed 32-bit value. lcong48() is
 * not supported.
 */
#include <stdint.h>
#include <stdlib.h>

long
jrand48(unsigned short xsubi[3])
{
    uint64_t x = (uint64_t)xsubi[0] | ((uint64_t)xsubi[1] << 16) | ((uint64_t)xsubi[2] << 32);

    x = (x * 0x5DEECE66Dull + 0xBu) & 0xFFFFFFFFFFFFull;
    xsubi[0] = (unsigned short)x;
    xsubi[1] = (unsigned short)(x >> 16);
    xsubi[2] = (unsigned short)(x >> 32);
    return (long)(int32_t)(uint32_t)(x >> 16);
}
