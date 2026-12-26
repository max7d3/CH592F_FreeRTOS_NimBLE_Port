/*
 * nimble_malloc.c: malloc/free/realloc/calloc on a fixed static arena, in place of newlib's heap
 * (no _sbrk, no heap region).
 *
 * Only NimBLE's start-up allocates: ble_gatts_add_svcs() reallocs the service list on each call,
 * and ble_gatts_start(), run once per boot by ble_hs_start(), allocates the attribute entries, the
 * client configurations and the service entries. So there is no locking, and the arena is a
 * stack: blocks are handed out in order, freeing the newest ones gives their space back, and
 * realloc of the newest one resizes it in place. A block freed below a live one is reused only
 * when everything above it is free.
 *
 * A request that does not fit stores its size in g_nimble_arena.fail and asserts, which resets
 * the chip. After nimble_arena_seal() every malloc or realloc asserts, so a ble_hs_stop() +
 * ble_hs_start() is not possible then.
 */
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "nimble_malloc.h"
#include "syscfg/syscfg.h"

/*
 * Contents, each block rounded up to 8 B: 20 B per attribute (struct ble_att_svr_entry), (BLE
 * connections + 1) x 4 B per CCCD, 8 B per service, 4 B per ble_gatts_add_svcs() call. The GAP and
 * GATT services take 13 attributes and one CCCD. 640 B holds them and a service of three
 * characteristics with a User Description each. g_nimble_arena.peak has the real use; project.toml
 * can set another size.
 */
#ifndef NIMBLE_ARENA_SIZE
#if (MYNEWT_VAL(CH592_FAST_LINK) == 1)
/* 64 B more: the peak is ~16 B higher with CH592_FAST_LINK */
#define NIMBLE_ARENA_SIZE   704
#else
#define NIMBLE_ARENA_SIZE   640
#endif
#endif
#define MAX_BLOCKS          8
#define ALIGN               8u          /* newlib's malloc alignment */

static uint8_t s_arena[NIMBLE_ARENA_SIZE] __attribute__((aligned(ALIGN)));

static struct {
    uint16_t off;
    uint16_t len;
    uint8_t live;
} s_blk[MAX_BLOCKS];
static int s_n;                         /* blocks on the stack, freed ones below a live one included */
static uint32_t s_top;                  /* first free byte */
static uint8_t s_sealed;

struct nimble_arena_stats g_nimble_arena = { .size = NIMBLE_ARENA_SIZE };

static uint32_t
round_up(uint32_t n)
{
    return (n + ALIGN - 1u) & ~(ALIGN - 1u);
}

static int
find(void *p)
{
    for (int i = 0; i < s_n; i++) {
        if (s_arena + s_blk[i].off == (uint8_t *)p) {
            return i;
        }
    }
    return -1;
}

static void
pop_free(void)
{
    while (s_n > 0 && !s_blk[s_n - 1].live) {
        s_n--;
        s_top = s_blk[s_n].off;
    }
    g_nimble_arena.used = s_top;
}

void *
malloc(size_t size)
{
    uint32_t len = round_up((uint32_t)size ? (uint32_t)size : 1u);

    g_nimble_arena.calls++;
    assert(!s_sealed);
    if (s_n >= MAX_BLOCKS || len > NIMBLE_ARENA_SIZE - s_top) {
        g_nimble_arena.fail = (uint32_t)size;
        assert(!"nimble arena too small (NIMBLE_ARENA_SIZE / MAX_BLOCKS)");
        return NULL;
    }
    s_blk[s_n].off = (uint16_t)s_top;
    s_blk[s_n].len = (uint16_t)len;
    s_blk[s_n].live = 1;
    s_n++;
    s_top += len;
    g_nimble_arena.used = s_top;
    if (s_top > g_nimble_arena.peak) {
        g_nimble_arena.peak = s_top;
    }
    return s_arena + s_blk[s_n - 1].off;
}

void
free(void *p)
{
    int i;

    if (p == NULL) {
        return;
    }
    i = find(p);
    assert(i >= 0 && s_blk[i].live);
    s_blk[i].live = 0;
    pop_free();
}

void *
realloc(void *p, size_t size)
{
    uint32_t len = round_up((uint32_t)size ? (uint32_t)size : 1u);
    void *q;
    int i;

    if (p == NULL) {
        return malloc(size);
    }
    i = find(p);
    assert(i >= 0 && s_blk[i].live);
    if (i == s_n - 1 && len <= NIMBLE_ARENA_SIZE - s_blk[i].off) {
        /* the newest block: resize in place */
        g_nimble_arena.calls++;
        assert(!s_sealed);
        s_blk[i].len = (uint16_t)len;
        s_top = s_blk[i].off + len;
        g_nimble_arena.used = s_top;
        if (s_top > g_nimble_arena.peak) {
            g_nimble_arena.peak = s_top;
        }
        return p;
    }
    q = malloc(size);
    if (q != NULL) {
        memcpy(q, p, s_blk[i].len < len ? s_blk[i].len : len);
        free(p);
    }
    return q;
}

void *
calloc(size_t n, size_t size)
{
    void *p;

    if (size && n > SIZE_MAX / size) {
        return NULL;
    }
    p = malloc(n * size);
    if (p != NULL) {
        memset(p, 0, n * size);
    }
    return p;
}

void
nimble_arena_seal(void)
{
    s_sealed = 1;
}
