/*
 * nimble_malloc.h: the static arena behind malloc() (nimble_malloc.c).
 */
#ifndef H_NIMBLE_MALLOC_
#define H_NIMBLE_MALLOC_

#include <stdint.h>

struct nimble_arena_stats {
    uint32_t size;      /* NIMBLE_ARENA_SIZE */
    uint32_t used;      /* in use, up to the newest live block */
    uint32_t peak;      /* highest value of used */
    uint32_t calls;     /* malloc and realloc calls */
    uint32_t fail;      /* size of the request that did not fit (0: none) */
};

extern struct nimble_arena_stats g_nimble_arena;

/* Makes every later malloc or realloc assert. Call when the host has synced (after ble_gatts_start()). */
void nimble_arena_seal(void);

#endif
