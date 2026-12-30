/* PSRAM level arena -- see srh_arena.h for the rules (write only with SrhArena_CopyIn; reset only after the
 * textures that reference it are deleted and a swap has run). */
#include "srh_arena.h"

#include <stddef.h>
#include <string.h>

volatile uint32_t g_arena_size = 0U;
volatile uint32_t g_arena_used = 0U;
volatile uint32_t g_arena_fail = 0U;

static uint8_t *s_arena_base = NULL;

void SrhArena_Init(void *base, uint32_t bytes)
{
    const uintptr_t b0 = (uintptr_t)base;
    const uintptr_t b = (b0 + (SRH_ARENA_ALIGN - 1U)) & ~(uintptr_t)(SRH_ARENA_ALIGN - 1U);
    const uint32_t lost = (uint32_t)(b - b0);
    s_arena_base = (uint8_t *)b;
    g_arena_size = (bytes > lost) ? ((bytes - lost) & ~(SRH_ARENA_ALIGN - 1U)) : 0U;
    g_arena_used = 0U;
}

void *SrhArena_Alloc(uint32_t bytes)
{
    const uint32_t need = (bytes + (SRH_ARENA_ALIGN - 1U)) & ~(SRH_ARENA_ALIGN - 1U);
    if ((s_arena_base == NULL) || (bytes == 0U) || (need < bytes) || (need > (g_arena_size - g_arena_used)))
    {
        g_arena_fail = g_arena_fail + 1U;
        return NULL;
    }
    void *const p = (void *)(s_arena_base + g_arena_used);
    g_arena_used = g_arena_used + need;
    return p;
}

void SrhArena_Reset(void)
{
    g_arena_used = 0U;
}

void SrhArena_CopyIn(void *dst, const void *src, uint32_t bytes)
{
    if (((uintptr_t)dst & 7U) != 0U)
    {
        g_arena_fail = g_arena_fail + 1U;
        return;
    }
    /* volatile 64-bit stores: PSRAM takes only full 8-byte writes (see srh_arena.h), and volatile keeps the compiler from
     * turning the loop into memcpy
     */
    volatile uint64_t *d = (volatile uint64_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    for (; bytes >= 8U; bytes -= 8U, s += 8U)
    {
        uint64_t v;
        memcpy(&v, s, 8U);
        *d++ = v;
    }
    if (bytes != 0U)
    {
        uint64_t v = 0U;
        memcpy(&v, s, bytes);
        *d = v;
    }
}
