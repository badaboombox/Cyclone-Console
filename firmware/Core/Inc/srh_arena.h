/* PSRAM level arena: a bump allocator over the first 4 MB of PSRAM, reset as a whole per level. For assets the driver
 * reads in place, such as textures given to glTexImageRefSRH. Allocations return NULL when the PSRAM boot test failed.
 *
 * WRITE RULE: write PSRAM only with SrhArena_CopyIn. The memory-mapped mode needs the ES0491 2.8.6 workaround, under
 * which any store smaller than 8 bytes zeroes its neighbours. Separate 8-byte stores into one 32-byte line with a gap
 * between them can lose the gap too: to change scattered words, rewrite the whole line. Reads are unrestricted.
 *
 * RESET RULE: delete every texture that points into the arena, let one buffer swap finish, then call SrhArena_Reset.
 */
#ifndef SRH_ARENA_H
#define SRH_ARENA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SRH_ARENA_ALIGN 32U   /* every allocation; a D-cache line, so caching PSRAM later (plan M5) stays clean */

void     SrhArena_Init(void *base, uint32_t bytes);   /* base rounded up to SRH_ARENA_ALIGN */
void    *SrhArena_Alloc(uint32_t bytes);              /* SRH_ARENA_ALIGN-aligned; NULL if not initialised or full */
void     SrhArena_Reset(void);                        /* see the RESET RULE above */
/* dst 8-byte aligned; writes bytes rounded up to 8 with a zero-padded tail. A misaligned dst writes nothing and counts
 * in g_arena_fail. src: any alignment, any memory.
 */
void     SrhArena_CopyIn(void *dst, const void *src, uint32_t bytes);

extern volatile uint32_t g_arena_size;   /* bytes the arena owns; 0 = PSRAM not usable */
extern volatile uint32_t g_arena_used;   /* bytes handed out since the last reset */
extern volatile uint32_t g_arena_fail;   /* refused allocations + misaligned copies */

#ifdef __cplusplus
}
#endif

#endif /* SRH_ARENA_H */
