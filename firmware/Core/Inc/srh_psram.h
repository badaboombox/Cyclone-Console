/* Cyclone Console - 8 MB APS6404L PSRAM on OCTOSPI1, memory-mapped at 0x90000000. See srh_psram.c.
 * WRITE RULE: 8-byte stores only. Use SrhArena_CopyIn (srh_arena.h). */
#ifndef SRH_PSRAM_H
#define SRH_PSRAM_H

#include <stdint.h>

#define SRH_PSRAM_BASE 0x90000000U

void SrhPsram_Init(void);      /* pins and controller, slow clock */
void SrhPsram_ReadId(void);    /* chip reset, then the ID check */
void SrhPsram_Map(void);       /* full speed, memory-mapped; tests 4 KB and opens the arena if it is clean */

extern volatile uint8_t  g_psram_id[8];
extern volatile int      g_psram_link_ok;   /* 1 = the expected chip answered */
extern volatile int      g_psram_mm_ok;     /* 1 = memory-mapped; negative = the step that failed */
extern volatile uint32_t g_psram_errs;      /* bad words in the boot test; all ones = not run */

#endif /* SRH_PSRAM_H */
