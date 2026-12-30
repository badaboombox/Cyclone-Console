/* Cyclone Console - microSD card on SDMMC1, read-only: nothing here writes the card. See srh_sd.c. */
#ifndef SRH_SD_H
#define SRH_SD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void SrhSd_Init(void);   /* card-detect pin; the card itself is not touched */
void SrhSd_Poll(void);   /* main loop: card detect and the debugger commands */

/* Loading files: main loop only, 8.3 names. The card is brought up and mounted when needed. */

/* Whole file into the PSRAM arena (srh_arena.h). Returns its address or NULL; *bytes = the file size. */
const void *SrhSd_LoadFile(const char *name, uint32_t *bytes);
/* Whole file to an 8-byte-aligned address, at most cap bytes; *fnv = FNV-1a over its 32-bit words. Returns 1 or 0. */
int SrhSd_LoadFileTo(const char *name, void *dst, uint32_t cap, uint32_t *bytes, uint32_t *fnv);

/* From a debugger: 1 = bring the card up and read sector 0, 3 = switch to high speed (34.4 MHz).
 * | 0x100 = also when card detect says there is no card. */
extern volatile uint32_t g_sd_cmd;
extern volatile uint32_t g_sd_present;    /* 1 = card in the slot (PD3 low) */
extern volatile uint32_t g_sd_step;       /* last step reached; 0x80 | n = step n failed */
extern volatile uint32_t g_sd_err;        /* HAL_SD_ERROR_* of the failure, or 0xCD = no card */
extern volatile uint32_t g_sd_runs;       /* times the card was brought up */

#ifdef __cplusplus
}
#endif

#endif /* SRH_SD_H */
