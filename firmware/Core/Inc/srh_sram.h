/* SRAM1/2 (D2) and SRAM4 (D3) for DMA buffers.
 *   SRH_SRAM_D2  0x30000000, 32 KB: DMA1/2 buffers. SDMMC1's DMA cannot reach it.
 *   SRH_SRAM_D3  0x38000000, 16 KB: the only SRAM that BDMA reaches.
 * Both are non-cacheable, so DMA needs no cache maintenance, but the CPU is slow there. Zeroed at boot; no initialisers.
 */
#ifndef SRH_SRAM_H
#define SRH_SRAM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SRH_SRAM_D2 __attribute__((section(".sram_d2"), aligned(32)))
#define SRH_SRAM_D3 __attribute__((section(".sram_d3"), aligned(32)))
/* AXI SRAM (0x24000000), reached by every DMA master, SDMMC1 included: the place for SD buffers. Write-back cached:
 * clean before a DMA reads it, invalidate after a DMA wrote it.
 */
#define SRH_AXI_BSS __attribute__((section(".axi_bss"), aligned(32)))

void SrhSram_Verify(void);

extern volatile uint32_t g_sram_ok;       /* 1 = clocks on, patterns clean, no ECC flag; 0 = not run; else fail */
extern volatile uint32_t g_sram_errs;     /* pattern mismatches, both regions */
extern volatile uint32_t g_sram_first;    /* first bad address */
extern volatile uint32_t g_sram_ecc;      /* RAMECC MxSR flags: [2:0] SRAM1, [10:8] SRAM2, [18:16] SRAM4 */
extern volatile uint32_t g_sram_ecc_far;  /* first latched failing address, if any */
extern volatile uint32_t g_sram_rcc;      /* RCC_AHB2ENR as seen by the test (bits 29 / 30 = SRAM1 / SRAM2) */
extern volatile uint32_t g_sram_d2_free;  /* bytes tested = not yet allocated by .sram_d2 */
extern volatile uint32_t g_sram_d3_free;

#ifdef __cplusplus
}
#endif

#endif /* SRH_SRAM_H */
