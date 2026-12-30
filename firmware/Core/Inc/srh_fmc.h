/* Cyclone Console - FMC bus to the FPGA, and the DMA queue that feeds the 3D command stream. See srh_fmc.c. */
#ifndef SRH_FMC_H
#define SRH_FMC_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void SrhFmc_Init(void);

/* Command stream by MDMA. Transfers leave in the order they were started. */
void SrhMdma_Init(void);
int  SrhMdma_Start(const void *src, uint32_t bytes);  /* 1 = started or queued, 0 = the caller must push it itself */
void SrhMdma_Wait(void);                              /* until the queue is empty and the last transfer has finished */

extern volatile uint32_t g_bcdma_starts;
extern volatile uint32_t g_bcdma_done;
extern volatile uint32_t g_bcdma_errs;
extern volatile uint32_t g_bcdma_waits;    /* SrhMdma_Wait calls that had to wait */
extern volatile uint32_t g_bcdma_queued;   /* starts that had to queue */
extern volatile uint32_t g_bcdma_qmax;     /* deepest queue seen */

#ifdef __cplusplus
}
#endif
#endif /* SRH_FMC_H */
