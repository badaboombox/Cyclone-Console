/* Cyclone Console - memory protection unit. Cache rules per memory, a no-access hole behind ITCM, and the stack guard. */
#include "stm32h7xx_hal.h"
#include "srh_mpu.h"
#include "srh_psram.h"

typedef enum
{
  MEM_STRONG,      /* strongly ordered: every access exactly once, in order */
  MEM_UNCACHED,    /* normal memory, no cache */
  MEM_WT,          /* normal, reads cached, writes go straight through */
  MEM_WB           /* normal, write-back cached */
} mem_t;

static void region(uint8_t n, uint32_t base, uint8_t size, uint8_t access, mem_t mem, uint8_t noexec)
{
  MPU_Region_InitTypeDef r = {0};
  r.Enable           = MPU_REGION_ENABLE;
  r.Number           = n;
  r.BaseAddress      = base;
  r.Size             = size;
  r.SubRegionDisable = 0x00U;
  r.AccessPermission = access;
  r.TypeExtField     = ((mem == MEM_STRONG) || (mem == MEM_WT)) ? MPU_TEX_LEVEL0 : MPU_TEX_LEVEL1;
  r.IsCacheable      = ((mem == MEM_WT) || (mem == MEM_WB)) ? MPU_ACCESS_CACHEABLE : MPU_ACCESS_NOT_CACHEABLE;
  r.IsBufferable     = (mem == MEM_WB) ? MPU_ACCESS_BUFFERABLE : MPU_ACCESS_NOT_BUFFERABLE;
  r.IsShareable      = (mem == MEM_STRONG) ? MPU_ACCESS_SHAREABLE : MPU_ACCESS_NOT_SHAREABLE;
  r.DisableExec      = noexec;
  HAL_MPU_ConfigRegion(&r);
}

#define CODE MPU_INSTRUCTION_ACCESS_ENABLE
#define DATA MPU_INSTRUCTION_ACCESS_DISABLE

void SrhMpu_Init(void)
{
  extern uint32_t _stack_guard[];

  HAL_MPU_Disable();

  /* The FPGA. In normal memory the core may repeat or merge accesses, which would corrupt the command stream. */
  region(MPU_REGION_NUMBER0, 0x60000000U, MPU_REGION_SIZE_256MB, MPU_REGION_FULL_ACCESS, MEM_STRONG, DATA);
  /* AXI SRAM: the driver's buffers and the heap */
  region(MPU_REGION_NUMBER1, 0x24000000U, MPU_REGION_SIZE_512KB, MPU_REGION_FULL_ACCESS, MEM_WB, CODE);
  /* PSRAM, uncached until SrhMpu_CachePsram */
  region(MPU_REGION_NUMBER2, SRH_PSRAM_BASE, MPU_REGION_SIZE_8MB, MPU_REGION_FULL_ACCESS, MEM_UNCACHED, DATA);
  /* The unused space behind ITCM is closed, or the core could read it speculatively. Region 4 reopens ITCM. */
  region(MPU_REGION_NUMBER3, 0x00000000U, MPU_REGION_SIZE_128MB, MPU_REGION_NO_ACCESS, MEM_STRONG, DATA);
  region(MPU_REGION_NUMBER4, 0x00000000U, MPU_REGION_SIZE_64KB, MPU_REGION_FULL_ACCESS, MEM_UNCACHED, CODE);
  /* SRAM1 + 2 and SRAM4: DMA buffers */
  region(MPU_REGION_NUMBER5, 0x30000000U, MPU_REGION_SIZE_32KB, MPU_REGION_FULL_ACCESS, MEM_UNCACHED, DATA);
  region(MPU_REGION_NUMBER6, 0x38000000U, MPU_REGION_SIZE_16KB, MPU_REGION_FULL_ACCESS, MEM_UNCACHED, DATA);
  /* 32 bytes below the stack: an overflow faults here instead of running into other data */
  region(MPU_REGION_NUMBER7, (uint32_t)_stack_guard, MPU_REGION_SIZE_32B, MPU_REGION_NO_ACCESS, MEM_UNCACHED, DATA);

  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/* Reads fill whole cache lines, one burst instead of one transfer per word. Writes still go out exactly as issued, so
 * the 8-byte write rule (srh_arena.h) stays. */
void SrhMpu_CachePsram(void)
{
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  SCB_CleanInvalidateDCache();
  HAL_MPU_Disable();
  region(MPU_REGION_NUMBER2, SRH_PSRAM_BASE, MPU_REGION_SIZE_8MB, MPU_REGION_FULL_ACCESS, MEM_WT, DATA);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
  SCB_InvalidateDCache();
  __set_PRIMASK(primask);
}
