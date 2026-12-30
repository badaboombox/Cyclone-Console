/* Cyclone Console - FPGA link: start-up checks, the boot display and the vblank interrupt. */
#include "stm32h7xx_hal.h"
#include "srh_fpga.h"
#include "srh_hud.h"
#include "srh_sdram_map.h"

#define OBJ_TILE_WORD (SRH_SDRAM_OBJ_BASE / 4U)   /* the upload pointer counts 32-bit words */

volatile uint16_t g_fpga_status_freewords = 0xDEAD;
volatile uint16_t g_fpga_status_flags = 0xDEAD;
volatile int      g_fmc_link_ok = 0;
volatile uint16_t g_fpga_id = 0xDEAD;
volatile uint32_t g_fpga_id_bad = 0U;
volatile uint8_t  g_fpga_done_timeout  = 0;
volatile uint8_t  g_sdram_wait_timeout = 0;

/* After power-on the FPGA loads its bitstream from flash, which can take seconds. Anything sent before that is lost
 * and leaves the 3D side in an unknown state. */
uint8_t SrhFpga_WaitReady(void)
{
  GPIO_InitTypeDef g = {0};
  uint32_t t0;

  __HAL_RCC_GPIOC_CLK_ENABLE();
  g.Pin  = GPIO_PIN_2;                /* FPGA DONE */
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOC, &g);

  t0 = HAL_GetTick();
  while (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_2) == GPIO_PIN_RESET)
  {
    if ((HAL_GetTick() - t0) > 15000U) { g_fpga_done_timeout = 1U; break; }
  }

  t0 = HAL_GetTick();
  while ((*FPGA_STATUS_FLAGS_ADDR & FPGA_FLAG_SDRAM_INIT_DONE) == 0U)
  {
    if ((HAL_GetTick() - t0) > 5000U) { g_sdram_wait_timeout = 1U; return 0U; }
  }
  return 1U;
}

/* A healthy link reads an empty 512-word FIFO; a dead bus reads 0x0000 or 0xFFFF. */
void SrhFpga_CheckLink(void)
{
  g_fpga_status_freewords = *FPGA_STATUS_FREEWORDS_ADDR;
  g_fmc_link_ok = (g_fpga_status_freewords == FPGA_FIFO_WORDS);
  g_fpga_status_flags = *FPGA_STATUS_FLAGS_ADDR;
  g_fpga_id     = *FPGA_STATUS_ID_ADDR;
  g_fpga_id_bad = (g_fpga_id != SRH_INTERFACE_ID_EXPECT) ? 1U : 0U;
}

static void SDRAM_SetPtr(uint32_t word_addr)
{
  *FPGA_SDRAM_PTR_LO = (uint16_t)(word_addr & 0xFFFFU);
  *FPGA_SDRAM_PTR_HI = (uint16_t)((word_addr >> 16) & 0x3FU);
}

/* The delay is needed: the upload port has no flow control, and a word sent too early replaces the one before it. */
static void SDRAM_WriteWord(uint32_t w)
{
  *FPGA_SDRAM_DATA = (uint16_t)(w & 0xFFFFU);
  *FPGA_SDRAM_DATA = (uint16_t)(w >> 16);
  for (volatile int d = 0; d < 120; d++) { }
}

/* One sprite. Sprite entries are not latched at vblank, so they are written right after it. */
static void OAM_WriteEntry(uint8_t entry, uint32_t w0, uint32_t w1)
{
  *FPGA_REG_OAM_ADDR = (uint16_t)(entry * 2U);
  *FPGA_REG_OAM_DATA = (uint16_t)(w0 & 0xFFFFU);
  *FPGA_REG_OAM_DATA = (uint16_t)(w0 >> 16);
  *FPGA_REG_OAM_DATA = (uint16_t)(w1 & 0xFFFFU);
  *FPGA_REG_OAM_DATA = (uint16_t)(w1 >> 16);
}

/* Uploads need the display off: the display has priority on the SDRAM. */
void SrhFpga_InitDisplay(void)
{
  *FPGA_REG_CTRL_ADDR = 0x0000U;
  HAL_Delay(20);   /* let the current frame end */

  SDRAM_SetPtr(OBJ_TILE_WORD + SRH_HUD_TILE0 * 8U);
  for (uint32_t g = 0U; g < SRH_HUD_GLYPHS; g++)
    for (uint32_t r = 0U; r < 8U; r++) SDRAM_WriteWord(SrhHud_TileWord(g, r));
  SrhHud_UploadPalettes();
  *FPGA_REG_SPR_TBASE_LO = (uint16_t)(OBJ_TILE_WORD & 0xFFFFU);
  *FPGA_REG_SPR_TBASE_HI = (uint16_t)(OBJ_TILE_WORD >> 16);

  *FPGA_REG_BACKDROP_ADDR = 0x0000U;
  *FPGA_REG_T3D_PRI_ADDR = 0U;
  *FPGA_REG_T3D_BASE_LO = 0U;   /* replaced by the 3D core's first buffer swap */
  *FPGA_REG_T3D_BASE_HI = 0U;

  *FPGA_REG_CTRL_ADDR = FPGA_CTRL_DISPLAY_EN;
}

void SrhFpga_ShowLayers(uint32_t t3d)
{
  /* the sprite memory holds random data after power-on */
  for (int i = 0; i < 256; i++) OAM_WriteEntry((uint8_t)i, 0U, 0U);
  *FPGA_REG_CTRL_ADDR = SrhHud_Ctrl((uint16_t)(FPGA_CTRL_DISPLAY_EN | ((t3d != 0U) ? FPGA_CTRL_T3D_EN : 0U)));
}

/* The FPGA's vblank pulse is only one clock long (15 ns), so PA0 has to catch its edge. */
void SrhFpga_InitVblankIrq(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  GPIO_InitStruct.Pin  = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}
