/* Cyclone Console - APS6404L PSRAM (8 MB, quad SPI) on OCTOSPI1.
 *
 * Starts at 10 MHz in single-line mode for the reset and the ID check, then switches to quad mode at 68.75 MHz and
 * maps the chip into memory at 0x90000000. */
#include "main.h"
#include "srh_psram.h"
#include "srh_arena.h"

#define PSRAM_CMD_READ_ID      0x9FU
#define PSRAM_CMD_RESET_ENABLE 0x66U
#define PSRAM_CMD_RESET        0x99U
#define PSRAM_CMD_ENTER_QUAD   0x35U
#define PSRAM_CMD_READ_QUAD    0xEBU   /* 6 dummy cycles */
#define PSRAM_CMD_WRITE_QUAD   0x38U
#define PSRAM_EXPECT_MFID      0x0DU   /* AP Memory */

static OSPI_HandleTypeDef hospi1;

volatile uint8_t  g_psram_id[8] = {0};
volatile int      g_psram_link_ok = 0;
volatile int      g_psram_mm_ok   = 0;
volatile uint32_t g_psram_errs    = 0xFFFFFFFFU;

/* The clock pin is AF9, all others are AF10 (DS13313 table 8). */
static void PSRAM_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

  GPIO_InitStruct.Alternate = GPIO_AF9_OCTOSPIM_P1;     /* CLK */
  GPIO_InitStruct.Pin       = GPIO_PIN_10;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  GPIO_InitStruct.Alternate = GPIO_AF10_OCTOSPIM_P1;    /* IO3, IO2, IO0, IO1 */
  GPIO_InitStruct.Pin       = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  GPIO_InitStruct.Alternate = GPIO_AF10_OCTOSPIM_P1;    /* NCS */
  GPIO_InitStruct.Pin       = GPIO_PIN_6;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);
}

void SrhPsram_Init(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  PSRAM_GPIO_Init();

  __HAL_RCC_OSPI1_CLK_ENABLE();
  __HAL_RCC_OCTOSPIM_CLK_ENABLE();   /* without it the pin routing below is silently ignored */

  /* route OCTOSPI1 to the port 1 pins; the chip has no DQS */
  MODIFY_REG(OCTOSPIM->PCR[0],
             OCTOSPIM_PCR_CLKEN | OCTOSPIM_PCR_NCSEN | OCTOSPIM_PCR_IOLEN | OCTOSPIM_PCR_DQSEN,
             OCTOSPIM_PCR_CLKEN | OCTOSPIM_PCR_NCSEN | OCTOSPIM_PCR_IOLEN);

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_OSPI;
  PeriphClkInit.OspiClockSelection   = RCC_OSPICLKSOURCE_HCLK;   /* 275 MHz */
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }

  hospi1.Instance = OCTOSPI1;
  hospi1.Init.FifoThreshold         = 4;
  hospi1.Init.DualQuad              = HAL_OSPI_DUALQUAD_DISABLE;
  hospi1.Init.MemoryType            = HAL_OSPI_MEMTYPE_APMEMORY;
  hospi1.Init.DeviceSize            = 23;                        /* 2^23 = 8 MB */
  hospi1.Init.ChipSelectHighTime    = 2;
  hospi1.Init.FreeRunningClock      = HAL_OSPI_FREERUNCLK_DISABLE;
  hospi1.Init.ClockMode             = HAL_OSPI_CLOCK_MODE_0;
  hospi1.Init.WrapSize              = HAL_OSPI_WRAP_NOT_SUPPORTED;
  hospi1.Init.ClockPrescaler        = 27;                        /* 275 / 27 = 10 MHz */
  hospi1.Init.SampleShifting        = HAL_OSPI_SAMPLE_SHIFTING_NONE;
  hospi1.Init.DelayHoldQuarterCycle = HAL_OSPI_DHQC_DISABLE;
  hospi1.Init.ChipSelectBoundary    = 10;                        /* a burst must not cross the chip's 1 KB page */
  hospi1.Init.DelayBlockBypass      = HAL_OSPI_DELAY_BLOCK_BYPASSED;
  hospi1.Init.MaxTran               = 0;
  hospi1.Init.Refresh               = 0;
  if (HAL_OSPI_Init(&hospi1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* An instruction without address or data, on one line or on four */
static HAL_StatusTypeDef PSRAM_SendCmd(uint8_t instruction, uint32_t lines)
{
  OSPI_RegularCmdTypeDef cmd = {0};
  cmd.OperationType      = HAL_OSPI_OPTYPE_COMMON_CFG;
  cmd.FlashId            = HAL_OSPI_FLASH_ID_1;
  cmd.Instruction        = instruction;
  cmd.InstructionMode    = lines;
  cmd.InstructionSize    = HAL_OSPI_INSTRUCTION_8_BITS;
  cmd.InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE;
  cmd.AddressMode        = HAL_OSPI_ADDRESS_NONE;
  cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
  cmd.DataMode           = HAL_OSPI_DATA_NONE;
  cmd.DummyCycles        = 0;
  cmd.DQSMode            = HAL_OSPI_DQS_DISABLE;
  cmd.SIOOMode           = HAL_OSPI_SIOO_INST_EVERY_CMD;
  return HAL_OSPI_Command(&hospi1, &cmd, HAL_MAX_DELAY);
}

/* The chip needs a reset before first use. After an MCU reset it may still be in quad mode, so the reset goes out in
 * quad mode first and then on one line. */
static HAL_StatusTypeDef PSRAM_Reset(void)
{
  HAL_StatusTypeDef status;

  status = PSRAM_SendCmd(PSRAM_CMD_RESET_ENABLE, HAL_OSPI_INSTRUCTION_4_LINES);
  if (status != HAL_OK) return status;
  status = PSRAM_SendCmd(PSRAM_CMD_RESET, HAL_OSPI_INSTRUCTION_4_LINES);
  if (status != HAL_OK) return status;
  HAL_Delay(1);

  status = PSRAM_SendCmd(PSRAM_CMD_RESET_ENABLE, HAL_OSPI_INSTRUCTION_1_LINE);
  if (status != HAL_OK) return status;
  status = PSRAM_SendCmd(PSRAM_CMD_RESET, HAL_OSPI_INSTRUCTION_1_LINE);
  if (status != HAL_OK) return status;
  HAL_Delay(1);
  return HAL_OK;
}

void SrhPsram_ReadId(void)
{
  OSPI_RegularCmdTypeDef cmd = {0};

  if (PSRAM_Reset() != HAL_OK) { return; }
  cmd.OperationType      = HAL_OSPI_OPTYPE_COMMON_CFG;
  cmd.FlashId            = HAL_OSPI_FLASH_ID_1;
  cmd.Instruction        = PSRAM_CMD_READ_ID;
  cmd.InstructionMode    = HAL_OSPI_INSTRUCTION_1_LINE;
  cmd.InstructionSize    = HAL_OSPI_INSTRUCTION_8_BITS;
  cmd.InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE;
  cmd.AddressMode        = HAL_OSPI_ADDRESS_1_LINE;
  cmd.Address            = 0;                       /* ignored, but the chip expects the 24 clocks */
  cmd.AddressSize        = HAL_OSPI_ADDRESS_24_BITS;
  cmd.AddressDtrMode     = HAL_OSPI_ADDRESS_DTR_DISABLE;
  cmd.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
  cmd.DataMode           = HAL_OSPI_DATA_1_LINE;
  cmd.NbData             = sizeof(g_psram_id);
  cmd.DataDtrMode        = HAL_OSPI_DATA_DTR_DISABLE;
  cmd.DummyCycles        = 0;
  cmd.DQSMode            = HAL_OSPI_DQS_DISABLE;
  cmd.SIOOMode           = HAL_OSPI_SIOO_INST_EVERY_CMD;
  if (HAL_OSPI_Command(&hospi1, &cmd, HAL_MAX_DELAY) != HAL_OK) { return; }
  if (HAL_OSPI_Receive(&hospi1, (uint8_t *)g_psram_id, HAL_MAX_DELAY) != HAL_OK) { return; }
  g_psram_link_ok = (g_psram_id[0] == PSRAM_EXPECT_MFID);
}

static int PSRAM_MemMap(void)
{
  OSPI_RegularCmdTypeDef c = {0};
  OSPI_MemoryMappedTypeDef mm = {0};

  HAL_OSPI_DeInit(&hospi1);
  hospi1.Init.ClockPrescaler     = 4;      /* 275 / 4 = 68.75 MHz */
  hospi1.Init.Refresh            = 400;    /* release chip select every 5.8 us; the chip allows 8 us */
  hospi1.Init.ChipSelectBoundary = 10;
  if (HAL_OSPI_Init(&hospi1) != HAL_OK) { return -1; }
  if (PSRAM_SendCmd(PSRAM_CMD_ENTER_QUAD, HAL_OSPI_INSTRUCTION_1_LINE) != HAL_OK) { return -2; }

  c.FlashId            = HAL_OSPI_FLASH_ID_1;
  c.InstructionMode    = HAL_OSPI_INSTRUCTION_4_LINES;
  c.InstructionSize    = HAL_OSPI_INSTRUCTION_8_BITS;
  c.AddressMode        = HAL_OSPI_ADDRESS_4_LINES;
  c.AddressSize        = HAL_OSPI_ADDRESS_24_BITS;
  c.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
  c.DataMode           = HAL_OSPI_DATA_4_LINES;
  c.SIOOMode           = HAL_OSPI_SIOO_INST_EVERY_CMD;

  /* DQS on for writes, although the chip has no such pin: workaround for erratum ES0491 2.8.6, where memory-mapped
   * writes fail without it. The price is that only full 8-byte writes are safe (srh_arena.h). */
  c.OperationType = HAL_OSPI_OPTYPE_WRITE_CFG;
  c.Instruction   = PSRAM_CMD_WRITE_QUAD;
  c.DummyCycles   = 0;
  c.DQSMode       = HAL_OSPI_DQS_ENABLE;
  if (HAL_OSPI_Command(&hospi1, &c, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) { return -3; }

  c.OperationType = HAL_OSPI_OPTYPE_READ_CFG;
  c.Instruction   = PSRAM_CMD_READ_QUAD;
  c.DummyCycles   = 6;
  c.DQSMode       = HAL_OSPI_DQS_DISABLE;
  if (HAL_OSPI_Command(&hospi1, &c, HAL_OSPI_TIMEOUT_DEFAULT_VALUE) != HAL_OK) { return -4; }

  mm.TimeOutActivation = HAL_OSPI_TIMEOUT_COUNTER_DISABLE;
  mm.TimeOutPeriod     = 0;
  if (HAL_OSPI_MemoryMapped(&hospi1, &mm) != HAL_OK) { return -5; }
  return 1;
}

void SrhPsram_Map(void)
{
  g_psram_mm_ok = PSRAM_MemMap();
  if (g_psram_mm_ok != 1) return;

  /* 4 KB of 8-byte writes across four chip pages */
  volatile uint64_t *q = (volatile uint64_t *)SRH_PSRAM_BASE;
  const uint32_t dwords = 512U;
  uint32_t errs = 0;
  for (uint32_t i = 0; i < dwords; i++) { q[i] = 0x0F0F0000ULL ^ (uint64_t)i; }
  for (uint32_t i = 0; i < dwords; i++)
  {
    if (q[i] != (0x0F0F0000ULL ^ (uint64_t)i)) { errs++; }
  }
  g_psram_errs = errs;

  /* the first 4 MB; the sound bank follows (srh_snd.h) */
  if (errs == 0U)
  {
    SrhArena_Init((void *)SRH_PSRAM_BASE, 4U * 1024U * 1024U);
  }
}
