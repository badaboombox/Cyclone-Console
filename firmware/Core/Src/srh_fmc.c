/* Cyclone Console - FMC bus to the FPGA (16-bit, asynchronous) and the MDMA queue for the 3D command stream. */
#include "main.h"
#include "srh_fmc.h"
#include "srh_fpga.h"

/* Bus timing in 275 MHz cycles (3.6 ns). The FPGA samples the write strobe with its own clock, so the strobe must stay
 * low long enough: at DATAST 12 the link is solid, 10 lost writes on this board. */
#define FMC_ADDSET  7
#define FMC_DATAST  12
#define FMC_BUSTURN 7

static void FMC_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();

  GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull      = GPIO_NOPULL;
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_FMC;

  /* D0-D3 (PD14, 15, 0, 1), D13-D15 (PD8-10), NOE (PD4), NWE (PD5), NWAIT (PD6), NE1 (PD7) */
  GPIO_InitStruct.Pin = GPIO_PIN_14 | GPIO_PIN_15 | GPIO_PIN_0 | GPIO_PIN_1 |
                         GPIO_PIN_8 | GPIO_PIN_9  | GPIO_PIN_10 |
                         GPIO_PIN_4 | GPIO_PIN_5  | GPIO_PIN_6 | GPIO_PIN_7;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* D4-D12 (PE7-15) */
  GPIO_InitStruct.Pin = GPIO_PIN_7 | GPIO_PIN_8  | GPIO_PIN_9  | GPIO_PIN_10 |
                         GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 |
                         GPIO_PIN_14 | GPIO_PIN_15;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* A0-A5 (PF0-5), A6-A9 (PF12-15) */
  GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
                         GPIO_PIN_4 | GPIO_PIN_5 |
                         GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);
}

void SrhFmc_Init(void)
{
  static SRAM_HandleTypeDef hsram1;
  FMC_NORSRAM_TimingTypeDef Timing = {0};

  FMC_GPIO_Init();
  __HAL_RCC_FMC_CLK_ENABLE();

  hsram1.Instance = FMC_NORSRAM_DEVICE;
  hsram1.Extended = FMC_NORSRAM_EXTENDED_DEVICE;
  hsram1.Init.NSBank             = FMC_NORSRAM_BANK1;
  hsram1.Init.DataAddressMux     = FMC_DATA_ADDRESS_MUX_DISABLE;
  hsram1.Init.MemoryType         = FMC_MEMORY_TYPE_SRAM;
  hsram1.Init.MemoryDataWidth    = FMC_NORSRAM_MEM_BUS_WIDTH_16;
  hsram1.Init.BurstAccessMode    = FMC_BURST_ACCESS_MODE_DISABLE;
  hsram1.Init.WaitSignalActive   = FMC_WAIT_TIMING_BEFORE_WS;
  hsram1.Init.WriteOperation     = FMC_WRITE_OPERATION_ENABLE;
  hsram1.Init.WaitSignal         = FMC_WAIT_SIGNAL_DISABLE;        /* burst mode only */
  /* Flow control: the FPGA holds the bus while its command FIFO is nearly full. Active high, despite the pin name. */
  hsram1.Init.AsynchronousWait   = FMC_ASYNCHRONOUS_WAIT_ENABLE;
  hsram1.Init.WaitSignalPolarity = FMC_WAIT_SIGNAL_POLARITY_HIGH;
  hsram1.Init.ExtendedMode       = FMC_EXTENDED_MODE_ENABLE;       /* separate read and write timing */
  hsram1.Init.WriteBurst         = FMC_WRITE_BURST_DISABLE;
  hsram1.Init.ContinuousClock    = FMC_CONTINUOUS_CLOCK_SYNC_ONLY;
  hsram1.Init.WriteFifo          = FMC_WRITE_FIFO_DISABLE;
  hsram1.Init.PageSize           = FMC_PAGE_SIZE_NONE;

  Timing.AddressSetupTime      = FMC_ADDSET;
  Timing.AddressHoldTime       = 7;
  Timing.DataSetupTime         = FMC_DATAST;
  Timing.BusTurnAroundDuration = FMC_BUSTURN;
  Timing.CLKDivision           = 2;
  Timing.DataLatency           = 2;
  Timing.AccessMode            = FMC_ACCESS_MODE_A;
  if (HAL_SRAM_Init(&hsram1, &Timing, &Timing) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ---- command stream queue ----
 *
 * One MDMA channel moves the driver's display lists into the FPGA's FIFO while the CPU builds the next frame. A start
 * while a transfer runs is queued; the interrupt starts the next one, so the order is kept. s_bc_busy stays 1 until
 * the queue is empty. */
MDMA_HandleTypeDef hmdma_bc;
static volatile uint32_t s_bc_busy = 0;
volatile uint32_t g_bcdma_starts = 0;
volatile uint32_t g_bcdma_done   = 0;
volatile uint32_t g_bcdma_errs   = 0;
volatile uint32_t g_bcdma_waits  = 0;
volatile uint32_t g_bcdma_queued = 0;
volatile uint32_t g_bcdma_qmax   = 0;

#define BC_Q_LEN 32U
static const void *s_bcq_src[BC_Q_LEN];
static uint32_t    s_bcq_len[BC_Q_LEN];
static volatile uint32_t s_bcq_head = 0;   /* next entry to start */
static volatile uint32_t s_bcq_tail = 0;   /* next free entry */

/* Channel idle; caller has interrupts masked or is the MDMA interrupt. */
static int BcMdma_Kick(const void *src, uint32_t bytes)
{
  MDMA_Channel1->CIFCR = 0x1FU;      /* a stale flag would end the transfer at once */
  if (HAL_MDMA_Start_IT(&hmdma_bc, (uint32_t)src,
                        (uint32_t)FPGA_STREAM_ADDR, bytes, 1U) != HAL_OK)
  {
    return 0;
  }
  g_bcdma_starts++;
  return 1;
}

/* Interrupt: start the next queued transfer, or go idle. One that will not start is counted and skipped. */
static void BcMdma_Next(void)
{
  while (s_bcq_head != s_bcq_tail)
  {
    const uint32_t h = s_bcq_head % BC_Q_LEN;
    s_bcq_head = s_bcq_head + 1U;
    if (BcMdma_Kick(s_bcq_src[h], s_bcq_len[h]))
    {
      return;
    }
    g_bcdma_errs++;
  }
  s_bc_busy = 0U;
}

static void BcMdma_Done(MDMA_HandleTypeDef *h)
{
  (void)h;
  g_bcdma_done++;
  BcMdma_Next();
}

static void BcMdma_Err(MDMA_HandleTypeDef *h)
{
  (void)h;
  g_bcdma_errs++;
  BcMdma_Next();
}

void SrhMdma_Init(void)
{
  __HAL_RCC_MDMA_CLK_ENABLE();
  hmdma_bc.Instance                  = MDMA_Channel1;
  hmdma_bc.Init.Request              = MDMA_REQUEST_SW;
  hmdma_bc.Init.TransferTriggerMode  = MDMA_BLOCK_TRANSFER;
  hmdma_bc.Init.Priority             = MDMA_PRIORITY_HIGH;
  hmdma_bc.Init.Endianness           = MDMA_LITTLE_ENDIANNESS_PRESERVE;
  hmdma_bc.Init.SourceInc            = MDMA_SRC_INC_HALFWORD;
  hmdma_bc.Init.DestinationInc       = MDMA_DEST_INC_DISABLE;      /* one FIFO address */
  hmdma_bc.Init.SourceDataSize       = MDMA_SRC_DATASIZE_HALFWORD;
  hmdma_bc.Init.DestDataSize         = MDMA_DEST_DATASIZE_HALFWORD;
  hmdma_bc.Init.DataAlignment        = MDMA_DATAALIGN_RIGHT;
  hmdma_bc.Init.BufferTransferLength = 64;
  hmdma_bc.Init.SourceBurst          = MDMA_SOURCE_BURST_SINGLE;
  hmdma_bc.Init.DestBurst            = MDMA_DEST_BURST_SINGLE;
  hmdma_bc.Init.SourceBlockAddressOffset = 0;
  hmdma_bc.Init.DestBlockAddressOffset   = 0;
  if (HAL_MDMA_Init(&hmdma_bc) != HAL_OK) { return; }

  (void)HAL_MDMA_RegisterCallback(&hmdma_bc, HAL_MDMA_XFER_CPLT_CB_ID, BcMdma_Done);
  (void)HAL_MDMA_RegisterCallback(&hmdma_bc, HAL_MDMA_XFER_ERROR_CB_ID, BcMdma_Err);

  HAL_NVIC_SetPriority(MDMA_IRQn, 6, 0);
  HAL_NVIC_EnableIRQ(MDMA_IRQn);
}

/* 0 only when the channel is idle and the queue is empty, so a push by the caller can never overtake queued data. */
int SrhMdma_Start(const void *src, uint32_t bytes)
{
  if (bytes == 0U) return 1;
  /* The CPU's writes may still sit in the cache. Whole 32-byte lines, or the edges would be missed. */
  {
    const uint32_t a = (uint32_t)src & ~31U;
    const uint32_t n = (bytes + ((uint32_t)src - a) + 31U) & ~31U;
    SCB_CleanDCache_by_Addr((uint32_t *)a, (int32_t)n);
  }

  while ((s_bcq_tail - s_bcq_head) >= BC_Q_LEN) { }

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (!s_bc_busy)
  {
    s_bc_busy = 1U;                  /* before the start: the interrupt can come first */
    const int ok = BcMdma_Kick(src, bytes);
    if (!ok) { s_bc_busy = 0U; }
    __set_PRIMASK(primask);
    return ok;
  }
  const uint32_t t = s_bcq_tail % BC_Q_LEN;
  s_bcq_src[t] = src;
  s_bcq_len[t] = bytes;
  __DMB();
  s_bcq_tail = s_bcq_tail + 1U;
  {
    const uint32_t depth = s_bcq_tail - s_bcq_head;
    if (depth > g_bcdma_qmax) { g_bcdma_qmax = depth; }
  }
  g_bcdma_queued++;
  __set_PRIMASK(primask);
  return 1;
}

void SrhMdma_Wait(void)
{
  if (s_bc_busy) { g_bcdma_waits++; }
  while (s_bc_busy) { }
}
