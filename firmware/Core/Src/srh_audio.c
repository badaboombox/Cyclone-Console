/* Audio output: I2S2 master transmit (PB12 WS, PB13 CK, PB15 SD) to two MAX98357A amplifiers, U8 left and U17 right.
 * 32 kHz, 16-bit stereo, BCLK 1.024 MHz from PLL3 (50 MHz / 5 x 65.536 / 20 = 32.768 MHz).
 *
 * DMA1 Stream 0 plays a 128-frame ring in SRAM4; an interrupt every 64 frames (2 ms) refills the half not playing.
 * The source is the sound mixer (srh_snd.c) or a test tone. A late refill is counted in g_aud_late.
 *
 * The amps have no shutdown pin. They go to standby when BCLK stops, and LRCLK must never stop alone, so muting takes
 * all three pins off the I2S block in one register write. A crash stops the output through SrhAudio_FaultStop.
 */
#include "stm32h7xx_hal.h"
#include "srh_audio.h"
#include "srh_snd.h"
#include "srh_sram.h"
#include <stdint.h>

#define AUD_RING_FRAMES    (2U * SRH_AUD_HALF_FRAMES)
#define AUD_RING_SMP       (2U * AUD_RING_FRAMES)   /* NDTR counts 16-bit samples (PSIZE) */
#define AUD_HALF_SMP       (AUD_RING_SMP / 2U)
#define AUD_LATE_SMP       (AUD_HALF_SMP - 16U)     /* closer than this to the wrap = late (DMA FIFO read-ahead) */
#define AUD_DMAREQ_SPI2_TX 40U                      /* RM0468 DMAMUX1 request inputs: spi2_tx_dma = 40 */
#define AUD_IRQ_PRIO       8U
#define AUD_RAMP_FRAMES    320U                     /* 10 ms fade in / out */
#define AUD_STOP_TIMEOUT   100U                     /* ms: a stop that never finishes its fade is forced */
#define AUD_QUIET_MS       250U                     /* muted this long -> amps to standby */
#define AUD_MODER_MASK     ((3UL << 24) | (3UL << 26) | (3UL << 30))   /* PB12 WS, PB13 CK, PB15 SD */
#define AUD_MODER_AF       ((2UL << 24) | (2UL << 26) | (2UL << 30))
#define AUD_MODER_OUT      ((1UL << 24) | (1UL << 26) | (1UL << 30))

#define AUD_PLL3_M    5U      /* 50 MHz / 5 = 10 MHz reference (PLL3RGE = 3: 8-16 MHz) */
#define AUD_PLL3_N    65U
#define AUD_PLL3_FRAC 4391U   /* x (65 + 4391/8192) = 655.3601 MHz */
#define AUD_PLL3_P    20U     /* -> 32.768006 MHz */
#define AUD_I2SDIV    16U     /* 2 x 16 + 0 = 32 */

SRH_SRAM_D3 static uint32_t s_ring[AUD_RING_FRAMES];

volatile uint32_t g_aud_cmd  = 0U;
volatile uint32_t g_aud_test = 1U;
volatile uint32_t g_aud_amp  = 583U;    /* -35 dBFS */
volatile uint32_t g_aud_amp_off = 0U;

/* SWD readback */
volatile uint32_t g_aud_state      = 0U;  /* 0 stopped (amps in standby), 1 running, 2 fading out to a stop */
volatile uint32_t g_aud_init       = 0U;  /* 0 not run, 1 ok, 2 PLL3 did not lock */
volatile uint32_t g_aud_starts     = 0U;
volatile uint32_t g_aud_irqs       = 0U;  /* half-ring handler calls */
volatile uint32_t g_aud_late       = 0U;  /* handler arrived after its half had started replaying */
volatile uint32_t g_aud_lat_max    = 0U;  /* worst handler latency after its half boundary, frames (31.25 us each) */
volatile uint32_t g_aud_cyc_max    = 0U;  /* longest handler, CPU cycles */
volatile uint32_t g_aud_udr        = 0U;  /* SPI underrun flags seen (expect 0) */
volatile uint32_t g_aud_dma_err    = 0U;  /* DMA transfer errors (each stops the output) */
volatile uint32_t g_aud_fifo_err   = 0U;  /* DMA FIFO error flags (counted only) */
volatile uint32_t g_aud_fs_mhz     = 0U;  /* measured frame rate, milli-hertz, over ~4 s (expect ~32,000,006) */
volatile uint32_t g_aud_forced     = 0U;  /* stops forced by the fade time-out */
volatile uint32_t g_aud_src        = SRH_AUD_SRC_TEST;   /* source of the running (or last) output */

static int16_t  s_sin[257];               /* Q15 sine, 256 steps + the wrap point for interpolation */
static uint32_t s_pat;                    /* pattern being played (0 = none yet) */
static uint32_t s_phase;
static uint32_t s_frame;                  /* frames since the pattern started */
static double   s_sweep_step;             /* sweep: phase step per frame */
static uint32_t s_side;                   /* pattern 4: 0 left, 1 right */
static uint32_t s_flip;                   /* pattern 4: switch sides at the next zero crossing */
static int32_t  s_gain;                   /* fade gain, Q15 x amp */
volatile uint32_t g_aud_pins = 0U;
static uint32_t s_quiet_t0;               /* last tick at which the output was not muted */
static volatile uint32_t s_stop_req;
static volatile uint32_t s_zero_halves;   /* halves written as pure silence since the stop fade ended */
static volatile uint32_t s_t_first, s_t_last, s_n_first, s_n_last;
static uint32_t s_stop_t0;

#define STEP_HZ(f) ((uint32_t)(((double)(f) * 4294967296.0) / (double)SRH_AUD_FS))

static int32_t aud_sin(uint32_t ph)
{
  const uint32_t i  = ph >> 24;
  const int32_t  fr = (int32_t)((ph >> 8) & 0xFFFFU);
  const int32_t  a  = s_sin[i];
  return a + (((s_sin[i + 1U] - a) * fr) >> 16);
}

static void aud_pattern_begin(uint32_t pat)
{
  s_pat   = pat;
  s_phase = 0U;
  s_frame = 0U;
  s_side  = 0U;
  s_flip  = 0U;
  s_sweep_step = (100.0 * 4294967296.0) / (double)SRH_AUD_FS;
}

/* One half-ring of the test pattern. Runs in the DMA handler. Returns 1 if the whole half is silence after a stop. */
static uint32_t aud_fill(uint32_t *dst)
{
  uint32_t amp = g_aud_amp;
  if (amp > SRH_AUD_TEST_AMP_MAX) { amp = SRH_AUD_TEST_AMP_MAX; }
  const uint32_t want = g_aud_test;
  const uint32_t stop = s_stop_req;
  if ((s_gain == 0) && (want != s_pat) && (stop == 0U)) { aud_pattern_begin(want); }
  const int32_t tgt  = ((stop != 0U) || (want != s_pat)) ? 0 : (int32_t)amp;
  const uint32_t silent = ((stop != 0U) && (s_gain == 0)) ? 1U : 0U;   /* this whole half is silence */
  int32_t rstep = (int32_t)(amp / AUD_RAMP_FRAMES);
  if (rstep < 1) { rstep = 1; }

  for (uint32_t i = 0U; i < SRH_AUD_HALF_FRAMES; i++)
  {
    if (s_gain < tgt)      { s_gain += rstep; if (s_gain > tgt) { s_gain = tgt; } }
    else if (s_gain > tgt) { s_gain -= rstep; if (s_gain < tgt) { s_gain = tgt; } }

    uint32_t step;
    switch (s_pat)
    {
      case 4U:  step = STEP_HZ(440); break;
      case 5U:
        step = (uint32_t)s_sweep_step;
        s_sweep_step *= 1.0000171174;            /* 80^(1 / (8 s x 32000)): 100 Hz -> 8 kHz in 8 s */
        if (s_sweep_step > ((8000.0 * 4294967296.0) / (double)SRH_AUD_FS))
        {
          s_sweep_step = (100.0 * 4294967296.0) / (double)SRH_AUD_FS;
        }
        break;
      case 6U:  step = 0U; break;
      default:  step = STEP_HZ(1000); break;
    }
    const uint32_t prev = s_phase;
    s_phase += step;
    int32_t smp = (s_pat == 6U) ? 0 : ((s_gain * aud_sin(s_phase)) >> 15);

    int32_t l = smp, r = smp;
    if (s_pat == 1U) { r = 0; }
    else if (s_pat == 2U) { l = 0; }
    else if (s_pat == 4U)
    {
      if ((s_frame % SRH_AUD_FS) == 0U && s_frame != 0U) { s_flip = 1U; }
      if ((s_flip != 0U) && (s_phase < prev)) { s_side ^= 1U; s_flip = 0U; }   /* wrap = zero crossing: no click */
      if (s_side == 0U) { r = 0; } else { l = 0; }
    }
    dst[i] = (uint32_t)(uint16_t)(int16_t)l | ((uint32_t)(uint16_t)(int16_t)r << 16);
    s_frame++;
  }
  return silent;
}

void SrhAudio_DmaIrq(void)
{
  const uint32_t t0 = DWT->CYCCNT;
  const uint32_t f  = DMA1->LISR & (DMA_LISR_FEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_TEIF0 | DMA_LISR_HTIF0 |
                                    DMA_LISR_TCIF0);
  DMA1->LIFCR = f;                      /* the clear bits sit at the same positions as the flags */
  if ((f & (DMA_LISR_TEIF0 | DMA_LISR_DMEIF0)) != 0U)
  {
    g_aud_dma_err++;
    SrhAudio_FaultStop();
    return;
  }
  if ((f & DMA_LISR_FEIF0) != 0U) { g_aud_fifo_err++; }
  if ((f & (DMA_LISR_HTIF0 | DMA_LISR_TCIF0)) == 0U) { return; }
  if ((DMA1_Stream0->CR & DMA_SxCR_EN) == 0U) { return; }   /* the TC that a software disable raises */

  const uint32_t pos = AUD_RING_SMP - DMA1_Stream0->NDTR;   /* samples handed to the SPI this lap */
  const uint32_t in2 = (pos >= AUD_HALF_SMP) ? 1U : 0U;
  const uint32_t lat = (in2 != 0U) ? (pos - AUD_HALF_SMP) : pos;
  if ((lat / 2U) > g_aud_lat_max) { g_aud_lat_max = lat / 2U; }
  if (((f & (DMA_LISR_HTIF0 | DMA_LISR_TCIF0)) == (DMA_LISR_HTIF0 | DMA_LISR_TCIF0)) || (lat >= AUD_LATE_SMP))
  {
    g_aud_late++;
  }
  uint32_t *const dst = (in2 != 0U) ? &s_ring[0] : &s_ring[SRH_AUD_HALF_FRAMES];
  const uint32_t silent = (g_aud_src == SRH_AUD_SRC_SND) ? SrhSnd_Mix(dst, s_stop_req) : aud_fill(dst);
  if (silent != 0U) { s_zero_halves++; }

  if ((SPI2->SR & SPI_SR_UDR) != 0U) { g_aud_udr++; SPI2->IFCR = SPI_IFCR_UDRC; }
  const uint32_t n = g_aud_irqs + 1U;
  g_aud_irqs = n;
  if (s_n_first == 0U) { s_n_first = n; s_t_first = t0; }
  s_n_last = n;
  s_t_last = t0;
  const uint32_t c = DWT->CYCCNT - t0;
  if (c > g_aud_cyc_max) { g_aud_cyc_max = c; }
}

static int aud_pll3_start(void)
{
  if ((RCC->CR & RCC_CR_PLL3ON) != 0U)
  {
    RCC->CR &= ~RCC_CR_PLL3ON;
    for (uint32_t g = 0U; g < 1000000U; g++) { if ((RCC->CR & RCC_CR_PLL3RDY) == 0U) { break; } }
  }
  MODIFY_REG(RCC->PLLCKSELR, RCC_PLLCKSELR_DIVM3, AUD_PLL3_M << RCC_PLLCKSELR_DIVM3_Pos);
  RCC->PLL3DIVR = ((AUD_PLL3_N - 1U) << RCC_PLL3DIVR_N3_Pos) | ((AUD_PLL3_P - 1U) << RCC_PLL3DIVR_P3_Pos) |
                  (1U << RCC_PLL3DIVR_Q3_Pos) | (1U << RCC_PLL3DIVR_R3_Pos);
  RCC->PLLCFGR &= ~RCC_PLLCFGR_PLL3FRACEN;
  RCC->PLL3FRACR = AUD_PLL3_FRAC << RCC_PLL3FRACR_FRACN3_Pos;
  MODIFY_REG(RCC->PLLCFGR,
             RCC_PLLCFGR_PLL3RGE | RCC_PLLCFGR_PLL3VCOSEL | RCC_PLLCFGR_DIVP3EN | RCC_PLLCFGR_DIVQ3EN |
             RCC_PLLCFGR_DIVR3EN,
             (3U << RCC_PLLCFGR_PLL3RGE_Pos) | RCC_PLLCFGR_DIVP3EN);   /* 8-16 MHz in, wide VCO, P output only */
  RCC->PLLCFGR |= RCC_PLLCFGR_PLL3FRACEN;   /* 0 -> 1 latches FRACN3 into the modulator (RM0468 8.7) */
  RCC->CR |= RCC_CR_PLL3ON;
  for (uint32_t g = 0U; g < 1000000U; g++) { if ((RCC->CR & RCC_CR_PLL3RDY) != 0U) { return 0; } }
  return 1;
}

void SrhAudio_Init(void)
{
  GPIO_InitTypeDef gi = {0};

  /* Q15 sine table by rotation (no libm): cos / sin of 2 pi / 256 */
  {
    const double c = 0.99969881869620425, s = 0.024541228522912288;
    double x = 1.0, y = 0.0;
    for (uint32_t i = 0U; i <= 256U; i++)
    {
      const double v = 32767.0 * y;
      s_sin[i] = (int16_t)((v >= 0.0) ? (v + 0.5) : (v - 0.5));
      const double nx = (x * c) - (y * s);
      y = (x * s) + (y * c);
      x = nx;
    }
    s_sin[0] = 0; s_sin[64] = 32767; s_sin[128] = 0; s_sin[192] = -32767; s_sin[256] = 0;
  }

  if (aud_pll3_start() != 0)
  {
    g_aud_init = 2U;   /* no kernel clock: leave the pins analog, the amps stay in standby */
    return;
  }
  MODIFY_REG(RCC->D2CCIP1R, RCC_D2CCIP1R_SPI123SEL, 2U << RCC_D2CCIP1R_SPI123SEL_Pos);   /* pll3_p */

  __HAL_RCC_SPI2_CLK_ENABLE();
  __HAL_RCC_SPI2_FORCE_RESET();
  __HAL_RCC_SPI2_RELEASE_RESET();
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configured while the pins are still analog (order of RM0468 55.9.6), so the clocks hold their idle levels from the
   * moment the pins switch over.
   */
  SPI2->CR1     = 0U;
  SPI2->I2SCFGR = SPI_I2SCFGR_I2SMOD;
  SPI2->I2SCFGR = SPI_I2SCFGR_I2SMOD |
                  (2U << SPI_I2SCFGR_I2SCFG_Pos) |          /* master transmit */
                  (0U << SPI_I2SCFGR_I2SSTD_Pos) |          /* Philips I2S */
                  (0U << SPI_I2SCFGR_DATLEN_Pos) |          /* 16-bit data; CHLEN = 0: 16-bit channels */
                  (AUD_I2SDIV << SPI_I2SCFGR_I2SDIV_Pos);   /* ODD = 0, MCKOE = 0, CKPOL = 0, WSINV = 0 */
  SPI2->CFG2    = SPI_CFG2_AFCNTR;
  SPI2->CFG1    = (SPI2->CFG1 & ~(SPI_CFG1_FTHLV | SPI_CFG1_RXDMAEN)) | SPI_CFG1_TXDMAEN;   /* FTHLV 0 = 1 sample */

  GPIOB->BSRR  = GPIO_PIN_12 | ((uint32_t)(GPIO_PIN_13 | GPIO_PIN_15) << 16);   /* idle levels for aud_pins(0) */
  gi.Pin       = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_15;   /* WS, CK, SD */
  gi.Mode      = GPIO_MODE_AF_PP;
  gi.Pull      = GPIO_NOPULL;
  gi.Speed     = GPIO_SPEED_FREQ_LOW;                       /* 1.024 MHz BCLK: slow edges, less EMI */
  gi.Alternate = GPIO_AF5_SPI2;
  HAL_GPIO_Init(GPIOB, &gi);
  g_aud_pins = 1U;

  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, AUD_IRQ_PRIO, 0U);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  g_aud_init = 1U;
}

static void aud_pins(uint32_t on)
{
  if (on == g_aud_pins) { return; }
  const uint32_t pm = __get_PRIMASK();
  __disable_irq();                               /* MODER is shared with the other port B pins */
  MODIFY_REG(GPIOB->MODER, AUD_MODER_MASK, (on != 0U) ? AUD_MODER_AF : AUD_MODER_OUT);
  __set_PRIMASK(pm);
  g_aud_pins = on;
}

static void aud_gate(void)
{
  const uint32_t now = HAL_GetTick();
  if (g_aud_amp_off != 0U) { aud_pins(0U); return; }
  if (g_aud_state == 2U) { return; }             /* fading out: a muted output stays off the pins */
  if ((g_aud_state == 1U) && (g_aud_src == SRH_AUD_SRC_SND) && (SrhSnd_GainIdle() != 0U))
  {
    if ((now - s_quiet_t0) >= AUD_QUIET_MS) { aud_pins(0U); }
    return;
  }
  s_quiet_t0 = now;
  aud_pins(1U);
}

static void aud_start(uint32_t src)
{
  DMA_Stream_TypeDef *const st = DMA1_Stream0;

  for (uint32_t i = 0U; i < AUD_RING_FRAMES; i++) { s_ring[i] = 0U; }   /* SRAM4: non-cacheable, plain stores */
  g_aud_src = src;
  s_pat = 0U;
  s_gain = 0;
  s_stop_req = 0U;
  s_zero_halves = 0U;
  s_n_first = 0U;

  st->CR = 0U;
  for (uint32_t g = 0U; g < 100000U; g++) { if ((st->CR & DMA_SxCR_EN) == 0U) { break; } }
  DMA1->LIFCR = DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTCIF0;
  DMAMUX1_Channel0->CCR = AUD_DMAREQ_SPI2_TX;     /* no sync, no event (SE = 0, SPOL = 00: ES0491 2.6.4) */
  st->PAR  = (uint32_t)&SPI2->TXDR;
  st->M0AR = (uint32_t)s_ring;
  st->NDTR = AUD_RING_SMP;
  st->FCR  = DMA_SxFCR_DMDIS | DMA_SxFCR_FTH;      /* FIFO mode, threshold full (4 words) */
  st->CR   = DMA_SxCR_DIR_0 | DMA_SxCR_CIRC | DMA_SxCR_MINC | DMA_SxCR_PSIZE_0 | DMA_SxCR_MSIZE_1 |
             DMA_SxCR_PL | DMA_SxCR_HTIE | DMA_SxCR_TCIE | DMA_SxCR_TEIE;
  NVIC_ClearPendingIRQ(DMA1_Stream0_IRQn);
  st->CR  |= DMA_SxCR_EN;

  SPI2->IFCR = SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_UDRC | SPI_IFCR_OVRC | SPI_IFCR_CRCEC | SPI_IFCR_TIFREC |
               SPI_IFCR_MODFC | SPI_IFCR_SUSPC;   /* the defined clear bits only */
  SPI2->CR1  = SPI_CR1_SPE;                       /* the DMA starts filling the TxFIFO */
  for (uint32_t g = 0U; g < 100000U; g++) { if ((SPI2->SR & SPI_SR_TXP) == 0U) { break; } }   /* FIFO full */
  SPI2->CR1  = SPI_CR1_SPE | SPI_CR1_CSTART;      /* CK starts 4 edges before the first WS fall (RM0468 55.9.7) */
  g_aud_state = 1U;
  g_aud_starts++;
}

void SrhAudio_Stop(void)
{
  if (g_aud_state == 0U) { return; }
  if ((SPI2->CR1 & SPI_CR1_CSTART) != 0U)
  {
    SPI2->CR1 |= SPI_CR1_CSUSP;                   /* finish the stereo frame, then CK and WS go idle together */
    for (uint32_t g = 0U; g < 200000U; g++) { if ((SPI2->CR1 & SPI_CR1_CSTART) == 0U) { break; } }
  }
  DMA1_Stream0->CR &= ~DMA_SxCR_EN;
  for (uint32_t g = 0U; g < 100000U; g++) { if ((DMA1_Stream0->CR & DMA_SxCR_EN) == 0U) { break; } }
  SPI2->CR1 = 0U;                                 /* SPE = 0: FIFOs flushed */
  DMA1->LIFCR = DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CTEIF0 | DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTCIF0;
  NVIC_ClearPendingIRQ(DMA1_Stream0_IRQn);
  g_aud_state = 0U;
}

void SrhAudio_FaultStop(void)
{
  SrhSnd_FaultStop();
  if ((RCC->APB1LENR & RCC_APB1LENR_SPI2EN) == 0U) { return; }
  SPI2->CR1 = 0U;           /* SPE = 0: CK and WS stop together at once and go to their AFCNTR idle levels */
  DMA1_Stream0->CR = 0U;
  g_aud_state = 0U;
}

void SrhAudio_Start(uint32_t src)
{
  if (g_aud_init != 1U) { return; }
  aud_gate();                                    /* pins first: a forced-silent run must not reach the amps */
  if (g_aud_state == 0U) { aud_start(src); }
  else if ((g_aud_state == 2U) && (g_aud_src == src)) { s_stop_req = 0U; g_aud_state = 1U; }   /* resume a fade-out */
}

void SrhAudio_RequestStop(void)
{
  if (g_aud_state != 1U) { return; }
  s_zero_halves = 0U;
  s_stop_req = 1U;
  s_stop_t0 = HAL_GetTick();
  g_aud_state = 2U;
}

void SrhAudio_Poll(void)
{
  const uint32_t cmd = g_aud_cmd;
  if (cmd != 0U)
  {
    g_aud_cmd = 0U;
    if (cmd == 1U) { SrhAudio_Start(SRH_AUD_SRC_TEST); }
    else if (cmd == 2U) { SrhAudio_RequestStop(); }
  }

  if (g_aud_init == 1U) { aud_gate(); }

  /* Stop only once BOTH halves hold silence: the last frame on the wire is then 0 and the amps fall quiet into
   * standby without a click. */
  if (g_aud_state == 2U)
  {
    if (s_zero_halves >= 2U) { SrhAudio_Stop(); }
    else if ((HAL_GetTick() - s_stop_t0) > AUD_STOP_TIMEOUT) { g_aud_forced++; SrhAudio_Stop(); }
  }

  /* Frame rate from handler timestamps over ~4 s (CYCCNT wraps at 7.8 s at 550 MHz). */
  if (g_aud_state != 0U)
  {
    const uint32_t pm = __get_PRIMASK();
    __disable_irq();
    const uint32_t nf = s_n_first, nl = s_n_last, tf = s_t_first, tl = s_t_last;
    __set_PRIMASK(pm);
    const uint32_t dt = tl - tf;
    if ((nf != 0U) && (dt >= (4U * SystemCoreClock)))
    {
      g_aud_fs_mhz = (uint32_t)((((uint64_t)(nl - nf) * SRH_AUD_HALF_FRAMES * 1000ULL) *
                                 (uint64_t)SystemCoreClock) / (uint64_t)dt);
      s_n_first = 0U;   /* the handler starts the next window */
    }
  }
}
