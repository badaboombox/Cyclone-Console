/* Cyclone Console - vblank wait, frame pacing and the frame-rate counter. */
#include "stm32h7xx_hal.h"
#include "srh_frame.h"
#include "srh_fpga.h"

#define VBLANK_WAIT_CYC 22000000U   /* 40 ms at 550 MHz: only a missing vblank ends a wait this way */
#define REFRESH_X100    6343U       /* panel refresh: 66.67 MHz / 7 / (525 x 286) = 63.43 Hz */

volatile uint32_t g_vblank_count = 0;
volatile uint32_t g_fps_x100     = 0;
volatile uint32_t g_die_temp     = 0;

void SrhFrame_VblankIrq(void) { g_vblank_count++; }

/* 3D frames shown per 64 vblanks */
void SrhFrame_MeasureFps(void)
{
  static uint32_t fps_last_vb = 0;
  static uint16_t fps_last_sc = 0;
  const uint32_t win = g_vblank_count - fps_last_vb;
  if (win >= 64U)
  {
    const uint16_t sc = (uint16_t)(*FPGA_STATUS_SWAPS_ADDR & 0x00FFU);
    const uint16_t d  = (uint16_t)((sc - fps_last_sc) & 0x00FFU);
    g_fps_x100  = ((uint32_t)d * REFRESH_X100) / win;
    fps_last_vb += win;
    fps_last_sc = sc;
    g_die_temp  = *FPGA_STATUS_DIETEMP_ADDR;
  }
}

void SrhFrame_WaitVblank(void)
{
  const uint32_t seen = g_vblank_count;
  const uint32_t c0 = DWT->CYCCNT;
  while ((g_vblank_count == seen) && ((DWT->CYCCNT - c0) < VBLANK_WAIT_CYC)) { }
}

/* Without pacing the MCU would run several frames ahead of the screen and add their delay to every button press.
 * Frames in flight = frames handed over minus buffer swaps counted by the FPGA. */
volatile uint32_t g_pace_max      = 1U;   /* 0xFF = no limit */
volatile uint32_t g_pace_inflight = 0U;
volatile uint32_t g_pace_waits    = 0U;
volatile uint32_t g_pace_to       = 0U;
volatile uint32_t g_swaptag       = 0U;
volatile uint32_t g_swaptag2      = 0U;
static uint32_t s_pace_issued  = 0U;
static uint32_t s_pace_retired = 0U;
static uint32_t s_pace_off     = 0U;      /* correction when the two counts disagree */
static uint8_t  s_pace_last    = 0U;
static uint8_t  s_pace_init    = 0U;

void SrhFrame_Pace(void)
{
  uint32_t pace_v0 = g_vblank_count;
  uint32_t pace_r0 = s_pace_retired;
  for (;;)
  {
    const uint8_t s = (uint8_t)(*FPGA_STATUS_SWAPS_ADDR & 0x00FFU);
    if (s_pace_init == 0U) { s_pace_last = s; s_pace_init = 1U; }
    s_pace_retired += (uint8_t)(s - s_pace_last);
    s_pace_last = s;
    int32_t inflight = (int32_t)(s_pace_issued - s_pace_retired - s_pace_off);
    if (inflight < 0)
    {
      s_pace_off = s_pace_issued - s_pace_retired;
      inflight = 0;
    }
    g_pace_inflight = (uint32_t)inflight;
    if ((g_pace_max == 0xFFU) || (inflight <= (int32_t)g_pace_max)) break;
    /* give up only after 32 vblanks without a single swap */
    if (s_pace_retired != pace_r0) { pace_r0 = s_pace_retired; pace_v0 = g_vblank_count; }
    if ((g_vblank_count - pace_v0) >= 32U)
    {
      s_pace_off = s_pace_issued - s_pace_retired - g_pace_max;
      g_pace_to++;
      break;
    }
    SrhFrame_WaitVblank();
    g_pace_waits++;
  }
  g_swaptag  = *FPGA_STATUS_SWAPTAG_ADDR;
  g_swaptag2 = *FPGA_STATUS_SWAPTAG2_ADDR;
}

void SrhFrame_Issued(void) { s_pace_issued++; }
