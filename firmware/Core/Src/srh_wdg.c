/* Watchdog (IWDG1). Without it a hang would leave the I2S DMA looping its last 4 ms: a loud buzz until power-off.
 *  - Everything dead: the tick stops feeding, and the MCU resets after SRH_WDG_HW_MS.
 *  - Only the main loop stuck: the tick stops feeding after SRH_WDG_LOOP_MS without a beat. The limit is long because an
 *    SD card read may take seconds.
 * Not covered: a hang before the main loop starts, and a caught fault, which parks on purpose so its record can be read.
 * A reset restarts only the MCU; the FPGA keeps its configuration. Frozen while a debugger halts the core.
 */
#include "stm32h7xx_hal.h"
#include "srh_wdg.h"

#define WDG_KEY_FEED    0xAAAAU
#define WDG_KEY_ACCESS  0x5555U
#define WDG_KEY_START   0xCCCCU
#define WDG_PR_DIV16    2U                          /* LSI / 16 = 2 kHz */
#define WDG_RELOAD      ((2U * SRH_WDG_HW_MS) - 1U)

volatile uint32_t g_wdg_on     = 0U;
volatile uint32_t g_wdg_resets = 0U;
volatile uint32_t g_wdg_late   = 0U;
volatile uint32_t g_wdg_test   = 0U;

static volatile uint32_t s_beat;

void SrhWdg_Start(void)
{
  DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;
  IWDG1->KR  = WDG_KEY_START;
  IWDG1->KR  = WDG_KEY_ACCESS;
  IWDG1->PR  = WDG_PR_DIV16;
  IWDG1->RLR = WDG_RELOAD;
  const uint32_t t0 = HAL_GetTick();                /* the new values cross into the LSI domain: a few ms */
  while ((IWDG1->SR != 0U) && ((HAL_GetTick() - t0) < 100U)) { }
  IWDG1->KR  = WDG_KEY_FEED;
  s_beat = HAL_GetTick();
  g_wdg_on = 1U;
}

void SrhWdg_Beat(void)
{
  const uint32_t now = HAL_GetTick();
  const uint32_t gap = now - s_beat;
  if ((g_wdg_on != 0U) && (gap > g_wdg_late)) { g_wdg_late = gap; }
  s_beat = now;
}

void SrhWdg_Tick1ms(void)
{
  if ((g_wdg_on != 0U) && ((HAL_GetTick() - s_beat) < SRH_WDG_LOOP_MS)) { IWDG1->KR = WDG_KEY_FEED; }
}

void SrhWdg_Park(void) { IWDG1->KR = WDG_KEY_FEED; }   /* no effect when it is not running */

void SrhWdg_Poll(void)
{
  if (g_wdg_test == 1U) { for (;;) { } }
  if (g_wdg_test == 2U) { __disable_irq(); for (;;) { } }
}
