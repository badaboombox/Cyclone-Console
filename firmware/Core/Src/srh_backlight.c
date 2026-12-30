/* Panel backlight: TPS61165 boost driver (U14), brightness by 25 kHz PWM from TIM3_CH2 on PB5 (CTRL).
 *
 * The chip turns the duty into a DC current: 100 % = 20 mA (10 ohm sense resistor). CTRL low for 2.5 ms shuts it down.
 * Its open-LED protection latches the light off until CTRL is toggled: SrhBacklight_Retoggle holds CTRL low for 5 ms
 * and lets the PWM resume. The timer keeps running while a debugger halts the core, so the light stays on.
 *
 * Debugger: g_bl_pm = brightness in per mille, g_bl_cmd = 1 re-toggles.
 */
#include "stm32h7xx_hal.h"
#include "srh_backlight.h"
#include <stdint.h>

#define BL_PWM_HZ   25000U
#define BL_HOLD_MS  6U        /* re-toggle: CTRL low for >= 5 ms (1 ms tick granularity); toff is 2.5 ms */
#define BL_OC_PWM1  (6U << TIM_CCMR1_OC2M_Pos)   /* OC2REF high while CNT < CCR2 */
#define BL_OC_LOW   (4U << TIM_CCMR1_OC2M_Pos)   /* forced inactive: CTRL low */

volatile uint32_t g_bl_pm      = SRH_BL_BOOT_PM;
volatile uint32_t g_bl_cmd     = 0U;
volatile uint32_t g_bl_applied = 0xFFFFFFFFU;  /* per mille the timer runs; all ones = not started */
volatile uint32_t g_bl_toggles = 0U;
volatile uint32_t g_bl_state   = 0U;           /* 0 not started, 1 PWM running, 2 CTRL held low (re-toggle) */
volatile uint32_t g_bl_period  = 0U;           /* timer counts per PWM period */

static uint32_t s_hold_t0;

static uint32_t bl_clamp(uint32_t pm)
{
  return (pm > 1000U) ? 1000U : pm;
}

/* CCR2 is preloaded: a new duty starts at the next period boundary, no runt pulse. 1000 -> CCR2 = ARR + 1 = always
 * high (the old flat-HIGH drive); 0 -> always low = shutdown after 2.5 ms. */
static void bl_apply(uint32_t pm)
{
  pm = bl_clamp(pm);
  TIM3->CCR2   = (pm * g_bl_period) / 1000U;
  g_bl_applied = pm;
}

void SrhBacklight_Init(uint32_t pm)
{
  GPIO_InitTypeDef gi = {0};
  uint32_t tclk = HAL_RCC_GetPCLK1Freq();

  /* RM0468 clock tree, TIMPRE = 0 (reset value, never set here): an APB1 prescaler above 1 doubles the timer clock. */
  if ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE1_2) != 0U)
  {
    tclk *= 2U;
  }

  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  TIM3->CR1   = 0U;
  TIM3->PSC   = 0U;
  g_bl_period = tclk / BL_PWM_HZ;                 /* 11000 at 275 MHz: fits the 16-bit counter */
  TIM3->ARR   = g_bl_period - 1U;
  TIM3->CCMR1 = BL_OC_PWM1 | TIM_CCMR1_OC2PE;
  TIM3->CCER  = TIM_CCER_CC2E;                    /* active high */
  g_bl_pm     = bl_clamp(pm);
  bl_apply(g_bl_pm);
  TIM3->EGR   = TIM_EGR_UG;                       /* load the ARR / CCR2 preloads now */
  TIM3->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;

  /* Only now hand PB5 to the running timer: CTRL goes from its pull-down straight to the PWM, never flat high. */
  gi.Pin       = GPIO_PIN_5;
  gi.Mode      = GPIO_MODE_AF_PP;
  gi.Pull      = GPIO_NOPULL;
  gi.Speed     = GPIO_SPEED_FREQ_LOW;
  gi.Alternate = GPIO_AF2_TIM3;                   /* PB5 AF2 = TIM3_CH2 (DS13313 Port B alternate functions) */
  HAL_GPIO_Init(GPIOB, &gi);

  g_bl_state = 1U;
}

void SrhBacklight_Set(uint32_t pm)
{
  g_bl_pm = bl_clamp(pm);
}

/* Steps of ~1.6 x: the eye sees brightness ratios, not differences. */
void SrhBacklight_Nudge(int32_t dir)
{
  static const uint16_t k_pm[7] = { SRH_BL_MIN_PM, 80U, 120U, 190U, 300U, 470U, SRH_BL_MAX_PM };
  const uint32_t pm = g_bl_pm;
  if (dir > 0)
  {
    for (uint32_t i = 0U; i < 7U; i++) { if (k_pm[i] > pm) { g_bl_pm = k_pm[i]; return; } }
  }
  else
  {
    for (uint32_t i = 7U; i != 0U; i--) { if (k_pm[i - 1U] < pm) { g_bl_pm = k_pm[i - 1U]; return; } }
  }
}

void SrhBacklight_Retoggle(void)
{
  g_bl_cmd = 1U;
}

void SrhBacklight_Poll(void)
{
  uint32_t pm;

  if (g_bl_state == 0U)
  {
    return;
  }
  if (g_bl_state == 2U)
  {
    if ((HAL_GetTick() - s_hold_t0) < BL_HOLD_MS)
    {
      return;
    }
    MODIFY_REG(TIM3->CCMR1, TIM_CCMR1_OC2M, BL_OC_PWM1);   /* CTRL back to the PWM: the chip restarts */
    g_bl_state = 1U;
    g_bl_toggles++;
    return;
  }
  if (g_bl_cmd != 0U)
  {
    uint32_t cmd = g_bl_cmd;
    g_bl_cmd = 0U;
    if (cmd == 1U)
    {
      MODIFY_REG(TIM3->CCMR1, TIM_CCMR1_OC2M, BL_OC_LOW);  /* CTRL low now */
      s_hold_t0  = HAL_GetTick();
      g_bl_state = 2U;
      return;
    }
  }
  pm = g_bl_pm;
  if (pm > 1000U)
  {
    pm = 1000U;
    g_bl_pm = pm;
  }
  if (pm != g_bl_applied)
  {
    bl_apply(pm);
  }
}
