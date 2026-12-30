/* Cyclone Console - ADC inputs.
 *   PC4   = ADC1_INP4   battery through 100k / 220k (x 0.6875)
 *   PC3_C = ADC3_INP1   volume knob
 *   ADC3_INP17          MCU temperature sensor (channel 17 on this part, not 18 as on most H7) */
#include "stm32h7xx_hal.h"
#include "srh_analog.h"
#include "srh_batt.h"
#include "srh_snd.h"
#include "srh_vol.h"

/* Colour thresholds of the readout (the same numbers are in srh_hud.c). Switching off is srh_batt.c's job. */
#define VBAT_LOW_MV        3500U
#define VBAT_LOW_CLEAR_MV  3600U
#define VBAT_CRIT_MV       3300U
#define VBAT_CRIT_CLEAR_MV 3400U
#define TJ_WARN_C          85
#define TJ_WARN_CLEAR_C    80
#define TJ_CRIT_C          105
#define TJ_CRIT_CLEAR_C    100

/* Factory calibration of the temperature sensor: 12-bit codes at 30 C and 130 C */
#define TS_CAL1      (*(volatile uint16_t *)0x1FF1E820U)
#define TS_CAL2      (*(volatile uint16_t *)0x1FF1E840U)
#define TS_CAL1_TEMP 30
#define TS_CAL2_TEMP 130

volatile uint32_t g_vbat_mv      = 0;
volatile uint32_t g_vbat_filt_mv = 0;
volatile uint32_t g_vbat_low     = 0;
volatile uint32_t g_vbat_crit    = 0;
volatile uint32_t g_vol_raw      = 0;
/* separate, so that one failing ADC does not take the other reading with it */
volatile uint32_t g_vbat_err     = 0;
volatile uint32_t g_vol_err      = 0;
volatile int32_t  g_tj_c         = 0;
volatile int32_t  g_tj_max       = -128;
volatile int32_t  g_tj_filt_c    = 0;
volatile uint32_t g_tj_warn      = 0;
volatile uint32_t g_tj_crit      = 0;
static int32_t    s_tj_filt_dc   = 0;   /* tenths of a degree: whole degrees would lose the filter's small steps */

static int adc_enable(ADC_TypeDef *a)
{
  a->CR &= ~ADC_CR_DEEPPWD;
  a->CR |= ADC_CR_ADVREGEN;
  for (volatile uint32_t d = 0; d < 20000U; d++) { __NOP(); }   /* regulator start-up, > 10 us */
  a->CR &= ~ADC_CR_ADCALDIF;                /* single-ended */
  a->CR |= ADC_CR_ADCALLIN | ADC_CR_ADCAL;
  for (uint32_t g = 0; g < 2000000U; g++) { if (!(a->CR & ADC_CR_ADCAL)) break; }
  if (a->CR & ADC_CR_ADCAL) { return 1; }
  for (volatile uint32_t d = 0; d < 2000U; d++) { __NOP(); }    /* required gap before ADEN */
  a->ISR = ADC_ISR_ADRDY;
  a->CR |= ADC_CR_ADEN;
  for (uint32_t g = 0; g < 2000000U; g++) { if (a->ISR & ADC_ISR_ADRDY) break; }
  if (!(a->ISR & ADC_ISR_ADRDY)) { return 2; }
  return 0;
}

void SrhAnalog_Init(void)
{
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIOC->MODER |=  (3UL << (4U * 2U));      /* PC4 analog */
  GPIOC->PUPDR &= ~(3UL << (4U * 2U));

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  SYSCFG->PMCR |= SYSCFG_PMCR_PC3SO;        /* PC3_C straight to ADC3 */

  /* 64 MHz HSI as kernel clock, / 4 = 16 MHz: independent of the CPU clock */
  RCC->CR |= RCC_CR_HSION;
  for (uint32_t g = 0; g < 100000U; g++) { if (RCC->CR & RCC_CR_HSIRDY) break; }
  RCC->D3CCIPR = (RCC->D3CCIPR & ~RCC_D3CCIPR_ADCSEL) | (2UL << RCC_D3CCIPR_ADCSEL_Pos);

  __HAL_RCC_ADC12_CLK_ENABLE();
  __HAL_RCC_ADC3_CLK_ENABLE();
  ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~ADC_CCR_PRESC) | (2UL << ADC_CCR_PRESC_Pos);
  ADC3_COMMON->CCR  = (ADC3_COMMON->CCR  & ~ADC_CCR_PRESC) | (2UL << ADC_CCR_PRESC_Pos);

  int e1 = adc_enable(ADC1);
  g_vbat_err = (uint32_t)e1;
  if (e1 == 0)
  {
    ADC1->PCSEL_RES0 |= (1UL << 4);           /* channel 4 */
    ADC1->SMPR1  = (7UL << (3U * 4U));        /* longest sampling: 69k source */
    ADC1->SQR1   = (4UL << ADC_SQR1_SQ1_Pos);
  }

  int e3 = adc_enable(ADC3);
  g_vol_err = (uint32_t)e3;
  if (e3 == 0)
  {
    ADC3->SMPR1  = (7UL << (3U * 1U));
    ADC3->SQR1   = (1UL << ADC_SQR1_SQ1_Pos);
    ADC3_COMMON->CCR |= ADC_CCR_TSEN;         /* temperature sensor on, then its start-up time */
    for (volatile uint32_t d = 0; d < 40000U; d++) { __NOP(); }
    ADC3->SMPR2 |= (7UL << (3U * (17U - 10U)));
  }
}

static uint32_t adc_convert(ADC_TypeDef *a, volatile uint32_t *err)
{
  a->ISR = ADC_ISR_EOC;
  a->CR |= ADC_CR_ADSTART;
  for (uint32_t g = 0; g < 4000000U; g++) { if (a->ISR & ADC_ISR_EOC) break; }
  if (!(a->ISR & ADC_ISR_EOC)) { *err = 3U; return 0U; }
  return a->DR & 0xFFFFU;
}

/* Volume knob: a conversion takes ~51 us, so it is started here and collected on a later pass. */
static uint32_t s_vol_busy = 0U, s_vol_t0 = 0U;

static void volume_take(void)
{
  for (uint32_t g = 0U; g < 200000U; g++) { if (ADC3->ISR & ADC_ISR_EOC) { break; } }
  s_vol_busy = 0U;
  if (!(ADC3->ISR & ADC_ISR_EOC)) { g_vol_err = 3U; return; }
  g_vol_raw = ADC3->DR & 0xFFFFU;
  SrhSnd_SetKnob(SrhVol_Sample(g_vol_raw, HAL_GetTick()));
}

void SrhAnalog_PollVolume(void)
{
  if (g_vol_err != 0U) { SrhSnd_SetKnob(SRH_SND_VOL_DEF); return; }   /* no knob: the normal level, not silence */
  const uint32_t now = HAL_GetTick();
  if (s_vol_busy != 0U)
  {
    if ((ADC3->ISR & ADC_ISR_EOC) != 0U) { volume_take(); }
    else { if ((now - s_vol_t0) > 5U) { s_vol_busy = 0U; g_vol_err = 3U; } return; }
  }
  if ((now - s_vol_t0) >= 8U)
  {
    ADC3->ISR = ADC_ISR_EOC;
    ADC3->CR |= ADC_CR_ADSTART;
    s_vol_t0 = now;
    s_vol_busy = 1U;
  }
}

static void sample_battery(void)
{
  if (g_vbat_err == 0U)
  {
    uint32_t raw = adc_convert(ADC1, &g_vbat_err);
    g_vbat_mv  = (uint32_t)(((uint64_t)raw * 3300ULL * 320ULL) / (65535ULL * 220ULL));

    /* smoothed, because the voltage sags under load; the first sample seeds the filter */
    if (g_vbat_filt_mv == 0U) { g_vbat_filt_mv = g_vbat_mv; }
    else { g_vbat_filt_mv = ((g_vbat_filt_mv * 7U) + g_vbat_mv) / 8U; }

    if (g_vbat_low)  { if (g_vbat_filt_mv > VBAT_LOW_CLEAR_MV)  g_vbat_low  = 0U; }
    else             { if (g_vbat_filt_mv < VBAT_LOW_MV)        g_vbat_low  = 1U; }
    if (g_vbat_crit) { if (g_vbat_filt_mv > VBAT_CRIT_CLEAR_MV) g_vbat_crit = 0U; }
    else             { if (g_vbat_filt_mv < VBAT_CRIT_MV)       g_vbat_crit = 1U; }
  }
  SrhBatt_Sample(g_vbat_mv, g_vbat_filt_mv, (g_vbat_err == 0U) ? 1U : 0U, HAL_GetTick());
}

/* ADC3 is shared with the knob: a running conversion is collected first, and the channel is set back at the end. */
static void sample_temperature(void)
{
  if (g_vol_err != 0U) { return; }
  if (s_vol_busy != 0U) { volume_take(); }
  ADC3->SQR1 = (17UL << ADC_SQR1_SQ1_Pos);
  uint32_t terr = 0U;
  uint32_t traw = adc_convert(ADC3, &terr);
  ADC3->SQR1 = (1UL << ADC_SQR1_SQ1_Pos);
  const int32_t c1 = (int32_t)TS_CAL1;
  const int32_t c2 = (int32_t)TS_CAL2;
  if ((terr != 0U) || (c2 == c1)) { return; }

  g_tj_c = (((int32_t)traw - c1) * (TS_CAL2_TEMP - TS_CAL1_TEMP)) / (c2 - c1)
         + TS_CAL1_TEMP;
  if (g_tj_c > g_tj_max) { g_tj_max = g_tj_c; }
  if (s_tj_filt_dc == 0) { s_tj_filt_dc = g_tj_c * 10; }
  else { s_tj_filt_dc = ((s_tj_filt_dc * 7) + (g_tj_c * 10)) / 8; }
  g_tj_filt_c = s_tj_filt_dc / 10;

  if (g_tj_warn) { if (g_tj_filt_c < TJ_WARN_CLEAR_C) g_tj_warn = 0U; }
  else           { if (g_tj_filt_c > TJ_WARN_C)       g_tj_warn = 1U; }
  if (g_tj_crit) { if (g_tj_filt_c < TJ_CRIT_CLEAR_C) g_tj_crit = 0U; }
  else           { if (g_tj_filt_c > TJ_CRIT_C)       g_tj_crit = 1U; }
}

void SrhAnalog_Poll(void)
{
  static uint32_t s_analog_t0 = 0U;
  if ((HAL_GetTick() - s_analog_t0) < 1000U) { return; }
  s_analog_t0 = HAL_GetTick();
  sample_battery();
  sample_temperature();
}
