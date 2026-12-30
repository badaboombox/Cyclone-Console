/* Cyclone Console - power button and switching off.
 *
 * An LTC2954 owns the power switch. PA1 (INT) goes low while the button is pressed; the firmware shuts down in order
 * and pulls PA2 (KILL) low, which opens the switch. A long press cuts the power without the firmware's help. */
#include "stm32h7xx_hal.h"
#include "srh_power.h"
#include "srh_audio.h"
#include "srh_batt.h"
#include "srh_fpga.h"
#include "srh_wdg.h"

#define INT_CONFIRM_MS 10U    /* INT must stay low this long: a shorter pulse is static, not a finger */
#define LOOP_WAIT_MS   100U   /* main loop did not react to a press: the tick switches off by itself */

volatile uint8_t  g_power_off_req = 0;
volatile uint32_t g_power_glitch = 0;
static volatile uint8_t  s_pwr_pending = 0;    /* edge seen, being confirmed */
static volatile uint8_t  s_pwr_lowms   = 0;    /* ms low in a row */
static volatile uint8_t  s_pwr_shutting = 0;   /* the orderly shutdown has begun */
static volatile uint16_t s_pwr_wait_ms  = 0;

volatile uint32_t g_rsr_boot       = 0;
volatile uint32_t g_pwr_trace_boot = 0;

/* Backup register 0 keeps how the last run ended, backup register 1 counts watchdog resets since power-on. */
void SrhPower_RecordBoot(void)
{
  g_rsr_boot = RCC->RSR;
  RCC->RSR |= RCC_RSR_RMVF;
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_RTC_CLK_ENABLE();
  g_pwr_trace_boot = RTC->BKP0R;
  RTC->BKP0R = 0U;
  if ((g_rsr_boot & RCC_RSR_PORRSTF) != 0U)        { RTC->BKP1R = 0U; }
  else if ((g_rsr_boot & RCC_RSR_IWDG1RSTF) != 0U) { RTC->BKP1R = RTC->BKP1R + 1U; }
  g_wdg_resets = RTC->BKP1R;
}

void SrhPower_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);   /* before the pin turns into an output: low = power off */
  GPIO_InitStruct.Pin   = GPIO_PIN_2;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);

  GPIO_InitStruct.Pin  = GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(EXTI1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);
}

/* Only starts the check; the tick confirms the press. */
void SrhPower_ButtonEdge(void)
{
  s_pwr_lowms   = 0U;
  s_pwr_pending = 1U;
}

void SrhPower_Tick1ms(void)
{
  if (g_power_off_req && !s_pwr_shutting)
  {
    s_pwr_wait_ms = (uint16_t)(s_pwr_wait_ms + 1U);
    if (s_pwr_wait_ms >= LOOP_WAIT_MS)
    {
      RTC->BKP0R = SRH_PWR_TRACE_TICK;
      SrhAudio_FaultStop();
      __DSB();
      GPIOA->BSRR = (uint32_t)GPIO_PIN_2 << 16U;   /* KILL low */
      for (;;) { }
    }
  }
  if (!s_pwr_pending) return;
  if ((GPIOA->IDR & GPIO_PIN_1) == 0U)
  {
    s_pwr_lowms = (uint8_t)(s_pwr_lowms + 1U);
    if (s_pwr_lowms >= INT_CONFIRM_MS)
    {
      s_pwr_pending   = 0U;
      g_power_off_req = 1U;
    }
  }
  else
  {
    s_pwr_pending = 0U;
    g_power_glitch++;
  }
}

static void shutdown(uint32_t trace)
{
  s_pwr_shutting = 1U;
  SrhAudio_Stop();                    /* first, so the amps are in standby when the supply drops */
  *FPGA_REG_CTRL_ADDR = 0x0000U;      /* panel off */
  HAL_Delay(20);
  RTC->BKP0R = trace;
  __DSB();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);   /* KILL low */
  while (1) { }
}

void SrhPower_Poll(void)
{
  if (g_power_off_req) shutdown(SRH_PWR_TRACE_KILL);
  if (SrhBatt_PowerOffDue(HAL_GetTick()) != 0U) shutdown(SRH_PWR_TRACE_BATT);
}
