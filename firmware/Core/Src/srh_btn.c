/* Game buttons. Each one shorts its pin to ground and has 100 nF across it; the pull-up is the MCU's own.
 * Sampled every 1 ms from SysTick; a key changes after 4 equal samples in a row.
 *
 * Shortcuts, with Select held: Up / Down = brightness, Left / Right = volume, X = relight the backlight, Y = mute.
 * A key pressed while Select is down never reaches the game. Select itself reaches the game as a short press when it is
 * released without a shortcut. The tick only counts requests; SrhBtn_Poll does the work in the main loop.
 *
 * Nothing is sampled until SETTLE_MS after the pins are set up: before that every key would read as pressed.
 */
#include "srh_btn.h"

#define REPEAT_FIRST_MS  400U
#define REPEAT_MS        120U
#define SEL_TAP_MS       50U      /* longer than one frame at 30 fps */
#define SETTLE_MS        50U      /* ~10 RC times of the pull-up (up to 50 k) and 100 nF */
#define REPEAT_KEYS      (SRH_BTN_UP | SRH_BTN_DOWN | SRH_BTN_LEFT | SRH_BTN_RIGHT)

volatile uint32_t g_btn_raw    = 0U;
volatile uint32_t g_btn_held   = 0U;
volatile uint32_t g_btn_game   = 0U;
volatile uint32_t g_btn_count[SRH_BTN_N];
volatile uint32_t g_btn_acts   = 0U;
volatile uint32_t g_btn_inject = 0U;

static uint32_t s_c0, s_c1;            /* per key: how many samples in a row differ from g_btn_held (2-bit counters) */
static uint32_t s_taken;               /* keys kept from the game until they are released */
static uint32_t s_sel_used;            /* a key went down since Select did: its release is no tap */
static uint32_t s_tap_ms;
static uint32_t s_rep_key, s_rep_ms;
static volatile uint32_t s_req[SRH_BTN_N];   /* shortcuts asked for, by key; written here, read by SrhBtn_Poll */
static volatile uint32_t s_settle = 0U;      /* 0 = pins not set up, > 1 = ms left to settle, 1 = sampling */

/* once per tick: 1 = the pins can be trusted */
static uint32_t btn_settled(void)
{
  if (s_settle > 1U) { s_settle--; return 0U; }
  return s_settle;
}

void SrhBtn_Step(uint32_t raw)
{
  raw = (raw | g_btn_inject) & SRH_BTN_ALL;
  const uint32_t was = g_btn_held;
  const uint32_t d = raw ^ was;
  s_c1 = (s_c1 ^ s_c0) & d;
  s_c0 = ~s_c0 & d;
  const uint32_t flip = d & ~s_c1 & ~s_c0;   /* the counter wrapped: the 4th different sample */
  const uint32_t held = was ^ flip;
  const uint32_t down = held & ~was, up = was & ~held;

  if (down != 0U)
  {
    for (uint32_t k = 0U; k < SRH_BTN_N; k++) { if ((down & (1U << k)) != 0U) { g_btn_count[k]++; } }
  }
  if ((down & SRH_BTN_SELECT) != 0U) { s_sel_used = 0U; }
  if ((held & SRH_BTN_SELECT) != 0U)
  {
    const uint32_t nk = down & ~SRH_BTN_SELECT;
    if (nk != 0U)
    {
      s_taken |= nk;
      s_sel_used = 1U;
      for (uint32_t k = 0U; k < SRH_BTN_N; k++) { if ((nk & (1U << k)) != 0U) { s_req[k]++; } }
      s_rep_key = nk & REPEAT_KEYS;
      s_rep_ms = REPEAT_FIRST_MS;
    }
    else if ((s_rep_key != 0U) && ((held & s_rep_key) == s_rep_key))
    {
      if (--s_rep_ms == 0U)
      {
        for (uint32_t k = 0U; k < SRH_BTN_N; k++) { if ((s_rep_key & (1U << k)) != 0U) { s_req[k]++; } }
        s_rep_ms = REPEAT_MS;
      }
    }
    else { s_rep_key = 0U; }
  }
  else { s_rep_key = 0U; }
  s_taken &= held;

  if (s_tap_ms != 0U) { s_tap_ms--; }
  if (((up & SRH_BTN_SELECT) != 0U) && (s_sel_used == 0U)) { s_tap_ms = SEL_TAP_MS; }

  g_btn_raw = raw;
  g_btn_held = held;
  g_btn_game = (held & ~s_taken & ~SRH_BTN_SELECT) | ((s_tap_ms != 0U) ? SRH_BTN_SELECT : 0U);
}

uint32_t SrhBtn_Game(void)     { return g_btn_game; }
uint16_t SrhBtn_KeyInput(void) { return (uint16_t)(~g_btn_game & 0x3FFU); }
uint16_t SrhBtn_ExtKeyIn(void) { return (uint16_t)(0x7CU | (~(g_btn_game >> 10) & 3U)); }   /* bits 2-6 read 1 */

#ifndef SRH_HOST_TEST
#include "stm32h7xx_hal.h"
#include "srh_backlight.h"
#include "srh_vol.h"

void SrhBtn_Init(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  g.Mode = GPIO_MODE_INPUT;
  g.Pull = GPIO_PULLUP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  /* PA15 and PB3 are JTDI and JTDO after reset. Taking them leaves SWD (PA13 / PA14) alone; JTAG and SWO are gone. */
  g.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_15;
  HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_3;
  HAL_GPIO_Init(GPIOB, &g);
  g.Pin = GPIO_PIN_0;
  HAL_GPIO_Init(GPIOC, &g);
  g.Pin = GPIO_PIN_11;
  HAL_GPIO_Init(GPIOD, &g);
  g.Pin = GPIO_PIN_1;
  HAL_GPIO_Init(GPIOE, &g);
  g.Pin = GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_15;
  HAL_GPIO_Init(GPIOG, &g);
  s_settle = SETTLE_MS + 1U;
}

void SrhBtn_Tick1ms(void)
{
  if (btn_settled() == 0U) { return; }
  const uint32_t a = ~GPIOA->IDR, b = ~GPIOB->IDR, c = ~GPIOC->IDR, d = ~GPIOD->IDR, e = ~GPIOE->IDR, gg = ~GPIOG->IDR;
  SrhBtn_Step((((a >> 4) & 1U) * SRH_BTN_A) | (((a >> 7) & 1U) * SRH_BTN_B) | (((e >> 1) & 1U) * SRH_BTN_SELECT) |
              ((c & 1U) * SRH_BTN_START) | (((gg >> 15) & 1U) * SRH_BTN_RIGHT) | (((gg >> 10) & 1U) * SRH_BTN_LEFT) |
              (((gg >> 9) & 1U) * SRH_BTN_UP) | (((b >> 3) & 1U) * SRH_BTN_DOWN) | (((d >> 11) & 1U) * SRH_BTN_R) |
              (((a >> 15) & 1U) * SRH_BTN_L) | (((a >> 5) & 1U) * SRH_BTN_X) | (((a >> 6) & 1U) * SRH_BTN_Y));
}

void SrhBtn_Poll(void)
{
  static uint32_t s_done[SRH_BTN_N];
  for (uint32_t k = 0U; k < SRH_BTN_N; k++)
  {
    const uint32_t n = s_req[k];
    while (s_done[k] != n)
    {
      s_done[k]++;
      switch (1U << k)
      {
        case SRH_BTN_UP:    SrhBacklight_Nudge(1); break;
        case SRH_BTN_DOWN:  SrhBacklight_Nudge(-1); break;
        case SRH_BTN_X:     SrhBacklight_Retoggle(); break;
        case SRH_BTN_RIGHT: SrhVol_Nudge(1); break;
        case SRH_BTN_LEFT:  SrhVol_Nudge(-1); break;
        case SRH_BTN_Y:     SrhVol_ToggleMute(); break;
        default:            continue;              /* no shortcut on this key */
      }
      g_btn_acts++;
    }
  }
}
#endif /* SRH_HOST_TEST */
