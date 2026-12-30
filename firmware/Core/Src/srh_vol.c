/* Volume knob -> output gain. RV1 on PC3 (ADC3) is read once a frame.
 *   raw -> median of 3 -> smoothing (~60 ms) -> step with hysteresis -> slew
 *
 * Curve: mute at the lower stop, then 0.5 dB steps from -55 dB up to the -25 dB cap, with a dead zone at both ends.
 * Louder is limited to 0.5 dB per 10 ms, so a broken knob (which reads as full) fades in instead of jumping.
 *
 * The knob is off by default (SRH_SND_KNOB = 0): on the first board it reads full whenever it is not being turned, cause
 * unknown. The Select shortcuts set the level instead (SrhVol_Nudge, SrhVol_ToggleMute).
 */
#include "srh_vol.h"
#include "srh_snd.h"

#define P_MUTE    160U
#define P_UNMUTE  200U
#define P_LO      220U    /* centre of step 1 */
#define P_HI      4030U   /* centre of the last step */
#define P_HYST    16U     /* a step is left this far beyond its edge */
#define UP_MS     10U
#define UP_BURST  4U      /* steps one call may make up after a stall */

/* round(32768 x 10^(dB / 20)), dB = -55 .. -25 in 0.5 steps */
static const uint16_t k_gain[SRH_VOL_STEPS] = {
    58U,   62U,   65U,   69U,   73U,   78U,   82U,   87U,   92U,   98U,
   104U,  110U,  116U,  123U,  130U,  138U,  146U,  155U,  164U,  174U,
   184U,  195U,  207U,  219U,  232U,  246U,  260U,  276U,  292U,  309U,
   328U,  347U,  368U,  389U,  413U,  437U,  463U,  490U,  519U,  550U,
   583U,  617U,  654U,  693U,  734U,  777U,  823U,  872U,  924U,  978U,
  1036U, 1098U, 1163U, 1232U, 1305U, 1382U, 1464U, 1550U, 1642U, 1740U,
  1843U };

volatile uint32_t g_vol_pos  = 0U;
volatile uint32_t g_vol_want = 0U;
volatile uint32_t g_vol_step = 0U;

static uint32_t s_h0, s_h1;     /* the two samples before this one */
static uint32_t s_f;            /* filtered position x 16 */
static uint32_t s_want, s_step, s_t;
static uint32_t s_init;

static uint32_t step_at(uint32_t p)
{
  if (p <= P_LO) { return 1U; }
  if (p >= P_HI) { return SRH_VOL_STEPS; }
  return 1U + ((((p - P_LO) * (SRH_VOL_STEPS - 1U)) + ((P_HI - P_LO) / 2U)) / (P_HI - P_LO));
}

/* Volume by buttons. The level lives in g_snd_vol_def. */
static uint32_t s_unmute;            /* the level a mute came from */

static void vol_set(uint32_t q15)
{
  g_snd_vol_def = q15;
  SrhSnd_SetVolume(q15);
}

void SrhVol_Nudge(int32_t dir)
{
  if (g_snd_vol_fixed == 0U) { return; }
  const uint32_t q = (g_snd_vol_def != 0U) ? g_snd_vol_def : s_unmute;
  uint32_t i = 0U;
  while ((i < (SRH_VOL_STEPS - 1U)) && (k_gain[i] < q)) { i++; }
  if (dir > 0) { i = ((i + SRH_VOL_NUDGE) < SRH_VOL_STEPS) ? (i + SRH_VOL_NUDGE) : (SRH_VOL_STEPS - 1U); }
  else         { i = (i > SRH_VOL_NUDGE) ? (i - SRH_VOL_NUDGE) : 0U; }
  vol_set(k_gain[i]);
}

void SrhVol_ToggleMute(void)
{
  if (g_snd_vol_fixed == 0U) { return; }
  if (g_snd_vol_def != 0U) { s_unmute = g_snd_vol_def; vol_set(0U); }
  else                     { vol_set((s_unmute != 0U) ? s_unmute : SRH_SND_VOL_DEF); }
}

uint32_t SrhVol_Sample(uint32_t raw, uint32_t ms)
{
  if (raw > 4095U) { raw = 4095U; }
  if (s_init == 0U) { s_h0 = raw; s_h1 = raw; s_f = raw << 4; s_t = ms; s_init = 1U; }
  const uint32_t lo  = (s_h0 < s_h1) ? s_h0 : s_h1, hi = (s_h0 < s_h1) ? s_h1 : s_h0;
  const uint32_t med = (raw < lo) ? lo : ((raw > hi) ? hi : raw);
  s_h1 = s_h0;
  s_h0 = raw;
  s_f  = (uint32_t)((int32_t)s_f + (((int32_t)(med << 4) - (int32_t)s_f) / 4));
  const uint32_t p = s_f >> 4;

  if (s_want == 0U)     { if (p > P_UNMUTE) { s_want = step_at(p); } }
  else if (p < P_MUTE)  { s_want = 0U; }
  else
  {
    const uint32_t c = P_LO + (((s_want - 1U) * (P_HI - P_LO)) / (SRH_VOL_STEPS - 1U));
    const uint32_t d = (p > c) ? (p - c) : (c - p);
    if (d > (((P_HI - P_LO) / (2U * (SRH_VOL_STEPS - 1U))) + P_HYST)) { s_want = step_at(p); }
  }

  if (s_step >= s_want) { s_step = s_want; s_t = ms; }
  else
  {
    if ((ms - s_t) > (UP_BURST * UP_MS)) { s_t = ms - (UP_BURST * UP_MS); }
    while (((ms - s_t) >= UP_MS) && (s_step < s_want)) { s_step++; s_t += UP_MS; }
  }
  g_vol_pos  = p;
  g_vol_want = s_want;
  g_vol_step = s_step;
  return (s_step == 0U) ? 0U : k_gain[s_step - 1U];
}
