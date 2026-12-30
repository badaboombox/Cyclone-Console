/* Low battery: warn below 3.15 V, switch the board off below 3.00 V for ~5 s or below 2.85 V for ~2 s.
 *
 * Without this the cell would drain to its protection chip at ~2.4 V. The "POWER OFF" notice stays up for 3 s, then the
 * board shuts down like on a press of the power button. The decision is not taken back: a cell always recovers a little
 * when the load drops. Failed readings and values below 2.0 V never switch the board off.
 */
#include "srh_batt.h"

volatile uint32_t g_batt_test_mv = 0U;
volatile uint32_t g_batt_state   = 0U;

static uint32_t s_n_off, s_n_fast;    /* samples in a row below each limit */
static uint32_t s_t0;                 /* when the state began */

void SrhBatt_Sample(uint32_t mv, uint32_t filt_mv, uint32_t ok, uint32_t ms)
{
  if (g_batt_test_mv != 0U) { mv = g_batt_test_mv; filt_mv = mv; ok = 1U; }
  if (g_batt_state == 2U) { return; }
  if ((ok == 0U) || (mv < SRH_BATT_SANE_MV)) { s_n_off = 0U; s_n_fast = 0U; return; }

  s_n_off  = ((mv < SRH_BATT_OFF_MV) && (filt_mv < SRH_BATT_OFF_MV)) ? (s_n_off + 1U) : 0U;
  s_n_fast = (mv < SRH_BATT_FAST_MV) ? (s_n_fast + 1U) : 0U;
  if ((s_n_off >= SRH_BATT_OFF_N) || (s_n_fast >= SRH_BATT_FAST_N)) { g_batt_state = 2U; s_t0 = ms; }
  else if (g_batt_state == 0U) { if (filt_mv < SRH_BATT_WARN_MV) { g_batt_state = 1U; s_t0 = ms; } }
  else if (filt_mv > SRH_BATT_WARN_CLR_MV) { g_batt_state = 0U; }
}

uint32_t SrhBatt_Message(uint32_t ms)
{
  if (g_batt_state == 2U) { return SRH_BATT_MSG_OFF; }
  if (g_batt_state == 1U)
  {
    return (((ms - s_t0) % SRH_BATT_REPEAT_MS) < SRH_BATT_NOTICE_MS) ? SRH_BATT_MSG_LOW : SRH_BATT_MSG_NONE;
  }
  return SRH_BATT_MSG_NONE;
}

uint32_t SrhBatt_PowerOffDue(uint32_t ms)
{
  return ((g_batt_state == 2U) && ((ms - s_t0) >= SRH_BATT_NOTICE_MS)) ? 1U : 0U;
}
