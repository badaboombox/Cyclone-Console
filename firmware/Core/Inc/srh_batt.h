/* Low battery: when to warn and when to switch the board off. See srh_batt.c. */
#ifndef SRH_BATT_H
#define SRH_BATT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SRH_BATT_WARN_MV      3150U   /* filtered: about 5 minutes left */
#define SRH_BATT_WARN_CLR_MV  3250U
#define SRH_BATT_OFF_MV       3000U   /* filtered AND measured below this for SRH_BATT_OFF_N samples */
#define SRH_BATT_OFF_N        5U
#define SRH_BATT_FAST_MV      2850U   /* measured below this for SRH_BATT_FAST_N samples: no waiting for the filter */
#define SRH_BATT_FAST_N       2U
#define SRH_BATT_SANE_MV      2000U   /* lower than the pack's own cut-off (~2.4 V): a bad reading, not a battery */
#define SRH_BATT_NOTICE_MS    3000U   /* how long each on-screen notice stays; also the delay before power-off */
#define SRH_BATT_REPEAT_MS    30000U  /* the warning comes back this often */

#define SRH_BATT_MSG_NONE 0U
#define SRH_BATT_MSG_LOW  1U          /* "LOW BATTERY" */
#define SRH_BATT_MSG_OFF  2U          /* "LOW BATTERY / POWER OFF" */

/* one battery measurement, ~1 a second: the instantaneous and the filtered voltage; ok = 0 when the ADC failed */
void     SrhBatt_Sample(uint32_t mv, uint32_t filt_mv, uint32_t ok, uint32_t ms);
/* main loop: the notice to show now (SRH_BATT_MSG_*) */
uint32_t SrhBatt_Message(uint32_t ms);
/* main loop: 1 = switch the board off now (the notice has been up for SRH_BATT_NOTICE_MS) */
uint32_t SrhBatt_PowerOffDue(uint32_t ms);

/* Debugger interface */
extern volatile uint32_t g_batt_test_mv;   /* write: pretend the battery is at this voltage (0 = the real one). A value
                                              below SRH_BATT_OFF_MV really switches the board off. */
extern volatile uint32_t g_batt_state;     /* 0 fine, 1 low (warning), 2 switching off */

#ifdef __cplusplus
}
#endif

#endif /* SRH_BATT_H */
