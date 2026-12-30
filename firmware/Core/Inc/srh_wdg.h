/* Watchdog: IWDG1, fed by the 1 ms tick while the main loop is alive. See srh_wdg.c. */
#ifndef SRH_WDG_H
#define SRH_WDG_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SRH_WDG_HW_MS     500U     /* no feed for this long: the MCU resets */
#define SRH_WDG_LOOP_MS   10000U   /* no SrhWdg_Beat for this long: the tick stops feeding */

void SrhWdg_Start(void);      /* right before the main loop; cannot be stopped again except by a reset */
void SrhWdg_Beat(void);       /* the main loop, once a pass, and long jobs inside it (every SD card read) */
void SrhWdg_Tick1ms(void);    /* SysTick */
void SrhWdg_Park(void);       /* one feed: for the crash handler, which parks on purpose to keep its record */
void SrhWdg_Poll(void);       /* main loop: the SWD hang tests */

extern volatile uint32_t g_wdg_on;       /* 1 = running */
extern volatile uint32_t g_wdg_resets;   /* watchdog resets since power-on (srh_power.c, RTC BKP1R) */
extern volatile uint32_t g_wdg_late;     /* longest gap between two beats, ms */
extern volatile uint32_t g_wdg_test;     /* SWD: 1 = hang the main loop, 2 = hang with interrupts off. RESETS THE MCU. */

#ifdef __cplusplus
}
#endif

#endif /* SRH_WDG_H */
