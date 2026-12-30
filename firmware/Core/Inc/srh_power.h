/* Cyclone Console - power button and switching off (LTC2954 controller). See srh_power.c. */
#ifndef SRH_POWER_H
#define SRH_POWER_H

#include <stdint.h>

void SrhPower_RecordBoot(void);   /* first thing at boot: why this boot happened */
void SrhPower_Init(void);
void SrhPower_ButtonEdge(void);   /* EXTI1 */
void SrhPower_Tick1ms(void);      /* SysTick */
void SrhPower_Poll(void);         /* main loop: switches the board off when the button or the battery asks for it */

extern volatile uint8_t  g_power_off_req;
extern volatile uint32_t g_power_glitch;     /* button edges too short to be a press */
extern volatile uint32_t g_rsr_boot;         /* RCC->RSR at this boot: the reset cause */
extern volatile uint32_t g_pwr_trace_boot;   /* how the previous run ended: SRH_PWR_TRACE_*, 0 = not by us */

#define SRH_PWR_TRACE_KILL 0x4B494C4CU   /* "KILL": power button */
#define SRH_PWR_TRACE_TICK 0x4B494C54U   /* "KILT": power button, main loop stuck */
#define SRH_PWR_TRACE_BATT 0x54544142U   /* "BATT": low battery */

#endif /* SRH_POWER_H */
