/* Cyclone Console - ADC: battery voltage, MCU temperature, volume knob. See srh_analog.c. */
#ifndef SRH_ANALOG_H
#define SRH_ANALOG_H

#include <stdint.h>

void SrhAnalog_Init(void);
void SrhAnalog_Poll(void);         /* main loop: battery and temperature, once a second */
void SrhAnalog_PollVolume(void);   /* main loop: the knob, without waiting */

extern volatile uint32_t g_vbat_mv;        /* battery, mV, as measured */
extern volatile uint32_t g_vbat_filt_mv;   /* smoothed */
extern volatile uint32_t g_vbat_low;
extern volatile uint32_t g_vbat_crit;
extern volatile uint32_t g_vbat_err;       /* ADC1: 0 = ok */
extern volatile uint32_t g_vol_raw;        /* knob, 12 bits */
extern volatile uint32_t g_vol_err;        /* ADC3: 0 = ok */
extern volatile int32_t  g_tj_c;           /* MCU temperature, C */
extern volatile int32_t  g_tj_max;
extern volatile int32_t  g_tj_filt_c;
extern volatile uint32_t g_tj_warn;
extern volatile uint32_t g_tj_crit;

#endif /* SRH_ANALOG_H */
