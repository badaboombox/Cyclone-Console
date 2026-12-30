/* Volume knob -> output gain. See srh_vol.c. */
#ifndef SRH_VOL_H
#define SRH_VOL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SRH_VOL_STEPS 61U     /* -55 dB .. -25 dB in 0.5 dB steps; step 0 = mute */

/* One knob sample: raw = the 12-bit ADC code, ms = HAL_GetTick(). Returns the output gain, Q15 (0 = mute). Main loop
 * only, about once a frame. */
uint32_t SrhVol_Sample(uint32_t raw, uint32_t ms);

/* The buttons (srh_btn.c), only while the knob is not in charge (g_snd_vol_fixed = 1, the default). Main loop. */
#define SRH_VOL_NUDGE 4U      /* table steps per press: 2 dB */
void SrhVol_Nudge(int32_t dir);      /* louder (> 0) / quieter, -55 .. -25 dB; ends a mute */
void SrhVol_ToggleMute(void);        /* mute, and back to the level before it */

/* SWD readback */
extern volatile uint32_t g_vol_pos;    /* filtered position, 0..4095 */
extern volatile uint32_t g_vol_want;   /* step the knob asks for */
extern volatile uint32_t g_vol_step;   /* step in use: 0 mute, n = -55.5 + n / 2 dB */

#ifdef __cplusplus
}
#endif

#endif /* SRH_VOL_H */
