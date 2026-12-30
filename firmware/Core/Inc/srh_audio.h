/* Audio output: I2S2 to two MAX98357A class-D amps (U8 left, U17 right), 32 kHz, 16-bit stereo. See srh_audio.c. */
#ifndef SRH_AUDIO_H
#define SRH_AUDIO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SRH_AUD_FS          32000U   /* output frames per second */
#define SRH_AUD_HALF_FRAMES 64U      /* frames per DMA half-ring = one mixer call (2 ms) */

void SrhAudio_Init(void);       /* PLL3 + I2S2 pins / config, I2S left stopped (amps in standby); call once at boot */
void SrhAudio_Poll(void);       /* main loop: SWD commands, the rate measurement, the stop after a fade-out */
void SrhAudio_DmaIrq(void);     /* DMA1 Stream 0 (stm32h7xx_it.c) */
void SrhAudio_Stop(void);       /* graceful stop: CK and WS end together at a frame boundary (CSUSP), then DMA off */
void SrhAudio_FaultStop(void);  /* fault / shutdown path: SPE = 0 at once (CK and WS stop together); no waiting */

#define SRH_AUD_SRC_TEST 0U     /* the test tones */
#define SRH_AUD_SRC_SND  1U     /* the DS-style mixer (srh_snd.c) */
void SrhAudio_Start(uint32_t src);   /* main loop: start the output from src (or resume a fade-out of the same src) */
void SrhAudio_RequestStop(void);     /* main loop: fade out, then the stop (SrhAudio_Poll finishes it) */
extern volatile uint32_t g_aud_init;    /* 0 not run, 1 ok, 2 PLL3 did not lock */
extern volatile uint32_t g_aud_state;   /* 0 stopped, 1 running, 2 fading out */
extern volatile uint32_t g_aud_src;     /* SRH_AUD_SRC_* of the running (or last) output */

/* Test tones, from a debugger: g_aud_cmd 1 = start, 2 = stop.
 * g_aud_test: 1 = 1 kHz left, 2 = right, 3 = both, 4 = 440 Hz alternating, 5 = sweep 100 Hz - 8 kHz, 6 = silence.
 * g_aud_amp: amplitude, Q15 of full scale, clamped to SRH_AUD_TEST_AMP_MAX.
 */
#define SRH_AUD_TEST_AMP_MAX 3277U   /* -20 dBFS */
/* Amps in standby while the output is muted (the volume knob at its stop, 250 ms after the fade): the I2S clocks leave the
 * pins, the mixer keeps running so sound timing does not change. g_aud_amp_off = 1 forces it: a silent test run. */
extern volatile uint32_t g_aud_amp_off;
extern volatile uint32_t g_aud_pins;    /* 1 = I2S on the pins (amps can play) */
extern volatile uint32_t g_aud_cmd;
extern volatile uint32_t g_aud_test;
extern volatile uint32_t g_aud_amp;

#ifdef __cplusplus
}
#endif

#endif /* SRH_AUDIO_H */
