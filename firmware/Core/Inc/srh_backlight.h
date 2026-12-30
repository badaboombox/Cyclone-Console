/* Panel backlight: TPS61165 (U14), PWM from TIM3_CH2 on PB5. See srh_backlight.c. */
#ifndef SRH_BACKLIGHT_H
#define SRH_BACKLIGHT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Boot brightness in per mille of full scale (1000 = 20 mA through the LED string) */
#ifndef SRH_BL_BOOT_PM
#define SRH_BL_BOOT_PM 750U
#endif

/* Range of the brightness buttons. More than 750 brings little light and needs a much higher string voltage. */
#define SRH_BL_MIN_PM 50U
#define SRH_BL_MAX_PM 750U

void SrhBacklight_Init(uint32_t pm);   /* timer + PB5; call once, early (before the FPGA wait) */
void SrhBacklight_Poll(void);          /* main loop: applies g_bl_pm, runs a requested re-toggle */
void SrhBacklight_Set(uint32_t pm);    /* request a brightness (0 = off, clamped to 1000); applied by the poll */
void SrhBacklight_Nudge(int32_t dir);  /* one brightness step up (> 0) or down, within SRH_BL_MIN_PM .. SRH_BL_MAX_PM */
void SrhBacklight_Retoggle(void);      /* request a CTRL re-toggle: clears the open-LED latch (datasheet §8.3.2) */

/* SWD interface: write g_bl_pm (a level: safe to write repeatedly) or g_bl_cmd = 1 (cleared when it starts). */
extern volatile uint32_t g_bl_pm;
extern volatile uint32_t g_bl_cmd;

#ifdef __cplusplus
}
#endif

#endif /* SRH_BACKLIGHT_H */
