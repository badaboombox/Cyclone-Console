/* Cyclone Console - vblank wait, frame pacing and the frame-rate counter. See srh_frame.c. */
#ifndef SRH_FRAME_H
#define SRH_FRAME_H

#include <stdint.h>

void SrhFrame_VblankIrq(void);    /* EXTI0 */
void SrhFrame_MeasureFps(void);   /* main loop */
void SrhFrame_WaitVblank(void);
void SrhFrame_Pace(void);         /* before a new 3D frame: waits until at most g_pace_max frames are in flight */
void SrhFrame_Issued(void);       /* after the frame has been handed over */

extern volatile uint32_t g_vblank_count;
extern volatile uint32_t g_fps_x100;        /* 3D frames per second x 100 */
extern volatile uint32_t g_pace_max;
extern volatile uint32_t g_pace_inflight;   /* frames in flight at the last start */
extern volatile uint32_t g_pace_waits;      /* vblanks spent waiting */
extern volatile uint32_t g_pace_to;         /* waits given up after 32 vblanks */
extern volatile uint32_t g_swaptag;         /* FPGA swap-tag errors, 0 = healthy */
extern volatile uint32_t g_swaptag2;        /* low byte 0 = healthy */
extern volatile uint32_t g_die_temp;        /* FPGA temperature code */

#endif /* SRH_FRAME_H */
