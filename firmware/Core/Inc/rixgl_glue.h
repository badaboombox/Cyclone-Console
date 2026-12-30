/* Cyclone Console - C entry points of the RasterIX driver and the demo scene. See rixgl_glue.cpp. */
#ifndef RIXGL_GLUE_H
#define RIXGL_GLUE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int  RixGL_Init(uint32_t width, uint32_t height);   /* 0 = ok */
void RixGL_DrawFrame(float angleDeg);               /* the demo scene: g_cube_n turning cubes */
void RixGL_SwapDisplayList(void);                   /* sends the frame to the FPGA */

extern volatile uint32_t g_cube_n;

#ifdef __cplusplus
}
#endif
#endif /* RIXGL_GLUE_H */
