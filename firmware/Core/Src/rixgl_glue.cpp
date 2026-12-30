/* Cyclone Console - the RasterIX OpenGL driver on this board, and the demo scene.
 *
 * The driver's objects are built in RixGL_Init and not as globals: globals are constructed before main, when neither
 * the clocks nor the FPGA link are up. */
#include "FMCBusConnector.hpp"
#include "NoThreadRunner.hpp"
#include "RIXGL.hpp"
#include "gl.h"
#include "glu.h"
#include "renderer/devicedatauploader/DeviceDataUploader.hpp"
#include "renderer/threadedvertextransformer/ThreadedVertexTransformer.hpp"
#include "rixgl_glue.h"
#include "srh_fmc.h"
#include "srh_fpga.h"
#include "srh_geo.h"
#include "vertexpipeline/VertexPipeline.hpp"
#include <cstdint>

namespace
{
bool s_ready = false;
srh::FMCBusConnector* s_busPtr = nullptr;
bool s_cube_up = false;
}

#define MAX_GEO_CUBES 576U
#ifndef SRH_BOOT_CUBE_N
#define SRH_BOOT_CUBE_N 1
#endif

extern "C" {
volatile uint32_t g_cube_n      = SRH_BOOT_CUBE_N;   /* cubes in the demo scene, up to 576 */
volatile uint32_t g_tris_drawn  = 0;
volatile uint32_t g_geo_fail    = 0;   /* refused draws and mesh uploads */
volatile uint32_t g_bc_stalled  = 0;   /* 1 = the FPGA stopped taking commands */
volatile uint32_t g_bc_badidx   = 0;
volatile uint32_t g_soft3d_polls = 0;  /* polls until the 3D reset began << 20 | until it ended */
volatile uint32_t g_soft3d_fail  = 0;  /* bit 0 = it never began, bit 1 = it never ended */

/* Counters of the driver (declared extern in it). Cycles and counts per frame. */
volatile unsigned g_prof_iu_count = 0;
volatile unsigned g_prof_iu_cyc   = 0;
volatile unsigned g_prof_ul_count = 0;
volatile unsigned g_prof_ul_cyc   = 0;
volatile unsigned g_prof_rast_count = 0;
volatile unsigned g_prof_rast_cyc   = 0;
volatile unsigned g_prof_cmd_count    = 0;
volatile unsigned g_prof_stream_count = 0;
volatile unsigned g_prof_loop_cyc     = 0;
volatile unsigned g_prof_swapup_cyc   = 0;
volatile unsigned g_prof_ensure_cyc   = 0;
volatile unsigned g_prof_decode_cyc   = 0;
volatile unsigned g_prof_state_cyc    = 0;
volatile unsigned g_prof_handle_cyc   = 0;
volatile uint32_t g_prof_gd_cyc[4]    = { 0 };
volatile unsigned g_prof_bound_cyc    = 0;
volatile unsigned g_prof_bound_n      = 0;
volatile unsigned g_prof_incr_cyc     = 0;
volatile unsigned g_prof_addc_cyc     = 0;
volatile unsigned g_prof_addc_n       = 0;
volatile unsigned g_prof_xform_cyc    = 0;
volatile unsigned g_prof_asm_cyc      = 0;
volatile unsigned g_prof_prim_cyc     = 0;
volatile unsigned g_prof_prim_n       = 0;
volatile unsigned g_prof_dtri_cyc     = 0;
volatile unsigned g_prof_dtri_n       = 0;
volatile unsigned g_prof_flush_count  = 0;      /* display list overflows; 0 = the frame fit */
volatile unsigned g_prof_strip[17]    = { 0 };

/* The same, since boot */
volatile uint32_t g_geo_draws          = 0;
volatile uint32_t g_geo_strips_skipped = 0;
volatile uint32_t g_geo_culled         = 0;
volatile uint32_t g_geo_once_objs      = 0;     /* objects whose vertices were transformed once and reused */
volatile uint32_t g_geo_once_reuse     = 0;
volatile uint32_t g_geo_arena_full     = 0;

/* Settings the driver reads: transform once per frame, and the SDRAM for those vertices */
volatile uint32_t g_geo_once           = 1;
volatile uint32_t g_geo_arena_base     = SRH_SDRAM_VERTEX_BASE;
volatile uint32_t g_geo_arena_bytes    = SRH_SDRAM_VERTEX_BYTES;

/* The FPGA keeps running when only the MCU resets, so its 3D side may be in the middle of an old frame. */
static void reset_3d(void)
{
    *FPGA_REG_SOFT3D_ADDR = 1U;
    uint32_t seen = 0U, done = 0U;
    while (((*FPGA_STATUS_FLAGS_ADDR & FPGA_FLAG_SOFT3D_BUSY) == 0U) && (seen < 20000U)) { seen++; }
    while (((*FPGA_STATUS_FLAGS_ADDR & FPGA_FLAG_SOFT3D_BUSY) != 0U) && (done < 2000000U)) { done++; }
    g_soft3d_polls = (seen << 20) | (done & 0xFFFFFU);
    g_soft3d_fail  = ((seen >= 20000U) ? 1U : 0U)
                   | (((*FPGA_STATUS_FLAGS_ADDR & FPGA_FLAG_SOFT3D_BUSY) != 0U) ? 2U : 0U);
}

int RixGL_Init(uint32_t width, uint32_t height)
{
    if (s_ready) return 0;

    SrhMdma_Init();
    static srh::FMCBusConnector s_bus {};
    static rr::NoThreadRunner s_workerThread {};
    static rr::NoThreadRunner s_uploadThread {};
    static rr::devicedatauploader::DeviceDataUploader s_dduDevice { s_bus };
    static rr::threadedvertextransformer::ThreadedVertexTransformer s_device {
        s_dduDevice, s_workerThread, s_uploadThread
    };
    s_busPtr = &s_bus;

    reset_3d();

    if (!rr::RIXGL::createInstance(s_device)) return -1;
    rr::RIXGL::getInstance().setRenderResolution(width, height);
    glViewport(0, 0, (GLsizei)width, (GLsizei)height);   /* the driver has no default viewport */

    s_ready = true;
    return 0;
}

void RixGL_SwapDisplayList(void)
{
    if (!s_ready) return;
    rr::RIXGL::getInstance().swapDisplayList();
    g_bc_stalled = s_busPtr->stalled() ? 1U : 0U;
    g_bc_badidx  = s_busPtr->badIndex();
}

/* The cube mesh goes into the FPGA's SDRAM once, with the first frame. */
static void cube_upload_once(void)
{
    if (s_cube_up) return;
    s_cube_up = true;
    uint8_t vb[SRH_GEO_CUBE_VB_BYTES];
    uint16_t ib[SRH_GEO_CUBE_TRIS * 3U];
    srh_geo_cube_mesh(vb, ib);
    rr::VertexPipeline& vp = rr::RIXGL::getInstance().pipeline();
    if (!srh_geo_upload(vp, vb, sizeof(vb), SRH_GEO_CUBE_VB)
        || !srh_geo_upload(vp, reinterpret_cast<const uint8_t*>(ib), sizeof(ib), SRH_GEO_CUBE_IB))
    {
        g_geo_fail++;
    }
}

static void clear_frame_counters(void)
{
    g_prof_iu_count = 0; g_prof_iu_cyc = 0;
    g_prof_ul_count = 0; g_prof_ul_cyc = 0;
    g_prof_rast_count = 0; g_prof_rast_cyc = 0;
    g_prof_cmd_count = 0; g_prof_stream_count = 0;
    g_prof_loop_cyc = 0; g_prof_swapup_cyc = 0;
    g_prof_ensure_cyc = 0; g_prof_decode_cyc = 0;
    g_prof_state_cyc = 0;  g_prof_handle_cyc = 0;
    for (unsigned k = 0; k < 4U; k++) { g_prof_gd_cyc[k] = 0U; }
    g_prof_bound_cyc = 0;  g_prof_bound_n = 0;
    g_prof_incr_cyc = 0;   g_prof_addc_cyc = 0; g_prof_addc_n = 0;
    g_prof_xform_cyc = 0;  g_prof_asm_cyc = 0;
    g_prof_prim_cyc = 0;   g_prof_prim_n = 0;
    g_prof_dtri_cyc = 0;   g_prof_dtri_n = 0;
    g_prof_flush_count = 0;
    for (unsigned i = 0; i < 17U; i++) { g_prof_strip[i] = 0; }
}

/* A square grid of cubes that turns as one. All of them share one mesh: per cube the CPU sends one matrix, and the FPGA
 * does the rest. */
void RixGL_DrawFrame(float angleDeg)
{
    if (!s_ready) return;

    clear_frame_counters();
    cube_upload_once();

    glClearColor(0.05f, 0.05f, 0.15f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDisable(GL_TEXTURE_2D);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    glFrontFace(GL_CW);

    uint32_t n = g_cube_n;
    if (n > MAX_GEO_CUBES) n = MAX_GEO_CUBES;
    g_tris_drawn = n * SRH_GEO_CUBE_TRIS;
    if (n == 0U) return;

    uint32_t side = 1U;
    while (side * side < n) side++;
    const float spacing = 2.6f;
    const float centre = (float)(side - 1U) * 0.5f;
    const float back = -5.0f - (float)side * 1.7f;
    const float zfar = (side > 14U) ? (-back + (float)(side - 1U) * spacing * 0.75f + 4.0f) : 50.0f;

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(55.0f, 320.0f / 192.0f, 1.0f, zfar);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glTranslatef(0.0f, 0.0f, back);
    glRotatef(angleDeg, 0.35f, 1.0f, 0.15f);

    /* the box of the mesh: the driver sends a cube only to the screen strips it touches */
    static const float boxMin[3] = { -1.0f, -1.0f, -1.0f };
    static const float boxMax[3] = { 1.0f, 1.0f, 1.0f };
    rr::VertexPipeline& vp = rr::RIXGL::getInstance().pipeline();
    float base[16];
    vp.clipMatrix(base);
    for (uint32_t ci = 0; ci < n; ci++)
    {
        /* base x translate(gx, gy, 0) */
        const float gx = ((float)(ci % side) - centre) * spacing;
        const float gy = ((float)(ci / side) - centre) * spacing;
        float clip[16];
        for (uint32_t r = 0; r < 4U; r++)
        {
            const float* bp = &base[r * 4U];
            clip[(r * 4U) + 0U] = bp[0];
            clip[(r * 4U) + 1U] = bp[1];
            clip[(r * 4U) + 2U] = bp[2];
            clip[(r * 4U) + 3U] = (bp[0] * gx) + (bp[1] * gy) + bp[3];
        }
        if (!vp.geoDrawClip(clip, SRH_GEO_CUBE_VB, SRH_GEO_CUBE_IB, SRH_GEO_CUBE_TRIS,
                            boxMin, boxMax, SRH_GEO_CUBE_VERTS))
        {
            g_geo_fail++;
        }
    }
}
} // extern "C"
