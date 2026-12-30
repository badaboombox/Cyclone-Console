/* Cyclone Console - meshes for the FPGA's geometry engine: vertex format, upload, and the demo cube.
 *
 * Vertex, 16 bytes, little-endian:
 *   +0  int16 x, y, z    S3.12: -8 to +7.9998; larger models need their scale in the matrix
 *   +6  uint16           joint, 0 here
 *   +8  RGBA8888         red in the low byte
 *   +12 int16 s, t       texel units x 16; 0 = no texture
 * Index: uint16, three per triangle. */
#ifndef SRH_GEO_H
#define SRH_GEO_H

#include <stdint.h>
#include "srh_sdram_map.h"

#define SRH_GEO_VERTEX_BYTES  16u

#define SRH_GEO_CUBE_VB       0x00880000u   /* SDRAM byte addresses */
#define SRH_GEO_CUBE_IB       0x00881000u
#define SRH_GEO_CUBE_VERTS    8u
#define SRH_GEO_CUBE_TRIS     12u
#define SRH_GEO_CUBE_VB_BYTES (SRH_GEO_CUBE_VERTS * SRH_GEO_VERTEX_BYTES)

#if (SRH_GEO_CUBE_VB < SRH_SDRAM_MESH_BASE) || ((SRH_GEO_CUBE_IB + 0x1000u) > (SRH_SDRAM_MESH_BASE + SRH_SDRAM_MESH_BYTES))
#error "the demo cube lies outside the mesh region"
#endif

#ifdef __cplusplus
/* The driver takes a limited number of bytes per call, so the data goes up in pieces. addr: a multiple of 4.
 * VP is rr::VertexPipeline. */
#define SRH_GEO_UPLOAD_CHUNK 4096u
template <typename VP>
static inline bool srh_geo_upload(VP& vp, const void* data, const uint32_t bytes, const uint32_t addr)
{
    const uint8_t* const p = static_cast<const uint8_t*>(data);
    for (uint32_t o = 0u; o < bytes; o += SRH_GEO_UPLOAD_CHUNK)
    {
        const uint32_t n = ((bytes - o) < SRH_GEO_UPLOAD_CHUNK) ? (bytes - o) : SRH_GEO_UPLOAD_CHUNK;
        if (!vp.writeToDeviceMemory({ p + o, n }, addr + o))
        {
            return false;
        }
    }
    return true;
}
#endif

/* float to S3.12, limited to its range */
static inline int16_t srh_geo_s312(const float v)
{
    float q = v * 4096.0f;
    q = (q >= 0.0f) ? (q + 0.5f) : (q - 0.5f);
    if (q > 32767.0f) return 32767;
    if (q < -32768.0f) return -32768;
    return (int16_t)q;
}

/* colour 0..1 to 8 bits */
static inline uint32_t srh_geo_c8(const float v)
{
    const float c = (v < 0.0f) ? 0.0f : ((v > 1.0f) ? 1.0f : v);
    return (uint32_t)((c * 255.0f) + 0.5f);
}

static inline void srh_geo_put_vertex(uint8_t* p, const float x, const float y, const float z,
                                      const float r, const float g, const float b, const float a)
{
    const uint16_t qx = (uint16_t)srh_geo_s312(x);
    const uint16_t qy = (uint16_t)srh_geo_s312(y);
    const uint16_t qz = (uint16_t)srh_geo_s312(z);
    const uint32_t rgba = srh_geo_c8(r) | (srh_geo_c8(g) << 8) | (srh_geo_c8(b) << 16) | (srh_geo_c8(a) << 24);
    p[0] = (uint8_t)qx; p[1] = (uint8_t)(qx >> 8);
    p[2] = (uint8_t)qy; p[3] = (uint8_t)(qy >> 8);
    p[4] = (uint8_t)qz; p[5] = (uint8_t)(qz >> 8);
    p[6] = 0u;            p[7] = 0u;
    p[8] = (uint8_t)rgba; p[9] = (uint8_t)(rgba >> 8);
    p[10] = (uint8_t)(rgba >> 16); p[11] = (uint8_t)(rgba >> 24);
    p[12] = 0u; p[13] = 0u; p[14] = 0u; p[15] = 0u;
}

/* The demo cube, 2 units wide, one colour per corner. Faces are clockwise seen from outside: glFrontFace(GL_CW). */
static inline void srh_geo_cube_mesh(uint8_t vb[SRH_GEO_CUBE_VB_BYTES],
                                     uint16_t ib[SRH_GEO_CUBE_TRIS * 3u])
{
    static const float v[8][3] = {
        { -1, -1, -1 }, { 1, -1, -1 }, { 1, 1, -1 }, { -1, 1, -1 },
        { -1, -1, 1 }, { 1, -1, 1 }, { 1, 1, 1 }, { -1, 1, 1 }
    };
    static const uint8_t f[6][4] = {
        { 0, 1, 2, 3 }, { 5, 4, 7, 6 }, { 4, 0, 3, 7 },
        { 1, 5, 6, 2 }, { 3, 2, 6, 7 }, { 4, 5, 1, 0 }
    };
    static const float c[6][3] = {
        { 1, 0.2f, 0.2f }, { 0.2f, 1, 0.2f }, { 0.2f, 0.4f, 1 },
        { 1, 1, 0.2f }, { 1, 0.4f, 1 }, { 0.3f, 1, 1 }
    };
    for (uint32_t k = 0; k < 8u; k++)
    {
        const float* cc = c[k % 6u];
        srh_geo_put_vertex(&vb[k * SRH_GEO_VERTEX_BYTES], v[k][0], v[k][1], v[k][2],
                           cc[0], cc[1], cc[2], 1.0f);
    }
    uint32_t n = 0;
    for (uint32_t i = 0; i < 6u; i++)
    {
        ib[n++] = f[i][0]; ib[n++] = f[i][1]; ib[n++] = f[i][2];
        ib[n++] = f[i][0]; ib[n++] = f[i][2]; ib[n++] = f[i][3];
    }
}

#endif /* SRH_GEO_H */
