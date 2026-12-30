// Cyclone Console - fragment attribute formats
//
// Sits in RasterIX's attribute interpolator slot. The walker has already interpolated everything, so
// this only converts formats:
//   depth   16-bit depth code, zero extended
//   s, t    DS 12.4 texel coordinates -> the TMU's normalised S16.15, using the texture size
//   colour  r, g, b and alpha pass through
// One registered stage, full throughput.
module ds_attr #(
    parameter INDEX_WIDTH      = 14,
    parameter SCREEN_POS_WIDTH = 11
) (
    input  wire                          clk,
    input  wire                          rst,
    input  wire [31:0]                   tex_cfg,      // confTMU0TextureConfig
    // from the rasterizer broadcast
    input  wire                          s_valid,
    output wire                          s_ready,
    input  wire                          s_pixel,
    input  wire                          s_last,
    input  wire                          s_keep,
    input  wire [SCREEN_POS_WIDTH-1:0]   s_spx,
    input  wire [SCREEN_POS_WIDTH-1:0]   s_spy,
    input  wire [INDEX_WIDTH-1:0]        s_index,
    input  wire [79:0]                   s_attr,       // {depth16, r8, g8, b8, a8, s16, t16}
    // to the PixelPipeline (the alrp_* stream)
    output wire                          m_valid,
    input  wire                          m_ready,
    output wire                          m_pixel,
    output wire                          m_last,
    output wire                          m_keep,
    output wire [SCREEN_POS_WIDTH-1:0]   m_spx,
    output wire [SCREEN_POS_WIDTH-1:0]   m_spy,
    output wire [INDEX_WIDTH-1:0]        m_index,
    output wire [31:0]                   m_depth_z,
    output wire [31:0]                   m_tex0_s,
    output wire [31:0]                   m_tex0_t,
    output wire [7:0]                    m_r,
    output wire [7:0]                    m_g,
    output wire [7:0]                    m_b,
    output wire [7:0]                    m_a
);
    wire [15:0] a_d  = s_attr[79:64];
    wire [7:0]  a_r  = s_attr[63:56];
    wire [7:0]  a_g  = s_attr[55:48];
    wire [7:0]  a_b  = s_attr[47:40];
    wire [7:0]  a_a  = s_attr[39:32];
    wire [15:0] a_s  = s_attr[31:16];
    wire [15:0] a_t  = s_attr[15:0];

    wire [3:0]  sh_s = 4'd11 - tex_cfg[3:0];
    wire [3:0]  sh_t = 4'd11 - tex_cfg[7:4];
    wire [31:0] n_s  = { {16{a_s[15]}}, a_s } << sh_s;
    wire [31:0] n_t  = { {16{a_t[15]}}, a_t } << sh_t;

    localparam DW = 3 + 2 * SCREEN_POS_WIDTH + INDEX_WIDTH + 16 + 32 + 32 + 32;

    skidbuffer #(
        .OPT_LOWPOWER(0),
        .OPT_OUTREG(1),
        .OPT_PASSTHROUGH(0),
        .DW(DW)
    ) u_slice (
        .i_clk(clk),
        .i_reset(rst),
        .i_valid(s_valid),
        .o_ready(s_ready),
        .i_data({ s_pixel, s_last, s_keep, s_spx, s_spy, s_index, a_d, n_s, n_t, a_r, a_g, a_b, a_a }),
        .o_valid(m_valid),
        .i_ready(m_ready),
        .o_data({ m_pixel, m_last, m_keep, m_spx, m_spy, m_index, m_depth_z[15:0], m_tex0_s, m_tex0_t, m_r, m_g, m_b, m_a })
    );
    assign m_depth_z[31:16] = 16'h0;
endmodule
