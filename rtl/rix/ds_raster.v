// Cyclone Console - DS polygon unit in RasterIX's rasterizer slot
//
// Wraps ds_poly and adds what the core's fragment stream needs:
//   m_index  strip-local framebuffer index, (y - line0) * xres + x
//   m_attr   {depth16, r8, g8, b8, a8, s16, t16} for ds_attr
//   m_edge   the fragment lies on a polygon edge (for edge marking)
//   m_aa     coverage sideband {start, x-major, right, cov10, step10} for the AA stage
//   busy     a packet, polygon or fragment is still inside
// 2D draws (DS_ATTR bit 31) carry no edge flag and full coverage.
// Pipeline: ds_poly -> S1 (row) -> S2 (index, depth code) -> out.
module ds_raster #(
    parameter INDEX_WIDTH      = 14,
    parameter SCREEN_POS_WIDTH = 11
) (
    input  wire                          clk,
    input  wire                          rst,
    input  wire                          pk_valid,
    output wire                          pk_ready,
    input  wire [31:0]                   pk_data,
    input  wire [31:0]                   cfg_attr,     // POLYGON_ATTR (DS_ATTR register)
    input  wire                          cfg_wbuf,
    input  wire [8:0]                    cfg_vp0,
    input  wire [7:0]                    cfg_vp3,
    input  wire [8:0]                    cfg_vp4,
    input  wire [7:0]                    cfg_vp5,
    input  wire [SCREEN_POS_WIDTH-1:0]   cfg_xres,     // RENDER_RESOLUTION x: viewport width = framebuffer row pitch
    input  wire [SCREEN_POS_WIDTH-1:0]   cfg_yres,     // RENDER_RESOLUTION y: strip lines
    output wire                          m_valid,
    input  wire                          m_ready,
    output wire [SCREEN_POS_WIDTH-1:0]   m_spx,
    output wire [SCREEN_POS_WIDTH-1:0]   m_spy,
    output wire [INDEX_WIDTH-1:0]        m_index,
    output wire                          m_edge,
    output wire [79:0]                   m_attr,       // {depth16, r8, g8, b8, a8, s16, t16}
    output wire [22:0]                   m_aa,         // AA sideband {cstart, xm, right, cov10, step10} (above)
    output reg                           busy
);
    // The polygon unit
    wire         f_valid, f_ready;
    wire [8:0]   f_x;
    wire [7:0]   f_y;
    wire [23:0]  f_z;
    wire [7:0]   f_r, f_g, f_b, f_alpha;
    wire [15:0]  f_s, f_t;
    wire [3:0]   f_edge;
    wire [1:0]   f_part;
    wire [20:0]  f_cov;
    wire         f_cstart;
    wire         p_idle;

    ds_poly u_poly (
        .clk(clk), .rst(rst),
        .pk_valid(pk_valid), .pk_ready(pk_ready), .pk_data(pk_data),
        .cfg_attr(cfg_attr), .cfg_wbuf(cfg_wbuf),
        .cfg_vp0(cfg_vp0), .cfg_vp3(cfg_vp3), .cfg_vp4(cfg_vp4), .cfg_vp5(cfg_vp5),
        .cfg_lines(cfg_yres[8:0]), .cfg_width(cfg_xres[9:0]),
        .f_valid(f_valid), .f_ready(f_ready),
        .f_x(f_x), .f_y(f_y), .f_z(f_z), .f_r(f_r), .f_g(f_g), .f_b(f_b), .f_s(f_s), .f_t(f_t),
        .f_edge(f_edge), .f_part(f_part), .f_alpha(f_alpha), .f_cov(f_cov), .f_cstart(f_cstart),
        .idle(p_idle), .dbg());

    // Header snoop: the strip's first line
    reg          h_hdr;                  // the next packet word is a header
    reg  [3:0]   h_n, h_vi;
    reg  [2:0]   h_wi;
    reg  [8:0]   line0;
    wire         pk_fire = pk_valid && pk_ready;

    always @(posedge clk)
    begin
        if (rst)
        begin
            h_hdr <= 1'b1;
            line0 <= 9'd0;
        end
        else if (pk_fire)
        begin
            if (h_hdr)
            begin
                h_n   <= pk_data[3:0];
                line0 <= pk_data[12:4];
                h_vi  <= 4'd0;
                h_wi  <= 3'd0;
                h_hdr <= 1'b0;
            end
            else if (h_wi == 3'd5)
            begin
                h_wi <= 3'd0;
                h_vi <= h_vi + 4'd1;
                if (h_vi == h_n - 4'd1) h_hdr <= 1'b1;
            end
            else
                h_wi <= h_wi + 3'd1;
        end
    end

    // S1: strip row and the depth's leading one. S2: framebuffer index and 16-bit depth code.
    //   Z-buffer  z24[23:8]
    //   W-buffer  a small float code (as in srh_wenc.v), monotonic, relative precision 2^-11
    reg          s1_v, s2_v;
    reg  [8:0]   s1_x, s2_x;
    reg  [7:0]   s1_y, s2_y;
    reg  [8:0]   s1_row;
    reg          s1_edge, s2_edge;
    // (the leading one is found in S2 and the normalising shift sits after S2, ahead of the core's semaphore skid
    // register: S1 takes the walker's output FIFO read with no logic after it)
    reg  [23:0]  s1_z, s2_z;
    reg  [4:0]   s2_p;                   // the leading one of s2_z (0 when s2_z is 0)
    reg  [63:0]  s1_rest, s2_rest;       // {r, g, b, a, s16, t16}
    reg  [INDEX_WIDTH-1:0] s2_index;
    reg  [1:0]   s1_part;
    reg  [20:0]  s1_cov;
    reg          s1_cst;
    reg  [22:0]  s2_aa;
    // AA sideband. An X-major start of 0x3FF counts as 0.
    wire         a_xm   = s1_cov[20] && (s1_part != 2'd2);
    wire [9:0]   a_c10  = (s1_part == 2'd2) ? (s1_edge ? 10'd31 : 10'd0)
                        : (a_xm && (s1_cov[19:10] == 10'h3FF)) ? 10'd0 : s1_cov[19:10];
    wire [22:0]  a_word = { s1_cst, a_xm, (s1_part == 2'd3), a_c10, a_xm ? s1_cov[9:0] : 10'd0 };
    wire         is2d   = cfg_attr[31];      // 2D draw (see the header)

    wire         s2_free = !s2_v || m_ready;
    wire         s1_free = !s1_v || s2_free;
    assign f_ready = s1_free;

    integer      i;
    reg  [4:0]   lead;
    always @*
    begin
        lead = 5'd0;
        for (i = 0; i < 24; i = i + 1)
            if (s1_z[i]) lead = i[4:0];
    end
    wire [23:0]  z_norm = s2_z << (5'd23 - s2_p);   // the leading one at bit 23
    wire [15:0]  w_code = (s2_z == 24'd0) ? 16'h0000 : { s2_p + 5'd1, z_norm[22:12] };
    wire [15:0]  depth  = cfg_wbuf ? w_code : s2_z[23:8];

    always @(posedge clk)
    begin
        if (s1_free)
        begin
            s1_v    <= f_valid;
            s1_x    <= f_x;
            s1_y    <= f_y;
            s1_row  <= { 1'b0, f_y } - line0;
            s1_edge <= |f_edge;
            s1_z    <= f_z;
            s1_rest <= { f_r, f_g, f_b, f_alpha, f_s, f_t };
            s1_part <= f_part;
            s1_cov  <= f_cov;
            s1_cst  <= f_cstart;
        end
        if (s2_free)
        begin
            s2_v     <= s1_v;
            s2_x     <= s1_x;
            s2_y     <= s1_y;
            /* verilator lint_off WIDTH */
            s2_index <= s1_row * cfg_xres + s1_x;
            /* verilator lint_on WIDTH */
            s2_edge  <= s1_edge && !is2d;
            s2_z     <= s1_z;
            s2_p     <= lead;
            s2_rest  <= s1_rest;
            s2_aa    <= is2d ? { s1_cst, 2'b00, 10'd31, 10'd0 } : a_word;
        end
        if (rst)
        begin
            s1_v <= 1'b0;
            s2_v <= 1'b0;
        end
    end

    assign m_valid = s2_v;
    assign m_spx   = { {(SCREEN_POS_WIDTH - 9){1'b0}}, s2_x };
    assign m_spy   = { {(SCREEN_POS_WIDTH - 8){1'b0}}, s2_y };
    assign m_index = s2_index;
    assign m_edge  = s2_edge;
    assign m_attr  = { depth, s2_rest };
    assign m_aa    = s2_aa;

    // Registered: may fall one clock late (safe) and rises while the packet is still streaming in.
    always @(posedge clk)
        busy <= !rst && (!p_idle || s1_v || s2_v || !h_hdr);

`ifndef SYNTHESIS
    always @(posedge clk)
        if (!rst && f_valid && f_ready
            && (({ 1'b0, f_y } < line0) || ({ 1'b0, f_y } >= line0 + cfg_yres[8:0])))
            $display("ds_raster: fragment y %0d outside the strip %0d + %0d", f_y, line0, cfg_yres);
`endif
endmodule
