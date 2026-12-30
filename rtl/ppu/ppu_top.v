// Cyclone Console - 2D PPU top
//
// Four text/affine background layers, the sprite unit and the 3D line fetcher all run at once per
// line, behind a fixed-priority arbiter and a shared cache. A per-pixel resolver then handles
// priority, windows, alpha blending and brightness.

module ppu_top #(
    parameter SCREEN_W = 480,
    parameter SCREEN_H = 272
) (
    input  wire         clk,
    input  wire         rst,

    // frame control
    input  wire         frame_start,
    output reg          frame_done,
    // paced mode: after each streamed line, wait for line_go (scanout's
    // line_req) before rendering the next. Tie pace_en=0 to free-run.
    input  wire         pace_en,
    input  wire         line_go,
    input  wire [8:0]   line_go_y,   // strict lock-step: render exactly this line
    input  wire         cache_flush, // invalidate cache (tie to asset uploads)

    // layer config, packed [layer3|layer2|layer1|layer0]
    input  wire [3:0]   layer_en,
    input  wire [7:0]   layer_pri,     // 2b per layer, 0 = front
    input  wire [39:0]  scroll_x_all,  // 10b per layer
    input  wire [39:0]  scroll_y_all,  // 10 bits per layer; bit 9 only matters with nowrap
    input  wire [127:0] map_base_all,  // 32b per layer (word addr)
    input  wire [127:0] tile_base_all, // 32b per layer (word addr)
    input  wire [15:0]  backdrop,

    // affine mode for layers 2/3, params packed x2
    input  wire [1:0]   layer_affine,
    input  wire [31:0]  aff_pa_all,
    input  wire [31:0]  aff_pb_all,
    input  wire [31:0]  aff_pc_all,
    input  wire [31:0]  aff_pd_all,
    input  wire [35:0]  aff_ox_all,
    input  wire [35:0]  aff_oy_all,

    // sprites
    input  wire         spr_en,
    input  wire [31:0]  spr_tile_base,
    input  wire         oam_wen,
    input  wire [8:0]   oam_waddr,
    input  wire [31:0]  oam_wdata,
    input  wire         mat_wen,
    input  wire [6:0]   mat_waddr,
    input  wire [15:0]  mat_wdata,

    // 3D layer (RasterIX color buffer in memory: RGB565, 2 px/word)
    input  wire         t3d_en,
    input  wire [1:0]   t3d_pri,
    // 3D source: always 320x192, upscaled to 480x272 with a bilinear filter from a two-line cache.
    input  wire [31:0]  t3d_base,

    // blending / brightness
    input  wire [5:0]   blend_en,      // per source: {bg3,bg2,bg1,bg0,3d,spr}
    input  wire [4:0]   eva,
    input  wire [4:0]   evb,
    input  wire [1:0]   bright_mode,   // 0 none, 1 lighten, 2 darken
    input  wire [4:0]   bright,

    // Windows, second targets and effects. All zero = off.
    // Source masks: {bd(6), bg3(5), bg2(4), bg1(3), bg0(2), 3d(1), spr(0)}; window masks have no bd.
    // A pixel is in a window when x1 <= x < x2 and y1 <= y < y2. x1 > x2 or y1 > y2 wraps. WIN0 wins
    // over WIN1. Per region: [5:0] layer enables, [6] colour effects enable.
    input  wire [1:0]   win_en,        // [0] WIN0, [1] WIN1
    input  wire [71:0]  win_rect_all,  // per window {y2,y1,x2,x1}, 9 b each; WIN0 [35:0]
    input  wire [13:0]  win_in,        // WIN0 [6:0], WIN1 [13:7]
    input  wire [6:0]   win_out,
    // Blending needs the pixel below to be a second target. 0 = blend with whatever is below.
    input  wire         blend2_en,
    input  wire [6:0]   blend2_tgt,
    // Per-layer brighten / darken for the top pixel, unless it was alpha-blended.
    // 0 none, 1 lighten, 2 darken.
    input  wire [1:0]   fx_mode,
    input  wire [4:0]   fx_evy,
    input  wire [6:0]   fx_tgt,

    // t3d_ds: the 3D layer is RGB555 plus a half-blend flag in green's LSB.
    // Over a second target, a flagged 3D pixel blends 17/32 with 15/32 of the pixel below and an
    // unflagged one stays as is. Otherwise only the brightness effect applies.
    input  wire         t3d_ds,

    // Per-line table (ppu_line_tab.v): lt_en[i] = layer i takes its scroll or origin from the table.
    input  wire [31:0]  lt_base,
    input  wire [3:0]   lt_en,

    // Per layer: 8 bpp tiles, extended palettes, no wrap.
    // Each unit has its own 1,024-entry palette; pal_wtgt selects which of them a write goes to.
    input  wire [3:0]   bg_bpp8,
    input  wire [3:0]   bg_ext,
    input  wire [3:0]   bg_nowrap,

    // palette preload ({bank, colour}, routed by pal_wtgt)
    input  wire         pal_wen,
    input  wire [9:0]   pal_waddr,
    input  wire [4:0]   pal_wtgt,
    input  wire [15:0]  pal_wdata,

    // memory read port (behavioral mem or the SDRAM controller adapter)
    output wire [31:0]  m_araddr,
    output wire         m_arvalid,
    output wire         m_burst,     // 8-word burst (8-aligned address)
    input  wire         m_arready,
    input  wire [31:0]  m_rdata,
    input  wire         m_rvalid,

    // cache statistics
    output wire [31:0]  stat_hits,
    output wire [31:0]  stat_misses,

    // sim debug
    output wire [2:0]   dbg_fstate,
    output wire [7:0]   dbg_done_seen,
    output wire [7:0]   dbg_unit_en,
    output wire [3:0]   dbg_spr_state,
    output wire [1:0]   dbg_cache_state,
    // Line overruns: a new line was requested before the previous one finished. Each one shows a
    // stale line.
    output reg  [15:0]  dbg_line_overrun,
    output wire [8:0]   dbg_t3d_words,   // line-buffer writes on the last 3D line
    output wire [4:0]   dbg_arb,   // {busy, owner}
    output wire [4:0]   dbg_arb2,
    output wire [11:0]  dbg_bg_states,
    output wire [7:0]   dbg_done_cnt,  // bg0 done pulses (wrap)
    output wire [2:0]   dbg_c,         // {c_arvalid, c_arready, c_rvalid}

    // pixel stream out
    output reg          out_valid,
    output reg  [8:0]   out_x,
    output reg  [8:0]   out_line,
    output reg  [15:0]  out_pixel
);

    reg [8:0] line_y;

    // Renderers (0-3 BG, 4-5 affine, 6 sprites) -> arbiter -> cache; cache + 3D stream -> arb2 -> memory

    wire [223:0] arb_araddr;
    wire [6:0]   arb_arvalid;
    wire [6:0]   arb_arready;
    wire [6:0]   arb_rvalid;
    wire [31:0]  arb_rdata;

    wire [31:0] c_araddr;
    wire        c_arvalid;
    wire        c_arready;
    wire [31:0] c_rdata;
    wire        c_rvalid;

    wire arb_mburst_nc; // renderers issue single words; cache makes the bursts

    ppu_arbiter #(.N(7)) arb (
        .clk(clk), .rst(rst),
        .s_araddr(arb_araddr),
        .s_arvalid(arb_arvalid),
        .s_burst(7'b0),
        .s_arready(arb_arready),
        .s_rvalid(arb_rvalid),
        .s_rdata(arb_rdata),
        .m_araddr(c_araddr),
        .m_arvalid(c_arvalid),
        .m_burst(arb_mburst_nc),
        .m_arready(c_arready),
        .m_rdata(c_rdata),
        .m_rvalid(c_rvalid),
        .dbg_busy(dbg_arb[4]),
        .dbg_owner(dbg_arb[3:0])
    );

    // cache master side + 3D direct -> final 2-port arbiter to memory
    wire [31:0] cm_araddr;
    wire        cm_arvalid;
    wire        cm_burst;
    wire        cm_arready;
    wire [31:0] cm_rdata;
    wire        cm_rvalid;
    wire        t3d_burst;

    // 512 lines = 16 KB, 4-way.
    ppu_cache #(.LINES(512)) cache (
        .clk(clk), .rst(rst),
        .flush(cache_flush),
        .s_araddr(c_araddr),
        .s_arvalid(c_arvalid),
        .s_arready(c_arready),
        .s_rdata(c_rdata),
        .s_rvalid(c_rvalid),
        .m_araddr(cm_araddr),
        .m_arvalid(cm_arvalid),
        .m_burst(cm_burst),
        .m_arready(cm_arready),
        .m_rdata(cm_rdata),
        .m_rvalid(cm_rvalid),
        .stat_hits(stat_hits),
        .stat_misses(stat_misses),
        .dbg_state(dbg_cache_state)
    );

    // Port 0 = cache, 1 = 3D line fetch, 2 = per-line table (lowest priority).
    wire [95:0] arb2_araddr;
    wire [2:0]  arb2_arvalid;
    wire [2:0]  arb2_arready;
    wire [2:0]  arb2_rvalid;
    wire [31:0] arb2_rdata;
    wire        lt_burst;

    ppu_arbiter #(.N(3)) arb2 (
        .clk(clk), .rst(rst),
        .s_araddr(arb2_araddr),
        .s_arvalid(arb2_arvalid),
        .s_burst({lt_burst, t3d_burst, cm_burst}),
        .s_arready(arb2_arready),
        .s_rvalid(arb2_rvalid),
        .s_rdata(arb2_rdata),
        .m_araddr(m_araddr),
        .m_arvalid(m_arvalid),
        .m_burst(m_burst),
        .m_arready(m_arready),
        .m_rdata(m_rdata),
        .m_rvalid(m_rvalid),
        .dbg_busy(dbg_arb2[4]),
        .dbg_owner(dbg_arb2[3:0])
    );

    assign arb2_araddr[0*32 +: 32] = cm_araddr;
    assign arb2_arvalid[0]         = cm_arvalid;
    assign cm_arready              = arb2_arready[0];
    assign cm_rdata                = arb2_rdata;
    assign cm_rvalid               = arb2_rvalid[0];

    // ---- 3D line fetcher (port 0) -------------------------------------------

    // The 3D sequencer starts the fetcher, one line at a time, into a slot.
    reg         t3d_fstart;   // one-cycle pulse: fetch fetch_line into slot t3d_wslot
    reg  [8:0]  fetch_line;
    reg         t3d_wslot;
    wire        t3d_fdone;    // the fetcher finished its line
    wire        t3d_done;     // the sequencer: every line the next output line needs is held (a pulse)
    wire [31:0] t3d_araddr;
    wire        t3d_arvalid;
    // The 3D fetcher's line-buffer port.
    wire [7:0]  fetch_lbword;
    wire [31:0] fetch_lbdata;
    wire        fetch_lbwen;
    wire        fetch_done;
    assign      t3d_fdone  = fetch_done;
    wire [7:0]  t3d_lbword = fetch_lbword;
    wire [31:0] t3d_lbdata = fetch_lbdata;
    wire        t3d_lbwen  = fetch_lbwen;

    // 3D upscale, 320x192 to 480x272. Vertical source position = y * 192/272 as a 16.16 accumulator
    // (46265/65536). It must follow line_y wherever line_y changes, including when a line is loaded.
    reg [24:0] vacc;
    wire [24:0] vacc_next    = vacc + 25'd46265;
    localparam [8:0] T3D_SRC_WORDS = 9'd160;   // 320 pixels

    // 3D line sequencer. The buffer holds two tagged source lines. Per output line it works out
    // y0 = floor(sy) and y1 = min(y0 + 1, 191), fetches whatever is missing, then pulses t3d_done.
    // At most one fetch per output line in steady state.
    reg         t3d_req, t3d_inval;
    reg  [1:0]  q_st;
    localparam  Q_IDLE = 2'd0, Q_PLAN = 2'd1, Q_F0 = 2'd2, Q_F1 = 2'd3;
    reg  [8:0]  tag0, tag1;
    reg         tv0, tv1;
    reg         rd_s0, rd_s1;      // the slots of y0 / y1 for the line being streamed
    reg  [4:0]  line_fy;           // its vertical weight (/32)
    reg         q_need1;           // y1 still to fetch after y0
    reg  [8:0]  q_y1;
    reg         q_done;
    assign      t3d_done = q_done;
    // The slots belong to the buffer at q_base. A new t3d_base makes them stale.
    reg  [31:0] q_base;
    // t3d_base and its compare are registered for timing. The base only changes at vsync, far from
    // any line fetch.
    reg  [31:0] t3d_base_r1, t3d_base_r2;
    reg         q_bchg;
    always @(posedge clk)
    begin
        t3d_base_r1 <= t3d_base;
        t3d_base_r2 <= t3d_base_r1;
        q_bchg      <= (t3d_base_r1 != q_base);
    end
    wire        q_inval = t3d_inval || q_bchg;
`ifdef SRH_T3D_BASE_MON
    /* verilator lint_off BLKSEQ */
    /* verilator lint_off PROCASSINIT */
    integer t3d_base_race = 0;
    always @(posedge clk)
        if (!rst && (q_st == Q_PLAN) && ((t3d_base != t3d_base_r1) || (t3d_base_r1 != t3d_base_r2)))
        begin
            t3d_base_race = t3d_base_race + 1;
            $display("SRH_T3D_BASE_MON: Q_PLAN within 2 clk of a t3d_base change (count %0d, line_y %0d)",
                     t3d_base_race, line_y);
        end
    /* verilator lint_on PROCASSINIT */
    /* verilator lint_on BLKSEQ */
`endif
    wire [8:0]  q_y0  = vacc[24:16];
    wire [8:0]  q_y1w = (q_y0 >= 9'd191) ? q_y0 : (q_y0 + 9'd1);
    /* fy = the fraction rounded to 5 bits, held at 31 (a fraction >= 63/64 stays on y0's side) */
    wire [5:0]  q_fy6 = {1'b0, vacc[15:11]} + {5'd0, vacc[10]};
    wire        q_h00 = !q_inval && tv0 && (tag0 == q_y0);   // y0 held in slot 0
    wire        q_h01 = !q_inval && tv1 && (tag1 == q_y0);   // ... slot 1
    wire        q_h10 = !q_inval && tv0 && (tag0 == q_y1w);
    wire        q_h11 = !q_inval && tv1 && (tag1 == q_y1w);
    wire        q_hit0 = q_h00 || q_h01;
    wire        q_hit1 = q_h10 || q_h11;
    /* y0's slot: where it is, else the one not holding y1 (slot 0 if neither) */
    wire        q_s0  = q_hit0 ? q_h01 : (q_hit1 ? q_h10 : 1'b0);
    /* y1's slot: where it is, else the other one */
    wire        q_s1  = (q_y1w == q_y0) ? q_s0 : (q_hit1 ? q_h11 : !q_s0);

    always @(posedge clk)
    begin
        t3d_fstart <= 1'b0;
        q_done     <= 1'b0;
        if (rst)
        begin
            q_st <= Q_IDLE;
            tv0  <= 1'b0;
            tv1  <= 1'b0;
        end
        else
        begin
            case (q_st)
                Q_IDLE:
                    if (t3d_req) q_st <= Q_PLAN;
                Q_PLAN:
                begin
                    q_base <= t3d_base_r2;     // the base q_bchg was computed against
                    if (q_inval)
                    begin
                        tv0 <= 1'b0;
                        tv1 <= 1'b0;
                    end
                    rd_s0    <= q_s0;
                    rd_s1    <= q_s1;
                    line_fy  <= q_fy6[5] ? 5'd31 : q_fy6[4:0];
                    q_y1     <= q_y1w;
                    q_need1  <= (q_y1w != q_y0) && !q_hit1;
                    if (!q_hit0)
                    begin
                        fetch_line <= q_y0;
                        t3d_wslot  <= q_s0;
                        if (q_s0) tv1 <= 1'b0; else tv0 <= 1'b0;
                        if (q_s0) tag1 <= q_y0; else tag0 <= q_y0;
                        t3d_fstart <= 1'b1;
                        q_st       <= Q_F0;
                    end
                    else if ((q_y1w != q_y0) && !q_hit1)
                    begin
                        fetch_line <= q_y1w;
                        t3d_wslot  <= q_s1;
                        if (q_s1) tv1 <= 1'b0; else tv0 <= 1'b0;
                        if (q_s1) tag1 <= q_y1w; else tag0 <= q_y1w;
                        t3d_fstart <= 1'b1;
                        q_need1    <= 1'b0;
                        q_st       <= Q_F1;
                    end
                    else
                    begin
                        q_done <= 1'b1;
                        q_st   <= Q_IDLE;
                    end
                end
                Q_F0:
                    if (t3d_fdone)
                    begin
                        if (t3d_wslot) tv1 <= 1'b1; else tv0 <= 1'b1;
                        if (q_need1)
                        begin
                            fetch_line <= q_y1;
                            t3d_wslot  <= rd_s1;
                            if (rd_s1) tv1 <= 1'b0; else tv0 <= 1'b0;
                            if (rd_s1) tag1 <= q_y1; else tag0 <= q_y1;
                            t3d_fstart <= 1'b1;
                            q_st       <= Q_F1;
                        end
                        else
                        begin
                            q_done <= 1'b1;
                            q_st   <= Q_IDLE;
                        end
                    end
                Q_F1:
                    if (t3d_fdone)
                    begin
                        if (t3d_wslot) tv1 <= 1'b1; else tv0 <= 1'b1;
                        q_done <= 1'b1;
                        q_st   <= Q_IDLE;
                    end
                default: q_st <= Q_IDLE;
            endcase
        end
    end

    ppu_t3d_fetch t3df (
        .clk(clk), .rst(rst),
        .start(t3d_fstart),
        .done(fetch_done),
        .line_y(fetch_line),
        .src_words(T3D_SRC_WORDS),
        .base(t3d_base),
        .m_araddr(t3d_araddr),
        .m_arvalid(t3d_arvalid),
        .m_burst(t3d_burst),
        .m_arready(arb2_arready[1]),
        .m_rdata(arb2_rdata),
        .m_rvalid(arb2_rvalid[1]),
        .lb_word(fetch_lbword),
        .lb_data(fetch_lbdata),
        .lb_wen(fetch_lbwen),
        .dbg_words(dbg_t3d_words)
    );

    assign arb2_araddr[1*32 +: 32] = t3d_araddr;
    assign arb2_arvalid[1]         = t3d_arvalid;

    // Per-line table (port 2 of arb2).
    // A line starts only once its table entry is held. The next line's entry is fetched ahead; line 0
    // waits for the frame's registers to commit.
    reg          lt_want;
    reg  [8:0]   lt_want_line;
    reg          lt_inval;
    reg  [143:0] lt_cur;
    wire         lt_any = |lt_en;
    wire         lt_ent_ok;
    wire [8:0]   lt_ent_line;
    wire [143:0] lt_ent;
    wire [31:0]  lt_araddr;
    wire         lt_arvalid;

    ppu_line_tab ltab (
        .clk(clk), .rst(rst),
        .base(lt_base),
        .want(lt_want && lt_any),
        .want_line(lt_want_line),
        .inval(lt_inval),
        .ent_ok(lt_ent_ok),
        .ent_line(lt_ent_line),
        .ent(lt_ent),
        .m_araddr(lt_araddr),
        .m_arvalid(lt_arvalid),
        .m_burst(lt_burst),
        .m_arready(arb2_arready[2]),
        .m_rdata(arb2_rdata),
        .m_rvalid(arb2_rvalid[2])
    );
    assign arb2_araddr[2*32 +: 32] = lt_araddr;
    assign arb2_arvalid[2]         = lt_arvalid;

    // ---- text BG layers (ports 1-4) ------------------------------------------

    reg  [3:0]  bg_start;
    wire [3:0]  bg_done;
    wire [31:0] araddr_l  [0:3];
    wire        arvalid_l [0:3];
    wire [8:0]  lbwa_l    [0:3];
    wire [15:0] lbwd_l    [0:3];
    wire        lbop_l    [0:3];
    wire        lbwe_l    [0:3];

    genvar gi;
    generate
        for (gi = 0; gi < 4; gi = gi + 1)
        begin : layers
            ppu_bg_line #(
                .LINE_W(SCREEN_W)
            ) bg (
                .clk(clk),
                .rst(rst),
                .start(bg_start[gi]),
                .done(bg_done[gi]),
                .line_y(line_y),
                // Scroll from the per-line table if enabled, else the frame's.
                .scroll_x(lt_en[gi] ? lt_cur[gi*36 +: 10]      : scroll_x_all[gi*10 +: 10]),
                .scroll_y(lt_en[gi] ? lt_cur[gi*36 + 18 +: 10] : scroll_y_all[gi*10 +: 10]),
                .map_base(map_base_all[gi*32 +: 32]),
                .tile_base(tile_base_all[gi*32 +: 32]),
                .bpp8(bg_bpp8[gi]),
                .ext_pal(bg_ext[gi]),
                .nowrap(bg_nowrap[gi]),
                .pal_wen(pal_wen && pal_wtgt[gi]),
                .pal_waddr(pal_waddr),
                .pal_wdata(pal_wdata),
                .m_araddr(araddr_l[gi]),
                .m_arvalid(arvalid_l[gi]),
                .m_arready(arb_arready[gi]),
                .m_rdata(arb_rdata),
                .m_rvalid(arb_rvalid[gi]),
                .lb_waddr(lbwa_l[gi]),
                .lb_wdata(lbwd_l[gi]),
                .lb_wopaque(lbop_l[gi]),
                .lb_wen(lbwe_l[gi]),
                .dbg_state(dbg_bg_states[gi*3 +: 3])
            );
            assign arb_araddr[gi*32 +: 32] = araddr_l[gi];
            assign arb_arvalid[gi]         = arvalid_l[gi];
        end
    endgenerate

    // ---- affine units for layers 2/3 (ports 5-6) ------------------------------

    reg  [1:0]  aff_start;
    wire [1:0]  aff_done;
    wire [31:0] aff_araddr  [0:1];
    wire        aff_arvalid [0:1];
    wire [8:0]  aff_lbwa    [0:1];
    wire [15:0] aff_lbwd    [0:1];
    wire        aff_lbop    [0:1];
    wire        aff_lbwe    [0:1];

    genvar ga;
    generate
        for (ga = 0; ga < 2; ga = ga + 1)
        begin : afflayers
            ppu_bg_affine_line #(
                .LINE_W(SCREEN_W)
            ) aff (
                .clk(clk),
                .rst(rst),
                .start(aff_start[ga]),
                .done(aff_done[ga]),
                .line_y(line_y),
                .pa($signed(aff_pa_all[ga*16 +: 16])),
                .pb($signed(aff_pb_all[ga*16 +: 16])),
                .pc($signed(aff_pc_all[ga*16 +: 16])),
                .pd($signed(aff_pd_all[ga*16 +: 16])),
                // Origin from the per-line table if enabled, else the frame's.
                .ox(lt_en[ga+2] ? $signed(lt_cur[(ga+2)*36 +: 18])      : $signed(aff_ox_all[ga*18 +: 18])),
                .oy(lt_en[ga+2] ? $signed(lt_cur[(ga+2)*36 + 18 +: 18]) : $signed(aff_oy_all[ga*18 +: 18])),
                .line_abs(lt_en[ga+2]),
                .map_base(map_base_all[(ga+2)*32 +: 32]),
                .tile_base(tile_base_all[(ga+2)*32 +: 32]),
                .bpp8(bg_bpp8[ga+2]),
                .ext_pal(bg_ext[ga+2]),
                .nowrap(bg_nowrap[ga+2]),
                .pal_wen(pal_wen && pal_wtgt[ga+2]),
                .pal_waddr(pal_waddr),
                .pal_wdata(pal_wdata),
                .m_araddr(aff_araddr[ga]),
                .m_arvalid(aff_arvalid[ga]),
                .m_arready(arb_arready[4+ga]),
                .m_rdata(arb_rdata),
                .m_rvalid(arb_rvalid[4+ga]),
                .lb_waddr(aff_lbwa[ga]),
                .lb_wdata(aff_lbwd[ga]),
                .lb_wopaque(aff_lbop[ga]),
                .lb_wen(aff_lbwe[ga])
            );
            assign arb_araddr[(4+ga)*32 +: 32] = aff_araddr[ga];
            assign arb_arvalid[4+ga]           = aff_arvalid[ga];
        end
    endgenerate

    // ---- sprite unit (port 7) --------------------------------------------------

    reg         spr_start;
    wire        spr_done;
    wire [31:0] spr_araddr;
    wire        spr_arvalid;
    wire [8:0]  spr_lbwa;
    wire [15:0] spr_lbwd;
    wire [1:0]  spr_lbpri;
    wire        spr_lbsemi;   // R9
    wire        spr_lbwe;
    wire        spr_lbclear;

    ppu_spr_line #(
        .LINE_W(SCREEN_W)
    ) spr (
        .clk(clk),
        .rst(rst),
        .start(spr_start),
        .done(spr_done),
        .line_y(line_y),
        .tile_base(spr_tile_base),
        .oam_wen(oam_wen),
        .oam_waddr(oam_waddr),
        .oam_wdata(oam_wdata),
        .mat_wen(mat_wen),
        .mat_waddr(mat_waddr),
        .mat_wdata(mat_wdata),
        // Sprite palette, all 4 banks.
        .pal_wen(pal_wen && pal_wtgt[4]),
        .pal_waddr(pal_waddr),
        .pal_wdata(pal_wdata),
        .m_araddr(spr_araddr),
        .m_arvalid(spr_arvalid),
        .m_arready(arb_arready[6]),
        .m_rdata(arb_rdata),
        .m_rvalid(arb_rvalid[6]),
        .lb_waddr(spr_lbwa),
        .lb_wdata(spr_lbwd),
        .lb_wpri(spr_lbpri),
        .lb_wsemi(spr_lbsemi),
        .lb_wen(spr_lbwe),
        .lb_clear(spr_lbclear),
        .dbg_state(dbg_spr_state)
    );

    assign arb_araddr[6*32 +: 32] = spr_araddr;
    assign arb_arvalid[6]         = spr_arvalid;

    // ---- line buffers ------------------------------------------------------------

    reg [16:0] lb0 [0:SCREEN_W-1];
    reg [16:0] lb1 [0:SCREEN_W-1];
    reg [16:0] lb2 [0:SCREEN_W-1];
    reg [16:0] lb3 [0:SCREEN_W-1];

    always @(posedge clk)
    begin
        if (lbwe_l[0]) lb0[lbwa_l[0]] <= {lbop_l[0], lbwd_l[0]};
        if (lbwe_l[1]) lb1[lbwa_l[1]] <= {lbop_l[1], lbwd_l[1]};
        if (layer_affine[0] ? aff_lbwe[0] : lbwe_l[2])
            lb2[layer_affine[0] ? aff_lbwa[0] : lbwa_l[2]]
                <= layer_affine[0] ? {aff_lbop[0], aff_lbwd[0]} : {lbop_l[2], lbwd_l[2]};
        if (layer_affine[1] ? aff_lbwe[1] : lbwe_l[3])
            lb3[layer_affine[1] ? aff_lbwa[1] : lbwa_l[3]]
                <= layer_affine[1] ? {aff_lbop[1], aff_lbwd[1]} : {lbop_l[3], lbwd_l[3]};
    end

    // Sprite line buffer: {semi-transparent, priority, RGB565} + validity bitmap.
    reg [18:0]          lbs [0:SCREEN_W-1];
    reg [SCREEN_W-1:0]  lbs_valid;

    always @(posedge clk)
    begin
        if (spr_lbclear)
        begin
            lbs_valid <= {SCREEN_W{1'b0}};
        end
        else if (spr_lbwe)
        begin
            lbs[spr_lbwa]       <= {spr_lbsemi, spr_lbpri, spr_lbwd};
            lbs_valid[spr_lbwa] <= 1'b1;
        end
    end

    // 3D line buffer: two source lines, even / odd pixel banks, true dual port. Port A writes during
    // the fetch and reads line y0 during streamout, port B reads line y1.
    reg [15:0] lb3d_e [0:511];
    reg [15:0] lb3d_o [0:511];

    // Streamout pipeline: line-buffer reads, 3D bilinear filter (the rest delayed), priority resolve,
    // blend and brightness.

    reg [8:0]  sx;

    // stage 0 registers
    reg        p0_v;
    reg [8:0]  p0_sx, p0_line;
    reg [16:0] p0_bg [0:3];
    reg [18:0] p0_spr;
    reg        p0_spr_valid;
    reg [15:0] p0_ae, p0_ao;   // line y0, even / odd banks
    reg [15:0] p0_be, p0_bo;   //      line y1, the same words
    reg        p0_odd;         // x0 odd
    reg        p0_clx;         // x0 is the source line's last pixel: x1 = x0
    reg [4:0]  p0_fx;          // horizontal weight (/32)
    // stage 1 registers (after the bilinear filter)
    reg        p1_v;
    reg [8:0]  p1_sx, p1_line;
    reg [16:0] p1_bg [0:3];
    reg [18:0] p1_spr;
    reg        p1_spr_valid;
    reg [15:0] p1_3d;          // the 3D candidate's colour: bilinear or the nearest sample

    // Horizontal upscale: the source pixel moves by 2/3 per output pixel (43691/65536).
    reg [24:0] hx3d;
    localparam [24:0] HX3D_STEP = 25'd43691;
    // hx3d must only advance together with sx, and is cleared with it.
    wire [7:0] t3d_rd_word = hx3d[24:17];
    wire       t3d_rd_odd  = hx3d[16];
    // x1 = x0 + 1 is in the other bank, so bank e reads word w + odd and bank o reads word w.
    wire [7:0] t3d_rd_e    = t3d_rd_word + {7'd0, t3d_rd_odd};
    wire [5:0] t3d_fx6     = {1'b0, hx3d[15:11]} + {5'd0, hx3d[10]};   // fraction rounded to 5 bits, held at 31
    wire [8:0] lb3d_aa_e   = t3d_lbwen ? {t3d_wslot, t3d_lbword} : {rd_s0, t3d_rd_e};
    wire [8:0] lb3d_aa_o   = t3d_lbwen ? {t3d_wslot, t3d_lbword} : {rd_s0, t3d_rd_word};

    always @(posedge clk)
    begin
        if (t3d_lbwen) lb3d_e[lb3d_aa_e] <= t3d_lbdata[15:0];
        p0_ae <= lb3d_e[lb3d_aa_e];
        p0_be <= lb3d_e[{rd_s1, t3d_rd_e}];
    end

    always @(posedge clk)
    begin
        if (t3d_lbwen) lb3d_o[lb3d_aa_o] <= t3d_lbdata[31:16];
        p0_ao <= lb3d_o[lb3d_aa_o];
        p0_bo <= lb3d_o[{rd_s1, t3d_rd_word}];
    end

    always @(posedge clk)
    begin
        p0_odd       <= t3d_rd_odd;
        p0_clx       <= (hx3d[24:16] >= 9'd319);
        p0_fx        <= t3d_fx6[5] ? 5'd31 : t3d_fx6[4:0];
        p0_bg[0]     <= lb0[sx];
        p0_bg[1]     <= lb1[sx];
        p0_bg[2]     <= lb2[sx];
        p0_bg[3]     <= lb3[sx];
        p0_spr       <= lbs[sx];
        p0_spr_valid <= lbs_valid[sx] && spr_en;
        p0_sx        <= sx;
        p0_line      <= line_y;
    end

    // Bilinear filter, five stages after the line-buffer read. If any of the four samples carries the
    // half-blend flag, the nearest sample is used instead.
    //   t = 32 a + (b - a) fx                        per line and channel
    //   c = (32 t0 + 512 + (t1 - t0) fy) >> 10
    // Stages: R samples, A select and subtract, H horizontal, V1 / V2 vertical.
    // The other candidates run in a delay line next to it.
    // In t3d_ds mode, green is expanded back to 6 bits: c * 2 + (c != 0).

    localparam DLW = 1 + 9 + 9 + 4 * 17 + 19 + 1;
    reg  [DLW - 1 : 0] dl0, dl1, dl2, dl3;
    always @(posedge clk)
    begin
        dl0 <= {p0_v, p0_sx, p0_line, p0_bg[0], p0_bg[1], p0_bg[2], p0_bg[3], p0_spr, p0_spr_valid};
        dl1 <= dl0;
        dl2 <= dl1;
        dl3 <= dl2;
    end

    // ---- R: the raw samples
    reg [15:0] r_ae, r_ao, r_be, r_bo;
    reg        r_odd, r_clx;
    reg [4:0]  r_fx;
    always @(posedge clk)
    begin
        r_ae  <= p0_ae;
        r_ao  <= p0_ao;
        r_be  <= p0_be;
        r_bo  <= p0_bo;
        r_odd <= p0_odd;
        r_clx <= p0_clx;
        r_fx  <= p0_fx;
    end

    // ---- A: the four samples, the rule, a and b - a
    wire [15:0] s00 = r_odd ? r_ao : r_ae;                    // (x0, y0): the nearest sample
    wire [15:0] s10 = r_clx ? s00 : (r_odd ? r_ae : r_ao);    // (x1, y0)
    wire [15:0] s01 = r_odd ? r_bo : r_be;                    // (x0, y1)
    wire [15:0] s11 = r_clx ? s01 : (r_odd ? r_be : r_bo);    // (x1, y1)
    wire        fl4 = t3d_ds && (s00[5] || s10[5] || s01[5] || s11[5]);
    wire        use_bil = !fl4;

    function [5:0] ch_g;   // green: 6 bits, or the 5 of t3d_ds mode
        input [15:0] s;
        input        ds;
        ch_g = ds ? {1'b0, s[10:6]} : s[10:5];
    endfunction

    function [10:0] dif11;   // b - a, modulo 2^11
        input [5:0] a;
        input [5:0] b;
        dif11 = {5'd0, b} - {5'd0, a};
    endfunction

    reg [15:0] a_near;
    reg        a_use;
    reg [4:0]  a_fx;
    reg [5:0]  a_rt, a_gt, a_bt, a_rb, a_gb, a_bb;    // a: x0's channel, top (y0) / bottom (y1) line
    reg [10:0] d_rt, d_gt, d_bt, d_rb, d_gb, d_bb;    // b - a
    always @(posedge clk)
    begin
        a_near <= s00;
        a_use  <= use_bil;
        a_fx   <= r_fx;
        a_rt   <= {1'b0, s00[15:11]};
        a_gt   <= ch_g(s00, t3d_ds);
        a_bt   <= {1'b0, s00[4:0]};
        a_rb   <= {1'b0, s01[15:11]};
        a_gb   <= ch_g(s01, t3d_ds);
        a_bb   <= {1'b0, s01[4:0]};
        d_rt   <= dif11({1'b0, s00[15:11]}, {1'b0, s10[15:11]});
        d_gt   <= dif11(ch_g(s00, t3d_ds), ch_g(s10, t3d_ds));
        d_bt   <= dif11({1'b0, s00[4:0]},   {1'b0, s10[4:0]});
        d_rb   <= dif11({1'b0, s01[15:11]}, {1'b0, s11[15:11]});
        d_gb   <= dif11(ch_g(s01, t3d_ds), ch_g(s11, t3d_ds));
        d_bb   <= dif11({1'b0, s01[4:0]},   {1'b0, s11[4:0]});
    end

    // ---- H: the horizontal lerps, t = 32 a + (b - a) fx (modulo 2^11)
    function [10:0] lerp_h;
        input [5:0]  a;
        input [10:0] d;
        input [4:0]  f;
        lerp_h = {a, 5'd0} + (d * {6'd0, f});
    endfunction

    reg [15:0] h_near;
    reg        h_use;
    reg [10:0] h_rt, h_gt, h_bt, h_rb, h_gb, h_bb;
    always @(posedge clk)
    begin
        h_near <= a_near;
        h_use  <= a_use;
        h_rt   <= lerp_h(a_rt, d_rt, a_fx);
        h_gt   <= lerp_h(a_gt, d_gt, a_fx);
        h_bt   <= lerp_h(a_bt, d_bt, a_fx);
        h_rb   <= lerp_h(a_rb, d_rb, a_fx);
        h_gb   <= lerp_h(a_gb, d_gb, a_fx);
        h_bb   <= lerp_h(a_bb, d_bb, a_fx);
    end

    // ---- V1: 32 t0 + 512 and t1 - t0 (modulo 2^17)
    reg [15:0] v_near;
    reg        v_use;
    reg [16:0] v_br, v_bg, v_bb;   // 32 t0 + 512
    reg [16:0] v_dr, v_dg, v_db;   // t1 - t0
    always @(posedge clk)
    begin
        v_near <= h_near;
        v_use  <= h_use;
        v_br   <= {1'b0, h_rt, 5'd0} + 17'd512;
        v_bg   <= {1'b0, h_gt, 5'd0} + 17'd512;
        v_bb   <= {1'b0, h_bt, 5'd0} + 17'd512;
        v_dr   <= {6'd0, h_rb} - {6'd0, h_rt};
        v_dg   <= {6'd0, h_gb} - {6'd0, h_gt};
        v_db   <= {6'd0, h_bb} - {6'd0, h_bt};
    end

    // ---- V2: the vertical lerp, pack, select -> stage 1 (the other candidates from the delay line)
    wire [16:0] acc_r = v_br + (v_dr * {12'd0, line_fy});
    wire [16:0] acc_g = v_bg + (v_dg * {12'd0, line_fy});
    wire [16:0] acc_b = v_bb + (v_db * {12'd0, line_fy});
    /* RGB565, or in t3d_ds mode RGB555 with the flag bit clear (a flagged sample never takes this path) */
    wire [15:0] bl_c = t3d_ds ? {acc_r[14:10], acc_g[14:10], 1'b0, acc_b[14:10]}
                              : {acc_r[14:10], acc_g[15:10], acc_b[14:10]};
    always @(posedge clk)
    begin
        {p1_v, p1_sx, p1_line, p1_bg[0], p1_bg[1], p1_bg[2], p1_bg[3], p1_spr, p1_spr_valid} <= dl3;
        p1_3d  <= v_use ? bl_c : v_near;
    end

    // candidates in tie-rank order spr > 3d > bg0..bg3 (from stage-1 regs)
    wire [5:0]  c_valid_w;
    wire [15:0] c_color_w [0:5];
    wire [1:0]  c_pri_w   [0:5];

    assign c_valid_w[0] = p1_spr_valid;
    assign c_color_w[0] = p1_spr[15:0];
    assign c_pri_w[0]   = p1_spr[17:16];
    wire        semi_w      = p1_spr[18];   // semi-transparent sprite pixel
    // Every 3D pixel is valid while the layer is on.
    assign c_valid_w[1] = t3d_en;
    assign c_color_w[1] = t3d_ds ? {p1_3d[15:6], |p1_3d[10:6], p1_3d[4:0]} : p1_3d;
    assign c_pri_w[1]   = t3d_pri;
    wire        h3d_w       = t3d_ds && p1_3d[5];

    genvar gc;
    generate
        for (gc = 0; gc < 4; gc = gc + 1)
        begin : cands
            assign c_valid_w[2+gc] = layer_en[gc] && p1_bg[gc][16];
            assign c_color_w[2+gc] = p1_bg[gc][15:0];
            assign c_pri_w[2+gc]   = layer_pri[gc*2 +: 2];
        end
    endgenerate

    // Window region of the stage-1 pixel. One axis: [a, b), wraps when a > b, empty when a == b.
    function in_span;
        input [8:0] v;
        input [8:0] a;
        input [8:0] b;
        begin
            in_span = (a <= b) ? ((v >= a) && (v < b)) : ((v >= a) || (v < b));
        end
    endfunction

    wire in_w0 = win_en[0]
        && in_span(p1_sx,   win_rect_all[ 8: 0], win_rect_all[17: 9])
        && in_span(p1_line, win_rect_all[26:18], win_rect_all[35:27]);
    wire in_w1 = win_en[1]
        && in_span(p1_sx,   win_rect_all[44:36], win_rect_all[53:45])
        && in_span(p1_line, win_rect_all[62:54], win_rect_all[71:63]);
    /* [5:0] layer enables, [6] colour effects; all on with no window enabled */
    wire [6:0] reg_mask = (win_en == 2'b00) ? 7'h7F
                        : in_w0 ? win_in[6:0]
                        : in_w1 ? win_in[13:7]
                        : win_out;

    // stage 1b: registered candidate set (keeps EBR clk-to-q + key compare
    // out of the resolver cone)
    reg        p1b_v;
    reg [8:0]  p1b_sx, p1b_line;
    reg [5:0]  c_valid;
    reg [15:0] c_color [0:5];
    reg [1:0]  c_pri   [0:5];
    reg        p1b_fx_ok;     // colour effects enabled in this pixel's region
    reg        c_h3d;         // 3D half-blend flag
    reg        c_semi;        // semi-transparent sprite
    integer ck;
    always @(posedge clk)
    begin
        p1b_v    <= p1_v;
        p1b_sx   <= p1_sx;
        p1b_line <= p1_line;
        c_valid  <= c_valid_w & reg_mask[5:0];
        p1b_fx_ok <= reg_mask[6];
        c_h3d    <= h3d_w;
        c_semi   <= semi_w;
        for (ck = 0; ck < 6; ck = ck + 1)
        begin
            c_color[ck] <= c_color_w[ck];
            c_pri[ck]   <= c_pri_w[ck];
        end
    end

    // Pick the top and second pixel first (two indices), then mux colours and work out the flags in
    // the next stage.
    reg [2:0]  win_src, blw_src;
    reg        win_found, blw_found;
    integer p, ci;
    always @(*)
    begin
        win_src   = 3'd7;
        blw_src   = 3'd6;      // nothing below: the backdrop
        win_found = 1'b0;
        blw_found = 1'b0;
        for (p = 0; p < 4; p = p + 1)
        begin
            for (ci = 0; ci < 6; ci = ci + 1)
            begin
                if (c_valid[ci] && (c_pri[ci] == p[1:0]))
                begin
                    if (!win_found)
                    begin
                        win_src   = ci[2:0];
                        win_found = 1'b1;
                    end
                    else if (!blw_found && (ci[2:0] != win_src))
                    begin
                        blw_src   = ci[2:0];
                        blw_found = 1'b1;
                    end
                end
            end
        end
    end

    // Stage 1c registers: the pick, the candidate colours, the per-pixel bits.
    reg        p1c_v;
    reg [8:0]  p1c_sx, p1c_line;
    reg        p1c_fx_ok;
    reg        k_h3d, k_semi;
    reg [15:0] k_color [0:5];
    reg [2:0]  k_win, k_blw;
    reg        k_wf, k_bf;
    integer kc;
    always @(posedge clk)
    begin
        p1c_v     <= p1b_v;
        p1c_sx    <= p1b_sx;
        p1c_line  <= p1b_line;
        p1c_fx_ok <= p1b_fx_ok;
        k_h3d     <= c_h3d;
        k_semi    <= c_semi;
        k_win     <= win_src;
        k_blw     <= blw_src;
        k_wf      <= win_found;
        k_bf      <= blw_found;
        for (kc = 0; kc < 6; kc = kc + 1)
            k_color[kc] <= c_color[kc];
    end

    function [15:0] k_sel;
        input [2:0] idx;
        input [15:0] c0, c1, c2, c3, c4, c5, bd;
        begin
            case (idx)
                3'd0:    k_sel = c0;
                3'd1:    k_sel = c1;
                3'd2:    k_sel = c2;
                3'd3:    k_sel = c3;
                3'd4:    k_sel = c4;
                3'd5:    k_sel = c5;
                default: k_sel = bd;
            endcase
        end
    endfunction
    wire [15:0] win_color = k_wf ? k_sel(k_win, k_color[0], k_color[1], k_color[2], k_color[3], k_color[4], k_color[5], backdrop)
                                 : backdrop;
    wire [15:0] blw_color = k_bf ? k_sel(k_blw, k_color[0], k_color[1], k_color[2], k_color[3], k_color[4], k_color[5], backdrop)
                                 : backdrop;

    // Blend only onto a second target and where the window allows effects. Brightness applies to the
    // top pixel if it wasn't blended.
    wire [2:0] win_idx    = k_wf ? k_win : 3'd6;
    wire       sec_ok     = !blend2_en || blend2_tgt[k_blw];
    // A 3D pixel on top in t3d_ds mode: never EVA / EVB (see the t3d_ds port).
    wire       ds3d       = t3d_ds && k_wf && (k_win == 3'd1);
    wire       h_now      = ds3d && k_h3d && sec_ok;
    // A semi-transparent sprite on top always blends over a second target.
    wire       semi_top   = k_wf && (k_win == 3'd0) && k_semi;
    wire       blend_now  = k_wf && !ds3d && (semi_top || (blend_en[k_win[2:0]] && p1c_fx_ok)) && sec_ok;
    wire       fx_now     = !blend_now && !(ds3d && sec_ok) && p1c_fx_ok && (fx_mode != 2'd0) && fx_tgt[win_idx];

    // stage 2 registers
    reg        p2_v;
    reg [8:0]  p2_sx, p2_line;
    reg [15:0] p2_win, p2_blw;
    reg        p2_blend;
    reg        p2_h;          // half blend
    reg        p2_fx;

    always @(posedge clk)
    begin
        p2_v     <= p1c_v;
        p2_sx    <= p1c_sx;
        p2_line  <= p1c_line;
        p2_win   <= win_color;
        p2_blw   <= blw_color;
        p2_blend <= blend_now;
        p2_h     <= h_now;
        p2_fx    <= fx_now;
    end

    wire do_blend = p2_blend;

    // EVA / EVB / EVY are in 1/16 steps and saturate at 16. 11 bits, so the blend can't overflow.
    function [4:0] k16;
        input [4:0] k;
        begin
            k16 = (k > 5'd16) ? 5'd16 : k;
        end
    endfunction

    function [15:0] blend565;
        input [15:0] a;
        input [15:0] b;
        input [4:0]  ka_in;
        input [4:0]  kb_in;
        reg [4:0]  ka, kb;
        reg [10:0] r, g, bl;
        begin
            ka = k16(ka_in);
            kb = k16(kb_in);
            r  = (a[15:11] * ka + b[15:11] * kb) >> 4;
            g  = (a[10:5]  * ka + b[10:5]  * kb) >> 4;
            bl = (a[4:0]   * ka + b[4:0]   * kb) >> 4;
            blend565 = { (r  > 10'd31) ? 5'd31 : r[4:0],
                         (g  > 10'd63) ? 6'd63 : g[5:0],
                         (bl > 10'd31) ? 5'd31 : bl[4:0] };
        end
    endfunction

    // 3D half blend: 17/32 of the 3D pixel + 15/32 of the pixel below, rounded.
    function [15:0] hblend565;
        input [15:0] a;
        input [15:0] b;
        reg [10:0] r, g, bl;
        begin
            r  = ({a[15:11], 4'd0} + a[15:11] + {b[15:11], 4'd0} - b[15:11] + 11'd16) >> 5;
            g  = ({a[10:5],  4'd0} + a[10:5]  + {b[10:5],  4'd0} - b[10:5]  + 11'd16) >> 5;
            bl = ({a[4:0],   4'd0} + a[4:0]   + {b[4:0],   4'd0} - b[4:0]   + 11'd16) >> 5;
            hblend565 = {r[4:0], g[5:0], bl[4:0]};
        end
    endfunction

    // stage 3: blend result registered before brightness
    reg        p3_v;
    reg [8:0]  p3_sx, p3_line;
    reg [15:0] p3_color;
    reg        p3_fx;

    always @(posedge clk)
    begin
        p3_v     <= p2_v;
        p3_sx    <= p2_sx;
        p3_line  <= p2_line;
        p3_color <= do_blend ? blend565(p2_win, p2_blw, eva, evb)
                  : p2_h     ? hblend565(p2_win, p2_blw)
                  :            p2_win;
        p3_fx    <= p2_fx;
    end

    /* k saturates at 16 (k16, above): with k up to 31 the lighten products
     * overflowed 10 bits and the result ran past the channel maximum. */
    function [15:0] bright565;
        input [15:0] a;
        input [1:0]  mode;
        input [4:0]  k_in;
        reg [4:0] k;
        reg [9:0] r, g, bl;
        begin
            k = k16(k_in);
            if (mode == 2'd1)
            begin
                r  = a[15:11] + (((5'd31 - a[15:11]) * k) >> 4);
                g  = a[10:5]  + (((6'd63 - a[10:5])  * k) >> 4);
                bl = a[4:0]   + (((5'd31 - a[4:0])   * k) >> 4);
            end
            else if (mode == 2'd2)
            begin
                r  = a[15:11] - ((a[15:11] * k) >> 4);
                g  = a[10:5]  - ((a[10:5]  * k) >> 4);
                bl = a[4:0]   - ((a[4:0]   * k) >> 4);
            end
            else
            begin
                r  = {5'd0, a[15:11]};
                g  = {4'd0, a[10:5]};
                bl = {5'd0, a[4:0]};
            end
            bright565 = {r[4:0], g[5:0], bl[4:0]};
        end
    endfunction

    // Stage 4: per-layer brighten / darken, registered before the master brightness.
    reg        p4_v;
    reg [8:0]  p4_sx, p4_line;
    reg [15:0] p4_color;

    always @(posedge clk)
    begin
        p4_v     <= p3_v;
        p4_sx    <= p3_sx;
        p4_line  <= p3_line;
        p4_color <= p3_fx ? bright565(p3_color, fx_mode, fx_evy) : p3_color;
    end

    // master brightness: every pixel, never windowed
    wire [15:0] resolved = bright565(p4_color, bright_mode, bright);

    // ---- frame sequencer: start everything, wait all, stream ------------------------

    // unit enables/dones: {spr, aff3, aff2, bg3, bg2, bg1, bg0, t3d}
    wire [7:0] unit_en = {
        spr_en,
        layer_en[3] && layer_affine[1],
        layer_en[2] && layer_affine[0],
        layer_en[3] && !layer_affine[1],
        layer_en[2] && !layer_affine[0],
        layer_en[1],
        layer_en[0],
        t3d_en
    };
    wire [7:0] unit_done_now = {
        spr_done, aff_done[1], aff_done[0],
        bg_done[3], bg_done[2], bg_done[1], bg_done[0],
        t3d_done
    };
    reg [7:0] done_seen;
    reg [3:0] drain;

    assign dbg_fstate    = fstate;
    assign dbg_c = {c_arvalid, c_arready, c_rvalid};
    reg [7:0] done_cnt_r;
    always @(posedge clk) if (bg_done[0]) done_cnt_r <= done_cnt_r + 8'd1;
    assign dbg_done_cnt = done_cnt_r;
    assign dbg_done_seen = done_seen;
    assign dbg_unit_en   = unit_en;

    localparam F_IDLE   = 3'd0;
    localparam F_RUN    = 3'd1;
    localparam F_STREAM = 3'd2;
    localparam F_DONE   = 3'd3;
    localparam F_WAITGO = 3'd4;
    localparam F_LT0    = 3'd5;   // waiting for line 0's table entry

    reg [2:0] fstate;
    reg       go_pend;   // line request from the scanout, latest wins
    reg [8:0] go_y;

    // The table entry for the line about to start is held (always true with the table off).
    wire [8:0] line_next  = line_y + 9'd1;
    wire       lt_ok_next = !lt_any || (lt_ent_ok && (lt_ent_line == line_next));
    wire       lt_ok_go   = !lt_any || (lt_ent_ok && (lt_ent_line == go_y));
    wire       lt_ok_0    = !lt_any || (lt_ent_ok && (lt_ent_line == 9'd0));

    always @(posedge clk)
    begin
        bg_start   <= 4'b0;
        aff_start  <= 2'b0;
        spr_start  <= 1'b0;
        t3d_req    <= 1'b0;   // t3d_inval stays set: the sequencer reads it one cycle later
        p0_v       <= 1'b0;
        frame_done <= 1'b0;
        lt_inval   <= 1'b0;

        // pipeline tail drives the stream outputs every cycle
        out_valid <= p4_v;
        out_x     <= p4_sx;
        out_line  <= p4_line;
        out_pixel <= resolved;

        if (rst)
        begin
            fstate  <= F_IDLE;
            line_y  <= 9'd0;
            vacc    <= 25'd0;
            go_pend <= 1'b0;
            dbg_line_overrun <= 16'd0;
            lt_want <= 1'b0;
            lt_want_line <= 9'd0;
        end
        else
        begin
            // Latest wins: if the renderer falls behind it skips to the newest line, so it can't drift.
            if (line_go && go_pend) dbg_line_overrun <= dbg_line_overrun + 16'd1;

            if (line_go)
            begin
                go_pend <= 1'b1;
                go_y    <= line_go_y;
            end

            case (fstate)
                F_IDLE, F_LT0:
                begin
                    // frame_start is a pulse, so F_LT0 waits for line 0's table entry.
                    if ((frame_start || (fstate == F_LT0)) && lt_ok_0)
                    begin
                        line_y <= 9'd0;
                        vacc   <= 25'd0;
                        t3d_inval <= 1'b1;      // frame start always fetches (a new 3D frame)
                        done_seen <= 8'd0;
                        bg_start  <= {layer_en[3] && !layer_affine[1],
                                      layer_en[2] && !layer_affine[0],
                                      layer_en[1], layer_en[0]};
                        aff_start <= {layer_en[3] && layer_affine[1],
                                      layer_en[2] && layer_affine[0]};
                        spr_start <= spr_en;
                        t3d_req   <= t3d_en;
                        lt_cur       <= lt_ent;
                        lt_want      <= 1'b1;          // prefetch line 1
                        lt_want_line <= 9'd1;
                        fstate    <= F_RUN;
                    end
                    else if (frame_start || (fstate == F_LT0))
                    begin
                        lt_want      <= 1'b1;
                        lt_want_line <= 9'd0;
                        fstate       <= F_LT0;
                    end
                end

                F_RUN:
                begin
                    done_seen <= done_seen | unit_done_now;
                    if (((done_seen | unit_done_now) & unit_en) == unit_en)
                    begin
                        sx     <= 9'd0;
                        hx3d   <= 25'd0;
                        drain  <= 2'd0;
                        fstate <= F_STREAM;
                    end
                end

                F_STREAM:
                begin
                    if (sx != SCREEN_W[8:0])
                    begin
                        p0_v <= 1'b1;          // issue stage-0 read for sx
                        sx   <= sx + 9'd1;
                        hx3d <= hx3d + HX3D_STEP;
                    end
                    else if (drain != 4'd11)
                    begin
                        drain <= drain + 4'd1; // let the pipeline empty
                    end
                    else if (pace_en)
                    begin
                        if (line_y == SCREEN_H[8:0] - 9'd1)
                        begin
                            frame_done <= 1'b1; // pulse; loop continues paced
                            lt_inval   <= 1'b1; // frame boundary: line 0 is fetched fresh
                        end
                        fstate <= F_WAITGO;
                    end
                    else if (line_y == SCREEN_H[8:0] - 9'd1)
                    begin
                        lt_inval <= 1'b1;       // frame boundary
                        fstate <= F_DONE;
                    end
                    else if (!lt_ok_next)
                    begin
                        // The next line's table entry isn't held yet: request it and check again.
                        lt_want      <= 1'b1;
                        lt_want_line <= line_next;
                    end
                    else
                    begin
                        lt_cur       <= lt_ent;
                        lt_want      <= (line_next != SCREEN_H[8:0] - 9'd1);   // prefetch the one after
                        lt_want_line <= line_next + 9'd1;
                        line_y    <= line_y + 9'd1;
                        vacc      <= vacc_next;
                        /* the bilinear filter reuses the lines it holds: at most one new source line
                         * is fetched per output line */
                        t3d_inval <= 1'b0;
                        done_seen <= 8'd0;
                        bg_start  <= {layer_en[3] && !layer_affine[1],
                                      layer_en[2] && !layer_affine[0],
                                      layer_en[1], layer_en[0]};
                        aff_start <= {layer_en[3] && layer_affine[1],
                                      layer_en[2] && layer_affine[0]};
                        spr_start <= spr_en;
                        t3d_req   <= t3d_en;
                        fstate    <= F_RUN;
                    end
                end

                F_WAITGO:
                begin
                    if (go_pend && !lt_ok_go)
                    begin
                        // Wait for the requested line's table entry.
                        lt_want      <= 1'b1;
                        lt_want_line <= go_y;
                    end
                    else if (go_pend)
                    begin
                        lt_cur       <= lt_ent;
                        lt_want      <= (go_y < SCREEN_H[8:0] - 9'd1);   // prefetch the next line
                        lt_want_line <= go_y + 9'd1;
                        go_pend   <= 1'b0;
                        line_y    <= go_y;
                        vacc      <= {16'd0, go_y} * 25'd46265;
                        // Line jump: the tags and the base decide which lines are still valid.
                        t3d_inval <= 1'b0;   // jump: tags + base decide
                        done_seen <= 8'd0;
                        bg_start  <= {layer_en[3] && !layer_affine[1],
                                      layer_en[2] && !layer_affine[0],
                                      layer_en[1], layer_en[0]};
                        aff_start <= {layer_en[3] && layer_affine[1],
                                      layer_en[2] && layer_affine[0]};
                        spr_start <= spr_en;
                        t3d_req   <= t3d_en;
                        fstate    <= F_RUN;
                    end
                end

                F_DONE:
                begin
                    frame_done <= 1'b1;
                    fstate     <= F_IDLE;
                end

                default: fstate <= F_IDLE;
            endcase
        end
    end

endmodule
