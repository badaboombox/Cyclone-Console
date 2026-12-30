// Cyclone Console - GPU SoC top
//
//   FMC bridge -> command FIFO -> RasterIX 3D core (with the geometry engine and the DS-style polygon
//                 unit in its command stream) -> colour buffers in SDRAM
//              -> register file (vsync-latched) -> 2D PPU, which also reads the 3D layer
//   PPU -> double-banked line buffer -> panel scanout
//   Shared SDRAM: sdram_mux -> sdram_cdc -> sdram_ctrl
//
// Clocks: `clk` (66.67 MHz) for the GPU, `clk_sdram` (133.33 MHz) inside sdram_cdc and for the FMC
// strobe capture.

module gpu_top #(
    parameter CE_DIV = 14,
    // RasterIX sizing that fits the LFE5U-85.
    parameter RIX_TMU_COUNT   = 1,
    // Sizes the texture RAM only: MAX^2 x 2 bytes = 32 KB at 128. Textures can be up to 256 on a side as
    // long as their texels fit in it.
    parameter RIX_MAX_TEX     = 128,
    // Texture page size in bytes (>= 1024). Must match RIX_CORE_TEXTURE_PAGE_SIZE in the driver.
    parameter RIX_TEX_PAGE    = 4096,
    // 1 = instantiate the behavioral SDRAM model internally (Verilator sim);
    // 0 = drive the SDRAM PHY pins (real chip / synthesis).
    parameter SIM_SDRAM       = 1,

    parameter RSQ_RING_LG     = 12,             // raster spill queue ring, in 8-word bursts (12 = 128 KB)
    parameter [21:0] RSQ_BASE = 22'h2A0000,     // word address = byte 0xA80000 (srh_sdram_map.h SRH_SDRAM_RSQ_BASE)

    // log2 depth of the geometry engine's output buffer: 512 words, about 28 triangles.
    parameter GEO_OUT_DEPTH_LG = 9
) (
    input  wire        clk,          // GPU domain, 66.67 MHz
    input  wire        clk_sdram,    // SDRAM domain (~133.33 MHz)
    input  wire        rst,

    // FMC (CPU)
    input  wire        fmc_ne,
    input  wire        fmc_nwe,
    input  wire        fmc_noe,
    input  wire [9:0]  fmc_a,
    input  wire [15:0] fmc_d_i,
    output wire [15:0] fmc_d_o,
    output wire        fmc_d_oe,
    output wire        fmc_nwait,   // cmd FIFO nearly full (pad handles polarity)
    output wire        cpu_irq,     // vblank

    // panel
    output wire        pclk,
    output wire        hsync,
    output wire        vsync,
    output wire        de,
    output wire [23:0] rgb,

    // SDRAM pins (or the model when SIM_SDRAM = 1). The board top adds the tristate pads.
    output wire        sdram_cke,
    output wire        sdram_cs_n,
    output wire        sdram_ras_n,
    output wire        sdram_cas_n,
    output wire        sdram_we_n,
    output wire [1:0]  sdram_ba,
    output wire [11:0] sdram_a,
    output wire [3:0]  sdram_dqm,
    output wire [31:0] sdram_dq_o,
    output wire        sdram_dq_oe,
    // Per-pin tristate control, active high = Hi-Z. sdram_dq_oe is the same thing as one bit.
    output wire [31:0] sdram_dq_t,
    input  wire [31:0] sdram_dq_i,

    // sim debug taps
    output wire [8:0]  dbg_ppu_line,
    output wire        dbg_ppu_outv,
    output wire        dbg_frame_done,
    output wire [2:0]  dbg_fstate,
    output wire [7:0]  dbg_done_seen,
    output wire [7:0]  dbg_unit_en,
    output wire [3:0]  dbg_spr_state,
    output wire [1:0]  dbg_cache_state,
    output wire [4:0]  dbg_arb,
    output wire [4:0]  dbg_arb2,
    output wire [11:0] dbg_bg_states,
    output wire [7:0]  dbg_done_cnt,
    output wire [2:0]  dbg_c,
    output wire [7:0]  dbg_swap_cnt,
    output wire        dbg_cmd_tready,
    output wire [15:0] dbg_axi
);

    // Head FIFO of the raster spill queue: 2,048 words.
    localparam RCQ_LG = 11;     // head FIFO of the raster spill queue: 2,048 words

    // ---- FMC bridge -----------------------------------------------------------

    wire        rw_wen;
    wire [7:0]  rw_addr;
    wire [15:0] rw_wdata;
    wire        up_wen;
    wire [21:0] up_addr;
    wire [31:0] up_wdata;
    // Command path: FMC FIFO -> RasterIX. tsu_cmd sits inside RasterIX_IF on the render-command stream,
    // because the outer stream also carries upload commands whose opcodes overlap with render commands.
    wire [31:0] cmd_tdata;       // FMC stream -> RasterIX (uploader layer)
    wire        cmd_tvalid;
    wire        cmd_tready;
    /* The render-command detour: RasterIX_IF hands out the stream with the
     * uploader layer already stripped, and takes back what the unit emits. */
    wire [31:0] rcmd_tdata;      // RasterIX -> setup unit
    wire        rcmd_tvalid;
    wire        rcmd_tready;
    wire [31:0] tsu_tdata;       // setup unit -> command queue
    wire        tsu_tvalid;
    wire        tsu_tready;
    wire [31:0] rcq_tdata;       // command FIFO -> RasterIX
    wire        rcq_tvalid;
    wire        rcq_tready;
    wire [15:0] dbg_die_temp;   // {DTR sample count, DTR code} -> STATUS slot 32

    // Status signals, declared ahead of the fmc_bridge instance that reads them.
    wire        swap_tag_push;    // tsu_cmd's swap tags -> t3d_swap (see swap_tag_ok below)
    wire [31:0] swap_tag_addr;
    wire        swap_tag_room;    // t3d_swap -> tsu_cmd: hold the next swap command (tag queue nearly full)
    wire [7:0]  swap_untagged, swap_tag_ovf;   // -> STATUS 62
    wire [3:0]  swap_tag_depth;                // -> STATUS 63 [15:12]
    reg  [7:0]  swap_tag_mism;                 // -> STATUS 63 [7:0], see the cross-check below t3d_swap
    // Slots 44/45: cycles the geometry engine has been busy.
    reg  [31:0] dbg_geo_busy_cyc;
    // Slots 57-60: command FIFO empty / waiting on the MCU (driven below).
    reg  [31:0] dbg_cyc_fempty, dbg_cyc_starve;
    wire [15:0] geo_outcoded;   // trivially rejected primitives (STATUS slot 75)
    // Triangles dropped as outside the strip (simulation only).
    /* verilator lint_off UNUSEDSIGNAL */
    wire [15:0] geo_stripped;
    /* verilator lint_on UNUSEDSIGNAL */
    wire        geo_busy;
    wire        geo_walk_busy;   // busy, except when only finished triangles are left to send

    // Geometry engine config port (registers 0x46-0x48).
    wire        geo_wen, geo_start;
    wire [5:0]  geo_waddr;
    wire [31:0] geo_wdata;
    wire [31:0] fmc_cmd_tdata;   // FMC STREAM FIFO side
    wire        fmc_cmd_tvalid;
    wire        fmc_cmd_tready;
    wire        sd_init_done;
    wire        scan_vsync_irq;
    // 3D soft reset: request, busy, bridge quiet, mux in flight.
    wire        soft3d_req;
    wire        soft3d_busy;
    wire        br_quiet;
    wire        mux_os_3d;
    // Raster spill queue: issuer quiet, debug bits (simulation only).
    wire        rsq_quiet;
    /* verilator lint_off UNUSEDSIGNAL */
    wire [63:0] rsq_dbg;
    /* verilator lint_on UNUSEDSIGNAL */

    // Reset tree: every block gets its own registered copy of the reset (srh_rst_rep), placed next to its
    // loads. The copies take the value one clock early, so all blocks still leave reset together.
    // rr_* = hard reset, r3_* = 3D reset, per block.
    wire rst_q;                                                          // this module's own logic, the sequencer
    wire rr_bridge, rr_regs, rr_ppu, rr_rsq, rr_mux, rr_cdc, rr_scan;
    wire rst3d;                                                          // this module's own logic
    wire r3_geo, r3_tsu, r3_rsq, r3_rsqs, r3_swap;
    wire rst_br;                                                         // axi_br

    fmc_bridge bridge (
        // clk_fast = clk_sdram (133.33): FMC strobe capture only. Halves the
        // "NWE-low > 3 sampling clocks" requirement that sets the DATAST floor.
        .clk(clk), .clk_fast(clk_sdram), .rst(rr_bridge),
        .fmc_ne(fmc_ne), .fmc_nwe(fmc_nwe), .fmc_noe(fmc_noe),
        .fmc_a(fmc_a), .fmc_d_i(fmc_d_i), .fmc_d_o(fmc_d_o), .fmc_d_oe(fmc_d_oe),
        .rw_wen(rw_wen), .rw_addr(rw_addr), .rw_wdata(rw_wdata),
        .cmd_tdata(fmc_cmd_tdata), .cmd_tvalid(fmc_cmd_tvalid), .cmd_tready(fmc_cmd_tready),
        .up_wen(up_wen), .up_addr(up_addr), .up_wdata(up_wdata),
        .dbg_overrun(ppu_line_overrun),
        // [13] core asked to sync the swap to vsync, [12] fb_swapped level (0 = swap in progress).
        .dbg_swaps({2'b0, rix_swap_vs, rix_swapped, swap_pend, swap_cnt}),
        .dbg_die_temp(dbg_die_temp),
        .dbg_geo_busy_cyc(dbg_geo_busy_cyc),
        .dbg_cyc_fempty(dbg_cyc_fempty), .dbg_cyc_starve(dbg_cyc_starve),
        .dbg_swaptag({swap_tag_ovf, swap_untagged}),          // slot 62 (t3d_swap.v)
        .dbg_swaptag2({swap_tag_depth, 4'd0, swap_tag_mism}),  // slot 63
        .dbg_geo_outcoded(geo_outcoded),                       // slot 75
        // STATUS slot 1: [0] SDRAM ready, [1] vsync, [2] the core's fb_swapped, [7] 3D soft reset running.
        .status_flags({8'd0, soft3d_busy, 4'd0, rix_swapped_flag, scan_vsync_irq, sd_init_done}),
        .fmc_wait(fmc_nwait),
        .stream_flush(soft3d_busy)   // command FIFO emptied and stream writes dropped during a 3D soft reset
    );

    // ---- register file ----------------------------------------------------------

    wire [3:0]   layer_en;
    wire         spr_en, t3d_en, display_en;
    wire [1:0]   layer_affine;
    wire [7:0]   layer_pri;
    wire [39:0]  scroll_x_all;
    wire [39:0]  scroll_y_all;   // 10 bits per layer
    wire [127:0] map_base_all, tile_base_all;
    wire [15:0]  backdrop;
    wire [5:0]   blend_en;
    wire [4:0]   eva, evb, bright;
    wire [1:0]   bright_mode, t3d_pri;
    wire         t3d_ds;                     // register 0x23 bit 2
    wire [31:0]  t3d_base, spr_tile_base;
    wire [31:0]  aff_pa_all, aff_pb_all, aff_pc_all, aff_pd_all;
    wire [35:0]  aff_ox_all, aff_oy_all;
    wire         pal_wen, oam_wen, mat_wen;
    wire [9:0]   pal_waddr;      // {bank, colour}
    wire [4:0]   pal_wtgt;       // {obj, bg3, bg2, bg1, bg0}
    wire [3:0]   bg_bpp8, bg_ext, bg_nowrap;   // BG modes (0x5F)
    wire [8:0]   oam_waddr;
    wire [15:0]  pal_wdata, mat_wdata;
    wire [31:0]  oam_wdata;
    wire [6:0]   mat_waddr;
    // Windows, second targets and per-layer brightness (0x50-0x5B).
    wire [1:0]   win_en;
    wire [71:0]  win_rect_all;
    wire [13:0]  win_in;
    wire [6:0]   win_out;
    wire         blend2_en;
    wire [6:0]   blend2_tgt;
    wire [1:0]   fx_mode;
    wire [4:0]   fx_evy;
    wire [6:0]   fx_tgt;
    wire [31:0]  lt_base;     // per-line scroll table
    wire [3:0]   lt_en;

    gpu_regfile regs (
        .clk(clk), .rst(rr_regs),
        .rw_wen(rw_wen), .rw_addr(rw_addr), .rw_wdata(rw_wdata),
        .vsync(scan_vsync_irq),
        .layer_en(layer_en), .spr_en(spr_en), .t3d_en(t3d_en),
        .layer_affine(layer_affine), .display_en(display_en),
        .layer_pri(layer_pri),
        .scroll_x_all(scroll_x_all), .scroll_y_all(scroll_y_all),
        .map_base_all(map_base_all), .tile_base_all(tile_base_all),
        .backdrop(backdrop), .blend_en(blend_en), .eva(eva), .evb(evb),
        .bright_mode(bright_mode), .bright(bright),
        .t3d_pri(t3d_pri), .t3d_ds(t3d_ds), .t3d_base(t3d_base),
        .spr_tile_base(spr_tile_base),
        .aff_pa_all(aff_pa_all), .aff_pb_all(aff_pb_all),
        .aff_pc_all(aff_pc_all), .aff_pd_all(aff_pd_all),
        .aff_ox_all(aff_ox_all), .aff_oy_all(aff_oy_all),
        .win_en(win_en), .win_rect_all(win_rect_all), .win_in(win_in), .win_out(win_out),
        .blend2_en(blend2_en), .blend2_tgt(blend2_tgt),
        .fx_mode(fx_mode), .fx_evy(fx_evy), .fx_tgt(fx_tgt),
        .lt_base(lt_base), .lt_en(lt_en),
        .bg_bpp8(bg_bpp8), .bg_ext(bg_ext), .bg_nowrap(bg_nowrap),
        .pal_wen(pal_wen), .pal_waddr(pal_waddr), .pal_wtgt(pal_wtgt), .pal_wdata(pal_wdata),
        .oam_wen(oam_wen), .oam_waddr(oam_waddr), .oam_wdata(oam_wdata),
        .mat_wen(mat_wen), .mat_waddr(mat_waddr), .mat_wdata(mat_wdata),
        .geo_wen(geo_wen), .geo_waddr(geo_waddr), .geo_wdata(geo_wdata),
        .geo_start(geo_start),
        .soft3d_req(soft3d_req)
    );

    // 3D soft reset (register 0x4A bit 0). Resets the whole 3D side while the registers, PPU, scanout,
    // uploads and SDRAM keep running, so the picture stays up:
    //   S3_QUIESCE  everything 3D held in reset; the AXI bridge first finishes a half-collected write burst
    //   S3_DRAIN    the bridge held in reset too, until no 3D transaction has been in flight for 256 cycles,
    //               so no block can receive an old reply
    // STATUS flags bit 7 = busy. A request while busy is ignored.
    // The next state is combinational, so the reset copies can register it one clock early.
    localparam [1:0] S3_IDLE = 2'd0, S3_QUIESCE = 2'd1, S3_DRAIN = 2'd2;
    reg  [1:0] soft3d_st;
    reg  [1:0] soft3d_nx;
    reg  [7:0] soft3d_quiet_cnt;
    assign     soft3d_busy = (soft3d_st != S3_IDLE);
    wire       br_quiesce  = (soft3d_st == S3_QUIESCE);
    always @(*)
        if (rst_q)
            soft3d_nx = S3_IDLE;
        else
            case (soft3d_st)
            S3_IDLE:    soft3d_nx = soft3d_req ? S3_QUIESCE : S3_IDLE;
            // the spill queue's issuer completes a started burst too (no orphan words)
            S3_QUIESCE: soft3d_nx = (br_quiet && rsq_quiet) ? S3_DRAIN : S3_QUIESCE;
            S3_DRAIN:   soft3d_nx = (!mux_os_3d && (soft3d_quiet_cnt == 8'd255)) ? S3_IDLE : S3_DRAIN;
            default:    soft3d_nx = S3_IDLE;
            endcase
    always @(posedge clk)
    begin
        soft3d_st <= soft3d_nx;
        if (rst_q)
            soft3d_quiet_cnt <= 8'd0;
        else
            case (soft3d_st)
            S3_QUIESCE:
                if (br_quiet && rsq_quiet)
                    soft3d_quiet_cnt <= 8'd0;
            S3_DRAIN:
                if (mux_os_3d)
                    soft3d_quiet_cnt <= 8'd0;
                else if (soft3d_quiet_cnt != 8'd255)
                    soft3d_quiet_cnt <= soft3d_quiet_cnt + 8'd1;
            default: ;
            endcase
    end
    wire       rst3d_nx    = rst || (soft3d_nx != S3_IDLE);     // rst3d one clock early (also RasterIX's resetn)
    wire       rst_br_nx   = rst || (soft3d_nx == S3_DRAIN);

    srh_rst_rep u_rr_top    (.clk(clk), .d(rst),       .q(rst_q));
    srh_rst_rep u_rr_bridge (.clk(clk), .d(rst),       .q(rr_bridge));
    srh_rst_rep u_rr_regs   (.clk(clk), .d(rst),       .q(rr_regs));
    srh_rst_rep u_rr_ppu    (.clk(clk), .d(rst),       .q(rr_ppu));
    srh_rst_rep u_rr_rsq    (.clk(clk), .d(rst),       .q(rr_rsq));
    srh_rst_rep u_rr_mux    (.clk(clk), .d(rst),       .q(rr_mux));
    srh_rst_rep u_rr_cdc    (.clk(clk), .d(rst),       .q(rr_cdc));
    srh_rst_rep u_rr_scan   (.clk(clk), .d(rst),       .q(rr_scan));
    srh_rst_rep u_r3_top    (.clk(clk), .d(rst3d_nx),  .q(rst3d));
    srh_rst_rep u_r3_geo    (.clk(clk), .d(rst3d_nx),  .q(r3_geo));
    srh_rst_rep u_r3_tsu    (.clk(clk), .d(rst3d_nx),  .q(r3_tsu));
    srh_rst_rep u_r3_rsq    (.clk(clk), .d(rst3d_nx),  .q(r3_rsq));
    srh_rst_rep u_r3_rsqs   (.clk(clk), .d(rst3d_nx),  .q(r3_rsqs));
    srh_rst_rep u_r3_swap   (.clk(clk), .d(rst3d_nx),  .q(r3_swap));
    srh_rst_rep u_rb_br     (.clk(clk), .d(rst_br_nx), .q(rst_br));

    // ---- PPU (scanout-paced) ------------------------------------------------------

    wire        scan_line_req;
    wire [8:0]  scan_line_req_y;
    wire [8:0]  scan_active_y;
    reg         frame_start;
    wire        frame_done;
    wire [31:0] p_araddr;
    wire        p_arvalid, p_burst;
    wire        p_arready;   // driven by sdram_mux
    wire [31:0] p_rdata;         // sdram_mux -> the PPU's read beat, raw (see p_rvalid_q)
    wire        p_rvalid;
    // The PPU's read beat, registered for timing: +1 clock per read transaction. Safe because the PPU
    // never stalls a beat and arb2 has one transaction at a time.
    reg  [31:0] p_rdata_q;
    reg         p_rvalid_q;
    always @(posedge clk)
    begin
        p_rdata_q  <= p_rdata;
        p_rvalid_q <= p_rvalid && !rr_ppu;
    end
    wire        out_valid;
    wire [8:0]  out_x, out_line;
    wire [15:0] out_pixel;
    wire [15:0] ppu_line_overrun;

    always @(posedge clk) frame_start <= display_en && scan_vsync_irq;

    ppu_top ppu (
        .clk(clk), .rst(rr_ppu),
        .frame_start(frame_start), .frame_done(frame_done),
        .pace_en(1'b1), .line_go(scan_line_req), .line_go_y(scan_line_req_y), .cache_flush(up_wen),
        .dbg_line_overrun(ppu_line_overrun),
        .dbg_t3d_words(),
        .layer_en(layer_en), .layer_pri(layer_pri),
        .scroll_x_all(scroll_x_all), .scroll_y_all(scroll_y_all),
        .map_base_all(map_base_all), .tile_base_all(tile_base_all),
        .backdrop(backdrop),
        .layer_affine(layer_affine),
        .aff_pa_all(aff_pa_all), .aff_pb_all(aff_pb_all),
        .aff_pc_all(aff_pc_all), .aff_pd_all(aff_pd_all),
        .aff_ox_all(aff_ox_all), .aff_oy_all(aff_oy_all),
        .spr_en(spr_en),
        .spr_tile_base(spr_tile_base),
        .oam_wen(oam_wen), .oam_waddr(oam_waddr), .oam_wdata(oam_wdata),
        .mat_wen(mat_wen), .mat_waddr(mat_waddr), .mat_wdata(mat_wdata),
        .t3d_en(t3d_en), .t3d_pri(t3d_pri), .t3d_ds(t3d_ds), .t3d_base(t3d_base_eff),
        .blend_en(blend_en), .eva(eva), .evb(evb),
        .bright_mode(bright_mode), .bright(bright),
        .win_en(win_en), .win_rect_all(win_rect_all), .win_in(win_in), .win_out(win_out),
        .blend2_en(blend2_en), .blend2_tgt(blend2_tgt),
        .fx_mode(fx_mode), .fx_evy(fx_evy), .fx_tgt(fx_tgt),
        .lt_base(lt_base), .lt_en(lt_en),
        .bg_bpp8(bg_bpp8), .bg_ext(bg_ext), .bg_nowrap(bg_nowrap),
        .pal_wen(pal_wen), .pal_waddr(pal_waddr), .pal_wtgt(pal_wtgt), .pal_wdata(pal_wdata),
        .m_araddr(p_araddr), .m_arvalid(p_arvalid), .m_burst(p_burst),
        .m_arready(p_arready), .m_rdata(p_rdata_q), .m_rvalid(p_rvalid_q),
        .stat_hits(), .stat_misses(),   // cache statistics, simulation only
        .dbg_fstate(dbg_fstate), .dbg_done_seen(dbg_done_seen),
        .dbg_unit_en(dbg_unit_en),
        .dbg_spr_state(dbg_spr_state), .dbg_cache_state(dbg_cache_state),
        .dbg_arb(dbg_arb), .dbg_arb2(dbg_arb2),
        .dbg_bg_states(dbg_bg_states), .dbg_done_cnt(dbg_done_cnt), .dbg_c(dbg_c),
        .out_valid(out_valid), .out_x(out_x),
        .out_line(out_line), .out_pixel(out_pixel)
    );

    // ---- SDRAM (PPU reads + CPU uploads + RasterIX AXI muxed) --------------------------

    wire        c_ready;
    wire [31:0] c_rdata;
    wire        c_rvalid;
    wire        c_wdone;

    // RasterIX-side client (from axi_sdram_bridge)
    wire        b_req, b_we, b_burst;
    // Write-burst data, bridge -> sdram_cdc's write-data FIFO.
    wire        br_wd_wr, br_wd_full;
    wire [35:0] br_wd_data;
    wire [21:0] b_addr;
    wire [31:0] b_wdata;
    wire [3:0]  b_wbe;

    // Arbitration is in sdram_mux.
    wire        b_ready, b_rvalid, b_wdone;
    wire        busy_lock, own_b;      // exported for dbg_axi
    wire        req_r, we_r, burst_w;
    wire        wsel_m;          // burst data is in sdram_cdc's FIFO 2 (raster spill queue)
    wire [21:0] addr_r;
    wire [31:0] wdata_m;
    wire [3:0]  wbe_m;

    // ---- sdram_mux D side: the geometry engine and the raster spill queue ----
    wire        d_req, d_we, d_burst, d_ready, d_rvalid, d_wdone;
    wire [21:0] d_addr;
    wire [31:0] d_wdata;

    // The geometry engine and the raster spill queue share the mux's D side.
    wire        geo_d_req, geo_d_we, geo_d_burst;
    wire [21:0] geo_d_addr;
    wire [31:0] geo_d_wdata;   // vertex store records

    // D-side sub-arbiter between the geometry engine and the raster spill queue. A 4-deep tag FIFO routes
    // the replies, which come back in order. Not reset by the 3D soft reset, so old replies still route.
    wire        rsq_d_req, rsq_d_we, rsq_d_burst, rsq_urgent;
    wire [21:0] rsq_d_addr;
    wire        rsq_wd_wr, rsq_wd_full;
    wire [35:0] rsq_wd_wdata;
    wire [31:0] rsq_h_tdata;                                 // the queue's head -> rsq_slice -> RasterIX
    wire        rsq_h_tvalid, rsq_h_tready;
    reg         ga_last_r;                                   // the last D issue went to the spill queue
`ifdef SRH_RSQ_ALTERNATE
    wire        ga_pick_r = rsq_d_req && (!geo_d_req || rsq_urgent || !ga_last_r);   // what-if: alternate
`else
    // The engine goes first. The spill queue wins when the engine is idle or RasterIX is about to starve.
    wire        ga_pick_r = rsq_d_req && (!geo_d_req || rsq_urgent);
`endif
    wire        ga_acc    = d_req && d_ready;                // a D transaction issued this cycle
    reg  [2:0]  gt_w, gt_r;                                  // tag FIFO pointers (depth 4)
    reg         gt_rsq [0:3];
    reg         gt_we  [0:3];
    reg  [3:0]  gt_bts [0:3];                                // read beats still to come
    wire        gt_have = (gt_w != gt_r);
    wire        gt_hr   = gt_rsq[gt_r[1:0]];
    wire        gt_hwe  = gt_we[gt_r[1:0]];
    wire        gt_pop  = gt_have && (gt_hwe ? d_wdone : (d_rvalid && (gt_bts[gt_r[1:0]] == 4'd1)));
    always @(posedge clk)
        if (rst_q)
        begin
            ga_last_r <= 1'b0;
            gt_w      <= 3'd0;
            gt_r      <= 3'd0;
        end
        else
        begin
            if (ga_acc)
            begin
                ga_last_r                <= ga_pick_r;
                gt_rsq[gt_w[1:0]]        <= ga_pick_r;
                gt_we [gt_w[1:0]]        <= d_we;
                gt_bts[gt_w[1:0]]        <= d_burst ? 4'd8 : 4'd1;
                gt_w                     <= gt_w + 3'd1;
            end
            if (gt_have && !gt_hwe && d_rvalid)
                gt_bts[gt_r[1:0]] <= gt_bts[gt_r[1:0]] - 4'd1;
            if (gt_pop) gt_r <= gt_r + 3'd1;
        end
    wire geo_ready  = d_ready  && !ga_pick_r;
    wire geo_rvalid = d_rvalid && gt_have && !gt_hr;
    wire geo_wdone  = d_wdone  && gt_have && !gt_hr;
    wire rsq_d_ready  = d_ready  && ga_pick_r;
    wire rsq_d_rvalid = d_rvalid && gt_have && gt_hr;
    wire rsq_d_wdone  = d_wdone  && gt_have && gt_hr;
    wire d_wsel = ga_pick_r && rsq_d_we && rsq_d_burst;   // its data is in sdram_cdc's FIFO 2

    assign d_req   = ga_pick_r ? rsq_d_req   : geo_d_req;
    assign d_we    = ga_pick_r ? rsq_d_we    : geo_d_we;
    assign d_burst = ga_pick_r ? rsq_d_burst : geo_d_burst;
    assign d_addr  = ga_pick_r ? rsq_d_addr  : geo_d_addr;
    assign d_wdata = geo_d_wdata;   // the spill queue only burst-writes (data via FIFO 2)

    // The FMC stream goes straight to the render-command path.
    assign cmd_tdata      = fmc_cmd_tdata;
    assign cmd_tvalid     = fmc_cmd_tvalid;
    assign fmc_cmd_tready = cmd_tready;

    // Geometry engine: one object descriptor in, transformed triangles out, which tsu_cmd turns into the
    // render stream. Started by tsu_cmd (op 8, GEO_DRAW) or directly through registers 0x46-0x48; a
    // register-started run drains its own output.
    // (counters, geo_busy and the checksum are declared near the top -- see there)
    wire        geo_out_tvalid, geo_out_tlast, geo_out_tready;
    wire        geo_out_tuser;      // the word belongs to a quad
    wire [31:0] geo_out_tdata;
    wire        tsu_geo_we, tsu_geo_start, tsu_geo_tready;
    wire [5:0]  tsu_geo_addr;
    wire [31:0] tsu_geo_data;
    // Strip window for the engine's out-of-strip reject. 0 = off, for register-started runs.
    wire [10:0] tsu_geo_line_start, tsu_geo_lines;
    wire [10:0] geo_strip_lines = tsu_geo_start ? tsu_geo_lines : 11'd0;

    wire        geo_cfg_we   = geo_wen | tsu_geo_we;
    wire [5:0]  geo_cfg_addr = tsu_geo_we ? tsu_geo_addr : geo_waddr;
    wire [31:0] geo_cfg_data = tsu_geo_we ? tsu_geo_data : geo_wdata;
    wire        geo_go       = geo_start | tsu_geo_start;

    reg geo_solo;
    always @(posedge clk)
        if (rst3d)              geo_solo <= 1'b0;
        else if (tsu_geo_start) geo_solo <= 1'b0;
        else if (geo_start)     geo_solo <= 1'b1;

    // Crossing registers between the engine and tsu_cmd, for timing: config and start are delayed together,
    // busy comes back one cycle late, and the triangles go through a skid buffer whose contents count as
    // busy. Same output, one cycle later each way.
    wire        eng_cfg_we, eng_go;
    wire [5:0]  eng_cfg_addr;
    wire [31:0] eng_cfg_data;
    wire [10:0] eng_line_start, eng_strip_lines;
    wire        xs_busy, xs_walk_busy, xs_tvalid, xs_tuser;
    wire [31:0] xs_tdata;
    reg        xg_we, xg_go;
    reg [5:0]  xg_addr;
    reg [31:0] xg_data;
    reg [10:0] xg_lstart, xg_lines;
    reg        xg_busy, xg_walk;
    always @(posedge clk)
    begin
        xg_we     <= !rst3d && geo_cfg_we;
        xg_go     <= !rst3d && geo_go;
        xg_addr   <= geo_cfg_addr;
        xg_data   <= geo_cfg_data;
        xg_lstart <= tsu_geo_line_start;
        xg_lines  <= geo_strip_lines;
        xg_busy   <= !rst3d && geo_busy;
        xg_walk   <= !rst3d && geo_walk_busy;
    end
    assign eng_cfg_we      = xg_we;
    assign eng_go          = xg_go;
    assign eng_cfg_addr    = xg_addr;
    assign eng_cfg_data    = xg_data;
    assign eng_line_start  = xg_lstart;
    assign eng_strip_lines = xg_lines;

    // skid buffer: engine (s) -> tsu_cmd (m); xg_sready and m_valid/m_data registered (plus the quad bit)
    reg        xg_ovalid, xg_kvalid;
    reg [31:0] xg_odata, xg_kdata;
    reg        xg_ouser, xg_kuser;
    wire xg_svalid  = geo_out_tvalid && !geo_solo;
    wire xg_sready  = !xg_kvalid;
    wire xg_take  = xg_svalid && xg_sready;
    wire xg_ofree = !xg_ovalid || tsu_geo_tready;
    always @(posedge clk)
        if (rst3d)
        begin
            xg_ovalid <= 1'b0;
            xg_kvalid <= 1'b0;
        end
        else if (xg_ofree)
        begin
            if (xg_kvalid)
            begin
                xg_ovalid <= 1'b1;                   // the parked beat goes out first
                xg_odata  <= xg_kdata;
                xg_ouser  <= xg_kuser;
                xg_kvalid <= 1'b0;                   // (xg_sready was 0: nothing taken)
            end
            else
            begin
                xg_ovalid <= xg_take;
                if (xg_take) begin xg_odata <= geo_out_tdata; xg_ouser <= geo_out_tuser; end
            end
        end
        else if (xg_take)
        begin
            xg_kvalid <= 1'b1;                       // output stalled: park this beat
            xg_kdata  <= geo_out_tdata;
            xg_kuser  <= geo_out_tuser;
        end
    assign geo_out_tready = geo_solo ? 1'b1 : xg_sready;
    assign xs_tvalid      = xg_ovalid;
    assign xs_tdata       = xg_odata;
    assign xs_tuser       = xg_ouser;
    assign xs_busy        = xg_busy || xg_ovalid || xg_kvalid;
    assign xs_walk_busy   = xg_walk;

    // Sends clip-space polygons with 3 or 4 vertices to the DS polygon unit.
    geo_engine #(.OUT_DEPTH_LG(GEO_OUT_DEPTH_LG)) u_geo (
        .aclk(clk), .resetn(~r3_geo),   // 3D soft reset
        .cfg_we(eng_cfg_we), .cfg_addr(eng_cfg_addr), .cfg_data(eng_cfg_data),
        .start(eng_go), .busy(geo_busy), .walk_busy(geo_walk_busy),
        .strip_start(eng_line_start), .strip_lines(eng_strip_lines),
        .m_req(geo_d_req), .m_we(geo_d_we), .m_burst(geo_d_burst),
        .m_addr(geo_d_addr),
        .m_ready(geo_ready),     // from the D-side sub-arbiter
        .m_rdata(c_rdata),
        .m_rvalid(geo_rvalid),
        .m_wdata(geo_d_wdata),
        .m_wdone(geo_wdone),
        .m_axis_tvalid(geo_out_tvalid),
        .m_axis_tready(geo_out_tready),
        .m_axis_tlast(geo_out_tlast),
        .m_axis_tdata(geo_out_tdata),
        .m_axis_tuser(geo_out_tuser),
        .dbg_outcoded(geo_outcoded),        // STATUS slot 75
        .dbg_xformed(), .dbg_rejected(), .dbg_culled(),   // simulation only
        .dbg_stripped(geo_stripped)
    );

    /* Busy time of the geometry engine, for STATUS.
     * It always owns the mux's D port, so a GEO_DRAW can run at any time. */

    // Free-running; the firmware takes differences per frame.
    always @(posedge clk)
        if (rst_q)
            dbg_geo_busy_cyc <= 32'd0;
        else if (geo_busy)
            dbg_geo_busy_cyc <= dbg_geo_busy_cyc + 32'd1;

    // Command unit (tsu_cmd.v + ds_pack.v): handles op 6 (one clip-space polygon), op 7 (re-send it for the
    // next strip) and op 8 (GEO_DRAW), and emits triangle-stream commands for the DS polygon unit. All
    // other commands pass through unchanged.
    tsu_cmd #(.SCREEN_POS_WIDTH(11)) setup_unit (
        .aclk(clk),
        .resetn(!r3_tsu),   // 3D soft reset
        .s_tdata(rcmd_tdata), .s_tvalid(rcmd_tvalid), .s_tready(rcmd_tready),
        .m_tdata(tsu_tdata), .m_tvalid(tsu_tvalid), .m_tready(tsu_tready),
        // The unit reads the strip height from the config writes that pass through it, so it always
        // matches what the driver set.
        // op 8 GEO_DRAW -> geometry engine
        .geo_cfg_we(tsu_geo_we), .geo_cfg_addr(tsu_geo_addr),
        .geo_cfg_data(tsu_geo_data), .geo_start(tsu_geo_start),
        .geo_busy(xs_busy),
        .geo_walk_busy(xs_walk_busy),
        .geo_tvalid(xs_tvalid),
        .geo_tready(tsu_geo_tready),
        .geo_tdata(xs_tdata),
        .geo_tuser(xs_tuser),
        .geo_line_start(tsu_geo_line_start), .geo_lines(tsu_geo_lines),
        // simulation only
        .dbg_triangles(), .dbg_rejected(), .dbg_vertex_cmds(), .dbg_reemit_cmds(), .dbg_geo_draws(),
        // each swap command's buffer (the colour-buffer address in force) -> t3d_swap
        .swap_tag_room(swap_tag_room),
        .swap_tag_push(swap_tag_push),
        .swap_tag_addr(swap_tag_addr)
    );

    // Command queue, setup unit -> RasterIX. Lets the geometry side keep working while RasterIX commits and
    // clears a strip. Its FIFO is the head of the raster spill queue (rsq.v).
    // Overflows to a ring buffer in SDRAM, through the D-side sub-arbiter.
    rsq #(.H_LG(RCQ_LG), .W_LG(5), .RING_LG(RSQ_RING_LG), .RING_BASE(RSQ_BASE)) u_rsq (
        .clk(clk), .rst(rr_rsq), .rst3d(r3_rsq),
        .quiet(rsq_quiet), .busy(),
        .s_tdata(tsu_tdata), .s_tvalid(tsu_tvalid), .s_tready(tsu_tready),
        .m_tdata(rsq_h_tdata), .m_tvalid(rsq_h_tvalid), .m_tready(rsq_h_tready),
        .d_req(rsq_d_req), .d_we(rsq_d_we), .d_burst(rsq_d_burst), .d_addr(rsq_d_addr),
        .d_ready(rsq_d_ready), .d_rdata(c_rdata), .d_rvalid(rsq_d_rvalid), .d_wdone(rsq_d_wdone),
        .wd_wr(rsq_wd_wr), .wd_wdata(rsq_wd_wdata), .wd_full(rsq_wd_full),
        .d_urgent(rsq_urgent),
        .dbg_wbursts(rsq_dbg[15:0]), .dbg_rbursts(rsq_dbg[31:16]),
        .dbg_fill(rsq_dbg[47:32]), .dbg_starve(rsq_dbg[63:48])
    );
    // Register slice between the queue and RasterIX, for timing.
    rsq_slice #(.W(32)) u_rsq_slice (
        .clk(clk), .rst(r3_rsqs),
        .s_tdata(rsq_h_tdata), .s_tvalid(rsq_h_tvalid), .s_tready(rsq_h_tready),
        .m_tdata(rcq_tdata), .m_tvalid(rcq_tvalid), .m_tready(rcq_tready)
    );

    sdram_mux mux (
        .clk(clk), .rst(rr_mux),
        .up_wen(up_wen), .up_addr(up_addr), .up_wdata(up_wdata),
        .p_arvalid(p_arvalid), .p_araddr(p_araddr), .p_burst(p_burst),
        .p_arready(p_arready), .p_rdata(p_rdata), .p_rvalid(p_rvalid),
        .b_req(b_req), .b_we(b_we), .b_burst(b_burst),
        .b_addr(b_addr), .b_wdata(b_wdata), .b_wbe(b_wbe),
        .b_ready(b_ready), .b_rvalid(b_rvalid), .b_wdone(b_wdone),
        .d_starve_max(8'd8),
        .d_req(d_req), .d_we(d_we), .d_burst(d_burst),
        .d_addr(d_addr), .d_wdata(d_wdata), .d_wsel(d_wsel),
        .d_ready(d_ready), .d_rvalid(d_rvalid), .d_wdone(d_wdone),
        .c_req(req_r), .c_we(we_r), .c_burst(burst_w), .c_wsel(wsel_m), .c_addr(addr_r),
        .c_wdata(wdata_m), .c_wbe(wbe_m),
        .c_ready(c_ready), .c_rdata(c_rdata), .c_rvalid(c_rvalid),
        .c_wdone(c_wdone),
        .dbg_busy_lock(busy_lock), .dbg_own_b(own_b),
        .dbg_own_beats(), .dbg_pend_rd(), .dbg_lock_wr(),
        .os_3d(mux_os_3d)   // a B or D transaction is still in flight
    );

    wire [31:0] dq_c2m;          // controller -> chip (write data)
    wire [31:0] dq_m2c;          // chip -> controller (read data)
    wire        dq_oe;

    // controller reads either the internal sim model or the external pin
    wire [31:0] cdc_dq_i = SIM_SDRAM ? dq_m2c : sdram_dq_i;

    // The controller runs in its own 133 MHz domain. The SDRAM needs 200 us (26,600 clocks) before
    // initialisation; simulations use 64.
    sdram_cdc #(
        .INIT_WAIT(SIM_SDRAM ? 64 : 26600)   // 200 us @ 133 MHz
    ) cdc (
        .clk_gpu(clk), .clk_sdram(clk_sdram), .rst(rr_cdc),
        .req(req_r), .we(we_r), .burst(burst_w), .addr(addr_r),
        .wdata(wdata_m), .wbe(wbe_m),
        .ready(c_ready), .rdata(c_rdata), .rvalid(c_rvalid),
        .wdone(c_wdone), .init_done(sd_init_done),
        .wd_wr(br_wd_wr), .wd_wdata(br_wd_data), .wd_full(br_wd_full),
        .wd2_wr(rsq_wd_wr), .wd2_wdata(rsq_wd_wdata), .wd2_full(rsq_wd_full), .wsel(wsel_m),   // the RSQ's bursts
        .s_cke(sdram_cke), .s_cs_n(sdram_cs_n), .s_ras_n(sdram_ras_n),
        .s_cas_n(sdram_cas_n), .s_we_n(sdram_we_n),
        .s_ba(sdram_ba), .s_a(sdram_a), .s_dqm(sdram_dqm),
        .s_dq_i(cdc_dq_i), .s_dq_o(dq_c2m), .s_dq_oe(dq_oe), .s_dq_t(sdram_dq_t)
    );

    assign sdram_dq_o  = dq_c2m;
    assign sdram_dq_oe = dq_oe;

    generate
    if (SIM_SDRAM)
    begin : g_sim_sdram
        sdram_model model (
            .clk(clk_sdram),
            .s_cke(sdram_cke), .s_cs_n(sdram_cs_n), .s_ras_n(sdram_ras_n),
            .s_cas_n(sdram_cas_n), .s_we_n(sdram_we_n),
            .s_ba(sdram_ba), .s_a(sdram_a), .s_dqm(sdram_dqm),
            .s_dq_i(dq_c2m), .s_dq_o(dq_m2c), .s_dq_oe(dq_oe)
        );
    end
    endgenerate

    // RasterIX 3D core. Commands come from the stream FIFO (tlast is unused, the protocol carries its own
    // lengths), memory goes through axi_sdram_bridge. Until the first swap, the register file's t3d_base
    // drives the 3D layer.

    wire        rix_swap, rix_swap_vs;
    wire [31:0] rix_fb_addr;
    wire [19:0] rix_fb_size;
    // The swap logic is in t3d_swap.v, instantiated below.
    wire        rix_swapped;
    wire [3:0]  swap_pend;   // COUNT, not a flag (t3d_swap.v)
    wire        use_rix_fb;
    wire [31:0] t3d_front;
    wire [7:0]  swap_cnt;
    wire        rix_swapped_flag;   // sticky-ish status bit for CPU polling

    // The three colour buffers, as word addresses. Must match RIX_CORE_COLOR_BUFFER_LOC_0..2 in the driver
    // build and the SDRAM map in srh_sdram_map.h.
    localparam [23:0] T3D_BUF0 = 24'h00E00000 >> 2;
    localparam [23:0] T3D_BUF1 = 24'h00D00000 >> 2;
    localparam [23:0] T3D_BUF2 = 24'h00C00000 >> 2;

    // tsu_cmd tags each swap with that frame's colour-buffer address. Anything that isn't one of the three
    // buffers counts as no tag.
    wire        swap_tag_ok  = (swap_tag_addr[31:2] == {8'b0, T3D_BUF0}) || (swap_tag_addr[31:2] == {8'b0, T3D_BUF1})
                            || (swap_tag_addr[31:2] == {8'b0, T3D_BUF2});
    wire [1:0]  swap_tag_idx = (swap_tag_addr[31:2] == {8'b0, T3D_BUF0}) ? 2'd0
                             : (swap_tag_addr[31:2] == {8'b0, T3D_BUF1}) ? 2'd1 : 2'd2;
    wire [1:0]  rot_idx;        // buffer being rendered into RIGHT NOW (the count; the tags are the truth)
    wire [1:0]  t3d_done_idx;   // buffer that completed at the last swap request
    wire [1:0]  t3d_front_idx;  // buffer on display
    wire        swap_req_edge;
    assign t3d_front = {8'b0, (t3d_front_idx == 2'd0) ? T3D_BUF0 :
                              (t3d_front_idx == 2'd1) ? T3D_BUF1 : T3D_BUF2};
    wire [31:0] t3d_base_eff = use_rix_fb ? t3d_front : t3d_base;

    // Colour-buffer swap and triple buffering. fb_swapped is idle high; its 0 -> 1 edge is the acknowledge.
    // The displayed buffer follows each swap's tag and only changes at vblank, so the scanout never mixes
    // two buffers.
    t3d_swap u_t3d_swap (
        .clk(clk), .rst(r3_swap),   // 3D soft reset
        .rix_swap(rix_swap),
        .vsync_irq(scan_vsync_irq),
        .tag_push(swap_tag_push),
        .tag_ok(swap_tag_ok),
        .tag_idx(swap_tag_idx),
        .tag_room(swap_tag_room),
        .tag_depth(swap_tag_depth),
        .dbg_untagged(swap_untagged),
        .dbg_tag_ovf(swap_tag_ovf),
        .rix_swapped(rix_swapped),
        .swap_pend(swap_pend),
        .swap_cnt(swap_cnt),
        .rot_idx(rot_idx),
        .done_idx(t3d_done_idx),
        .front_idx(t3d_front_idx),
        .use_rix_fb(use_rix_fb),
        .swapped_flag(rix_swapped_flag),
        .req_edge(swap_req_edge)
    );

    // Cross-check: fb_addr at the swap request should match the tagged buffer. Mismatches are counted in
    // STATUS slot 63.
    reg        req_chk;
    reg [1:0]  req_fb_idx;
    wire       req_fb_ok = (rix_fb_addr[31:2] == {8'b0, T3D_BUF0}) || (rix_fb_addr[31:2] == {8'b0, T3D_BUF1})
                        || (rix_fb_addr[31:2] == {8'b0, T3D_BUF2});
    always @(posedge clk)
    begin

        if (rst3d)
        begin
            req_chk       <= 1'b0;
            req_fb_idx    <= 2'd0;
            swap_tag_mism <= 8'd0;
        end
        else
        begin
            req_chk    <= swap_req_edge && req_fb_ok;
            req_fb_idx <= (rix_fb_addr[31:2] == {8'b0, T3D_BUF0}) ? 2'd0
                        : (rix_fb_addr[31:2] == {8'b0, T3D_BUF1}) ? 2'd1 : 2'd2;
            if (req_chk && (req_fb_idx != t3d_done_idx) && (swap_tag_mism != 8'hFF))
                swap_tag_mism <= swap_tag_mism + 8'd1;
        end
    end

    wire        x_awvalid, x_awready, x_wlast, x_wvalid, x_wready;
    wire        x_bvalid, x_bready, x_arvalid, x_arready;
    wire        x_rlast, x_rvalid, x_rready;
    wire [7:0]  x_awid, x_bid, x_arid, x_rid;
    wire [31:0] x_awaddr, x_araddr, x_wdata, x_rdata;
    wire [7:0]  x_awlen, x_arlen;
    wire [3:0]  x_wstrb;

    RasterIX #(
        .VARIANT("if"),
        // 16,384 pixels per strip: 4 strips of 48 lines at 320x192. RIX_FB_LG in the firmware Makefile must match.
        .FRAMEBUFFER_SIZE_IN_PIXEL_LG(14),
        .FRAMEBUFFER_SUB_PIXEL_WIDTH(6),
        .SUB_PIXEL_CALC_PRECISION(8),
        // The stencil path holds the DS-style attribute buffer (polygon ID + edge flag, 8 bits per pixel).
        // It is cleared with each strip, and the edge marker reads it directly.
        .ENABLE_STENCIL_BUFFER(1),
        .ENABLE_DEPTH_BUFFER(1),
        .TMU_COUNT(RIX_TMU_COUNT),
        .ENABLE_MIPMAPPING(0),
        // Nearest-texel sampling only, as on the DS.
        .ENABLE_TEXTURE_FILTERING(0),
        .TEXTURE_PAGE_SIZE(RIX_TEX_PAGE),
        .TEXTURE_BANKS(2),            // two texture banks for TMU0
        .DS_RASTER(1),                // the DS-style polygon unit
        // RasterIX makes its own registered reset copies, so it takes the reset one clock early.
        .RESET_REPL(1),
        // Fog is off. The core still accepts fog-table commands.
        .ENABLE_FOG(0),
        .MAX_TEXTURE_SIZE(RIX_MAX_TEX),
        .ADDR_WIDTH(32),
        .ID_WIDTH(8),
        .DATA_WIDTH(32),
        .ENABLE_MEMORY_COALESCING(1),
        .RASTERIZER_ENABLE_FLOAT_INTERPOLATION(0)
    ) rix (
        .aclk(clk),
        .resetn(!rst3d_nx),   // 3D soft reset, one clock early (RESET_REPL)

        .s_cmd_axis_tvalid(cmd_tvalid),
        .s_cmd_axis_tready(cmd_tready),
        .s_cmd_axis_tlast(1'b0),
        .s_cmd_axis_tdata(cmd_tdata),

        /* Render-command detour -> tsu_cmd -> back: tsu_cmd turns draw commands into
         * polygons before the core sees them. */
        .m_rcmd_axis_tvalid(rcmd_tvalid),
        .m_rcmd_axis_tready(rcmd_tready),
        .m_rcmd_axis_tdata(rcmd_tdata),
        .s_rcmd_axis_tvalid(rcq_tvalid),
        .s_rcmd_axis_tready(rcq_tready),
        .s_rcmd_axis_tdata(rcq_tdata),

        .m_cmd_resp_axis_tvalid(),      // board-phase: readback via STATUS
        .m_cmd_resp_axis_tready(1'b1),
        .m_cmd_resp_axis_tlast(),
        .m_cmd_resp_axis_tdata(),

        .swap_fb(rix_swap),
        .swap_fb_enable_vsync(rix_swap_vs),
        .fb_addr(rix_fb_addr),
        .fb_size(rix_fb_size),
        .fb_swapped(rix_swapped),

        .m_axi_awid(x_awid), .m_axi_awaddr(x_awaddr), .m_axi_awlen(x_awlen),
        .m_axi_awsize(), .m_axi_awburst(), .m_axi_awlock(),
        .m_axi_awcache(), .m_axi_awprot(),
        .m_axi_awvalid(x_awvalid), .m_axi_awready(x_awready),
        .m_axi_wdata(x_wdata), .m_axi_wstrb(x_wstrb), .m_axi_wlast(x_wlast),
        .m_axi_wvalid(x_wvalid), .m_axi_wready(x_wready),
        .m_axi_bid(x_bid), .m_axi_bresp(2'b00),
        .m_axi_bvalid(x_bvalid), .m_axi_bready(x_bready),
        .m_axi_arid(x_arid), .m_axi_araddr(x_araddr), .m_axi_arlen(x_arlen),
        .m_axi_arsize(), .m_axi_arburst(), .m_axi_arlock(),
        .m_axi_arcache(), .m_axi_arprot(),
        .m_axi_arvalid(x_arvalid), .m_axi_arready(x_arready),
        .m_axi_rid(x_rid), .m_axi_rdata(x_rdata), .m_axi_rresp(2'b00),
        .m_axi_rlast(x_rlast), .m_axi_rvalid(x_rvalid), .m_axi_rready(x_rready),

        // Colour framebuffer tap: not used.
        .m_fbtap_avalid(), .m_fbtap_aaddr(),
        .m_fbtap_abeats(), .m_fbtap_tvalid(),
        .m_fbtap_tready(), .m_fbtap_tlast(),
        .m_fbtap_tdata(),  .m_fbtap_tstrb(),
        .m_fbtap_arnw(),   .m_fbtap_aready(),
        .s_fbdiv_en(1'b0),
        .s_fbdiv_aready(1'b0), .s_fbdiv_tready(1'b0)
    );

    axi_sdram_bridge axi_br (
        .clk(clk), .rst(rst_br),   // held in reset only once the bridge is quiet
        .quiesce(br_quiesce), .quiet(br_quiet),
        .s_awid(x_awid), .s_awaddr(x_awaddr), .s_awlen(x_awlen),
        .s_awvalid(x_awvalid), .s_awready(x_awready),
        .s_wdata(x_wdata), .s_wstrb(x_wstrb), .s_wlast(x_wlast),
        .s_wvalid(x_wvalid), .s_wready(x_wready),
        .s_bid(x_bid), .s_bresp(), .s_bvalid(x_bvalid), .s_bready(x_bready),
        .s_arid(x_arid), .s_araddr(x_araddr), .s_arlen(x_arlen),
        .s_arvalid(x_arvalid), .s_arready(x_arready),
        .s_rid(x_rid), .s_rdata(x_rdata), .s_rresp(), .s_rlast(x_rlast),
        .s_rvalid(x_rvalid), .s_rready(x_rready),
        .m_req(b_req), .m_we(b_we), .m_burst(b_burst),
        .m_addr(b_addr), .m_wdata(b_wdata), .m_wbe(b_wbe),
        .m_ready(b_ready), .m_rdata(c_rdata), .m_rvalid(b_rvalid),
        .m_wdone(b_wdone),
        .m_wd_wr(br_wd_wr), .m_wd_data(br_wd_data), .m_wd_full(br_wd_full),
        .dbg_state(dbg_axi_state)
    );

    wire [2:0] dbg_axi_state;

    // Frame timeline counters, STATUS slots 57-60 (free-running):
    //   fempty  the command FIFO is empty
    //   starve  fempty, engine idle and no AXI traffic: waiting on the MCU
    reg [7:0] axi_wr_out, axi_rd_out;   // bursts accepted, response not yet back
    wire axi_wr_busy = (axi_wr_out != 8'd0) || x_awvalid || x_wvalid;
    wire axi_rd_busy = (axi_rd_out != 8'd0) || x_arvalid;
    always @(posedge clk)
    begin
        if (rst_q)
        begin
            axi_wr_out     <= 8'd0;
            axi_rd_out     <= 8'd0;
            dbg_cyc_fempty <= 32'd0;
            dbg_cyc_starve <= 32'd0;
        end
        else
        begin
            axi_wr_out <= axi_wr_out + {7'd0, x_awvalid && x_awready}
                                     - {7'd0, x_bvalid && x_bready};
            axi_rd_out <= axi_rd_out + {7'd0, x_arvalid && x_arready}
                                     - {7'd0, x_rvalid && x_rready && x_rlast};
            if (!fmc_cmd_tvalid) dbg_cyc_fempty <= dbg_cyc_fempty + 32'd1;
            if (!fmc_cmd_tvalid && !geo_busy && !axi_wr_busy && !axi_rd_busy)
                dbg_cyc_starve <= dbg_cyc_starve + 32'd1;
        end
    end

    // ECP5 die temperature (DTR) -> STATUS slot 32. The low byte is the raw code, the upper byte counts
    // samples, so a frozen reading can be told from a stable one.
    wire        dtr_out7, dtr_out6, dtr_out5, dtr_out4;
    wire        dtr_out3, dtr_out2, dtr_out1, dtr_out0;

    // Sample pacer: a 21-bit LFSR (x^21 + x^19 + 1), one sample every 31 ms. No carry chain, so it is
    // easier to place than a counter.
    reg  [20:0] dtr_lfsr  = 21'd1;      // MUST be non-zero; 0 is the lock-up state
    reg  [7:0]  dtr_code  = 8'd0;
    reg  [7:0]  dtr_count = 8'd0;

    /* One shared 20-input NOR feeds both the tick and the lock-up guard, so
     * this is a LUT tree, not another chain. */
    wire        dtr_hi_zero = ~|dtr_lfsr[20:1];
    wire        dtr_tick    = dtr_hi_zero &  dtr_lfsr[0];   // state == 1
    wire        dtr_stuck   = dtr_hi_zero & ~dtr_lfsr[0];   // state == 0
    // All zeros would lock the LFSR, so force the feedback high there.
    wire        dtr_fb      = dtr_lfsr[20] ^ dtr_lfsr[18] ^ dtr_stuck;

`ifdef VERILATOR
    // No DTR model in simulation: use a fixed code.
    assign { dtr_out7, dtr_out6, dtr_out5, dtr_out4,
             dtr_out3, dtr_out2, dtr_out1, dtr_out0 } = 8'h5A;
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_dtr_tick = dtr_tick;
    /* verilator lint_on UNUSEDSIGNAL */
`else
    DTR dtr_inst (
        .STARTPULSE(dtr_tick),
        .DTROUT7(dtr_out7), .DTROUT6(dtr_out6),
        .DTROUT5(dtr_out5), .DTROUT4(dtr_out4),
        .DTROUT3(dtr_out3), .DTROUT2(dtr_out2),
        .DTROUT1(dtr_out1), .DTROUT0(dtr_out0)
    );
`endif

    always @(posedge clk)
    begin
        if (rst_q)
        begin
            dtr_lfsr  <= 21'd1;     // never 21'd0: that state never leaves
            dtr_code  <= 8'd0;
            dtr_count <= 8'd0;
        end
        else
        begin
            dtr_lfsr <= { dtr_lfsr[19:0], dtr_fb };
            // Latched every cycle.
            dtr_code <= { dtr_out7, dtr_out6, dtr_out5, dtr_out4,
                          dtr_out3, dtr_out2, dtr_out1, dtr_out0 };
            if (dtr_tick)
                dtr_count <= dtr_count + 8'd1;
        end
    end

    assign dbg_die_temp = { dtr_count, dtr_code };

    // Debug bits, simulation only.
    assign dbg_axi = { busy_lock, own_b,
                       x_awvalid, x_wvalid, x_bvalid, x_arvalid, x_rvalid,
                       rix_swap, swap_pend, 1'b0, dbg_axi_state };

    // ---- double-banked line buffer + scanout ------------------------------------------

    reg [15:0] lbank0 [0:479];
    reg [15:0] lbank1 [0:479];

    always @(posedge clk)
    begin
        if (out_valid)
        begin
            if (out_line[0])
                lbank1[out_x] <= out_pixel;
            else
                lbank0[out_x] <= out_pixel;
        end
    end

    wire [8:0]  so_raddr;
    wire [15:0] so_rdata = scan_active_y[0] ? lbank1[so_raddr] : lbank0[so_raddr];

    dpi_scanout #(
        .CE_DIV(CE_DIV)
    ) scan (
        .clk(clk), .rst(rr_scan),
        .lb_raddr(so_raddr),
        .lb_rdata(so_rdata),
        .line_req(scan_line_req),
        .line_req_y(scan_line_req_y),
        .vsync_irq(scan_vsync_irq),
        .active_y(scan_active_y),
        .pclk(pclk), .hsync(hsync), .vsync(vsync), .de(de), .rgb(rgb)
    );

    // The vsync pulse is one clock long, too short for the MCU to catch reliably. Stretch it to 128
    // clocks (about 1.9 us) at the pin.
    reg [6:0] irq_stretch;
    reg       cpu_irq_r;
    always @(posedge clk)
    begin
        if (rst_q)
        begin
            irq_stretch <= 7'd0;
            cpu_irq_r   <= 1'b0;
        end
        else if (scan_vsync_irq)
        begin
            irq_stretch <= 7'd127;
            cpu_irq_r   <= 1'b1;
        end
        else if (irq_stretch != 7'd0)
        begin
            irq_stretch <= irq_stretch - 7'd1;
        end
        else
        begin
            cpu_irq_r <= 1'b0;
        end
    end
    assign cpu_irq = cpu_irq_r;

    assign dbg_ppu_line   = out_line;
    assign dbg_ppu_outv   = out_valid;
    assign dbg_frame_done = frame_done;
    assign dbg_swap_cnt   = swap_cnt;
    assign dbg_cmd_tready = cmd_tready;

endmodule
