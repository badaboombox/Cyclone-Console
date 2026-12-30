// Cyclone Console - GPU register file
//
// Decodes the FMC bridge's register bus. Frame-visible state is shadowed and committed at
// vsync, so 2D changes never tear. The data ports (palette, OAM, matrix) apply at once.
//
// Map (word addresses in the REGS window):
//   0x00 CTRL      [3:0] layer_en, [4] spr_en, [5] t3d_en, [7:6] layer_affine, [8] display_en
//   0x01 layer_pri [7:0], 2 bits per layer
//   0x02-0x05 scroll_x l0-l3 [9:0]      0x06-0x09 scroll_y l0-l3 [9:0]
//   0x10-0x17 map_base lo/hi l0-l3 (SDRAM word address)
//   0x18-0x1F tile_base lo/hi l0-l3
//   0x20 backdrop                       0x21 {evb[4:0], eva[4:0], blend_en[5:0]}
//   0x22 {bright[4:0], bright_mode[1:0]}
//   0x23 {t3d_ds, t3d_pri[1:0]}         t3d_ds: the 3D layer blends by the DS rules
//   0x25/0x26 t3d_base lo/hi            0x27/0x28 spr_tile_base lo/hi
//   0x29-0x30 affine unit 0: pa, pb, pc, pd, ox_lo, ox_hi, oy_lo, oy_hi
//   0x31-0x38 affine unit 1: same
//   0x40 pal_addr {bank[1:0], colour[7:0]}   0x41 pal_data (auto-increment)
//   0x42 oam_addr                            0x43 oam_data (low/high pairs, auto-increment)
//   0x44 mat_addr                            0x45 mat_data (auto-increment)
//   0x46/0x47/0x48 geometry engine address / data / control
//   0x49 PAL_TGT [4:0] palettes a 0x41 write goes to: {obj, bg3, bg2, bg1, bg0}
//   0x4A [0] 3D soft reset request
//   0x50-0x53 WIN0 x1, x2, y1, y2       0x54-0x57 WIN1 x1, x2, y1, y2
//   0x58 WININ  [6:0] WIN0 {fx, bg3..bg0, 3d, spr}, [14:8] WIN1
//   0x59 WINOUT [6:0] outside both, [9:8] enable {WIN1, WIN0}
//   0x5A BLEND2 [6:0] second-target mask, [7] enable
//   0x5B FX     [6:0] target mask, [8:7] mode (0 none, 1 lighten, 2 darken), [13:9] amount
//   0x5C/0x5D LT_BASE lo/hi: per-line scroll table in SDRAM (8 words per line)
//   0x5E LT_EN  [3:0] layers that use the table
//   0x5F BGMODE [3:0] 8 bpp, [7:4] extended palettes, [11:8] no wrap, one bit per layer
// Every address must appear only once in the case below.

module gpu_regfile (
    input  wire        clk,
    input  wire        rst,

    // from fmc_bridge
    input  wire        rw_wen,
    input  wire [7:0]  rw_addr,
    input  wire [15:0] rw_wdata,

    // commit point
    input  wire        vsync,

    // PPU config out
    output reg  [3:0]   layer_en,
    output reg          spr_en,
    output reg          t3d_en,
    output reg  [1:0]   layer_affine,
    output reg          display_en,
    output reg  [7:0]   layer_pri,
    output reg  [39:0]  scroll_x_all,
    output reg  [39:0]  scroll_y_all,     // 10 bits per layer
    output reg  [127:0] map_base_all,
    output reg  [127:0] tile_base_all,
    output reg  [15:0]  backdrop,
    output reg  [5:0]   blend_en,
    output reg  [4:0]   eva,
    output reg  [4:0]   evb,
    output reg  [1:0]   bright_mode,
    output reg  [4:0]   bright,
    output reg  [1:0]   t3d_pri,
    output reg          t3d_ds,          // register 0x23 bit 2
    output reg  [31:0]  t3d_base,
    output reg  [31:0]  spr_tile_base,
    output reg  [31:0]  aff_pa_all,
    output reg  [31:0]  aff_pb_all,
    output reg  [31:0]  aff_pc_all,
    output reg  [31:0]  aff_pd_all,
    output reg  [35:0]  aff_ox_all,
    output reg  [35:0]  aff_oy_all,

    // Windows, second targets, brightness (see ppu_top).
    output reg  [1:0]   win_en,
    output reg  [71:0]  win_rect_all,
    output reg  [13:0]  win_in,
    output reg  [6:0]   win_out,
    output reg          blend2_en,
    output reg  [6:0]   blend2_tgt,
    output reg  [1:0]   fx_mode,
    output reg  [4:0]   fx_evy,
    output reg  [6:0]   fx_tgt,

    // Per-line scroll / origin table.
    output reg  [31:0]  lt_base,
    output reg  [3:0]   lt_en,

    // BG modes (0x5F).
    output reg  [3:0]   bg_bpp8,
    output reg  [3:0]   bg_ext,
    output reg  [3:0]   bg_nowrap,

    // auto-inc write ports
    output reg          pal_wen,
    output reg  [9:0]   pal_waddr,        // {bank, colour}
    output reg  [4:0]   pal_wtgt,         // target palettes of this write (0x49): {obj, bg3, bg2, bg1, bg0}
    output reg  [15:0]  pal_wdata,
    output reg          oam_wen,
    output reg  [8:0]   oam_waddr,
    output reg  [31:0]  oam_wdata,
    output reg          mat_wen,
    output reg  [6:0]   mat_waddr,
    output reg  [15:0]  mat_wdata,

    // Geometry engine config port (0x46-0x48).
    output reg          geo_wen,
    output reg  [5:0]   geo_waddr,
    output reg  [31:0]  geo_wdata,
    output reg          geo_start,
    // Register 0x4A bit 0: one-cycle request for the 3D soft reset (sequenced in gpu_top).
    output reg          soft3d_req
);

    // ---- shadows (committed at vsync, or immediately while display off) ----

    reg [3:0]   sh_layer_en;
    reg         sh_spr_en, sh_t3d_en;
    reg [1:0]   sh_layer_affine;
    reg [7:0]   sh_layer_pri;
    reg [39:0]  sh_scroll_x;
    reg [39:0]  sh_scroll_y;
    reg [15:0]  sh_backdrop;
    reg [5:0]   sh_blend_en;
    reg [4:0]   sh_eva, sh_evb, sh_bright;
    reg [1:0]   sh_bright_mode, sh_t3d_pri;
    reg         sh_t3d_ds;
    reg [31:0]  sh_pa, sh_pb, sh_pc, sh_pd;
    reg [35:0]  sh_ox, sh_oy;
    reg [1:0]   sh_win_en;
    reg [71:0]  sh_win_rect;
    reg [13:0]  sh_win_in;
    reg [6:0]   sh_win_out;
    reg         sh_blend2_en;
    reg [6:0]   sh_blend2_tgt;
    reg [1:0]   sh_fx_mode;
    reg [4:0]   sh_fx_evy;
    reg [6:0]   sh_fx_tgt;
    reg [31:0]  sh_lt_base;
    reg [3:0]   sh_lt_en;
    reg [11:0]  sh_bg_mode;

    wire commit = vsync || !display_en;

    // auto-inc address counters + pair state
    reg [9:0]  pal_a;
    reg [4:0]  pal_tgt;
    reg [8:0]  oam_a;      // 32b word address (0..511 = 256 entries x 2 words)
    reg [6:0]  mat_a;
    reg [15:0] oam_lo;
    reg        oam_have;

    // 32-bit engine values are written low half first; the high half commits.
    reg [5:0]  geo_a;
    reg [15:0] geo_lo;
    reg        geo_have;

    always @(posedge clk)
    begin
        pal_wen <= 1'b0;
        oam_wen <= 1'b0;
        mat_wen <= 1'b0;
        geo_wen <= 1'b0;
        geo_start <= 1'b0;      // single-cycle pulse
        soft3d_req <= 1'b0;     // single-cycle pulse

        if (rst)
        begin
            geo_a           <= 6'd0;
            geo_have        <= 1'b0;
            display_en      <= 1'b0;
            sh_layer_en     <= 4'b0;
            sh_spr_en       <= 1'b0;
            sh_t3d_en       <= 1'b0;
            sh_layer_affine <= 2'b0;
            oam_have        <= 1'b0;
            // Reset values, set explicitly instead of relying on flip-flop initialisation.
            sh_layer_pri    <= 8'b0;
            sh_t3d_pri      <= 2'b0;
            sh_t3d_ds       <= 1'b0;   t3d_ds     <= 1'b0;   // off at reset
            // Windows, second targets and effects off until the firmware sets them.
            sh_win_en       <= 2'b0;   win_en     <= 2'b0;
            sh_win_rect     <= 72'd0;  win_rect_all <= 72'd0;
            sh_win_in       <= 14'd0;  win_in     <= 14'd0;
            sh_win_out      <= 7'd0;   win_out    <= 7'd0;
            sh_blend2_en    <= 1'b0;   blend2_en  <= 1'b0;
            sh_blend2_tgt   <= 7'd0;   blend2_tgt <= 7'd0;
            sh_fx_mode      <= 2'd0;   fx_mode    <= 2'd0;
            sh_fx_evy       <= 5'd0;   fx_evy     <= 5'd0;
            sh_fx_tgt       <= 7'd0;   fx_tgt     <= 7'd0;
            // Per-line table off.
            sh_lt_base      <= 32'd0;  lt_base    <= 32'd0;
            sh_lt_en        <= 4'd0;   lt_en      <= 4'd0;
            // 4 bpp, wrapping layers; palette writes go to every palette.
            sh_bg_mode      <= 12'd0;
            bg_bpp8         <= 4'd0;   bg_ext     <= 4'd0;   bg_nowrap <= 4'd0;
            pal_tgt         <= 5'h1F;
        end
        else
        begin
            // ---- CPU writes -------------------------------------------------
            if (rw_wen)
            begin
                casez (rw_addr)
                    8'h00:
                    begin
                        sh_layer_en     <= rw_wdata[3:0];
                        sh_spr_en       <= rw_wdata[4];
                        sh_t3d_en       <= rw_wdata[5];
                        sh_layer_affine <= rw_wdata[7:6];
                        display_en      <= rw_wdata[8];
                    end
                    8'h01: sh_layer_pri <= rw_wdata[7:0];
                    // Each scroll field is written out. An indexed part-select here cost a multiplier and timing.
                    8'h02: sh_scroll_x[ 9: 0] <= rw_wdata[9:0];
                    8'h03: sh_scroll_x[19:10] <= rw_wdata[9:0];
                    8'h04: sh_scroll_x[29:20] <= rw_wdata[9:0];
                    8'h05: sh_scroll_x[39:30] <= rw_wdata[9:0];
                    8'h06: sh_scroll_y[ 9: 0] <= rw_wdata[9:0];
                    8'h07: sh_scroll_y[19:10] <= rw_wdata[9:0];
                    8'h08: sh_scroll_y[29:20] <= rw_wdata[9:0];
                    8'h09: sh_scroll_y[39:30] <= rw_wdata[9:0];
                    8'b0001_0???: // 0x10-0x17 map_base lo/hi
                    begin
                        if (rw_addr[0])
                            map_base_all[(rw_addr[2:1])*32 + 16 +: 16] <= rw_wdata;
                        else
                            map_base_all[(rw_addr[2:1])*32 +: 16] <= rw_wdata;
                    end
                    8'b0001_1???: // 0x18-0x1F tile_base lo/hi
                    begin
                        if (rw_addr[0])
                            tile_base_all[(rw_addr[2:1])*32 + 16 +: 16] <= rw_wdata;
                        else
                            tile_base_all[(rw_addr[2:1])*32 +: 16] <= rw_wdata;
                    end
                    8'h20: sh_backdrop <= rw_wdata;
                    8'h21: {sh_evb, sh_eva, sh_blend_en} <= rw_wdata;
                    8'h22: {sh_bright, sh_bright_mode} <= rw_wdata[6:0];
                    8'h23: {sh_t3d_ds, sh_t3d_pri} <= rw_wdata[2:0];
                    8'h25: t3d_base[15:0]  <= rw_wdata;
                    8'h26: t3d_base[31:16] <= rw_wdata;
                    8'h27: spr_tile_base[15:0]  <= rw_wdata;
                    8'h28: spr_tile_base[31:16] <= rw_wdata;
                    // affine unit 0: 0x29-0x30
                    8'h29: sh_pa[15:0]  <= rw_wdata;
                    8'h2A: sh_pb[15:0]  <= rw_wdata;
                    8'h2B: sh_pc[15:0]  <= rw_wdata;
                    8'h2C: sh_pd[15:0]  <= rw_wdata;
                    8'h2D: sh_ox[15:0]  <= rw_wdata;
                    8'h2E: sh_ox[17:16] <= rw_wdata[1:0];
                    8'h2F: sh_oy[15:0]  <= rw_wdata;
                    8'h30: sh_oy[17:16] <= rw_wdata[1:0];
                    // affine unit 1: 0x31-0x38
                    8'h31: sh_pa[31:16] <= rw_wdata;
                    8'h32: sh_pb[31:16] <= rw_wdata;
                    8'h33: sh_pc[31:16] <= rw_wdata;
                    8'h34: sh_pd[31:16] <= rw_wdata;
                    8'h35: sh_ox[33:18] <= rw_wdata;
                    8'h36: sh_ox[35:34] <= rw_wdata[1:0];
                    8'h37: sh_oy[33:18] <= rw_wdata;
                    8'h38: sh_oy[35:34] <= rw_wdata[1:0];
                    // data ports
                    8'h40: pal_a <= rw_wdata[9:0];
                    8'h41:
                    begin
                        pal_wen   <= 1'b1;
                        pal_waddr <= pal_a;
                        pal_wtgt  <= pal_tgt;
                        pal_wdata <= rw_wdata;
                        pal_a     <= pal_a + 10'd1;
                    end
                    8'h49: pal_tgt <= rw_wdata[4:0];
                    8'h42: begin oam_a <= rw_wdata[8:0]; oam_have <= 1'b0; end
                    8'h43:
                    begin
                        if (!oam_have)
                        begin
                            oam_lo   <= rw_wdata;
                            oam_have <= 1'b1;
                        end
                        else
                        begin
                            oam_wen   <= 1'b1;
                            oam_waddr <= oam_a;
                            oam_wdata <= {rw_wdata, oam_lo};
                            oam_a     <= oam_a + 9'd1;
                            oam_have  <= 1'b0;
                        end
                    end
                    // Geometry engine: 0x46 sets the address (auto-increment), 0x47 takes low then high,
                    // 0x48 bit 1 starts it. The engine's address map is in geo_engine.v.
                    8'h46: begin geo_a <= rw_wdata[5:0]; geo_have <= 1'b0; end
                    8'h47:
                    begin
                        if (!geo_have)
                        begin
                            geo_lo   <= rw_wdata;
                            geo_have <= 1'b1;
                        end
                        else
                        begin
                            geo_wen   <= 1'b1;
                            geo_waddr <= geo_a;
                            geo_wdata <= {rw_wdata, geo_lo};
                            geo_a     <= geo_a + 6'd1;
                            geo_have  <= 1'b0;
                        end
                    end
                    8'h48: geo_start <= rw_wdata[1];
                    8'h4A: soft3d_req <= rw_wdata[0];   // 3D soft reset request
                    // Windows: WIN0 x1 x2 y1 y2, WIN1 x1 x2 y1 y2.
                    8'h50: sh_win_rect[ 8: 0] <= rw_wdata[8:0];
                    8'h51: sh_win_rect[17: 9] <= rw_wdata[8:0];
                    8'h52: sh_win_rect[26:18] <= rw_wdata[8:0];
                    8'h53: sh_win_rect[35:27] <= rw_wdata[8:0];
                    8'h54: sh_win_rect[44:36] <= rw_wdata[8:0];
                    8'h55: sh_win_rect[53:45] <= rw_wdata[8:0];
                    8'h56: sh_win_rect[62:54] <= rw_wdata[8:0];
                    8'h57: sh_win_rect[71:63] <= rw_wdata[8:0];
                    8'h58: sh_win_in <= {rw_wdata[14:8], rw_wdata[6:0]};
                    8'h59: begin sh_win_out <= rw_wdata[6:0];
                                 sh_win_en  <= rw_wdata[9:8]; end
                    // Second targets, per-layer brighten / darken.
                    8'h5A: begin sh_blend2_tgt <= rw_wdata[6:0];
                                 sh_blend2_en  <= rw_wdata[7]; end
                    8'h5B: begin sh_fx_tgt  <= rw_wdata[6:0];
                                 sh_fx_mode <= rw_wdata[8:7];
                                 sh_fx_evy  <= rw_wdata[13:9]; end
                    // Per-line table.
                    8'h5C: sh_lt_base[15:0]  <= rw_wdata;
                    8'h5D: sh_lt_base[31:16] <= rw_wdata;
                    8'h5E: sh_lt_en          <= rw_wdata[3:0];
                    // BG modes.
                    8'h5F: sh_bg_mode        <= rw_wdata[11:0];
                    8'h44: mat_a <= rw_wdata[6:0];
                    8'h45:
                    begin
                        mat_wen   <= 1'b1;
                        mat_waddr <= mat_a;
                        mat_wdata <= rw_wdata;
                        mat_a     <= mat_a + 7'd1;
                    end
                    default: ;
                endcase
            end

            // vsync commit
            if (commit)
            begin
                layer_en     <= sh_layer_en;
                spr_en       <= sh_spr_en;
                t3d_en       <= sh_t3d_en;
                layer_affine <= sh_layer_affine;
                layer_pri    <= sh_layer_pri;
                scroll_x_all <= sh_scroll_x;
                scroll_y_all <= sh_scroll_y;
                backdrop     <= sh_backdrop;
                blend_en     <= sh_blend_en;
                eva          <= sh_eva;
                evb          <= sh_evb;
                bright_mode  <= sh_bright_mode;
                bright       <= sh_bright;
                t3d_pri      <= sh_t3d_pri;
                t3d_ds       <= sh_t3d_ds;
                aff_pa_all   <= sh_pa;
                aff_pb_all   <= sh_pb;
                aff_pc_all   <= sh_pc;
                aff_pd_all   <= sh_pd;
                aff_ox_all   <= sh_ox;
                aff_oy_all   <= sh_oy;
                win_en       <= sh_win_en;
                win_rect_all <= sh_win_rect;
                win_in       <= sh_win_in;
                win_out      <= sh_win_out;
                blend2_en    <= sh_blend2_en;
                blend2_tgt   <= sh_blend2_tgt;
                fx_mode      <= sh_fx_mode;
                fx_evy       <= sh_fx_evy;
                fx_tgt       <= sh_fx_tgt;
                lt_base      <= sh_lt_base;
                lt_en        <= sh_lt_en;
                bg_bpp8      <= sh_bg_mode[3:0];
                bg_ext       <= sh_bg_mode[7:4];
                bg_nowrap    <= sh_bg_mode[11:8];
            end
        end
    end

endmodule
