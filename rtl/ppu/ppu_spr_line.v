// Cyclone Console - sprite scanline renderer
//
// OAM: 256 entries x 2 words
//   w0: [9:0] x, [18:10] y, [20:19] size, [22:21] priority, [23] enable, [24] hflip, [25] vflip,
//       [29:26] palette, [31:30] shape
//         shape 0 square      8x8   16x16 32x32 64x64
//               1 horizontal  16x8  32x8  32x16 64x32
//               2 vertical    8x16  8x32  16x32 32x64
//   w1: [9:0] tile (32-byte units, 1D mapping), [14:10] matrix, [15] affine, [16] double size,
//       [17] semi-transparent, [18] 8 bpp, [20:19] 8 bpp palette bank
// Palette: 1,024 entries = 4 banks of 256.
//
// Up to SPR_PER_LINE sprites per line; the lower OAM index wins. Three parts run side by side:
//   scan   one OAM entry per clock into the hit list
//   fetch  one tile-row word per visible 8 px column into a FIFO
//   plot   1 px per clock from the FIFO
// Affine sprites run on their own once the FIFO and plotter are empty (2 clocks per pixel).

module ppu_spr_line #(
    parameter LINE_W       = 480,
    parameter SPR_PER_LINE = 128  // visible sprites per scanline
) (
    input  wire        clk,
    input  wire        rst,

    input  wire        start,
    output reg         done,
    input  wire [8:0]  line_y,

    input  wire [31:0] tile_base,    // sprite tileset (word address)

    // OAM preload: waddr = {entry[7:0], word_sel}
    input  wire        oam_wen,
    input  wire [8:0]  oam_waddr,
    input  wire [31:0] oam_wdata,

    // affine matrix table preload: waddr = {mat[4:0], param[1:0]} (pa,pb,pc,pd)
    input  wire        mat_wen,
    input  wire [6:0]  mat_waddr,
    input  wire [15:0] mat_wdata,

    // Palette load, {bank, colour}.
    input  wire        pal_wen,
    input  wire [9:0]  pal_waddr,
    input  wire [15:0] pal_wdata,

    // memory read port
    output reg  [31:0] m_araddr,
    output reg         m_arvalid,
    input  wire        m_arready,
    input  wire [31:0] m_rdata,
    input  wire        m_rvalid,

    // sprite line buffer write port: {semi, priority, RGB565}
    output reg  [8:0]  lb_waddr,
    output reg  [15:0] lb_wdata,
    output reg  [1:0]  lb_wpri,
    output reg         lb_wsemi,     // the pixel's sprite is semi-transparent
    output reg         lb_wen,
    output reg         lb_clear,     // pulse at line start: invalidate buffer
    output wire [3:0]  dbg_state
);

    // OAM (two arrays -> both words readable per cycle)
    reg [31:0] oam_w0 [0:255];
    reg [31:0] oam_w1 [0:255];
    always @(posedge clk)
    begin
        if (oam_wen)
        begin
            if (oam_waddr[0])
                oam_w1[oam_waddr[8:1]] <= oam_wdata;
            else
                oam_w0[oam_waddr[8:1]] <= oam_wdata;
        end
    end

    // affine matrices
    reg [15:0] mat_pa [0:31];
    reg [15:0] mat_pb [0:31];
    reg [15:0] mat_pc [0:31];
    reg [15:0] mat_pd [0:31];
    always @(posedge clk)
    begin
        if (mat_wen)
        begin
            case (mat_waddr[1:0])
                2'd0: mat_pa[mat_waddr[6:2]] <= mat_wdata;
                2'd1: mat_pb[mat_waddr[6:2]] <= mat_wdata;
                2'd2: mat_pc[mat_waddr[6:2]] <= mat_wdata;
                default: mat_pd[mat_waddr[6:2]] <= mat_wdata;
            endcase
        end
    end

    // Palette in block RAM: one write port, one registered read port shared by the text plotter and
    // the affine path. lb_wen decides whether the result is used.
    (* ram_style = "block" *) reg [15:0] palette [0:1023];
    // The text plotter and the affine path never plot at the same time.
    // 8 bpp reads {bank, byte}, 4 bpp reads {0, palette, nibble}.
    wire [9:0] pal_ra = pl_v ? pl_ra
                             : (s_b8 ? {s_bank, a_byte} : {2'b00, s_pal, a_nibble});
    always @(posedge clk)
    begin
        if (pal_wen)
            palette[pal_waddr] <= pal_wdata;
        lb_wdata <= palette[pal_ra];
    end

    // first-writer-wins mask
    reg [LINE_W-1:0] wr_mask;

    // scan-hit list (element holds an OAM index 0..255 -> 8 bits): written by the
    // scan, read by the fetch side while the scan goes on
    localparam HW = $clog2(SPR_PER_LINE);
    (* ram_style = "distributed" *) reg [7:0] hits [0:SPR_PER_LINE-1];
    reg [HW:0] hit_cnt;   // 0..SPR_PER_LINE
    reg [HW:0] hit_i;

    // log2(width / 8) and log2(height / 8), as {wlog, hlog}. All sizes are powers of two.
    function [3:0] obj_log;
        input [1:0] shape;
        input [1:0] size;
        begin
            case (shape)
                2'd1:    // horizontal: 16x8 32x8 32x16 64x32
                    case (size)
                        2'd0:    obj_log = {2'd1, 2'd0};
                        2'd1:    obj_log = {2'd2, 2'd0};
                        2'd2:    obj_log = {2'd2, 2'd1};
                        default: obj_log = {2'd3, 2'd2};
                    endcase
                2'd2:    // vertical: 8x16 8x32 16x32 32x64
                    case (size)
                        2'd0:    obj_log = {2'd0, 2'd1};
                        2'd1:    obj_log = {2'd0, 2'd2};
                        2'd2:    obj_log = {2'd1, 2'd2};
                        default: obj_log = {2'd2, 2'd3};
                    endcase
                2'd3:    obj_log = 4'd0;            // prohibited: 8x8
                default: obj_log = {size, size};    // square
            endcase
        end
    endfunction

    // current sprite registers
    reg [9:0] s_x;
    reg [1:0] s_wlog;     // log2(width / 8)
    reg [1:0] s_pri;
    reg       s_hf;       // (y and v-flip are only needed at S_LOAD2: s_row / s_tidx0)
    reg [3:0] s_pal;
    reg [9:0] s_tile;
    reg       s_dbl;
    reg [4:0] s_mat;
    reg       s_semi;     // R9
    reg       s_b8;       // 8 bpp
    reg [1:0] s_bank;     // 8 bpp palette bank

    // affine working registers
    reg signed [15:0] a_pa, a_pb, a_pc, a_pd;
    reg signed [17:0] a_u, a_v;         // s10.8 texture coords
    reg [7:0]         apx;              // window pixel counter
    reg [9:0]         a_ox_r;           // = s_x + apx, kept in step with apx
    reg               a_ox_ok_r;        // = (a_ox_r < LINE_W), precomputed
    reg [31:0]        tc_addr;          // 1-entry tile-word cache
    reg               tc_ok;
    reg [31:0]        tc_word;

    reg  [6:0]  s_h;      // height 8..64 (registered at S_LOAD2)
    reg  [6:0]  s_w;      // width  8..64
    reg  [3:0]  s_wtiles; // 1..8
    reg  [7:0]  w_win;    // render window (2x when affine+dbl)

    reg  [3:0]  colc;                                    // tile column counter
    wire [3:0]  col_eff  = s_hf ? (s_wtiles - 4'd1 - colc) : colc;
    // An 8 bpp column is two words. colh = 0 is the left half on screen.
    reg         colh;
    wire        whalf    = s_hf ? !colh : colh;

    // 1D tile mapping: tile + rowtile * width + column. The width is a power of two, so this is a shift.
    // Row and row offset are worked out once per sprite (S_LOAD2 / S_LOAD3), so S_COL only adds the
    // column. Kept in registers for timing.
    reg  [6:0]  s_ry7;    // line_y - y, low 7 bits (registered at S_LOAD2)
    reg         s_vf;     // v-flip (registered at S_LOAD2)
    wire [6:0]  row7     = s_vf ? (s_h - 7'd1 - s_ry7) : s_ry7;
    wire [9:0]  rowt     = {6'd0, row7[6:3]} << s_wlog;   // row tile x tiles per row
    reg  [2:0]  s_row;    // pixel row within the tile (registered at S_LOAD3)
    reg  [9:0]  s_tidx0;  // s_tile + the row's tile offset (8 bpp: doubled), mod 1024 (S_LOAD3)
    wire [9:0]  tidx = s_tidx0 + (s_b8 ? {5'd0, col_eff, 1'b0} : {6'd0, col_eff});
    // word within the tile: the row (4 bpp: 1 word per row; 8 bpp: 2, then the half)
    wire [3:0]  twrd = s_b8 ? {s_row, whalf} : {1'b0, s_row};

    // Screen x of the column being fetched. It is visible if it starts on screen or wraps onto it.
    wire [9:0]  col_x  = s_x + {3'd0, colc, 3'd0};
    wire        col_on = (col_x < LINE_W) || (col_x > 10'd1016);
    // Screen x of the word's first pixel (8 bpp: the right half starts 4 pixels on).
    wire [9:0]  wrd_x  = col_x + {7'd0, colh, 2'd0};

    // ---- tile-row FIFO between fetch and plot: {semi, 8 bpp, bank, h-flip, priority, palette, screen x, word} ------
    localparam QW = 1 + 1 + 2 + 1 + 2 + 4 + 10 + 32;
    reg  [QW-1:0] q_mem [0:3];
    reg  [1:0]    q_wp, q_rp;
    reg  [2:0]    q_cnt;           // 0..4
    wire [QW-1:0] q_head = q_mem[q_rp];

    // ---- plot side ------------------------------------------------------------------------------------------------
    reg         p_active;          // a word is being plotted
    reg  [31:0] p_word;
    reg  [2:0]  p_k;               // pixel within the word
    reg  [9:0]  p_x;               // its screen x (wraps in 1024 space), kept in step with p_k
    reg  [3:0]  p_pal;
    reg  [1:0]  p_pri;
    reg         p_hf;
    reg         p_semi;            // R9
    reg         p_b8;              // the word holds 4 pixels of 8 bits
    reg  [1:0]  p_bank;            // R10
    wire [2:0]  nib_sel = p_hf ? (3'd7 - p_k) : p_k;
    wire [1:0]  byt_sel = p_hf ? (2'd3 - p_k[1:0]) : p_k[1:0];
    reg  [7:0]  pbyte;
    always @(*)
    begin
        case (byt_sel)
            2'd0:    pbyte = p_word[7:0];
            2'd1:    pbyte = p_word[15:8];
            2'd2:    pbyte = p_word[23:16];
            default: pbyte = p_word[31:24];
        endcase
    end
    reg  [3:0]  nibble;
    always @(*)
    begin
        case (nib_sel)
            3'd0: nibble = p_word[3:0];
            3'd1: nibble = p_word[7:4];
            3'd2: nibble = p_word[11:8];
            3'd3: nibble = p_word[15:12];
            3'd4: nibble = p_word[19:16];
            3'd5: nibble = p_word[23:20];
            3'd6: nibble = p_word[27:24];
            default: nibble = p_word[31:28];
        endcase
    end
    wire p_last  = p_b8 ? (p_k == 3'd3) : (p_k == 3'd7);
    wire p_opq   = p_b8 ? (pbyte != 8'd0) : (nibble != 4'd0);   // colour 0 is transparent at either depth
    wire q_pop   = (q_cnt != 3'd0) && (!p_active || p_last);   // next word straight after the last pixel
    // Plot stage P1: writes the line buffer and mask from registers. A bypass covers a read of the
    // pixel written in the same cycle, so the first writer still wins.
    reg         pl_v;              // stage P1 holds a pixel
    reg  [9:0]  pl_x;
    reg         pl_ok;             // on screen and opaque
    reg         pl_free;           // its mask bit was clear (after the bypass)
    reg  [1:0]  pl_pri;
    reg         pl_semi;
    reg  [9:0]  pl_ra;             // its palette address
    wire        pl_we  = pl_v && pl_ok && pl_free;
    wire plot_idle = !p_active && !pl_v && (q_cnt == 3'd0);

    // Scan pipeline: registered OAM read, hit test, hit-list write.
    reg  [8:0]  scan_i;    // counts 0..257 (256-deep OAM)
    reg  [7:0]  scan_e;    // entry index being evaluated (scan_i - 1)
    reg         sc_hv;     // stage 3: the entry in scan_e2 is a hit (a real entry, read at scan_i 0..255)
    reg  [7:0]  scan_e2;   // stage 3: its index
    reg         sc_on;     // scanning this line
    reg         scan_done; // the hit list is complete
    reg  [31:0] sc_w0_r;
    reg  [31:0] sc_w1_r;
    wire [8:0]  sc_ry  = line_y - sc_w0_r[18:10];
    wire [3:0]  sc_log = obj_log(sc_w0_r[31:30], sc_w0_r[20:19]);
    wire [7:0]  sc_h   = (sc_w1_r[15] && sc_w1_r[16]) ? (8'd16 << sc_log[1:0])
                                                      : (8'd8  << sc_log[1:0]);
    wire [7:0]  sc_ww  = (sc_w1_r[15] && sc_w1_r[16]) ? (8'd16 << sc_log[3:2])
                                                      : (8'd8  << sc_log[3:2]);
    // on screen in x: starts on screen, or wraps past 1023 onto it
    wire        sc_xon = (sc_w0_r[9:0] < LINE_W) || (({1'b0, sc_w0_r[9:0]} + {3'd0, sc_ww}) > 11'd1024);
    wire        sc_hit = sc_w0_r[23] && ({1'd0, sc_ry} < {2'd0, sc_h}) && sc_xon;

    // load-phase registered OAM words
    reg  [31:0] ld_w0;
    reg  [31:0] ld_w1;
    wire [3:0]  ld_log = obj_log(ld_w0[31:30], ld_w0[20:19]);   // {wlog, hlog}
    wire        ld_dbl = ld_w1[15] && ld_w1[16];                 // affine double-size
    wire [8:0]  ld_ry  = line_y - ld_w0[18:10];                  // wraps mod 512 (S_LOAD2 -> s_ry7)

    // affine window geometry for the current sprite (registered at S_LOAD2)
    reg signed [9:0] a_dy;
    // texture bounds: 0 <= u < s_w, 0 <= v < s_h (sprite native size)
    function aff_ok;
        input [17:0] u, v;
        input [6:0]  w, h;
        aff_ok = !u[17] && ({1'b0, u[16:8]} < {3'd0, w}) && !v[17] && ({1'b0, v[16:8]} < {3'd0, h});
    endfunction
    // 8 bpp doubles the tile offset and reads word {row, u[2]}, byte u[1:0].
    function [31:0] aff_want;
        input [17:0] u, v;
        input [1:0]  wlog;
        input [9:0]  tile;
        input        b8;
        input [31:0] tbase;
        reg   [9:0]  f_toff, f_tidx;
        reg   [3:0]  f_twrd;
        begin
            f_toff   = ({6'd0, v[13:11]} << wlog) + {6'd0, u[13:11]};
            f_tidx   = tile + (b8 ? {f_toff[8:0], 1'b0} : f_toff);
            f_twrd   = b8 ? {v[10:8], u[10]} : {1'b0, v[10:8]};
            aff_want = tbase + {19'd0, f_tidx, 3'd0} + {28'd0, f_twrd};
        end
    endfunction
    // Fetch address and in-texture flag for the current texel, prepared one step ahead, so S_ACHK
    // only compares registers.
    wire signed [17:0] a_u_n = a_u + {{2{a_pa[15]}}, a_pa};
    wire signed [17:0] a_v_n = a_v + {{2{a_pc[15]}}, a_pc};
    reg  [31:0] a_want_r;
    reg         a_ok_r;
    reg         a_pre;      // a_want_r / a_ok_r hold the current (a_u, a_v)
    // Screen x of the affine pixel, kept in a register that steps with apx.
    wire [9:0]  a_ox    = a_ox_r;
    // 10 bits, so it wraps the same way as a_ox_r.
    wire [9:0]  a_ox_next = a_ox_r + 10'd1;

    reg [3:0] a_nibble;
    always @(*)
    begin
        case (a_u[10:8])
            3'd0: a_nibble = tc_word[3:0];
            3'd1: a_nibble = tc_word[7:4];
            3'd2: a_nibble = tc_word[11:8];
            3'd3: a_nibble = tc_word[15:12];
            3'd4: a_nibble = tc_word[19:16];
            3'd5: a_nibble = tc_word[23:20];
            3'd6: a_nibble = tc_word[27:24];
            default: a_nibble = tc_word[31:28];
        endcase
    end
    reg [7:0] a_byte;   // R10
    always @(*)
    begin
        case (a_u[9:8])
            2'd0:    a_byte = tc_word[7:0];
            2'd1:    a_byte = tc_word[15:8];
            2'd2:    a_byte = tc_word[23:16];
            default: a_byte = tc_word[31:24];
        endcase
    end
    wire a_opq = s_b8 ? (a_byte != 8'd0) : (a_nibble != 4'd0);

    // fetch-side states (the scan and the plotter run beside them)
    localparam S_IDLE   = 4'd0;
    localparam S_WAIT   = 4'd1;    // next hit: wait for the scan to find one, or end
    localparam S_LOAD   = 4'd2;
    localparam S_LOAD2  = 4'd6;
    localparam S_COL    = 4'd5;    // a column: skip it (off screen) or request its word
    localparam S_TAR    = 4'd3;
    localparam S_TR     = 4'd4;
    localparam S_DONE   = 4'd7;
    localparam S_ASETUP  = 4'd8;
    localparam S_ASETUP2 = 4'd12;
    localparam S_ACHK    = 4'd9;
    localparam S_ATR     = 4'd10;
    localparam S_APLOT   = 4'd11;
    localparam S_AWAIT   = 4'd13;  // affine: wait until the plotter has drained
    localparam S_END     = 4'd14;  // no more hits: wait until the plotter has drained
    localparam S_LOAD3   = 4'd15;  // regular sprite: row and tile offset

    // affine setup pipeline products
    reg signed [25:0] mUA, mUB, mVA, mVB;

    reg [3:0] state;
    assign dbg_state = state;
    wire q_push = (state == S_TR) && m_rvalid;   // a column's word arrives

    always @(posedge clk)
    begin
        lb_wen   <= 1'b0;
        lb_clear <= 1'b0;
        done     <= 1'b0;

        if (rst)
        begin
            state     <= S_IDLE;
            m_arvalid <= 1'b0;
            tc_ok     <= 1'b0;
            sc_on     <= 1'b0;
            sc_hv     <= 1'b0;
            scan_done <= 1'b0;
            p_active  <= 1'b0;
            pl_v      <= 1'b0;
            q_cnt     <= 3'd0;
            q_wp      <= 2'd0;
            q_rp      <= 2'd0;
        end
        else
        begin
            case (state)
                S_IDLE:
                begin
                    if (start)
                    begin
                        scan_i    <= 9'd0;
                        hit_cnt   <= {(HW+1){1'b0}};
                        hit_i     <= {(HW+1){1'b0}};
                        sc_on     <= 1'b1;
                        scan_done <= 1'b0;
                        wr_mask   <= {LINE_W{1'b0}};
                        lb_clear  <= 1'b1;
                        state     <= S_WAIT;
                    end
                end

                S_WAIT:
                begin
                    // hits[hit_i] was written by the edge that made hit_cnt pass it
                    if (hit_i != hit_cnt)
                        state <= S_LOAD;
                    else if (scan_done)
                        state <= S_END;
                end

                S_LOAD:
                begin
                    ld_w0 <= oam_w0[hits[hit_i[HW-1:0]]];
                    ld_w1 <= oam_w1[hits[hit_i[HW-1:0]]];
                    state <= S_LOAD2;
                end

                S_LOAD2:
                begin
                    s_x    <= ld_w0[9:0];
                    s_wlog <= ld_log[3:2];
                    s_pri  <= ld_w0[22:21];
                    s_hf   <= ld_w0[24];
                    s_pal  <= ld_w0[29:26];
                    s_tile <= ld_w1[9:0];
                    s_ry7  <= ld_ry[6:0];
                    s_vf   <= ld_w0[25];
                    s_mat  <= ld_w1[14:10];
                    s_dbl  <= ld_w1[16];
                    s_semi <= ld_w1[17];
                    s_b8   <= ld_w1[18];
                    s_bank <= ld_w1[20:19];
                    colh   <= 1'b0;
                    s_h      <= 7'd8 << ld_log[1:0];
                    s_w      <= 7'd8 << ld_log[3:2];
                    s_wtiles <= 4'd1 << ld_log[3:2];
                    w_win    <= ld_dbl ? (8'd16 << ld_log[3:2]) : (8'd8 << ld_log[3:2]);
                    // affine: line offset from the window's vertical centre
                    a_dy     <= $signed({1'b0, line_y - ld_w0[18:10]})
                              - $signed({3'b0, ld_dbl ? (7'd8 << ld_log[1:0])
                                                      : (7'd4 << ld_log[1:0])});
                    a_pa   <= $signed(mat_pa[ld_w1[14:10]]);
                    a_pb   <= $signed(mat_pb[ld_w1[14:10]]);
                    a_pc   <= $signed(mat_pc[ld_w1[14:10]]);
                    a_pd   <= $signed(mat_pd[ld_w1[14:10]]);
                    colc   <= 4'd0;
                    state  <= ld_w1[15] ? S_AWAIT : S_LOAD3;
                end

                // Row and tile offset from registers (see s_ry7).
                S_LOAD3:
                begin
                    s_row   <= row7[2:0];
                    s_tidx0 <= s_tile + (s_b8 ? {rowt[8:0], 1'b0} : rowt);
                    state   <= S_COL;
                end

                S_COL:
                begin
                    if (!col_on)
                    begin
                        // nothing of this column is on screen: no fetch
                        if (colc == (s_wtiles - 4'd1))
                        begin
                            hit_i <= hit_i + 1'b1;
                            state <= S_WAIT;
                        end
                        else
                            colc <= colc + 4'd1;
                    end
                    else if (q_cnt != 3'd4)
                    begin
                        // room for its word (one fetch in flight at most, and only this side pushes)
                        m_araddr  <= tile_base + {19'd0, tidx, 3'd0} + {28'd0, twrd};
                        m_arvalid <= 1'b1;
                        state     <= S_TAR;
                    end
                end

                S_TAR:
                begin
                    if (m_arvalid && m_arready)
                    begin
                        m_arvalid <= 1'b0;
                        state     <= S_TR;
                    end
                end

                S_TR:
                begin
                    if (m_rvalid)
                    begin
                        // (the word goes into the FIFO: q_push, below)
                        if (s_b8 && !colh)
                        begin
                            // Second word of the same 8 bpp column.
                            colh  <= 1'b1;
                            state <= S_COL;
                        end
                        else if (colc == (s_wtiles - 4'd1))
                        begin
                            colh  <= 1'b0;
                            hit_i <= hit_i + 1'b1;
                            state <= S_WAIT;
                        end
                        else
                        begin
                            colh  <= 1'b0;
                            colc  <= colc + 4'd1;
                            state <= S_COL;
                        end
                    end
                end

                S_AWAIT:
                begin
                    if (plot_idle)
                        state <= S_ASETUP;
                end

                // ---- affine path ----------------------------------------

                S_ASETUP:
                begin
                    // Texture coordinates of the window's left edge, relative to the centre (s10.8).
                    // Stage 1: the four products.
                    mUA   <= a_pa * (-$signed({10'b0, w_win[7:1]}));
                    mUB   <= a_pb * a_dy;
                    mVA   <= a_pc * (-$signed({10'b0, w_win[7:1]}));
                    mVB   <= a_pd * a_dy;
                    state <= S_ASETUP2;
                end

                S_ASETUP2:
                begin
                    // stage 2: sums (+ half the native width / height, s10.8)
                    a_u   <= mUA[17:0] + mUB[17:0] + $signed({4'd0, s_w, 7'd0});
                    a_v   <= mVA[17:0] + mVB[17:0] + $signed({4'd0, s_h, 7'd0});
                    a_pre <= 1'b0;   // the first S_ACHK loads a_want_r / a_ok_r
                    apx       <= 8'd0;
                    a_ox_r    <= s_x;
                    a_ox_ok_r <= (s_x < LINE_W);
                    state     <= S_ACHK;
                end

                S_ACHK:
                begin
                    if (!a_pre)
                    begin
                        // First pixel of the sprite: load the registers from the setup values.
                        a_want_r <= aff_want(a_u, a_v, s_wlog, s_tile, s_b8, tile_base);
                        a_ok_r   <= aff_ok(a_u, a_v, s_w, s_h);
                        a_pre    <= 1'b1;
                    end
                    else if (!a_ok_r)
                    begin
                        state <= S_APLOT; // out of texture: skip fetch, no plot
                    end
                    else if (tc_ok && (tc_addr == a_want_r))
                    begin
                        state <= S_APLOT;
                    end
                    else
                    begin
                        m_araddr  <= a_want_r;
                        m_arvalid <= 1'b1;
                        if (m_arvalid && m_arready)
                        begin
                            m_arvalid <= 1'b0;
                            state     <= S_ATR;
                        end
                    end
                end

                S_ATR:
                begin
                    if (m_rvalid)
                    begin
                        tc_word <= m_rdata;
                        tc_addr <= a_want_r;
                        tc_ok   <= 1'b1;
                        state   <= S_APLOT;
                    end
                end

                S_APLOT:
                begin
                    if (a_ok_r && a_ox_ok_r
                        && a_opq && !wr_mask[a_ox[8:0]])
                    begin
                        lb_waddr         <= a_ox[8:0];
                        // lb_wdata comes from the registered palette read (pal_ra)
                        lb_wpri          <= s_pri;
                        lb_wsemi         <= s_semi;
                        lb_wen           <= 1'b1;
                        wr_mask[a_ox[8:0]] <= 1'b1;
                    end
                    a_u <= a_u_n;
                    a_v <= a_v_n;
                    // The next pixel's fetch address and in-texture flag.
                    a_want_r <= aff_want(a_u_n, a_v_n, s_wlog, s_tile, s_b8, tile_base);
                    a_ok_r   <= aff_ok(a_u_n, a_v_n, s_w, s_h);
                    a_pre    <= 1'b1;
                    if (apx == (w_win - 8'd1))
                    begin
                        hit_i <= hit_i + 1'b1;
                        state <= S_WAIT;
                    end
                    else
                    begin
                        apx       <= apx + 8'd1;
                        a_ox_r    <= a_ox_next;
                        a_ox_ok_r <= (a_ox_next < LINE_W);
                        state     <= S_ACHK;
                    end
                end

                S_END:
                begin
                    if (plot_idle)
                        state <= S_DONE;
                end

                S_DONE:
                begin
                    done  <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase

            // ---- scan: one OAM entry per clock, beside the fetch side ------------------------------------------
            if (sc_on)
            begin
                // stage 1: registered OAM read for scan_i
                sc_w0_r <= oam_w0[scan_i[7:0]];
                sc_w1_r <= oam_w1[scan_i[7:0]];
                scan_e  <= scan_i[7:0];
                // stage 2: evaluate the previously read entry (read at scan_i - 1, a real entry
                // only for scan_i 1..256: at 0 sc_w0_r is the last line's, at 257 the read of 256)
                sc_hv   <= (scan_i != 9'd0) && (scan_i <= 9'd256) && sc_hit;
                scan_e2 <= scan_e;
                // stage 3: append it to the hit list
                if (sc_hv && (hit_cnt < SPR_PER_LINE))
                begin
                    hits[hit_cnt[HW-1:0]] <= scan_e2;
                    hit_cnt               <= hit_cnt + 1'b1;
                end
                if (scan_i == 9'd257)   // 0..255 read + evaluate drain + append drain
                begin
                    sc_on     <= 1'b0;
                    scan_done <= 1'b1;
                end
                else
                begin
                    scan_i <= scan_i + 9'd1;
                end
            end

            // ---- tile-row FIFO and the plotter -------------------------------------------------------------------
            if (q_push)
            begin
                q_mem[q_wp] <= {s_semi, s_b8, s_bank, s_hf, s_pri, s_pal, wrd_x, m_rdata};
                q_wp        <= q_wp + 2'd1;
            end
            // P0 -> P1: the pixel's tests, its mask bit (with the bypass) and its palette address.
            pl_v    <= p_active;
            pl_x    <= p_x;
            pl_ok   <= (p_x < LINE_W) && p_opq;
            pl_free <= !wr_mask[p_x[8:0]] && !(pl_we && (pl_x == p_x));
            pl_pri  <= p_pri;
            pl_semi <= p_semi;
            pl_ra   <= p_b8 ? {p_bank, pbyte} : {2'b00, p_pal, nibble};
            // P1: write the line buffer and the mask.
            if (pl_we)
            begin
                lb_waddr    <= pl_x[8:0];
                // lb_wdata comes from the registered palette read (pal_ra = pl_ra)
                lb_wpri     <= pl_pri;
                lb_wsemi    <= pl_semi;
                lb_wen      <= 1'b1;
                wr_mask[pl_x[8:0]] <= 1'b1;
            end
            if (q_pop)
            begin
                {p_semi, p_b8, p_bank, p_hf, p_pri, p_pal, p_x, p_word} <= q_head;
                p_k      <= 3'd0;
                p_active <= 1'b1;
                q_rp     <= q_rp + 2'd1;
            end
            else if (p_active)
            begin
                if (p_last)
                    p_active <= 1'b0;
                else
                begin
                    p_k <= p_k + 3'd1;
                    p_x <= p_x + 10'd1;
                end
            end
            q_cnt <= q_cnt + {2'd0, q_push} - {2'd0, q_pop};
        end
    end

endmodule
