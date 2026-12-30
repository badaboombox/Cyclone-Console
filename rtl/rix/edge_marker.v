// Cyclone Console - edge marking and anti-aliasing on the colour commit stream
// The rules follow melonDS's software renderer (GPU3D_Soft.cpp), GPL-3.0-or-later, by the melonDS team.
// Edge marking: a pixel on a polygon edge gets EDGE_COLOR[ID >> 3] if any 4-neighbour has a different
// opaque polygon ID and a greater depth. Beyond the screen counts as the clear plane.
// Anti-aliasing (cfg_aa): afterwards, edge pixels are blended with the pixel underneath by coverage
// (17/32 for marked pixels).
// Half-blend flag (cfg_hblend): the output is RGB555, and green's LSB marks edge pixels with nothing
// underneath, which the PPU blends with the 2D layers.
//
// Sits between the colour buffer's commit stream and the crossbar. Each pixel's attribute, depth and AA
// word come along as tuser. Commits without the edge bit pass straight through.
//
// Strips are committed top to bottom, so a strip's last row is written provisionally. When the next
// strip arrives, that row is recomputed with its real lower neighbour and written again first.
// Edge flags are forced on at the screen border. Write data always follows its own address.
//
// One beat per clock, any back-pressure. Pixel 0 is in the low bits:
//   s_tuser per pixel  {aa, attr, depth}; attr = {drawn before, ..., edge flag, polygon ID}
//                      aa = {valid, alpha > 0 underneath, coverage[4:0], colour underneath RGB555}
//   cfg_edge_color     EDGE[i] (RGB565) at [i*16 +: 16]
`default_nettype none

module edge_marker #(
    parameter PPB     = 2,      // pixels per beat (power of two)
    parameter ID_W    = 6,
    parameter ATTR_W  = 16,
    parameter COV_POS = ATTR_W - 1,  // attr bit: an opaque fragment was written under the top one
    parameter DEPTH_W = 16,
    parameter AA_W    = 22,     // per-pixel AA word (layout in the header); fixed
    parameter COL_W   = 16,     // RGB565
    parameter STRB_W  = 4,
    parameter ADDR_W  = 32,
    parameter XW      = 11,     // resolution register field width
    parameter RB_LG   = 8,      // log2(max beats per row): 256 beats = 512 px at PPB 2
    parameter CNT_W   = 20      // beat counters: a commit carries < 2^CNT_W beats (1M; the core's is <= 256K)
)(
    input  wire                         clk,
    input  wire                         rst,

    // ---- configuration (static while a commit runs) ----------------------
    input  wire [XW-1:0]                cfg_xres,        // pixels per row; multiple of PPB, >= 2*PPB
    input  wire [XW-1:0]                cfg_yres,        // rows per strip, >= 2
    input  wire [ID_W-1:0]              cfg_clear_id,
    input  wire [DEPTH_W-1:0]           cfg_clear_depth,
    input  wire [8*COL_W-1:0]           cfg_edge_color,
    input  wire                         cfg_edge_pass,   // sampled with the commit's address
    input  wire                         cfg_hblend,      // RGB555 + half-blend flag, sampled when an edge commit starts
    input  wire                         cfg_aa,          // the AA blend; sampled when an edge commit starts
    input  wire                         cfg_mark_off,    // no edge marking (AA blend only); sampled likewise

    // ---- upstream: colour framebuffer commit -----------------------------
    input  wire                         s_avalid,
    input  wire [ADDR_W-1:0]            s_aaddr,
    input  wire [ADDR_W-1:0]            s_abeats,
    input  wire                         s_arnw,
    output wire                         s_aready,
    input  wire                         s_tvalid,
    output wire                         s_tready,
    input  wire                         s_tlast,
    input  wire [PPB*COL_W-1:0]         s_tdata,
    input  wire [STRB_W-1:0]            s_tstrb,
    input  wire [PPB*(AA_W+ATTR_W+DEPTH_W)-1:0] s_tuser,

    // ---- downstream: crossbar / divert sink -------------------------------
    output wire                         m_avalid,
    output wire [ADDR_W-1:0]            m_aaddr,
    output wire [ADDR_W-1:0]            m_abeats,
    output wire                         m_arnw,
    input  wire                         m_aready,
    output wire                         m_tvalid,
    input  wire                         m_tready,
    output wire                         m_tlast,
    output wire [PPB*COL_W-1:0]         m_tdata,
    output wire [STRB_W-1:0]            m_tstrb,

    // ---- telemetry ---------------------------------------------------------
    output reg  [15:0]                  dbg_passes,      // edge commits
    output reg  [15:0]                  dbg_fixups       // seam rows rewritten
);
    localparam PPB_LG = (PPB <= 1) ? 0 : $clog2(PPB);
    localparam PX_U   = AA_W + ATTR_W + DEPTH_W;   // tuser bits per pixel
    localparam PX_K   = 2 + ID_W + DEPTH_W;        // kept per pixel: {drawn before, flag, id, depth}
    localparam HB_BIT = 5;                         // green's LSB in RGB565 carries the half-blend flag
    localparam PX_N   = ID_W + DEPTH_W;            // neighbour per pixel: {id, depth}
    localparam AA_OFF = STRB_W + PPB*COL_W + PPB*PX_K;   // C layout: the AA words above everything else
    localparam C_W    = AA_OFF + PPB*AA_W;
    // the AA word's fields
    localparam AA_VALID = 21, AA_A2POS = 20, AA_COV = 15;
    localparam U_W    = PPB*PX_N;
    localparam RW     = 12;                        // row counters (rows incl. padding)
    localparam RB_N   = 1 << RB_LG;

    // Commit-level state
    localparam ST_IDLE = 2'd0, ST_RUN = 2'd1, ST_DRAIN = 2'd2;
    reg  [1:0]          st;

    reg  [RB_LG-1:0]    rb_m1;          // beats per row - 1
    reg  [RW-1:0]       yres_r;
    reg                 contig;         // this commit continues the held strip
    reg  [ADDR_W-1:0]   main_addr;
    reg  [ADDR_W-1:0]   main_beats;

    // the strip whose last row the line buffers hold
    reg                 hold_valid;
    reg  [ADDR_W-1:0]   hold_next;      // address the next strip must start at
    reg  [ADDR_W-1:0]   hold_fix;       // address of the held row
    reg  [XW-1:0]       hold_xres;
    reg  [XW-1:0]       hold_yres;

    reg  [XW-1:0]       xres_l;         // geometry of the running commit
    reg  [XW-1:0]       yres_l;
    reg                 full_rows;      // the running commit stored its last strip row
    reg                 hb;             // cfg_hblend of the running commit
    reg                 aa;             // cfg_aa of the running commit
    reg                 mo;             // cfg_mark_off of the running commit

    // The running commit's geometry in bytes. Taken from latched values, because the core may already
    // program the next strip while this one commits.
    reg  [ADDR_W-1:0]   row_bytes;
    reg  [ADDR_W-1:0]   strip_bytes;
    wire [ADDR_W-1:0]   xres_w = {{(ADDR_W-XW){1'b0}}, xres_l};
    wire [ADDR_W-1:0]   yres_w = {{(ADDR_W-XW){1'b0}}, yres_l};
    always @(posedge clk) begin
        row_bytes   <= xres_w * (COL_W / 8);
        strip_bytes <= row_bytes * yres_w;
    end

    // a pass-through write whose address is accepted and whose tlast has not passed
    reg                 pt_open;

    // an edge commit waits (it is never passed through) while a pass-through write
    // is open; and only one pass-through write is open at a time
    wire edge_req  = s_avalid && s_arnw && cfg_edge_pass;
    wire take_edge = (st == ST_IDLE) && edge_req && !pt_open;
    wire pt_addr_ok = !(s_arnw && pt_open);
    wire contig_now = hold_valid && (s_aaddr == hold_next)
                      && (cfg_xres == hold_xres) && (cfg_yres == hold_yres);

    // Address sequencer: [fix-up row], then the strip itself
    reg                 a_req;
    reg  [ADDR_W-1:0]   a_addr;
    reg  [ADDR_W-1:0]   a_beats;
    reg                 a_is_fix;       // the outstanding/last address was the fix-up
    reg                 fix_addr_done;
    reg                 fix_data_done;
    reg                 main_addr_done;
    reg                 main_data_done;

    // Pipeline stepping
    // Beat counts are down-counters with registered zero flags, and the output is a 2-entry skid, so
    // `step` depends only on registers.
    reg                 o_valid;
    reg                 o_last;
    reg                 o_fix;
    reg  [PPB*COL_W-1:0] o_data;
    reg  [STRB_W-1:0]   o_strb;
    reg                 k_valid;
    reg                 k_last;
    reg                 k_fix;
    reg  [PPB*COL_W-1:0] k_data;
    reg  [STRB_W-1:0]   k_strb;

    // Stage C: the edge decision is registered here and the colour select happens after it. One more step
    // at the end of a commit pushes the last result out.
    reg                 c_v;            // stage C holds a result to push
    reg                 c_last;
    reg                 c_fix;
    reg  [STRB_W-1:0]   c_strb;
    reg  [PPB-1:0]      c_edge;         // pixel q is an edge pixel
    reg  [PPB*COL_W-1:0] c_col;         // the pixels' own colours (0 outside the stored rows)
    reg  [PPB*COL_W-1:0] c_ecol;        // their edge colours, EDGE[ID >> 3]

    reg  [CNT_W-1:0]    in_left;        // real input beats still to accept
    reg  [RB_LG:0]      fix_left;       // fix-up output beats still to load
    reg  [CNT_W-1:0]    main_left;      // strip output beats still to load
    reg                 in_z;           // in_left == 0
    reg                 fix_z;          // fix_left == 0
    reg                 main_z;         // main_left == 0
    reg                 main_1;         // main_left == 1

    wire in_phase   = !in_z;
    wire all_loaded = fix_z && main_z;
    // the head beat may go: its own transaction's address has been accepted
    wire o_ok       = o_fix ? fix_addr_done : main_addr_done;
    wire o_take     = o_valid && o_ok && m_tready;
    wire out_free   = !k_valid;
    wire want_step  = (st == ST_RUN) && (!all_loaded || c_v);     // c_v: stage C's last result still to push
    wire step       = want_step && out_free && (in_phase ? s_tvalid : 1'b1);

    // stage A position (the input beat being accepted, real or virtual)
    reg  [RB_LG-1:0]    col_a;
    reg  [RW-1:0]       row_a;

    // ---- line buffers -------------------------------------------------------
    reg  [C_W-1:0]      cmem [0 : RB_N-1];
    reg  [U_W-1:0]      umem [0 : RB_N-1];
    reg  [C_W-1:0]      cq;             // C[col_a] as read at the last step
    reg  [U_W-1:0]      uq;

    // stage A registers
    reg                 a_v;
    reg                 a_real;         // a real input beat (not a flush step)
    reg  [RB_LG-1:0]    a_col;
    reg  [RW-1:0]       a_row;          // input row
    reg  [C_W-1:0]      a_in;           // packed input beat (C layout)

    // stage B registers (centre beat = row a_row-1)
    reg                 b_v;
    reg  [RB_LG-1:0]    b_col;
    // the stage-B row (input row a_row; centre row = a_row - 1) is kept only as its classification, computed from
    // a_row and registered when the beat moves to stage B (see "Edge rule" below)
    reg                 b_fix;          // centre row -1: the seam fix-up row
    reg                 c_real;         // a stored strip row
    reg                 top_row;
    reg                 bot_row;
    reg                 down_border;    // centre row >= yres-1
    reg  [C_W-1:0]      b_c;            // centre beat
    reg  [U_W-1:0]      b_u;            // up beat
    reg  [C_W-1:0]      b_d;            // down beat (the input that came with it)
    reg  [PX_N-1:0]     b_left;         // last pixel of the previous centre beat

    // ---- pack the input beat into the C layout -------------------------------
    // C layout: { aa[PPB], strb, colour[PPB], keep[PPB] }, keep px i = {drawn before, flag, id, depth}
    reg  [C_W-1:0]      in_packed;
    integer             pi;
    always @(*) begin
        in_packed = {C_W{1'b0}};
        if (in_phase) begin
            for (pi = 0; pi < PPB; pi = pi + 1)
                in_packed[AA_OFF + pi*AA_W +: AA_W] = s_tuser[pi*PX_U + DEPTH_W + ATTR_W +: AA_W];   // AA word
            in_packed[PPB*PX_K + PPB*COL_W +: STRB_W] = s_tstrb;
            in_packed[PPB*PX_K +: PPB*COL_W]          = s_tdata;
            for (pi = 0; pi < PPB; pi = pi + 1) begin
                in_packed[pi*PX_K +: DEPTH_W]    = s_tuser[pi*PX_U +: DEPTH_W];
                in_packed[pi*PX_K + DEPTH_W +: ID_W] = s_tuser[pi*PX_U + DEPTH_W +: ID_W];
                in_packed[pi*PX_K + DEPTH_W + ID_W]  = s_tuser[pi*PX_U + DEPTH_W + ID_W];
                in_packed[pi*PX_K + DEPTH_W + ID_W + 1] = s_tuser[pi*PX_U + DEPTH_W + COV_POS];   // R6
            end
        end
    end

    // neighbour part ({id, depth} per pixel) of a C beat
    function [U_W-1:0] c2u;
        input [C_W-1:0] c;
        integer k;
        begin
            c2u = {U_W{1'b0}};
            for (k = 0; k < PPB; k = k + 1)
                c2u[k*PX_N +: PX_N] = c[k*PX_K +: PX_N];
        end
    endfunction

    // write enables (stage B, on a step): only real strip rows are stored, so
    // the buffers end every commit holding rows yres-1 (C) and yres-2 (U)
    wire wr_c = step && a_v && a_real && (a_row < yres_r);
    wire wr_u = wr_c && ((a_row != {RW{1'b0}}) || contig);

    always @(posedge clk) begin
        if (step) begin
            cq <= cmem[col_a];
            uq <= umem[col_a];
        end
        if (wr_c) cmem[a_col] <= a_in;
        if (wr_u) umem[a_col] <= c2u(cq);
    end

    // Edge rule, on stage B and the right neighbour
    // Row classification of the stage-B beat, computed one stage early for timing.
    wire [RW-1:0]     a_crow   = a_row - 1'b1;                       // the centre row it will have at stage B
    wire              n_fix    = (a_row == {RW{1'b0}});
    wire              n_real   = !n_fix && (a_crow < yres_r);
    wire              n_top    = !n_fix && (a_crow == {RW{1'b0}});
    wire              n_bot    = !n_fix && (a_crow == yres_r - 1'b1);
    wire              n_down   = !n_fix && !(a_row < yres_r);
    wire              up_border   = top_row && !contig;
    wire              right_ok = (b_col != rb_m1);                   // cq holds the next beat of this row
    wire              left_ok  = (b_col != {RB_LG{1'b0}});

    wire [PX_N-1:0]   border_n = {cfg_clear_id, cfg_clear_depth};

    function term;                          // id differs and the neighbour is farther
        input [PX_N-1:0] me;
        input [PX_N-1:0] nb;
        begin
            term = (me[DEPTH_W +: ID_W] != nb[DEPTH_W +: ID_W]) &&
                   (me[0 +: DEPTH_W] <  nb[0 +: DEPTH_W]);
        end
    endfunction

    // AA blend of one RGB565 pixel: per channel floor((t * k + b * (32 - k)) / 32), k = coverage + 1.
    // The differences and k come precomputed from stage B.
    function [15:0] aa_mix_d;
        input [15:0] b;
        input [30:0] d;
        input [4:0]  k;
        /* verilator lint_off UNUSEDSIGNAL */      // the products' [4:0]: the fraction, dropped
        reg   [9:0]  pr, pb;
        reg   [10:0] pg;
        /* verilator lint_on UNUSEDSIGNAL */
        begin
            pr = d[30:21] * {5'd0, k};
            pg = d[20:10] * {6'd0, k};
            pb = d[9:0]   * {5'd0, k};
            aa_mix_d = {b[15:11] + pr[9:5], b[10:5] + pg[10:5], b[4:0] + pb[9:5]};
        end
    endfunction

    // Blend for a marked pixel (k = 17), with shifts and adds only: (16 t + t + 15 b) >> 5.
    function [15:0] aa_mix17_e;
        input [15:0] t;
        input [27:0] e;
        /* verilator lint_off UNUSEDSIGNAL */      // the sums' [4:0]: the fraction, dropped
        reg   [9:0]  sr, sb;
        reg   [10:0] sg;
        /* verilator lint_on UNUSEDSIGNAL */
        begin
            sr = {1'b0, t[15:11], 4'd0} + {5'd0, t[15:11]} + {1'b0, e[27:19]};
            sg = {1'b0, t[10:5], 4'd0}  + {5'd0, t[10:5]}  + {1'b0, e[18:9]};
            sb = {1'b0, t[4:0], 4'd0}   + {5'd0, t[4:0]}   + {1'b0, e[8:0]};
            aa_mix17_e = {sr[9:5], sg[10:5], sb[9:5]};
        end
    endfunction

    // Blend operands from the centre beat, registered together with it:
    //   b_dt   own colour minus the pixel underneath, per channel
    //   b_k    coverage + 1
    //   b_e15  15 x the pixel underneath
    reg  [PPB*31-1:0]   b_dt;
    reg  [PPB*5-1:0]    b_k;
    reg  [PPB*28-1:0]   b_e15;
    reg  [PPB*31-1:0]   nx_dt;
    reg  [PPB*5-1:0]    nx_k;
    reg  [PPB*28-1:0]   nx_e15;
    integer             pq;
    /* verilator lint_off UNUSEDSIGNAL */      // the AA word's valid / alpha bits: read at stage B from b_c
    reg  [AA_W-1:0]     pav;
    /* verilator lint_on UNUSEDSIGNAL */
    reg  [15:0]         pbot, pown;
    always @(*) begin
        nx_dt = {PPB*31{1'b0}}; nx_k = {PPB*5{1'b0}}; nx_e15 = {PPB*28{1'b0}};
        pav = {AA_W{1'b0}}; pbot = 16'd0; pown = 16'd0;
        for (pq = 0; pq < PPB; pq = pq + 1) begin
            pav  = cq[AA_OFF + pq*AA_W +: AA_W];
            pbot = {pav[14:10], pav[9:5], pav[9], pav[4:0]};
            pown = cq[PPB*PX_K + pq*COL_W +: COL_W];
            nx_dt[pq*31 +: 31]  = {{5'd0, pown[15:11]} - {5'd0, pbot[15:11]},
                                   {5'd0, pown[10:5]}  - {5'd0, pbot[10:5]},
                                   {5'd0, pown[4:0]}   - {5'd0, pbot[4:0]}};
            nx_k[pq*5 +: 5]     = pav[AA_COV +: 5] + 5'd1;
            nx_e15[pq*28 +: 28] = {{pbot[15:11], 4'd0} - {4'd0, pbot[15:11]},
                                   {pbot[10:5], 4'd0}  - {4'd0, pbot[10:5]},
                                   {pbot[4:0], 4'd0}   - {4'd0, pbot[4:0]}};
        end
    end

    // stage B's result, registered into stage C: per pixel the decision and both colour candidates
    reg  [PPB-1:0]       res_edge;
    reg  [PPB*COL_W-1:0] res_col;
    reg  [PPB*COL_W-1:0] res_ecol;
    reg  [STRB_W-1:0]    res_strb;
    integer              q;
    reg  [PX_K-1:0]      kp;
    reg  [PX_N-1:0]      me, nl, nr, nu, nd;
    reg                  flag_eff, is_edge;
    reg  [2:0]           eidx;
    reg  [AA_W-1:0]      av;                 // the pixel's AA word
    reg  [15:0]          bot, own, ecol;     //   the pixel underneath (RGB565), the two candidates
    reg  [4:0]           cov;
    always @(*) begin
        res_edge = {PPB{1'b0}};
        res_col  = {PPB*COL_W{1'b0}};
        res_ecol = {PPB*COL_W{1'b0}};
        res_strb = {STRB_W{1'b0}};
        kp = {PX_K{1'b0}}; me = {PX_N{1'b0}};
        nl = {PX_N{1'b0}}; nr = {PX_N{1'b0}}; nu = {PX_N{1'b0}}; nd = {PX_N{1'b0}};
        flag_eff = 1'b0; is_edge = 1'b0; eidx = 3'd0;
        av = {AA_W{1'b0}}; bot = 16'd0; own = 16'd0; ecol = 16'd0; cov = 5'd0;
        if (b_fix || c_real) begin
            res_strb = b_c[PPB*PX_K + PPB*COL_W +: STRB_W];
            for (q = 0; q < PPB; q = q + 1) begin
                kp = b_c[q*PX_K +: PX_K];
                me = kp[PX_N-1:0];
                // left
                if (q > 0)          nl = b_c[(q-1)*PX_K +: PX_N];
                else if (left_ok)   nl = b_left;
                else                nl = border_n;
                // right
                if (q < PPB-1)      nr = b_c[(q+1)*PX_K +: PX_N];
                else if (right_ok)  nr = cq[0 +: PX_N];
                else                nr = border_n;
                // up / down
                nu = up_border   ? border_n : b_u[q*PX_N +: PX_N];
                nd = down_border ? border_n : b_d[q*PX_K +: PX_N];
                flag_eff = kp[PX_N]
                         || (!left_ok  && (q == 0))
                         || (!right_ok && (q == PPB-1))
                         || (top_row && !contig)
                         || bot_row;
                is_edge = !mo && flag_eff && (term(me, nl) || term(me, nr) || term(me, nu) || term(me, nd));
                eidx = me[DEPTH_W + ID_W - 1 -: 3];
                // both candidates blended with the pixel underneath
                av   = b_c[AA_OFF + q*AA_W +: AA_W];
                bot  = {av[14:10], av[9:5], av[9], av[4:0]};
                cov  = av[AA_COV +: 5];
                own  = b_c[PPB*PX_K + q*COL_W +: COL_W];
                ecol = cfg_edge_color[eidx*COL_W +: COL_W];
                if (aa && av[AA_VALID]) begin
                    if (kp[PX_N] && (cov != 5'd31)) begin
                        if (cov == 5'd0)
                            own = bot;
                        else if (av[AA_A2POS])
                            own = aa_mix_d(bot, b_dt[q*31 +: 31], b_k[q*5 +: 5]);   // aa_mix(own, bot, cov + 1)
                    end
                    if (av[AA_A2POS])
                        ecol = aa_mix17_e(ecol, b_e15[q*28 +: 28]);              // aa_mix(ecol, bot, 17)
                end
                res_edge[q]                = is_edge;
                res_ecol[q*COL_W +: COL_W] = ecol;
                res_col[q*COL_W +: COL_W]  = own;
                // The half-blend flag goes into both colour candidates.
                if (hb) begin
                    res_ecol[q*COL_W + HB_BIT] = !kp[PX_N + 1];      // edge pixel with nothing drawn under it
                    res_col[q*COL_W + HB_BIT]  = 1'b0;
                end
            end
        end
    end

    // stage C's beat: the colour select after the registered decision
    reg  [PPB*COL_W-1:0] c_data;
    integer              cp;
    always @(*) begin
        for (cp = 0; cp < PPB; cp = cp + 1)
            c_data[cp*COL_W +: COL_W] = c_edge[cp] ? c_ecol[cp*COL_W +: COL_W] : c_col[cp*COL_W +: COL_W];
    end

    // output classification of the beat at stage B (registered into stage C with it)
    wire res_valid = b_v && (b_fix ? contig : !main_z);
    wire res_last  = b_fix ? (b_col == rb_m1) : main_1;
    wire push      = step && c_v;            // stage C's result; k is empty whenever step (out_free)

    // Sequential control
    always @(posedge clk) begin
        if (rst) begin
            st             <= ST_IDLE;
            hold_valid     <= 1'b0;
            pt_open        <= 1'b0;
            a_req          <= 1'b0;
            o_valid        <= 1'b0;
            k_valid        <= 1'b0;
            a_v            <= 1'b0;
            b_v            <= 1'b0;
            c_v            <= 1'b0;
            dbg_passes     <= 16'd0;
            dbg_fixups     <= 16'd0;
        end else begin
            case (st)
            ST_IDLE: begin
                a_v <= 1'b0;
                b_v <= 1'b0;
                c_v <= 1'b0;
                o_valid <= 1'b0;
                k_valid <= 1'b0;
                // pass-through write: open on its address, close on its tlast
                // (a new address in the same cycle as an old tlast opens)
                if (m_tvalid && m_tready && m_tlast)
                    pt_open <= 1'b0;
                if (m_avalid && m_aready && s_arnw)
                    pt_open <= 1'b1;
                if (take_edge) begin
                    st         <= ST_RUN;
                    rb_m1      <= cfg_xres[PPB_LG +: RB_LG] - 1'b1;
                    yres_r     <= {{(RW-XW){1'b0}}, cfg_yres};
                    contig     <= contig_now;
                    xres_l     <= cfg_xres;
                    yres_l     <= cfg_yres;
                    full_rows  <= 1'b0;
                    hb         <= cfg_hblend;
                    aa         <= cfg_aa;
                    mo         <= cfg_mark_off;
                    main_addr  <= s_aaddr;
                    main_beats <= s_abeats;
                    in_left    <= s_abeats[CNT_W-1:0];
                    main_left  <= s_abeats[CNT_W-1:0];
                    fix_left   <= contig_now ? cfg_xres[PPB_LG +: RB_LG+1] : {(RB_LG+1){1'b0}};
                    in_z       <= (s_abeats[CNT_W-1:0] == {CNT_W{1'b0}});
                    main_z     <= (s_abeats[CNT_W-1:0] == {CNT_W{1'b0}});
                    main_1     <= (s_abeats[CNT_W-1:0] == {{(CNT_W-1){1'b0}}, 1'b1});
                    fix_z      <= contig_now ? (cfg_xres[PPB_LG +: RB_LG+1] == {(RB_LG+1){1'b0}}) : 1'b1;
                    col_a      <= {RB_LG{1'b0}};
                    row_a      <= {RW{1'b0}};
                    fix_addr_done  <= 1'b0;
                    fix_data_done  <= 1'b0;
                    main_addr_done <= 1'b0;
                    main_data_done <= 1'b0;
                    a_req      <= 1'b1;
                    a_is_fix   <= contig_now;
                    a_addr     <= contig_now ? hold_fix : s_aaddr;
                    a_beats    <= contig_now ? {{(ADDR_W-XW+PPB_LG){1'b0}}, cfg_xres[XW-1:PPB_LG]}
                                             : s_abeats;
                    dbg_passes <= dbg_passes + 16'd1;
                    if (contig_now) dbg_fixups <= dbg_fixups + 16'd1;
                end
            end

            ST_RUN, ST_DRAIN: begin
                // ---- pipeline -------------------------------------------------
                if (step) begin
                    if (in_phase) begin
                        in_left <= in_left - 1'b1;
                        in_z    <= (in_left == {{(CNT_W-1){1'b0}}, 1'b1});
                    end
                    if (col_a == rb_m1) begin
                        col_a <= {RB_LG{1'b0}};
                        row_a <= row_a + 1'b1;
                    end else begin
                        col_a <= col_a + 1'b1;
                    end
                    if (wr_c && (a_row == yres_r - 1'b1) && (a_col == rb_m1))
                        full_rows <= 1'b1;
                    // stage A
                    a_v    <= 1'b1;
                    a_real <= in_phase;
                    a_col  <= col_a;
                    a_row <= row_a;
                    a_in  <= in_packed;
                    // stage B
                    b_v    <= a_v;
                    b_col  <= a_col;
                    b_fix       <= n_fix;
                    c_real      <= n_real;
                    top_row     <= n_top;
                    bot_row     <= n_bot;
                    down_border <= n_down;
                    b_c    <= cq;
                    b_dt   <= nx_dt;            // BLEND PRECOMPUTE: from the same cq, on the same step
                    b_k    <= nx_k;
                    b_e15  <= nx_e15;
                    b_u    <= uq;
                    b_d    <= a_in;
                    b_left <= b_c[(PPB-1)*PX_K +: PX_N];
                    // stage C (its previous content is pushed by this same step, below)
                    c_v    <= res_valid;
                    c_last <= res_last;
                    c_fix  <= b_fix;
                    c_strb <= res_strb;
                    c_edge <= res_edge;
                    c_col  <= res_col;
                    c_ecol <= res_ecol;
                    if (res_valid) begin
                        if (b_fix) begin
                            fix_left  <= fix_left - 1'b1;
                            fix_z     <= (fix_left == {{RB_LG{1'b0}}, 1'b1});
                        end else begin
                            main_left <= main_left - 1'b1;
                            main_z    <= main_1;
                            main_1    <= (main_left == {{(CNT_W-2){1'b0}}, 2'd2});
                        end
                    end
                end

                // ---- output skid: push = a valid stage-C result, pop = o_take --
                if (o_take) begin
                    if (k_valid) begin                        // (no push: k busy)
                        o_last <= k_last; o_fix <= k_fix; o_data <= k_data; o_strb <= k_strb;
                        k_valid <= 1'b0;
                    end else if (push) begin
                        o_last <= c_last; o_fix <= c_fix; o_data <= c_data; o_strb <= c_strb;
                    end else begin
                        o_valid <= 1'b0;
                    end
                end else if (push) begin
                    if (!o_valid) begin
                        o_valid <= 1'b1;
                        o_last <= c_last; o_fix <= c_fix; o_data <= c_data; o_strb <= c_strb;
                    end else begin
                        k_valid <= 1'b1;
                        k_last <= c_last; k_fix <= c_fix; k_data <= c_data; k_strb <= c_strb;
                    end
                end

                // ---- addresses ----------------------------------------------
                if (a_req && m_aready) begin
                    a_req <= 1'b0;
                    if (a_is_fix) fix_addr_done  <= 1'b1;
                    else          main_addr_done <= 1'b1;
                end
                if (o_take && o_last) begin
                    if (o_fix) fix_data_done  <= 1'b1;
                    else       main_data_done <= 1'b1;
                end
                // the strip's own address goes out once the fix-up row is complete
                if (a_is_fix && !a_req && fix_data_done) begin
                    a_req    <= 1'b1;
                    a_is_fix <= 1'b0;
                    a_addr   <= main_addr;
                    a_beats  <= main_beats;
                end

                if (st == ST_RUN && all_loaded && !c_v)     // and stage C pushed (STAGE C above)
                    st <= ST_DRAIN;
                if (st == ST_DRAIN && main_addr_done && main_data_done) begin
                    st         <= ST_IDLE;
                    // the buffers now hold rows yres-1 / yres-2 of this strip,
                    // provided the commit carried them all
                    hold_valid <= full_rows;
                    hold_next  <= main_addr + strip_bytes;
                    hold_fix   <= main_addr + strip_bytes - row_bytes;
                    hold_xres  <= xres_l;
                    hold_yres  <= yres_l;
                end
            end

            default: st <= ST_IDLE;
            endcase
        end
    end

    // Ports: pass-through while idle, the marked stream while running
    wire idle = (st == ST_IDLE);

    assign s_aready = idle ? (edge_req ? take_edge : (m_aready && pt_addr_ok)) : 1'b0;
    assign m_avalid = idle ? (s_avalid && !edge_req && pt_addr_ok) : a_req;
    assign m_aaddr  = idle ? s_aaddr  : a_addr;
    assign m_abeats = idle ? s_abeats : a_beats;
    assign m_arnw   = idle ? s_arnw   : 1'b1;

    // data only after its own address (ADDRESS BEFORE DATA in the header)
    assign s_tready = idle ? (m_tready && pt_open) : (want_step && out_free && in_phase);
    assign m_tvalid = idle ? (s_tvalid && pt_open) : (o_valid && o_ok);
    assign m_tlast  = idle ? s_tlast  : o_last;
    assign m_tdata  = idle ? s_tdata  : o_data;
    assign m_tstrb  = idle ? s_tstrb  : o_strb;

endmodule

`default_nettype wire
