// Cyclone Console - DS-style polygon walker
// The rules follow melonDS's software renderer (GPU3D_Soft.cpp), GPL-3.0-or-later, by the melonDS team.
// Walks a screen-space polygon (up to 10 vertices) row by row and outputs one fragment per clock, with
// the DS's integer edge, interpolation and coverage rules.
// IN   four vertex RAM banks plus a descriptor: vertex count, facing, W-buffer, rows, width, alpha
// OUT  x, y, z (24 bits), r / g / b, s / t, edge flags, span part (1 left edge, 2 inside, 3 right edge),
//      alpha and the AA coverage of the edge run
// Stages, with FIFOs between them:
//   GEN   polygon setup and edge walking, one edge item per clock
//   EVAL  edge factor (ds_div), then interpolation along the edges
//   SPAN  pairs left and right, works out the span
//   PGEN  one pixel per clock
//   PIPE  span factor (ds_div), then interpolation across the span
// f_cov: X-major { 1, start[9:0], step[9:0] }, Y-major { 0, 5'd0, coverage[4:0], 10'd0 }, inside 0.
module ds_walk #(
    parameter EF_LG = 4,    // edge FIFO 16
    parameter SF_LG = 2,    // span FIFO 4
    parameter OF_LG = 5     // output FIFO 32
) (
    input  wire          clk,
    input  wire          rst,
    // polygon RAM write port: {t16, s16, b8, g8, r8, w16, z24, y8, x9}
    input  wire          vw_en,
    input  wire [1:0]    vw_bank,
    input  wire [3:0]    vw_idx,
    input  wire [112:0]  vw_data,
    // polygon descriptor
    input  wire          pd_valid,
    output wire          pd_ready,
    input  wire [1:0]    pd_bank,
    input  wire [3:0]    pd_n,
    input  wire          pd_facing,
    input  wire          pd_wbuf,
    input  wire [7:0]    pd_alpha,       // per polygon, passed through to f_alpha
    input  wire          pd_degen,
    input  wire [8:0]    pd_y0s,
    input  wire [8:0]    pd_y1s,
    input  wire [9:0]    pd_width,
    output wire [3:0]    bank_free,
    // fragments
    output wire          f_valid,
    input  wire          f_ready,
    output wire [8:0]    f_x,
    output wire [7:0]    f_y,
    output wire [23:0]   f_z,
    output wire [7:0]    f_r,
    output wire [7:0]    f_g,
    output wire [7:0]    f_b,
    output wire [15:0]   f_s,
    output wire [15:0]   f_t,
    output wire [3:0]    f_edge,
    output wire [1:0]    f_part,
    output wire [7:0]    f_alpha,
    output wire [20:0]   f_cov,
    output wire          f_cstart,
    output wire          idle
);
    localparam EF_N = 1 << EF_LG, OF_N = 1 << OF_LG;

    // Vertex RAM, and a reciprocal ROM floor(2^22 / n) for n = 1..512
    reg [112:0] vram [0:63];            // 4 banks x 16 (<= 10 used)
    always @(posedge clk)
        if (vw_en) vram[{ vw_bank, vw_idx }] <= vw_data;

    reg [22:0] rcp [0:511];
    integer ri;
    initial
        for (ri = 0; ri < 512; ri = ri + 1)
            rcp[ri] = 4194304 / (ri + 1);

    // GEN
    localparam [4:0] G_IDLE = 5'd0, G_SCAN = 5'd1, G_DECIDE = 5'd2, G_FLAT0 = 5'd3, G_FLAT1 = 5'd4, G_ADV = 5'd5,
                     G_RD1 = 5'd6, G_PREP = 5'd7, G_P1 = 5'd8, G_P1W = 5'd9, G_P2 = 5'd10, G_P2W = 5'd11,
                     G_P3 = 5'd12, G_P3W = 5'd13, G_P4 = 5'd14, G_P4W = 5'd15, G_P5 = 5'd16, G_LIN = 5'd17,
                     G_EMITL = 5'd18, G_EMITR = 5'd19;
    reg [4:0]  gst;
    reg [1:0]  g_bank;
    reg        g_facing, g_wbuf, g_degen, g_flat, g_busy;
    reg [7:0]  g_alpha;
    reg [3:0]  g_n, g_si, g_vtop, g_vbot;
    reg [8:0]  g_y0s, g_y1s;
    reg [9:0]  g_width;
    reg [7:0]  g_ytop, g_ybot;
    reg [8:0]  g_xbot, g_x0v, g_x1v, g_xnv;
    reg [8:0]  g_y, g_ye;
    reg [3:0]  g_cur [0:1];
    reg [3:0]  g_nxt [0:1];
    reg [7:0]  g_ynx [0:1];              // Y of each side's next vertex
    reg        g_eset [0:1];             // edge set up for this polygon
    reg        g_adv [0:1];              // chain advanced since the last setup
    reg        g_sd;                     // side in ADV / setup

    // Per-side edge state.
    reg [8:0]  e_x0 [0:1];
    reg [8:0]  e_xmin [0:1];
    reg [8:0]  e_xmax [0:1];
    reg        e_neg [0:1];
    reg        e_xmaj [0:1];
    reg        e_lin [0:1];
    reg [27:0] e_inc [0:1];
    reg [31:0] e_dx [0:1];
    reg [7:0]  e_ylen [0:1];
    reg [7:0]  e_xi [0:1];
    reg [31:0] e_num [0:1];
    reg [23:0] e_den [0:1];
    reg [14:0] e_w0n [0:1];
    reg [15:0] e_w0d [0:1];
    reg [14:0] e_w1d [0:1];
    reg [15:0] e_wa [0:1];
    reg [15:0] e_wb [0:1];
    reg [23:0] e_za [0:1];
    reg [23:0] e_zb [0:1];
    reg [7:0]  e_ra [0:1];
    reg [7:0]  e_rb [0:1];
    reg [7:0]  e_ga [0:1];
    reg [7:0]  e_gb [0:1];
    reg [7:0]  e_ba [0:1];
    reg [7:0]  e_bb [0:1];
    reg [15:0] e_sa [0:1];
    reg [15:0] e_sb [0:1];
    reg [15:0] e_ta [0:1];
    reg [15:0] e_tb [0:1];
    reg        e_zc [0:1];
    // AA: X-major coverage constants -- qa = xcov_incr, ra, qb, rb (divmods by xlen), the ROM's 2^22 / xlen
    reg [9:0]  e_cqa [0:1];
    reg [9:0]  e_cra [0:1];
    reg [9:0]  e_cqb [0:1];
    reg [9:0]  e_crb [0:1];
    // e_rx: 2^22 / xlen as ONE 18-bit multiplier operand: xlen <= 16 keeps rx[22:5] (e_rsh 2: product << 5),
    // xlen > 256 halves M instead (e_rsh 1: M[18:1], product << 1), else rx[17:0] as is (e_rsh 0) -- see C4
    reg [17:0] e_rx [0:1];
    reg [1:0]  e_rsh [0:1];
    reg [9:0]  e_xl [0:1];
    reg        e_zinc [0:1];
    reg [23:0] e_zbase [0:1];
    reg [3:0]  e_zsh [0:1];
    reg [32:0] e_zA [0:1];
    reg [41:0] e_zP [0:1];
    // linear edges: DDA per attribute, index side * 6 + a (a: 0 w, 1 r, 2 g, 3 b, 4 s, 5 t)
    reg [16:0] e_dv [0:11];
    reg [16:0] e_dq [0:11];
    reg [7:0]  e_dr [0:11];
    // DDA accumulator stored as its next test value, so the carry is the sign bit.
    reg signed [8:0] e_ds [0:11];
    reg signed [8:0] e_drmy [0:11];
    reg        e_dlt [0:11];

    // vertex read (async)
    reg  [3:0]   g_ra;
    wire [112:0] rv   = vram[{ g_bank, g_ra }];
    wire [8:0]   rv_x = rv[8:0];
    wire [7:0]   rv_y = rv[16:9];
    wire [23:0]  rv_z = rv[40:17];
    wire [15:0]  rv_w = rv[56:41];
    wire [7:0]   rv_r = rv[64:57];
    wire [7:0]   rv_g = rv[72:65];
    wire [7:0]   rv_b = rv[80:73];
    wire [15:0]  rv_s = rv[96:81];
    wire [15:0]  rv_t = rv[112:97];

    reg  [8:0]   t_x0, t_x1;
    reg  [7:0]   t_y0, t_y1;

    // shared multiplier: 33 x 10 bits; operands registered, product registered one clock later
    reg  [32:0]  m_big;
    reg  [9:0]   m_small;
    reg  [42:0]  m_prod;
    always @(posedge clk) m_prod <= m_big * m_small;

    // reciprocal ROM port A
    reg  [8:0]   ra_a;
    reg  [22:0]  rcp_a;
    always @(posedge clk) rcp_a <= rcp[ra_a];

    // GEN's iterative divider (linear-edge DDA setup)
    reg          gd_start;
    reg  [33:0]  gd_num;
    reg  [24:0]  gd_den;
    wire         gd_busy, gd_done;
    wire [33:0]  gd_q;
    wire [24:0]  gd_rm;
    ds_idiv #(.NW(34), .DW(25)) u_gdiv (.clk(clk), .rst(rst), .start(gd_start), .wsel(2'd0), .num(gd_num), .den(gd_den),
                                        .busy(gd_busy), .done(gd_done), .q(gd_q), .rm(gd_rm));

    wire        sd = g_sd;
    // the edge being set up (endpoints in t_x0 / t_y0 / t_x1 / t_y1)
    wire        ts_neg  = t_x1 < t_x0;
    wire [8:0]  ts_xmin = ts_neg ? t_x1 : t_x0;
    wire [8:0]  ts_xmax = ts_neg ? (t_x0 - 9'd1) : ((t_x1 > t_x0) ? (t_x1 - 9'd1) : t_x0);
    wire [9:0]  ts_xlen = { 1'b0, ts_xmax } + 10'd1 - { 1'b0, ts_xmin };
    wire [7:0]  ts_ylen = t_y1 - t_y0;
    wire [8:0]  ts_adx  = ts_neg ? (t_x0 - t_x1) : (t_x1 - t_x0);
    reg  [9:0]  g_xlen;                 // ts_xlen, |x1 - x0|, y - y0 registered in G_P1 (timing)
    reg  [8:0]  g_adx;
    reg  [7:0]  g_dy;
    // |za - zb| from two parallel subtractions, then the shift, one step per clock.
    wire [24:0] ts_dab  = { 1'b0, e_za[sd] } - { 1'b0, e_zb[sd] };
    wire [23:0] ts_dba  = e_zb[sd] - e_za[sd];
    wire        ts_zinc = ts_dab[24];
    wire [23:0] ts_zdis = ts_zinc ? ts_dba : ts_dab[23:0];
    reg  [23:0] g_zdis;
    reg  [3:0]  g_zsh;
    reg  [9:0]  g_zdn;
    reg  [3:0]  ts_zsh;
    integer zi;
    always @*
    begin
        ts_zsh = 4'd0;
        for (zi = 10; zi < 24; zi = zi + 1)
            if (g_zdis[zi]) ts_zsh = zi[3:0] - 4'd9;
    end
    // inc from |x1 - x0| * floor(2^18 / ylen) (m_prod in G_P3)
    wire        g_eqlen = ({ 2'd0, e_ylen[sd] } == g_xlen) && (g_xlen != 10'd1);
    wire        g_ylz   = (e_ylen[sd] == 8'd0);
    wire [27:0] g_incn  = g_ylz ? 28'd0 : (g_eqlen ? 28'h40000 : m_prod[27:0]);
    // Compares done as bit tests, for timing.
    wire        g_ige   = !g_ylz && (g_eqlen || (|m_prod[27:18]));
    wire        g_igt   = !g_ylz && !g_eqlen && ((|m_prod[27:19]) || (m_prod[18] && (|m_prod[17:0])));
    wire        g_ion   = g_ige && (sd ^ e_neg[sd]);
    // dx start per side (Slope::Setup), from e_inc / e_xmaj registered in G_P3
    wire [31:0] g_dx0   = sd ? (e_xmaj[sd] ? (e_neg[sd] ? 32'h60000 : ({ 4'd0, e_inc[sd] } - 32'h20000))
                                           : ((e_inc[sd] != 28'd0) ? (e_neg[sd] ? 32'h40000 : 32'd0) : 32'd0))
                             : (e_xmaj[sd] ? (e_neg[sd] ? ({ 4'd0, e_inc[sd] } + 32'h20000) : 32'h20000)
                                           : ((e_inc[sd] != 28'd0) ? (e_neg[sd] ? 32'h40000 : 32'd0) : 32'd0));
    // AA coverage setup for X-major edges: two quotients per edge from the reciprocal ROM, each with one
    // correction step, so they are exact. Shares the edge setup's multiplier.
    wire         g_rxlo = (g_xlen <= 10'd16);
    wire [17:0]  g_rx18 = g_rxlo ? rcp_a[22:5] : rcp_a[17:0];
    wire [25:0]  g_cp   = e_ylen[sd] * g_rx18;
    reg  [30:0]  c_P;
    reg  [9:0]   c_ea, c_eb;
    reg  [10:0]  c_ra0, c_rb0;
    wire [39:0]  c_P511 = { c_P, 9'd0 } - { 9'd0, c_P };
    wire [19:0]  c_rad  = { 2'd0, e_ylen[g_sd], 10'd0 } - m_prod[19:0];                          // in G_LIN 7
    wire [19:0]  c_rbd  = { 3'd0, e_ylen[g_sd], 9'd0 } - { 12'd0, e_ylen[g_sd] } - m_prod[39:20];
    wire         c_cora = (c_ra0 >= { 1'b0, g_xlen });
    wire         c_corb = (c_rb0 >= { 1'b0, g_xlen });
    wire [10:0]  c_rac  = c_ra0 - { 1'b0, g_xlen };
    wire [10:0]  c_rbc  = c_rb0 - { 1'b0, g_xlen };

    // chain successor of vertex v on side s (left: +1 when facing; right: -1 when facing)
    function [3:0] succ; input s; input [3:0] v; input facing; input [3:0] n;
        succ = (s ^ !facing) ? ((v == 4'd0) ? n - 4'd1 : v - 4'd1) : ((v == n - 4'd1) ? 4'd0 : v + 4'd1);
    endfunction
    wire        g_needadv0 = !g_flat && (g_y >= { 1'b0, g_ynx[0] }) && (g_cur[0] != g_vbot);
    wire        g_needadv1 = !g_flat && (g_y >= { 1'b0, g_ynx[1] }) && (g_cur[1] != g_vbot);

    // linear-edge DDA setup: attribute g_la of side sd
    reg  [2:0]  g_la;
    reg  [3:0]  g_lph;
    function [16:0] attA; input [15:0] w; input [7:0] r, g, b; input [15:0] s, t; input [2:0] a;
        case (a)
        3'd0: attA = { 1'b0, w };
        3'd1: attA = { 9'd0, r };
        3'd2: attA = { 9'd0, g };
        3'd3: attA = { 9'd0, b };
        3'd4: attA = { s[15], s };
        default: attA = { t[15], t };
        endcase
    endfunction
    // Registered attribute mux.
    reg  [16:0] la_a, la_b, la_lo;
    reg         la_ltr;
    reg  [7:0]  la_dr;
    reg  signed [8:0] la_drmy;
    always @(posedge clk)
    begin
        la_a <= attA(e_wa[sd], e_ra[sd], e_ga[sd], e_ba[sd], e_sa[sd], e_ta[sd], g_la);
        la_b <= attA(e_wb[sd], e_rb[sd], e_gb[sd], e_bb[sd], e_sb[sd], e_tb[sd], g_la);
    end
    wire        la_lt = $signed(la_a) < $signed(la_b);
    wire [16:0] la_D  = la_lt ? (la_b - la_a) : (la_a - la_b);
    wire [3:0]  la_ix = { 3'd0, sd } * 4'd6 + { 1'b0, g_la };

    // XVal and the unswapped part length (Slope::EdgeParams)
    function [8:0] xval; input [8:0] x0, xmin, xmax; input neg; input [31:0] dx;
        reg signed [13:0] r;
        begin
            r = neg ? ($signed({ 5'd0, x0 }) - $signed({ 2'd0, dx[29:18] })) : ($signed({ 5'd0, x0 }) + $signed({ 2'd0, dx[29:18] }));
            if (r < $signed({ 5'd0, xmin })) xval = xmin;
            else if (r > $signed({ 5'd0, xmax })) xval = xmax;
            else xval = r[8:0];
        end
    endfunction
    function [9:0] elen; input xmaj, side, neg; input [31:0] dx; input [27:0] inc;
        reg [31:0] a, b;
        begin
            if (!xmaj) elen = 10'd1;
            else
            begin
                if (side ^ neg) begin a = dx; b = dx - { 4'd0, inc }; end
                else begin a = dx + { 4'd0, inc }; b = dx; end
                elen = a[27:18] - b[27:18];
            end
        end
    endfunction

    // ---- edge item -> EVAL ----
    // {alpha, side, y, yedge, wbuf, width, x, inc0, len, ylen0, wa, wb, za, zb, ra, rb, ga, gb, ba, bb, sa, sb, ta, tb}
    localparam EPW = 8 + 1 + 8 + 4 + 1 + 10 + 9 + 1 + 10 + 1 + 32 + 48 + 48 + 64;   // 245
    function [EPW-1:0] g_item; input s;
        reg [3:0] ye; reg [23:0] zl, za, zb; reg li;
        reg [15:0] wa, wb, sa, sb, ta, tb; reg [7:0] ra, rb, ga, gb, ba, bb;
        begin
            ye = (g_y[7:0] == g_ytop) ? 4'd4 : ((g_y[7:0] == g_ybot - 8'd1) ? 4'd8 : 4'd0);
            // valz: xdiff 0 or z0 == z1 -> z0 (vertex cur's z); else base + (((disp * factor * xrecip) >> 22) << shift)
            zl = e_zc[s] ? e_za[s] : (e_zbase[s] + (e_zP[s][41:22] << e_zsh[s]));
            li = e_lin[s] && (e_ylen[s] != 8'd0);
            wa = li ? e_dv[s*6+0][15:0] : e_wa[s];  wb = li ? e_dv[s*6+0][15:0] : e_wb[s];
            ra = li ? e_dv[s*6+1][7:0]  : e_ra[s];  rb = li ? e_dv[s*6+1][7:0]  : e_rb[s];
            ga = li ? e_dv[s*6+2][7:0]  : e_ga[s];  gb = li ? e_dv[s*6+2][7:0]  : e_gb[s];
            ba = li ? e_dv[s*6+3][7:0]  : e_ba[s];  bb = li ? e_dv[s*6+3][7:0]  : e_bb[s];
            sa = li ? e_dv[s*6+4][15:0] : e_sa[s];  sb = li ? e_dv[s*6+4][15:0] : e_sb[s];
            ta = li ? e_dv[s*6+5][15:0] : e_ta[s];  tb = li ? e_dv[s*6+5][15:0] : e_tb[s];
            za = g_wbuf ? e_za[s] : zl;             zb = g_wbuf ? e_zb[s] : zl;
            g_item = { g_alpha, s, g_y[7:0], ye, g_wbuf, g_width, xval(e_x0[s], e_xmin[s], e_xmax[s], e_neg[s], e_dx[s]),
                       (e_inc[s] == 28'd0), elen(e_xmaj[s], s, e_neg[s], e_dx[s], e_inc[s]), (e_ylen[s] == 8'd0),
                       wa, wb, za, zb, ra, rb, ga, gb, ba, bb, sa, sb, ta, tb };
        end
    endfunction

    reg              ev_valid;
    reg  [31:0]      ev_num;
    reg  [23:0]      ev_den;
    reg  [EPW-1:0]   ev_pay;
    reg  [EF_LG:0]   ev_cnt;            // items in EVAL + edge FIFO
    wire             ef_pop;
    reg              ev_can;            // ev_cnt < EF_N, registered
    wire             ev_issue = ((gst == G_EMITL) && (g_y < g_ye) && !g_needadv0 && !g_needadv1 && ev_can)
                             || ((gst == G_EMITR) && ev_can);

    assign pd_ready  = (gst == G_IDLE);
    assign bank_free = { !(g_busy && (g_bank == 2'd3)), !(g_busy && (g_bank == 2'd2)),
                         !(g_busy && (g_bank == 2'd1)), !(g_busy && (g_bank == 2'd0)) };

    wire [EF_LG:0]   ev_cnt_n = ev_cnt + { {EF_LG{1'b0}}, ev_issue } - { {EF_LG{1'b0}}, ef_pop };
    integer gi, gj;
    always @(posedge clk)
    begin
        ev_valid <= 1'b0;
        gd_start <= 1'b0;
        if (rst)
        begin
            gst    <= G_IDLE;
            g_busy <= 1'b0;
            ev_cnt <= {(EF_LG+1){1'b0}};
            ev_can <= 1'b1;
        end
        else
        begin
            ev_cnt <= ev_cnt_n;
            ev_can <= (ev_cnt_n < EF_N[EF_LG:0]);
            case (gst)
            G_IDLE:
                if (pd_valid)
                begin
                    g_bank <= pd_bank; g_n <= pd_n; g_facing <= pd_facing; g_wbuf <= pd_wbuf; g_degen <= pd_degen;
                    g_alpha <= pd_alpha;
                    g_y0s <= pd_y0s; g_y1s <= pd_y1s; g_width <= pd_width;
                    g_busy <= 1'b1;
                    g_si <= 4'd0; g_ra <= 4'd0;
                    g_ytop <= 8'd192; g_vtop <= 4'd0; g_ybot <= 8'd0; g_vbot <= 4'd0; g_xbot <= 9'd0;
                    gst <= G_SCAN;
                end
            G_SCAN:   // SubmitPolygon's bounds: first minimum y; maximum y, ties to the LARGER x
            begin
                if (rv_y < g_ytop) begin g_ytop <= rv_y; g_vtop <= g_si; end
                if ((rv_y > g_ybot) || ((rv_y == g_ybot) && (rv_x > g_xbot)))
                begin
                    g_ybot <= rv_y; g_vbot <= g_si; g_xbot <= rv_x;
                end
                if (g_si == 4'd0) g_x0v <= rv_x;
                if (g_si == 4'd1) g_x1v <= rv_x;
                if (g_si == g_n - 4'd1) begin g_xnv <= rv_x; gst <= G_DECIDE; end
                g_si <= g_si + 4'd1;
                g_ra <= g_si + 4'd1;
            end
            G_DECIDE:
            begin
                g_eset[0] <= 1'b0; g_eset[1] <= 1'b0; g_adv[0] <= 1'b0; g_adv[1] <= 1'b0;
                g_sd <= 1'b0;
                if (g_degen || (g_ybot > 8'd192))
                begin
                    g_busy <= 1'b0; gst <= G_IDLE;
                end
                else if (g_ybot == g_ytop)
                begin   // flat: dummy edges at the smallest / largest x of vertices 0, 1, n-1
                    g_flat <= 1'b1;
                    if (({ 1'b0, g_ytop } < g_y0s) || ({ 1'b0, g_ytop } >= g_y1s))
                    begin
                        g_busy <= 1'b0; gst <= G_IDLE;
                    end
                    else
                    begin
                        g_y  <= { 1'b0, g_ytop };
                        g_ye <= { 1'b0, g_ytop } + 9'd1;
                        g_cur[0] <= (g_xnv < ((g_x1v < g_x0v) ? g_x1v : g_x0v)) ? (g_n - 4'd1) : ((g_x1v < g_x0v) ? 4'd1 : 4'd0);
                        g_cur[1] <= (g_xnv > ((g_x1v > g_x0v) ? g_x1v : g_x0v)) ? (g_n - 4'd1) : ((g_x1v > g_x0v) ? 4'd1 : 4'd0);
                        gst <= G_FLAT0;
                    end
                end
                else
                begin
                    g_flat <= 1'b0;
                    g_y  <= ({ 1'b0, g_ytop } > g_y0s) ? { 1'b0, g_ytop } : g_y0s;
                    g_ye <= ({ 1'b0, g_ybot } < g_y1s) ? { 1'b0, g_ybot } : g_y1s;
                    g_cur[0] <= g_vtop; g_cur[1] <= g_vtop;
                    g_nxt[0] <= succ(1'b0, g_vtop, g_facing, g_n);
                    g_nxt[1] <= succ(1'b1, g_vtop, g_facing, g_n);
                    g_ra <= succ(1'b0, g_vtop, g_facing, g_n);
                    if ((({ 1'b0, g_ytop } > g_y0s) ? { 1'b0, g_ytop } : g_y0s) >= (({ 1'b0, g_ybot } < g_y1s) ? { 1'b0, g_ybot } : g_y1s))
                    begin
                        g_busy <= 1'b0; gst <= G_IDLE;
                    end
                    else
                        gst <= G_ADV;
                end
            end
            G_FLAT0:
            begin
                g_ra <= g_cur[sd];
                gst  <= G_FLAT1;
            end
            G_FLAT1:  // Slope::SetupDummy: x0 = xmin = xmax, inc 0, Interp xdiff 0 (values = this vertex's)
            begin
                e_x0[sd] <= rv_x; e_xmin[sd] <= rv_x; e_xmax[sd] <= rv_x; e_neg[sd] <= 1'b0; e_xmaj[sd] <= 1'b0;
                e_inc[sd] <= 28'd0; e_dx[sd] <= 32'd0; e_ylen[sd] <= 8'd0; e_xi[sd] <= 8'd0; e_lin[sd] <= 1'b0;
                e_num[sd] <= 32'd0; e_den[sd] <= 24'd0; e_w0n[sd] <= 15'd0; e_w0d[sd] <= 16'd0; e_w1d[sd] <= 15'd0;
                e_wa[sd] <= rv_w; e_wb[sd] <= rv_w; e_za[sd] <= rv_z; e_zb[sd] <= rv_z;
                e_ra[sd] <= rv_r; e_rb[sd] <= rv_r; e_ga[sd] <= rv_g; e_gb[sd] <= rv_g; e_ba[sd] <= rv_b; e_bb[sd] <= rv_b;
                e_sa[sd] <= rv_s; e_sb[sd] <= rv_s; e_ta[sd] <= rv_t; e_tb[sd] <= rv_t;
                e_zc[sd] <= 1'b1; e_zbase[sd] <= rv_z; e_zinc[sd] <= 1'b1; e_zsh[sd] <= 4'd0;
                e_zA[sd] <= 33'd0; e_zP[sd] <= 42'd0;
                if (sd == 1'b0) begin g_sd <= 1'b1; gst <= G_FLAT0; end
                else gst <= G_EMITL;
            end
            G_ADV:    // rv = vertex g_nxt[sd]: advance the chain, or set the edge up, or go on
            begin
                if ((g_y >= { 1'b0, rv_y }) && (g_cur[sd] != g_vbot))
                begin
                    g_cur[sd] <= g_nxt[sd];
                    g_nxt[sd] <= succ(sd, g_nxt[sd], g_facing, g_n);
                    g_ra      <= succ(sd, g_nxt[sd], g_facing, g_n);
                    g_adv[sd] <= 1'b1;
                end
                else
                begin
                    g_ynx[sd] <= rv_y;
                    if (!g_eset[sd] || g_adv[sd])
                    begin
                        g_ra <= g_cur[sd];
                        gst  <= G_RD1;
                    end
                    else if (sd == 1'b0)
                    begin
                        g_sd <= 1'b1; g_ra <= g_nxt[1];
                    end
                    else
                        gst <= G_EMITL;
                end
            end
            G_RD1:    // rv = vertex cur: the edge's first endpoint
            begin
                t_x0 <= rv_x; t_y0 <= rv_y; e_x0[sd] <= rv_x;
                e_wa[sd] <= rv_w; e_za[sd] <= rv_z; e_ra[sd] <= rv_r; e_ga[sd] <= rv_g; e_ba[sd] <= rv_b;
                e_sa[sd] <= rv_s; e_ta[sd] <= rv_t;
                g_ra <= g_nxt[sd];
                gst  <= G_PREP;
            end
            G_PREP:   // rv = vertex next: the second endpoint
            begin
                t_x1 <= rv_x; t_y1 <= rv_y;
                e_wb[sd] <= rv_w; e_zb[sd] <= rv_z; e_rb[sd] <= rv_r; e_gb[sd] <= rv_g; e_bb[sd] <= rv_b;
                e_sb[sd] <= rv_s; e_tb[sd] <= rv_t;
                gst  <= G_P1;
            end
            G_P1:     // geometry; Interpolator<1> constants; ROM read of 2^22 / ylen
            begin
                e_neg[sd] <= ts_neg; e_xmin[sd] <= ts_xmin; e_xmax[sd] <= ts_xmax; e_ylen[sd] <= ts_ylen;
                e_zc[sd]  <= (ts_ylen == 8'd0) || (e_za[sd] == e_zb[sd]);
                e_zinc[sd] <= ts_zinc;
                e_zbase[sd] <= ts_zinc ? e_za[sd] : e_zb[sd];
                g_zdis <= ts_zdis;
                e_lin[sd] <= (e_wa[sd] == e_wb[sd]) && ((e_wa[sd] & 16'h007E) == 16'd0);
                e_w0n[sd] <= e_wa[sd][15:1];
                e_w0d[sd] <= ({ 1'b0, e_wa[sd] } + { 16'd0, (e_wa[sd][0] & !e_wb[sd][0]) }) >> 1;
                e_w1d[sd] <= e_wb[sd][15:1];
                ra_a <= (ts_ylen == 8'd0) ? 9'd0 : ({ 1'b0, ts_ylen } - 9'd1);
                g_xlen <= ts_xlen; g_adx <= ts_adx; g_dy <= g_y[7:0] - t_y0;
                gst  <= G_P1W;
            end
            G_P1W:    // ROM output registered at the end of this clock; Z shift
            begin
                e_zsh[sd] <= ts_zsh;
                g_zsh <= ts_zsh;
                gst <= G_P2;
            end
            G_P2:     // issue |x1 - x0| * floor(2^18 / ylen)
            begin
                g_zdn <= g_zdis >> g_zsh;
                m_big   <= { 14'd0, (e_ylen[sd] == 8'd0) ? 19'd0 : rcp_a[22:4] };
                m_small <= { 1'b0, g_adx };
                ra_a    <= g_xlen[8:0] - 9'd1;         // AA: 2^22 / xlen (xlen 1..512 -> 0..511)
                gst <= G_P2W;
            end
            G_P2W:    // issue dispn * floor(2^22 / ylen) (Z-linear step)
            begin
                m_big   <= { 10'd0, (e_ylen[sd] == 8'd0) ? 23'd0 : rcp_a };
                m_small <= g_zdn;
                gst <= G_P3;
            end
            G_P3:     // inc, XMajor, xi = y - y0 + io; issue (y - y0) * inc
            begin
                e_inc[sd]  <= g_incn;
                e_xmaj[sd] <= g_igt;
                e_xi[sd]   <= g_dy + { 7'd0, g_ion };
                m_big   <= { 5'd0, g_incn };
                m_small <= { 2'd0, g_dy };
                c_P      <= g_rxlo ? { g_cp, 5'd0 } : { 5'd0, g_cp };   // AA: ylen * 2^22 / xlen
                e_rx[sd]  <= g_rx18;
                e_rsh[sd] <= g_rxlo ? 2'd2 : ((g_xlen > 10'd256) ? 2'd1 : 2'd0);
                e_xl[sd] <= g_xlen;
                gst <= G_P3W;
            end
            G_P3W:    // zA; issue xi * w0n
            begin
                e_zA[sd] <= m_prod[32:0];
                m_big   <= { 18'd0, e_w0n[sd] };
                m_small <= { 2'd0, e_xi[sd] };
                c_ea <= c_P[21:12];                    // AA: (ylen << 10) * R >> 22
                c_eb <= c_P511[31:22];                 // AA: 511 ylen * R >> 22
                gst <= G_P4;
            end
            G_P4:     // dx = start + (y - y0) * inc; issue xi * w0d
            begin
                e_dx[sd] <= g_dx0 + m_prod[31:0];
                m_big   <= { 17'd0, e_w0d[sd] };
                m_small <= { 2'd0, e_xi[sd] };
                gst <= G_P4W;
            end
            G_P4W:    // num = (xi * w0n) << 9; issue (ylen - xi) * w1d
            begin
                e_num[sd] <= { m_prod[22:0], 9'd0 };
                m_big   <= { 18'd0, e_w1d[sd] };
                m_small <= { 2'd0, e_ylen[sd] - e_xi[sd] };
                gst <= G_P5;
            end
            G_P5:     // den = xi * w0d (+ below); issue zA * factor0
            begin
                e_den[sd] <= m_prod[23:0];
                m_big   <= e_zA[sd];
                m_small <= { 2'd0, e_zinc[sd] ? e_xi[sd] : (e_ylen[sd] - e_xi[sd]) };
                g_lph <= 4'd0;
                gst <= G_LIN;
            end
            G_LIN:
            begin
                case (g_lph)
                4'd0:   // den += (ylen - xi) * w1d; AA: issue xlen * {qb', 10'd0, qa'} (zA * factor0 stays in m_prod for 1)
                begin
                    e_den[sd] <= e_den[sd] + m_prod[23:0];
                    m_big   <= { 3'd0, c_eb, 10'd0, c_ea };
                    m_small <= g_xlen;
                    g_lph <= 4'd1;
                end
                4'd1:   // zP = zA * factor0
                begin
                    e_zP[sd] <= m_prod[41:0];
                    g_la <= 3'd0;
                    g_lph <= 4'd7;
                end
                4'd7:   // AA: ra', rb' from qa' xlen, qb' xlen (m_prod)
                begin
                    c_ra0 <= c_rad[10:0];
                    c_rb0 <= c_rbd[10:0];
                    g_lph <= 4'd8;
                end
                4'd8:   // AA: one correction each; linear edge -> DDA setup
                begin
                    e_cqa[sd] <= c_cora ? (c_ea + 10'd1) : c_ea;
                    e_cra[sd] <= c_cora ? c_rac[9:0] : c_ra0[9:0];
                    e_cqb[sd] <= c_corb ? (c_eb + 10'd1) : c_eb;
                    e_crb[sd] <= c_corb ? c_rbc[9:0] : c_rb0[9:0];
                    g_lph <= (e_lin[sd] && (e_ylen[sd] != 8'd0)) ? 4'd6 : 4'd5;
                end
                4'd6:   // wait for the registered attribute mux (la_a, la_b)
                    g_lph <= 4'd2;
                4'd2:   // attribute g_la: step q, r = D divmod ylen; issue D * k0
                begin
                    la_lo <= la_lt ? la_a : la_b;
                    la_ltr <= la_lt;
                    e_dlt[la_ix] <= la_lt;
                    m_big   <= { 16'd0, la_D };
                    m_small <= { 2'd0, la_lt ? e_xi[sd] : (e_ylen[sd] - e_xi[sd]) };
                    gd_num  <= { 17'd0, la_D };
                    gd_den  <= { 17'd0, e_ylen[sd] };
                    gd_start <= 1'b1;
                    g_lph <= 4'd3;
                end
                4'd3:
                    if (gd_done)
                    begin
                        e_dq[la_ix] <= gd_q[16:0];
                        e_dr[la_ix] <= gd_rm[7:0];
                        la_dr <= gd_rm[7:0];
                        la_drmy <= $signed({ 1'b0, gd_rm[7:0] }) - $signed({ 1'b0, e_ylen[sd] });
                        e_drmy[la_ix] <= $signed({ 1'b0, gd_rm[7:0] }) - $signed({ 1'b0, e_ylen[sd] });
                        gd_num  <= { 9'd0, m_prod[24:0] };   // D * k0 (operands held since 3'd2)
                        gd_den  <= { 17'd0, e_ylen[sd] };
                        gd_start <= 1'b1;
                        g_lph <= 4'd4;
                    end
                4'd4:   // start value and accumulator
                    if (gd_done)
                    begin
                        e_dv[la_ix]  <= la_lo + gd_q[16:0];
                        e_ds[la_ix]  <= la_ltr ? ($signed({ 1'b0, gd_rm[7:0] }) + la_drmy)
                                                : ($signed({ 1'b0, gd_rm[7:0] }) - $signed({ 1'b0, la_dr }));
                        if (g_la == 3'd5) g_lph <= 4'd5;
                        else begin g_la <= g_la + 3'd1; g_lph <= 4'd6; end
                    end
                default:   // setup done: the other side, or emit
                begin
                    g_eset[sd] <= 1'b1;
                    g_adv[sd]  <= 1'b0;
                    if (sd == 1'b0)
                    begin
                        g_sd <= 1'b1; g_ra <= g_nxt[1]; gst <= G_ADV;
                    end
                    else
                        gst <= G_EMITL;
                end
                endcase
            end
            G_EMITL:  // row start: done? chain advance needed? else the left item
            begin
                if (g_y >= g_ye)
                begin
                    g_busy <= 1'b0; gst <= G_IDLE;
                end
                else if (g_needadv0 || g_needadv1)
                begin
                    g_sd <= 1'b0; g_ra <= g_nxt[0]; gst <= G_ADV;
                end
                else if (ev_can)
                begin
                    ev_valid <= 1'b1;
                    ev_num   <= e_num[0];
                    ev_den   <= e_den[0];
                    ev_pay   <= g_item(1'b0);
                    gst <= G_EMITR;
                end
            end
            G_EMITR:  // the right item, then step both edges (Slope::Step, Interpolator::SetX(y + 1), DDA)
                if (ev_can)
                begin
                    ev_valid <= 1'b1;
                    ev_num   <= e_num[1];
                    ev_den   <= e_den[1];
                    ev_pay   <= g_item(1'b1);
                    for (gi = 0; gi < 2; gi = gi + 1)
                    begin
                        e_dx[gi]  <= e_dx[gi] + { 4'd0, e_inc[gi] };
                        e_xi[gi]  <= e_xi[gi] + 8'd1;
                        e_num[gi] <= e_num[gi] + { 8'd0, e_w0n[gi], 9'd0 };
                        e_den[gi] <= e_den[gi] + { 8'd0, e_w0d[gi] } - { 9'd0, e_w1d[gi] };
                        e_zP[gi]  <= e_zinc[gi] ? (e_zP[gi] + { 9'd0, e_zA[gi] }) : (e_zP[gi] - { 9'd0, e_zA[gi] });
                        for (gj = 0; gj < 6; gj = gj + 1)
                            if (e_dlt[gi*6+gj])
                            begin   // acc + r >= ylen <=> ds >= 0: acc + r - ylen, v + q + 1; else acc + r, v + q
                                if (!e_ds[gi*6+gj][8])
                                begin
                                    e_ds[gi*6+gj] <= e_ds[gi*6+gj] + e_drmy[gi*6+gj];
                                    e_dv[gi*6+gj] <= e_dv[gi*6+gj] + e_dq[gi*6+gj] + 17'd1;
                                end
                                else
                                begin
                                    e_ds[gi*6+gj] <= e_ds[gi*6+gj] + $signed({ 1'b0, e_dr[gi*6+gj] });
                                    e_dv[gi*6+gj] <= e_dv[gi*6+gj] + e_dq[gi*6+gj];
                                end
                            end
                            else if (e_ds[gi*6+gj][8])
                            begin   // acc < r <=> ds < 0: acc + ylen - r, v - q - 1; else acc - r, v - q
                                e_ds[gi*6+gj] <= e_ds[gi*6+gj] - e_drmy[gi*6+gj];
                                e_dv[gi*6+gj] <= e_dv[gi*6+gj] - e_dq[gi*6+gj] - 17'd1;
                            end
                            else
                            begin
                                e_ds[gi*6+gj] <= e_ds[gi*6+gj] - $signed({ 1'b0, e_dr[gi*6+gj] });
                                e_dv[gi*6+gj] <= e_dv[gi*6+gj] - e_dq[gi*6+gj];
                            end
                    end
                    g_y <= g_y + 9'd1;
                    gst <= G_EMITL;
                end
            default:
                gst <= G_IDLE;
            endcase
        end
    end

    // AA coverage per edge item: six stages next to EVAL, into a FIFO popped with the edge FIFO.
    //   start = startx * qa + qb + (startx * ra + rb) / xlen, with the division done by ROM + correction
    wire        cv_s = (gst == G_EMITR);       // the side being issued (G_EMITL: left)
    reg         cv0_v, cv0_xm, cv0_side, cv0_neg, cv0_inc0;
    reg [31:0]  cv0_dx;
    reg [17:0]  cv0_inch;
    reg [9:0]   cv0_len, cv0_xl, cv0_qa, cv0_ra, cv0_qb, cv0_rb;
    reg [17:0]  cv0_rx;
    reg [1:0]   cv0_rsh;
    always @(posedge clk)
    begin
        cv0_v <= !rst && ev_issue;
        if (ev_issue)
        begin
            cv0_xm <= e_xmaj[cv_s]; cv0_side <= cv_s; cv0_neg <= e_neg[cv_s]; cv0_inc0 <= (e_inc[cv_s] == 28'd0);
            cv0_dx <= e_dx[cv_s]; cv0_inch <= e_inc[cv_s][27:10];
            cv0_len <= elen(e_xmaj[cv_s], cv_s, e_neg[cv_s], e_dx[cv_s], e_inc[cv_s]);
            cv0_xl <= e_xl[cv_s]; cv0_qa <= e_cqa[cv_s]; cv0_ra <= e_cra[cv_s]; cv0_qb <= e_cqb[cv_s];
            cv0_rb <= e_crb[cv_s];
            cv0_rx <= e_rx[cv_s]; cv0_rsh <= e_rsh[cv_s];
        end
    end
    // C1: startx = dx >> 18; neg -> xlen - startx; right side -> startx - len + 1. Y-major: ((dx >> 9) + (inc >> 10)) >> 4,
    // 31 when its >> 5 differs from dx >> 18
    wire [11:0] c1_dxi = cv0_dx[29:18];
    wire [11:0] c1_sx0 = cv0_neg ? ({ 2'd0, cv0_xl } - c1_dxi) : c1_dxi;
    wire [11:0] c1_sx  = cv0_side ? (c1_sx0 - { 2'd0, cv0_len } + 12'd1) : c1_sx0;
    wire [23:0] c1_ys  = { 1'b0, cv0_dx[31:9] } + { 6'd0, cv0_inch };
    wire [4:0]  c1_y5  = (c1_ys[23:9] != { 1'b0, cv0_dx[31:18] }) ? 5'd31 : c1_ys[8:4];
    reg         cv1_v, cv1_xm, cv1_side, cv1_neg, cv1_inc0;
    reg [9:0]   cv1_sx, cv1_xl, cv1_qa, cv1_ra, cv1_qb, cv1_rb;
    reg [4:0]   cv1_y5;
    reg [17:0]  cv1_rx;
    reg [1:0]   cv1_rsh;
    reg         cv2_v, cv2_xm, cv2_side, cv2_neg, cv2_inc0;
    reg [19:0]  cv2_m1;
    reg [9:0]   cv2_m2, cv2_xl, cv2_qa, cv2_qb, cv2_rb;
    reg [4:0]   cv2_y5;
    reg [17:0]  cv2_rx;
    reg [1:0]   cv2_rsh;
    reg         cv3_v, cv3_xm, cv3_side, cv3_neg, cv3_inc0;
    reg [19:0]  cv3_M;
    reg [9:0]   cv3_base, cv3_xl, cv3_qa;
    reg [4:0]   cv3_y5;
    reg [17:0]  cv3_rx;
    reg [1:0]   cv3_rsh;
    reg         cv4_v, cv4_xm, cv4_side, cv4_neg, cv4_inc0;
    reg [19:0]  cv4_M;
    reg [10:0]  cv4_e0;
    reg [9:0]   cv4_base, cv4_xl, cv4_qa;
    reg [4:0]   cv4_y5;
    reg         cv5_v, cv5_xm, cv5_side, cv5_neg, cv5_inc0;
    reg [19:0]  cv5_M;
    reg [21:0]  cv5_chk;
    reg [10:0]  cv5_e0;
    reg [9:0]   cv5_base, cv5_qa;
    reg [4:0]   cv5_y5;
    reg         cv6_v;
    reg [28:0]  cv6_rec;
    wire [19:0] c2_m1 = cv1_sx * cv1_ra;
    wire [19:0] c2_m2 = cv1_sx * cv1_qa;
    wire [17:0] c4_Ms = cv3_rsh[0] ? cv3_M[18:1] : cv3_M[17:0];     // M < 2^19; < 2^18 unless xlen > 256
    wire [35:0] c4_P  = c4_Ms * cv3_rx;
    wire [10:0] c4_e0 = cv3_rsh[1] ? c4_P[27:17] : (cv3_rsh[0] ? c4_P[31:21] : c4_P[32:22]);
    wire [21:0] c5_p  = ({ 11'd0, cv4_e0 } + 22'd1) * { 12'd0, cv4_xl };
    wire [10:0] c6_e  = cv5_e0 + { 10'd0, (cv5_chk <= { 2'd0, cv5_M }) };
    always @(posedge clk)
    begin
        cv1_v <= !rst && cv0_v;  cv2_v <= !rst && cv1_v;  cv3_v <= !rst && cv2_v;
        cv4_v <= !rst && cv3_v;  cv5_v <= !rst && cv4_v;  cv6_v <= !rst && cv5_v;
        cv1_xm <= cv0_xm; cv1_side <= cv0_side; cv1_neg <= cv0_neg; cv1_inc0 <= cv0_inc0;
        cv1_sx <= c1_sx[9:0]; cv1_y5 <= c1_y5; cv1_xl <= cv0_xl; cv1_qa <= cv0_qa; cv1_ra <= cv0_ra; cv1_qb <= cv0_qb;
        cv1_rb <= cv0_rb; cv1_rx <= cv0_rx; cv1_rsh <= cv0_rsh;
        cv2_xm <= cv1_xm; cv2_side <= cv1_side; cv2_neg <= cv1_neg; cv2_inc0 <= cv1_inc0;
        cv2_m1 <= c2_m1; cv2_m2 <= c2_m2[9:0]; cv2_y5 <= cv1_y5; cv2_xl <= cv1_xl; cv2_qa <= cv1_qa; cv2_qb <= cv1_qb;
        cv2_rb <= cv1_rb; cv2_rx <= cv1_rx; cv2_rsh <= cv1_rsh;
        cv3_xm <= cv2_xm; cv3_side <= cv2_side; cv3_neg <= cv2_neg; cv3_inc0 <= cv2_inc0;
        cv3_M <= cv2_m1 + { 10'd0, cv2_rb }; cv3_base <= cv2_m2 + cv2_qb; cv3_y5 <= cv2_y5; cv3_xl <= cv2_xl;
        cv3_qa <= cv2_qa; cv3_rx <= cv2_rx; cv3_rsh <= cv2_rsh;
        cv4_xm <= cv3_xm; cv4_side <= cv3_side; cv4_neg <= cv3_neg; cv4_inc0 <= cv3_inc0;
        cv4_M <= cv3_M; cv4_e0 <= c4_e0; cv4_base <= cv3_base; cv4_xl <= cv3_xl; cv4_qa <= cv3_qa; cv4_y5 <= cv3_y5;
        cv5_xm <= cv4_xm; cv5_side <= cv4_side; cv5_neg <= cv4_neg; cv5_inc0 <= cv4_inc0;
        cv5_M <= cv4_M; cv5_chk <= c5_p; cv5_e0 <= cv4_e0; cv5_base <= cv4_base; cv5_qa <= cv4_qa; cv5_y5 <= cv4_y5;
        cv6_rec <= { cv5_xm, cv5_base + c6_e[9:0], cv5_qa, cv5_y5, cv5_neg, cv5_side, cv5_inc0 };
    end
    wire [28:0] cf_rd;
    wire        cf_empty;
    ds_fifo #(.W(29), .LG(EF_LG)) u_cf (.clk(clk), .rst(rst), .wr(cv6_v), .wdata(cv6_rec), .rd(ef_pop), .rdata(cf_rd),
                                        .empty(cf_empty), .full(), .count());
    // the coverage word of the edge serving a span part (Slope::EdgeParams<swapped>, coverage half): X-major as is;
    // vertical (inc 0): 0 when swapped, else 31; Y-major: inverted when swapped ? side ^ neg : !(side ^ neg)
    function [20:0] cword; input [28:0] c; input sw;
        reg inv; reg [4:0] y;
        begin
            inv = sw ? (c[1] ^ c[2]) : !(c[1] ^ c[2]);
            y   = c[0] ? (sw ? 5'd0 : 5'd31) : (inv ? (5'd31 - c[7:3]) : c[7:3]);
            cword = c[28] ? c[28:8] : { 6'd0, y, 10'd0 };
        end
    endfunction

    // EVAL: edge factor (10-bit quotient) -> interpolation -> edge FIFO
    wire             ed_v;
    wire [9:0]       ed_q;
    wire [EPW-1:0]   ed_p;
    ds_div #(.NW(32), .DW(24), .QW(10), .PW(EPW)) u_ediv (
        .clk(clk), .rst(rst), .in_valid(ev_valid), .in_num(ev_num), .in_den(ev_den), .in_pay(ev_pay),
        .out_valid(ed_v), .out_q(ed_q), .out_pay(ed_p));

    // payload fields
    wire [7:0]  ep_alpha = ed_p[244:237];
    wire        ep_side  = ed_p[236];
    wire [7:0]  ep_y     = ed_p[235:228];
    wire [3:0]  ep_ye    = ed_p[227:224];
    wire        ep_wbuf  = ed_p[223];
    wire [9:0]  ep_width = ed_p[222:213];
    wire [8:0]  ep_x     = ed_p[212:204];
    wire        ep_inc0  = ed_p[203];
    wire [9:0]  ep_len   = ed_p[202:193];
    wire        ep_yl0   = ed_p[192];
    wire [15:0] ep_wa = ed_p[191:176], ep_wb = ed_p[175:160];
    wire [23:0] ep_za = ed_p[159:136], ep_zb = ed_p[135:112];
    wire [7:0]  ep_ra = ed_p[111:104], ep_rb = ed_p[103:96], ep_ga = ed_p[95:88], ep_gb = ed_p[87:80];
    wire [7:0]  ep_ba = ed_p[79:72],   ep_bb = ed_p[71:64];
    wire [15:0] ep_sa = ed_p[63:48], ep_sb = ed_p[47:32], ep_ta = ed_p[31:16], ep_tb = ed_p[15:0];

    wire [15:0] el_w;  wire [23:0] el_z;  wire [7:0] el_r, el_g, el_b;  wire [15:0] el_s, el_t;
    ds_lerp #(.W(16), .SH(9), .SGN(0)) u_elw (.clk(clk), .a0(ep_wa), .a1(ep_wb), .f(ed_q), .byp(ep_yl0), .v(el_w));
    ds_lerp #(.W(24), .SH(9), .SGN(0)) u_elz (.clk(clk), .a0(ep_za), .a1(ep_zb), .f(ed_q), .byp(ep_yl0), .v(el_z));
    ds_lerp #(.W(8),  .SH(9), .SGN(0)) u_elr (.clk(clk), .a0(ep_ra), .a1(ep_rb), .f(ed_q), .byp(ep_yl0), .v(el_r));
    ds_lerp #(.W(8),  .SH(9), .SGN(0)) u_elg (.clk(clk), .a0(ep_ga), .a1(ep_gb), .f(ed_q), .byp(ep_yl0), .v(el_g));
    ds_lerp #(.W(8),  .SH(9), .SGN(0)) u_elb (.clk(clk), .a0(ep_ba), .a1(ep_bb), .f(ed_q), .byp(ep_yl0), .v(el_b));
    ds_lerp #(.W(16), .SH(9), .SGN(1)) u_els (.clk(clk), .a0(ep_sa), .a1(ep_sb), .f(ed_q), .byp(ep_yl0), .v(el_s));
    ds_lerp #(.W(16), .SH(9), .SGN(1)) u_elt (.clk(clk), .a0(ep_ta), .a1(ep_tb), .f(ed_q), .byp(ep_yl0), .v(el_t));

    // the non-lerped fields, delayed to match the lerps (3 clk)
    localparam EHW = 8 + 1 + 8 + 4 + 1 + 10 + 9 + 1 + 10;   // 52
    reg [EHW-1:0] eh1, eh2, eh3;
    reg           ev1, ev2, ev3;
    always @(posedge clk)
    begin
        ev1 <= rst ? 1'b0 : ed_v;   eh1 <= { ep_alpha, ep_side, ep_y, ep_ye, ep_wbuf, ep_width, ep_x, ep_inc0, ep_len };
        ev2 <= rst ? 1'b0 : ev1;    eh2 <= eh1;
        ev3 <= rst ? 1'b0 : ev2;    eh3 <= eh2;
    end

    // edge FIFO: {head 52, w 16, z 24, r 8, g 8, b 8, s 16, t 16} = 148
    localparam EFW = EHW + 16 + 24 + 24 + 32;
    wire [EFW-1:0] ef_rd;
    wire           ef_empty;
    ds_fifo #(.W(EFW), .LG(EF_LG)) u_ef (.clk(clk), .rst(rst), .wr(ev3), .wdata({ eh3, el_w, el_z, el_r, el_g, el_b, el_s, el_t }),
                                         .rd(ef_pop), .rdata(ef_rd), .empty(ef_empty), .full(), .count());

    // SPAN: pair left / right -> span setup -> span FIFO
    reg            pa_have;            // left record held
    reg [EFW-1:0]  pa_L;
    reg [28:0]     pa_cL;              // AA: the coverage records ride beside the edge records
    reg            sB_v;  reg [EFW-1:0] sB_L, sB_R;
    reg [28:0]     sB_cL, sB_cR;
    wire           sB_ready;
    assign ef_pop = !ef_empty && (!pa_have || sB_ready);
    always @(posedge clk)
        if (rst) begin pa_have <= 1'b0; sB_v <= 1'b0; end
        else
        begin
            if (ef_pop && !pa_have) begin pa_L <= ef_rd; pa_cL <= cf_rd; pa_have <= 1'b1; end
            if (ef_pop && pa_have) begin sB_L <= pa_L; sB_R <= ef_rd; sB_cL <= pa_cL; sB_cR <= cf_rd; pa_have <= 1'b0; end
            if (ef_pop && pa_have) sB_v <= 1'b1;
            else if (sB_ready) sB_v <= 1'b0;
        end

    // unpack the pair (stage B input)
    `define EF_ALPHA(e) e[147:140]
    `define EF_SIDE(e)  e[139]
    `define EF_Y(e)     e[138:131]
    `define EF_YE(e)    e[130:127]
    `define EF_WBUF(e)  e[126]
    `define EF_WIDTH(e) e[125:116]
    `define EF_X(e)     e[115:107]
    `define EF_INC0(e)  e[106]
    `define EF_LEN(e)   e[105:96]
    `define EF_W(e)     e[95:80]
    `define EF_Z(e)     e[79:56]
    `define EF_R(e)     e[55:48]
    `define EF_G(e)     e[47:40]
    `define EF_B(e)     e[39:32]
    `define EF_S(e)     e[31:16]
    `define EF_T(e)     e[15:0]

    // stage B: the pair resolved (right end adjusted, swapped into left / right), registered into B2 (timing)
    wire [8:0]  b_xs0 = `EF_X(sB_L), b_xe0 = `EF_X(sB_R);
    wire        b_vr  = `EF_INC0(sB_R) && (!`EF_INC0(sB_L) || (b_xs0 != b_xe0)) && (b_xe0 != 9'd0);
    wire [8:0]  b_xe1 = b_xe0 - { 8'd0, b_vr };
    // Swap test, written without a decrement in front of the compare.
    wire        b_sw  = (b_xs0 > b_xe0) || ((b_xs0 == b_xe0) && `EF_INC0(sB_R) && !`EF_INC0(sB_L) && (|b_xe0));
    wire [8:0]  b_ra  = b_sw ? (b_xs0 - b_xe1) : (b_xe1 - b_xs0);   // ROM address xe - xs after the swap
    reg         sB2_v;
    reg [8:0]   sB2_xs, sB2_xe;
    reg [EFW-1:0] sB2_iL, sB2_iR;       // the pair as it came, swapped at stage C
    reg           sB2_sw;
    reg [9:0]   sB2_llen, sB2_rlen, sB2_width;
    reg [7:0]   sB2_y;  reg [3:0] sB2_ye;  reg sB2_wbuf;
    reg [7:0]   sB2_alpha;
    reg [28:0]  sB2_cL, sB2_cR;        // AA coverage records as they came (resolved with the swap at the stage-C load)
    wire        sB2_ready;
    assign sB_ready = !sB2_v || sB2_ready;
    always @(posedge clk)
        if (rst) sB2_v <= 1'b0;
        else if (sB_ready)
        begin
            sB2_v <= sB_v;
            if (sB_v)
            begin
                sB2_cL <= sB_cL; sB2_cR <= sB_cR;
                sB2_xs <= b_sw ? b_xe1 : b_xs0;
                sB2_xe <= b_sw ? b_xs0 : b_xe1;
                sB2_iL <= sB_L;
                sB2_iR <= sB_R;
                sB2_sw <= b_sw;
                sB2_llen <= b_sw ? 10'd1 : `EF_LEN(sB_L);
                sB2_rlen <= b_sw ? 10'd1 : `EF_LEN(sB_R);
                sB2_width <= `EF_WIDTH(sB_L);
                sB2_y <= `EF_Y(sB_L); sB2_ye <= `EF_YE(sB_L); sB2_wbuf <= `EF_WBUF(sB_L);
                sB2_alpha <= `EF_ALPHA(sB_L);
            end
        end

    // stage B2: span bounds, depth slope inputs, DDA decision
    wire [8:0]  b_xs  = sB2_xs;
    wire [8:0]  b_xe  = sB2_xe;
    // the pair unswapped (L / R as from the edge FIFO); everything B2 computes from it is order-free except zinc
    wire [15:0] b_wL  = `EF_W(sB2_iL);
    wire [15:0] b_wR  = `EF_W(sB2_iR);
    wire [23:0] b_zL  = `EF_Z(sB2_iL);
    wire [23:0] b_zR  = `EF_Z(sB2_iR);
    wire [EFW-1:0] b_iL = sB2_iL;
    wire [EFW-1:0] b_iR = sB2_iR;
    wire        b_sw2 = sB2_sw;
    wire [9:0]  b_llen = sB2_llen;
    wire [9:0]  b_rlen = sB2_rlen;
    wire [9:0]  b_xdiff = { 1'b0, b_xe } + 10'd1 - { 1'b0, b_xs };
    wire [9:0]  b_width = sB2_width;
    wire [10:0] b_xe1p  = { 2'd0, b_xe } + 11'd1;
    wire [10:0] b_xend  = (b_xe1p < { 1'b0, b_width }) ? b_xe1p : { 1'b0, b_width };
    wire [10:0] b_b1r   = { 2'd0, b_xs } + { 1'b0, b_llen };
    wire [10:0] b_b1    = (b_b1r < b_xend) ? b_b1r : b_xend;
    wire signed [11:0] b_b2r = $signed({ 3'd0, b_xe }) - $signed({ 2'd0, b_rlen }) + 12'sd1;
    wire signed [11:0] b_b2  = (b_b2r < $signed({ 1'b0, b_xend })) ? b_b2r : $signed({ 1'b0, b_xend });
    wire        b_lin   = (b_wL == b_wR) && ((b_wL & 16'h007F) == 16'd0);
    wire        b_wbuf  = sB2_wbuf;
    wire        b_empty = (sB2_y >= 8'd192) || (b_xend <= { 2'd0, b_xs });
    wire        b_zlt   = b_zL < b_zR;
    wire        b_zeq   = (b_zL == b_zR);
    wire        b_zinc  = b_sw2 ? (!b_zlt && !b_zeq) : b_zlt;              // swapped left z < swapped right z
    wire [23:0] b_zdis  = b_zlt ? (b_zR - b_zL) : (b_zL - b_zR);           // |zl - zr|
    wire [23:0] b_zmin  = b_zlt ? b_zL : b_zR;                             // = zinc ? zl : zr
    // linear span with differing attributes -> DDA
    wire        b_dda   = b_lin && ((`EF_R(b_iL) != `EF_R(b_iR)) || (`EF_G(b_iL) != `EF_G(b_iR)) ||
                                   (`EF_B(b_iL) != `EF_B(b_iR)) || (`EF_S(b_iL) != `EF_S(b_iR)) ||
                                   (`EF_T(b_iL) != `EF_T(b_iR)));

    // Second reciprocal ROM port, with a register behind the block RAM.
    reg  [22:0] rcp_r, rcp_b;
    always @(posedge clk)
        if (sB_ready && sB_v) rcp_r <= rcp[b_ra];
    always @(posedge clk)
        if (sB2_ready && sB2_v) rcp_b <= rcp_r;

    // stage C: products (2^22 / xdiff from the ROM)
    reg         sC_v;
    reg [7:0]   sC_y;  reg [3:0] sC_ye;  reg sC_wbuf, sC_empty, sC_dda, sC_zc, sC_zinc;
    reg [8:0]   sC_xs; reg [10:0] sC_xend, sC_b1; reg signed [11:0] sC_b2; reg [9:0] sC_xdiff;
    reg [15:0]  sC_w0, sC_w1;  reg [23:0] sC_zl, sC_zr, sC_zbase; reg [14:0] sC_zdn;
    reg [EFW-1:0] sC_i0, sC_i1;
    reg [7:0]   sC_alpha;
    reg [20:0]  sC_c1, sC_c3;           // AA: coverage words of the left / right edge runs (EdgeParams<swapped>)
    wire        sC_ready;
    assign sB2_ready = !sC_v || sC_ready;
    always @(posedge clk)
        if (rst) sC_v <= 1'b0;
        else if (sB2_ready)
        begin
            sC_v <= sB2_v;
            if (sB2_v)
            begin
                sC_y <= sB2_y; sC_ye <= sB2_ye; sC_wbuf <= b_wbuf; sC_empty <= b_empty; sC_dda <= b_dda;
                sC_alpha <= sB2_alpha;
                // swapped: the right slope (side 1) runs the left part, the left slope the right part
                sC_c1 <= cword(b_sw2 ? sB2_cR : sB2_cL, b_sw2);
                sC_c3 <= cword(b_sw2 ? sB2_cL : sB2_cR, b_sw2);
                sC_xs <= b_xs; sC_xend <= b_xend; sC_b1 <= b_b1; sC_b2 <= b_b2; sC_xdiff <= b_xdiff;
                sC_w0 <= b_sw2 ? b_wR : b_wL; sC_w1 <= b_sw2 ? b_wL : b_wR;
                sC_zl <= b_sw2 ? b_zR : b_zL; sC_zr <= b_sw2 ? b_zL : b_zR;
                sC_zc <= b_zeq; sC_zinc <= b_zinc; sC_zbase <= b_zmin; sC_zdn <= b_zdis[23:9];
                sC_i0 <= b_sw2 ? b_iR : b_iL; sC_i1 <= b_sw2 ? b_iL : b_iR;
            end
        end

    // stage D: zA = (disp >> 9) * 2^22 / xdiff, den0 = xdiff * w1 (rcp_b valid in stage C's clock: ROM read is
    // registered on the clock that loads stage C, so rcp_b belongs to the record now in C)
    reg         sD_v;
    reg [7:0]   sD_y;  reg [3:0] sD_ye;  reg sD_wbuf, sD_empty, sD_dda, sD_zc, sD_zinc;
    reg [8:0]   sD_xs; reg [10:0] sD_xend, sD_b1; reg signed [11:0] sD_b2; reg [9:0] sD_xdiff;
    reg [15:0]  sD_w0, sD_w1;  reg [23:0] sD_zl, sD_zr, sD_zbase;
    reg [37:0]  sD_zA;  reg [24:0] sD_den0;
    reg [EFW-1:0] sD_i0, sD_i1;
    reg [7:0]   sD_alpha;
    reg [20:0]  sD_c1, sD_c3;
    wire        sD_ready;
    assign sC_ready = !sD_v || sD_ready;
    always @(posedge clk)
        if (rst) sD_v <= 1'b0;
        else if (sC_ready)
        begin
            sD_v <= sC_v;
            if (sC_v)
            begin
                sD_y <= sC_y; sD_ye <= sC_ye; sD_wbuf <= sC_wbuf; sD_empty <= sC_empty; sD_dda <= sC_dda;
                sD_alpha <= sC_alpha;
                sD_c1 <= sC_c1; sD_c3 <= sC_c3;
                sD_zc <= sC_zc; sD_zinc <= sC_zinc;
                sD_xs <= sC_xs; sD_xend <= sC_xend; sD_b1 <= sC_b1; sD_b2 <= sC_b2; sD_xdiff <= sC_xdiff;
                sD_w0 <= sC_w0; sD_w1 <= sC_w1; sD_zl <= sC_zl; sD_zr <= sC_zr; sD_zbase <= sC_zbase;
                sD_zA <= sC_zdn * rcp_b;
                sD_den0 <= sC_xdiff * sC_w1;
                sD_i0 <= sC_i0; sD_i1 <= sC_i1;
            end
        end

    // stage E: zP0 = zinc ? 0 : zA * xdiff; linear-span DDA setup (stall); push
    reg         sE_v;
    reg [7:0]   sE_y;  reg [3:0] sE_ye;  reg sE_wbuf, sE_empty, sE_dda, sE_zc, sE_zinc;
    reg [8:0]   sE_xs; reg [10:0] sE_xend, sE_b1; reg signed [11:0] sE_b2; reg [9:0] sE_xdiff;
    reg [15:0]  sE_w0, sE_w1;  reg [23:0] sE_zl, sE_zr, sE_zbase;
    reg [37:0]  sE_zA;  reg [47:0] sE_zP0;  reg [24:0] sE_den0;
    reg [EFW-1:0] sE_i0, sE_i1;
    reg [7:0]   sE_alpha;
    reg [20:0]  sE_c1, sE_c3;
    reg         sE_ddaok;
    reg [2:0]   sE_da;                  // DDA attribute 0..4 (r, g, b, s, t)
    reg         sE_dph;
    reg [16:0]  sE_dq [0:4];
    reg [9:0]   sE_dr [0:4];
    reg         sE_dlt [0:4];
    wire        sf_full;
    wire        sE_push = sE_v && sE_ddaok && !sf_full;
    assign sD_ready = !sE_v || sE_push;

    reg          sd_start;
    reg  [33:0]  sd_num;
    reg  [24:0]  sd_den;
    wire         sd_busy, sd_done;
    wire [33:0]  sd_q;
    wire [24:0]  sd_rm;
    ds_idiv #(.NW(34), .DW(25)) u_sdiv (.clk(clk), .rst(rst), .start(sd_start), .wsel(2'd0), .num(sd_num), .den(sd_den),
                                        .busy(sd_busy), .done(sd_done), .q(sd_q), .rm(sd_rm));
    function [16:0] att5; input [EFW-1:0] e; input [2:0] a;
        case (a)
        3'd0: att5 = { 9'd0, `EF_R(e) };
        3'd1: att5 = { 9'd0, `EF_G(e) };
        3'd2: att5 = { 9'd0, `EF_B(e) };
        3'd3: att5 = { e[31], `EF_S(e) };
        default: att5 = { e[15], `EF_T(e) };
        endcase
    endfunction
    wire [16:0] da_a  = att5(sE_i0, sE_da), da_b = att5(sE_i1, sE_da);
    wire        da_lt = $signed(da_a) < $signed(da_b);
    wire [16:0] da_D  = da_lt ? (da_b - da_a) : (da_a - da_b);

    integer si;
    always @(posedge clk)
    begin
        sd_start <= 1'b0;
        if (rst) sE_v <= 1'b0;
        else
        begin
            if (sD_ready)
            begin
                sE_v <= sD_v;
                if (sD_v)
                begin
                    sE_y <= sD_y; sE_ye <= sD_ye; sE_wbuf <= sD_wbuf; sE_empty <= sD_empty; sE_dda <= sD_dda;
                    sE_alpha <= sD_alpha;
                    sE_c1 <= sD_c1; sE_c3 <= sD_c3;
                    sE_zc <= sD_zc; sE_zinc <= sD_zinc;
                    sE_xs <= sD_xs; sE_xend <= sD_xend; sE_b1 <= sD_b1; sE_b2 <= sD_b2; sE_xdiff <= sD_xdiff;
                    sE_w0 <= sD_w0; sE_w1 <= sD_w1; sE_zl <= sD_zl; sE_zr <= sD_zr; sE_zbase <= sD_zbase;
                    sE_zA <= sD_zA; sE_zP0 <= sD_zinc ? 48'd0 : (sD_zA * sD_xdiff); sE_den0 <= sD_den0;
                    sE_i0 <= sD_i0; sE_i1 <= sD_i1;
                    sE_ddaok <= !(sD_dda && !sD_empty);
                    sE_da <= 3'd0; sE_dph <= 1'b0;
                    for (si = 0; si < 5; si = si + 1) begin sE_dq[si] <= 17'd0; sE_dr[si] <= 10'd0; sE_dlt[si] <= 1'b0; end
                end
            end
            else if (sE_v && !sE_ddaok)
            begin   // DDA setup, one attribute at a time: q, r = D divmod xdiff
                if (!sE_dph)
                begin
                    sd_num <= { 17'd0, da_D }; sd_den <= { 15'd0, sE_xdiff };
                    sd_start <= 1'b1; sE_dph <= 1'b1;
                    sE_dlt[sE_da] <= da_lt;
                end
                else if (sd_done)
                begin
                    sE_dq[sE_da] <= sd_q[16:0]; sE_dr[sE_da] <= sd_rm[9:0];
                    sE_dph <= 1'b0;
                    if (sE_da == 3'd4) sE_ddaok <= 1'b1;
                    else sE_da <= sE_da + 3'd1;
                end
            end
        end
    end

    // span FIFO record
    localparam SFW = 21 + 21 + 8 + 8 + 4 + 1 + 1 + 1 + 1 + 1 + 9 + 11 + 11 + 12 + 10 + 16 + 16 + 24 + 24 + 24 + 38 + 48 + 25
                   + 48 + 64 + 5 * (17 + 10 + 1);
    wire [SFW-1:0] sf_wd = { sE_c1, sE_c3, sE_alpha, sE_y, sE_ye, sE_wbuf, sE_empty, sE_dda, sE_zc, sE_zinc, sE_xs, sE_xend, sE_b1, sE_b2,
                             sE_xdiff, sE_w0, sE_w1, sE_zl, sE_zr, sE_zbase, sE_zA, sE_zP0, sE_den0,
                             `EF_R(sE_i0), `EF_R(sE_i1), `EF_G(sE_i0), `EF_G(sE_i1), `EF_B(sE_i0), `EF_B(sE_i1),
                             `EF_S(sE_i0), `EF_S(sE_i1), `EF_T(sE_i0), `EF_T(sE_i1),
                             sE_dq[0], sE_dr[0], sE_dlt[0], sE_dq[1], sE_dr[1], sE_dlt[1], sE_dq[2], sE_dr[2], sE_dlt[2],
                             sE_dq[3], sE_dr[3], sE_dlt[3], sE_dq[4], sE_dr[4], sE_dlt[4] };
    wire [SFW-1:0] sf_rd;
    wire           sf_empty;
    wire           sf_pop;
    ds_fifo #(.W(SFW), .LG(SF_LG)) u_sf (.clk(clk), .rst(rst), .wr(sE_push), .wdata(sf_wd), .rd(sf_pop), .rdata(sf_rd),
                                         .empty(sf_empty), .full(sf_full), .count());

    // PGEN: pixels of the current span. Positions of the span record's fields:
    localparam SO_DDA = 5 * 28;                       // 140
    localparam SO_T1 = SO_DDA, SO_T0 = SO_T1 + 16, SO_S1 = SO_T0 + 16, SO_S0 = SO_S1 + 16;
    localparam SO_B1C = SO_S0 + 16, SO_B0C = SO_B1C + 8, SO_G1 = SO_B0C + 8, SO_G0 = SO_G1 + 8;
    localparam SO_R1 = SO_G0 + 8, SO_R0 = SO_R1 + 8;
    localparam SO_DEN0 = SO_R0 + 8, SO_ZP0 = SO_DEN0 + 25, SO_ZA = SO_ZP0 + 48, SO_ZBASE = SO_ZA + 38;
    localparam SO_ZR = SO_ZBASE + 24, SO_ZL = SO_ZR + 24, SO_W1 = SO_ZL + 24, SO_W0 = SO_W1 + 16;
    localparam SO_XDIFF = SO_W0 + 16, SO_B2 = SO_XDIFF + 10, SO_B1 = SO_B2 + 12, SO_XEND = SO_B1 + 11;
    localparam SO_XS = SO_XEND + 11, SO_ZINC = SO_XS + 9, SO_ZC = SO_ZINC + 1, SO_DDAF = SO_ZC + 1;
    localparam SO_EMPTY = SO_DDAF + 1, SO_WBUF = SO_EMPTY + 1, SO_YE = SO_WBUF + 1, SO_Y = SO_YE + 4;
    localparam SO_ALPHA = SO_Y + 8, SO_C3 = SO_ALPHA + 8, SO_C1 = SO_C3 + 21;

    reg         p_act;
    reg [7:0]   p_y;   reg [3:0] p_ye;  reg p_wbuf, p_dda, p_zc, p_zinc;
    reg [7:0]   p_alpha;
    reg [20:0]  p_c1, p_c3;             // AA: coverage words of the span's left / right edge runs
    reg         p_first;                // AA: the span's first pixel not yet issued
    reg [1:0]   p_pprt;                 // AA: the part of the previous pixel of this span
    reg [9:0]   p_x;   reg [10:0] p_xend, p_b1;  reg signed [11:0] p_b2;  reg [9:0] p_xdiff;
    reg [15:0]  p_w0, p_w1;
    reg [33:0]  p_num; reg [24:0] p_den;
    reg [23:0]  p_zl, p_zr, p_zbase;
    reg [37:0]  p_zA;  reg [47:0] p_zP;
    reg [7:0]   p_r0, p_r1, p_g0, p_g1, p_bl0, p_bl1;
    reg [15:0]  p_s0, p_s1, p_t0, p_t1;
    reg [16:0]  p_dv [0:4];
    reg [16:0]  p_dq [0:4];
    reg [9:0]   p_dr [0:4];
    reg [9:0]   p_dac [0:4];
    reg         p_dlt [0:4];

    reg  [OF_LG:0] px_cnt;              // pixels in PIPE + output FIFO
    wire           of_pop = f_valid && f_ready;
    wire           px_can = (px_cnt < OF_N[OF_LG:0]);
    wire           px_issue = p_act && px_can;
    reg            p_last;             // x + 1 >= xend, registered
    assign sf_pop = !sf_empty && (!p_act || (px_issue && p_last));

    // the pixel item -> PIPE: {cstart 1, cov 21, alpha 8, x 9, y 8, eflag 4, part 2, za, zb, r0, r1, g0, g1, b0, b1,
    // s0, s1, t0, t1}
    localparam PPW = 1 + 21 + 8 + 9 + 8 + 4 + 2 + 48 + 48 + 64;    // 213
    wire [1:0]  p_part  = ({ 1'b0, p_x } < p_b1) ? 2'd1 : ($signed({ 2'd0, p_x }) < p_b2) ? 2'd2 : 2'd3;
    wire [3:0]  p_eflag = p_ye | ((p_part == 2'd1) ? 4'd1 : (p_part == 2'd3) ? 4'd2 : 4'd0);
    wire [23:0] p_zlin  = p_zc ? p_zbase : (p_zbase + p_zP[36:13]);
    wire        p_cst   = p_first || (p_part != p_pprt);   // a new (polygon, y, part): the model's seg change
    wire [20:0] p_cov   = (p_part == 2'd1) ? p_c1 : (p_part == 2'd3) ? p_c3 : 21'd0;
    wire [PPW-1:0] p_item = { p_cst, p_cov, p_alpha, p_x[8:0], p_y, p_eflag, p_part,
                              p_wbuf ? p_zl : p_zlin, p_wbuf ? p_zr : p_zlin,
                              p_dda ? p_dv[0][7:0] : p_r0, p_dda ? p_dv[0][7:0] : p_r1,
                              p_dda ? p_dv[1][7:0] : p_g0, p_dda ? p_dv[1][7:0] : p_g1,
                              p_dda ? p_dv[2][7:0] : p_bl0, p_dda ? p_dv[2][7:0] : p_bl1,
                              p_dda ? p_dv[3][15:0] : p_s0, p_dda ? p_dv[3][15:0] : p_s1,
                              p_dda ? p_dv[4][15:0] : p_t0, p_dda ? p_dv[4][15:0] : p_t1 };

    integer pi;
    always @(posedge clk)
        if (rst)
        begin
            p_act  <= 1'b0;
            px_cnt <= {(OF_LG+1){1'b0}};
        end
        else
        begin
            px_cnt <= px_cnt + { {OF_LG{1'b0}}, px_issue } - { {OF_LG{1'b0}}, of_pop };
            if (px_issue)
            begin   // step: x + 1, numerator += w0 << 8, denominator += w0 - w1, Z-linear, DDA
                p_first <= 1'b0; p_pprt <= p_part;
                p_x   <= p_x + 10'd1;
                p_last <= ({ 1'b0, p_x } + 11'd2 >= p_xend);
                p_num <= p_num + { 10'd0, p_w0, 8'd0 };
                p_den <= p_den + { 9'd0, p_w0 } - { 9'd0, p_w1 };
                p_zP  <= p_zinc ? (p_zP + { 10'd0, p_zA }) : (p_zP - { 10'd0, p_zA });
                for (pi = 0; pi < 5; pi = pi + 1)
                    if (p_dlt[pi])
                    begin
                        if (p_dac[pi] + p_dr[pi] >= p_xdiff) begin p_dac[pi] <= p_dac[pi] + p_dr[pi] - p_xdiff; p_dv[pi] <= p_dv[pi] + p_dq[pi] + 17'd1; end
                        else begin p_dac[pi] <= p_dac[pi] + p_dr[pi]; p_dv[pi] <= p_dv[pi] + p_dq[pi]; end
                    end
                    else
                    begin
                        if (p_dac[pi] < p_dr[pi]) begin p_dac[pi] <= p_dac[pi] + p_xdiff - p_dr[pi]; p_dv[pi] <= p_dv[pi] - p_dq[pi] - 17'd1; end
                        else begin p_dac[pi] <= p_dac[pi] - p_dr[pi]; p_dv[pi] <= p_dv[pi] - p_dq[pi]; end
                    end
                if (p_last) p_act <= 1'b0;
            end
            if (sf_pop)
            begin   // load the next span (skipped if empty)
                p_act   <= !sf_rd[SO_EMPTY];
                p_y     <= sf_rd[SO_Y +: 8];      p_ye   <= sf_rd[SO_YE +: 4];   p_wbuf <= sf_rd[SO_WBUF];
                p_alpha <= sf_rd[SO_ALPHA +: 8];
                p_c1    <= sf_rd[SO_C1 +: 21];    p_c3   <= sf_rd[SO_C3 +: 21];  p_first <= 1'b1;
                p_dda   <= sf_rd[SO_DDAF];        p_zc   <= sf_rd[SO_ZC];        p_zinc <= sf_rd[SO_ZINC];
                p_x     <= { 1'b0, sf_rd[SO_XS +: 9] };
                p_last  <= ({ 2'b0, sf_rd[SO_XS +: 9] } + 11'd1 >= sf_rd[SO_XEND +: 11]);
                p_xend  <= sf_rd[SO_XEND +: 11];  p_b1   <= sf_rd[SO_B1 +: 11];  p_b2   <= sf_rd[SO_B2 +: 12];
                p_xdiff <= sf_rd[SO_XDIFF +: 10];
                p_w0    <= sf_rd[SO_W0 +: 16];    p_w1   <= sf_rd[SO_W1 +: 16];
                p_num   <= 34'd0;                 p_den  <= sf_rd[SO_DEN0 +: 25];
                p_zl    <= sf_rd[SO_ZL +: 24];    p_zr   <= sf_rd[SO_ZR +: 24];  p_zbase <= sf_rd[SO_ZBASE +: 24];
                p_zA    <= sf_rd[SO_ZA +: 38];    p_zP   <= sf_rd[SO_ZP0 +: 48];
                p_r0 <= sf_rd[SO_R0 +: 8]; p_r1 <= sf_rd[SO_R1 +: 8]; p_g0 <= sf_rd[SO_G0 +: 8]; p_g1 <= sf_rd[SO_G1 +: 8];
                p_bl0 <= sf_rd[SO_B0C +: 8]; p_bl1 <= sf_rd[SO_B1C +: 8];
                p_s0 <= sf_rd[SO_S0 +: 16]; p_s1 <= sf_rd[SO_S1 +: 16]; p_t0 <= sf_rd[SO_T0 +: 16]; p_t1 <= sf_rd[SO_T1 +: 16];
                // DDA: start at the left value (both branches), accumulator 0
                p_dv[0] <= { 9'd0, sf_rd[SO_R0 +: 8] };  p_dv[1] <= { 9'd0, sf_rd[SO_G0 +: 8] };
                p_dv[2] <= { 9'd0, sf_rd[SO_B0C +: 8] };
                p_dv[3] <= { sf_rd[SO_S0 + 15], sf_rd[SO_S0 +: 16] };  p_dv[4] <= { sf_rd[SO_T0 + 15], sf_rd[SO_T0 +: 16] };
                for (pi = 0; pi < 5; pi = pi + 1)
                begin
                    p_dq[pi]  <= sf_rd[(4 - pi) * 28 + 11 +: 17];
                    p_dr[pi]  <= sf_rd[(4 - pi) * 28 + 1 +: 10];
                    p_dlt[pi] <= sf_rd[(4 - pi) * 28];
                    p_dac[pi] <= 10'd0;
                end
            end
        end

    // PIPE: span factor (9-bit quotient) -> interpolation -> output FIFO
    wire           pd_v;
    wire [8:0]     pd_q;
    wire [PPW-1:0] pd_p;
    ds_div #(.NW(34), .DW(25), .QW(9), .PW(PPW)) u_pdiv (
        .clk(clk), .rst(rst), .in_valid(px_issue), .in_num(p_num), .in_den(p_den), .in_pay(p_item),
        .out_valid(pd_v), .out_q(pd_q), .out_pay(pd_p));

    wire [23:0] pl_z; wire [7:0] pl_r, pl_g, pl_b; wire [15:0] pl_s, pl_t;
    ds_lerp #(.W(24), .SH(8), .SGN(0)) u_plz (.clk(clk), .a0(pd_p[159:136]), .a1(pd_p[135:112]), .f(pd_q), .byp(1'b0), .v(pl_z));
    ds_lerp #(.W(8),  .SH(8), .SGN(0)) u_plr (.clk(clk), .a0(pd_p[111:104]), .a1(pd_p[103:96]),  .f(pd_q), .byp(1'b0), .v(pl_r));
    ds_lerp #(.W(8),  .SH(8), .SGN(0)) u_plg (.clk(clk), .a0(pd_p[95:88]),   .a1(pd_p[87:80]),   .f(pd_q), .byp(1'b0), .v(pl_g));
    ds_lerp #(.W(8),  .SH(8), .SGN(0)) u_plb (.clk(clk), .a0(pd_p[79:72]),   .a1(pd_p[71:64]),   .f(pd_q), .byp(1'b0), .v(pl_b));
    ds_lerp #(.W(16), .SH(8), .SGN(1)) u_pls (.clk(clk), .a0(pd_p[63:48]),   .a1(pd_p[47:32]),   .f(pd_q), .byp(1'b0), .v(pl_s));
    ds_lerp #(.W(16), .SH(8), .SGN(1)) u_plt (.clk(clk), .a0(pd_p[31:16]),   .a1(pd_p[15:0]),    .f(pd_q), .byp(1'b0), .v(pl_t));

    reg [52:0] ph1, ph2, ph3;           // {cstart, cov 21, alpha 8, x 9, y 8, eflag 4, part 2}, delayed to match the lerps (3 clk)
    reg        pv1, pv2, pv3;
    always @(posedge clk)
    begin
        pv1 <= rst ? 1'b0 : pd_v;  ph1 <= pd_p[212:160];
        pv2 <= rst ? 1'b0 : pv1;   ph2 <= ph1;
        pv3 <= rst ? 1'b0 : pv2;   ph3 <= ph2;
    end

    localparam OFW = 53 + 24 + 24 + 32;   // 133
    wire [OFW-1:0] of_rd;
    wire           of_empty;
    ds_fifo #(.W(OFW), .LG(OF_LG)) u_of (.clk(clk), .rst(rst), .wr(pv3), .wdata({ ph3, pl_z, pl_r, pl_g, pl_b, pl_s, pl_t }),
                                         .rd(of_pop), .rdata(of_rd), .empty(of_empty), .full(), .count());
    assign f_valid = !of_empty;
    assign f_cstart = of_rd[132];
    assign f_cov   = of_rd[131:111];
    assign f_alpha = of_rd[110:103];
    assign f_x    = of_rd[102:94];
    assign f_y    = of_rd[93:86];
    assign f_edge = of_rd[85:82];
    assign f_part = of_rd[81:80];
    assign f_z    = of_rd[79:56];
    assign f_r    = of_rd[55:48];
    assign f_g    = of_rd[47:40];
    assign f_b    = of_rd[39:32];
    assign f_s    = of_rd[31:16];
    assign f_t    = of_rd[15:0];

    assign idle = (gst == G_IDLE) && (ev_cnt == {(EF_LG+1){1'b0}}) && !pa_have && !sB_v && !sB2_v && !sC_v && !sD_v && !sE_v
               && sf_empty && !p_act && (px_cnt == {(OF_LG+1){1'b0}});
endmodule

// Interpolates a value pair by f in [0, 2^SH]: a0 + ((a1 - a0) * f >> SH), taken from the smaller end.
// Three clocks.
module ds_lerp #(
    parameter W   = 16,
    parameter SH  = 9,
    parameter SGN = 0
) (
    input  wire          clk,
    input  wire [W-1:0]  a0,
    input  wire [W-1:0]  a1,
    input  wire [SH:0]   f,
    input  wire          byp,
    output reg  [W-1:0]  v
);
    wire          s0 = SGN ? a0[W-1] : 1'b0;
    wire          s1 = SGN ? a1[W-1] : 1'b0;
    wire          lt = $signed({ s0, a0 }) < $signed({ s1, a1 });
    wire [W:0]    diff = lt ? ({ s1, a1 } - { s0, a0 }) : ({ s0, a0 } - { s1, a1 });
    wire [SH:0]   fac = lt ? f : ((1 << SH) - f);
    // operands registered before the multiply
    reg           lt0, byp0, lt1, byp1;
    reg  [W-1:0]  a00, a10, a01, a11;
    reg  [W:0]    diff0;
    reg  [SH:0]   fac0;
    reg  [W+SH+1:0] prod1;
    always @(posedge clk)
    begin
        lt0   <= lt;
        byp0  <= byp || (a0 == a1);
        a00   <= a0;
        a10   <= a1;
        diff0 <= diff;
        fac0  <= fac;
        lt1   <= lt0;
        byp1  <= byp0;
        a01   <= a00;
        a11   <= a10;
        prod1 <= diff0 * fac0;
    end
    wire [W+SH+1:0] sh = prod1 >> SH;
    always @(posedge clk)
        v <= byp1 ? a01 : (lt1 ? (a01 + sh[W-1:0]) : (a11 + sh[W-1:0]));
endmodule

// Synchronous FIFO, first-word fall-through, LUT-RAM storage, registered empty / full.
module ds_fifo #(
    parameter W  = 8,
    parameter LG = 4
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          wr,
    input  wire [W-1:0]  wdata,
    input  wire          rd,
    output wire [W-1:0]  rdata,
    output wire          empty,
    output wire          full,
    output wire [LG:0]   count
);
    reg [W-1:0] mem [0:(1 << LG) - 1];
    reg [LG:0]  wp, rp;
    reg         empty_r, full_r;
    always @(posedge clk)
        if (rst) begin wp <= {(LG+1){1'b0}}; rp <= {(LG+1){1'b0}}; empty_r <= 1'b1; full_r <= 1'b0; end
        else
        begin
            if (wr) begin mem[wp[LG-1:0]] <= wdata; wp <= wp + 1'b1; end
            if (rd) rp <= rp + 1'b1;
            if (wr && !rd)      begin empty_r <= 1'b0; full_r <= (count == (1 << LG) - 1); end
            else if (rd && !wr) begin full_r <= 1'b0;  empty_r <= (count == 1); end
        end
    assign rdata = mem[rp[LG-1:0]];
    assign count = wp - rp;
    assign empty = empty_r;
    assign full  = full_r;
endmodule
