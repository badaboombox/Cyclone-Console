// Cyclone Console - per-polygon vertex stage around the clipper
// The rules follow melonDS's software renderer (GPU3D.cpp), GPL-3.0-or-later, by the melonDS team.
// Facing cull, then per vertex the viewport transform, depth (Z or normalised W) and the walker's
// colour format, with the DS's integer rounding.
// IN   clip x, y, z, w (s32), colour {a, b, g, r}, {t16, s16}; go with n, attributes, viewport
// OUT  done with culled / facing / degenerate; vertices as {t16, s16, b8, g8, r8, w16, z24, y8, x9}
// MODE 0: cull + viewport, 1: cull only, 2: viewport only. Each mode builds only its own hardware.
// One divider does x, y and z on consecutive clocks. Divisions outside its range are detected and
// redone on a full-width iterative divider, so the result is exact for any input.
module ds_vtx #(
    parameter MODE = 0
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          in_we,
    input  wire [3:0]    in_idx,
    input  wire [31:0]   in_x,
    input  wire [31:0]   in_y,
    input  wire [31:0]   in_z,
    input  wire [31:0]   in_w,
    input  wire [31:0]   in_col,
    input  wire [31:0]   in_st,
    input  wire          go,
    input  wire [3:0]    n,
    input  wire [31:0]   attr,
    input  wire          wbuf,
    input  wire [8:0]    vp0,
    input  wire [7:0]    vp3,
    input  wire [8:0]    vp4,
    input  wire [7:0]    vp5,
    input  wire          facing_in,
    output reg           done,
    output reg           culled,
    output reg           facing,
    output reg           degen,
    input  wire [3:0]    out_idx,
    output wire [112:0]  out_v
);
    localparam CULL = (MODE != 2), VP = (MODE != 1);
    // viewport: every vertex (distributed RAM, read at k and at rj)
    reg signed [31:0] cx [0:9], cy [0:9], cz [0:9], cw [0:9];
    reg        [31:0] ccol [0:9], cst [0:9];
    always @(posedge clk)
        if (in_we && VP) begin cx[in_idx] <= in_x; cy[in_idx] <= in_y; cz[in_idx] <= in_z; cw[in_idx] <= in_w;
                               ccol[in_idx] <= in_col; cst[in_idx] <= in_st; end
    // cull: vertices 0-2 x, y, w in plain registers (fixed-index reads of the RAM would each copy it)
    reg signed [31:0] ux0, ux1, ux2, uy0, uy1, uy2, uw0, uw1, uw2;
    always @(posedge clk)
        if (in_we && CULL)
            case (in_idx)
            4'd0: begin ux0 <= in_x; uy0 <= in_y; uw0 <= in_w; end
            4'd1: begin ux1 <= in_x; uy1 <= in_y; uw1 <= in_w; end
            4'd2: begin ux2 <= in_x; uy2 <= in_y; uw2 <= in_w; end
            default: ;
            endcase

    // output vertices {t16, s16, b8, g8, r8, w16, z24, y8, x9}, by field (one write port each: the slow path
    // patches x, y or z alone)
    reg [71:0]  ov_r [0:9];                // {t16, s16, b8, g8, r8, w16}
    reg [23:0]  ov_z [0:9];
    reg [7:0]   ov_y [0:9];
    reg [8:0]   ov_x [0:9];
    assign out_v = { ov_r[out_idx], ov_z[out_idx], ov_y[out_idx], ov_x[out_idx] };

    // Shared 33 x 33 signed multiplier in two clocks, split into high and low halves.
    reg  signed [32:0] ma, mb;
    reg  signed [49:0] pph, ppl;
    reg  signed [65:0] mp;
    always @(posedge clk)
    begin
        pph <= CULL ? ma * $signed(mb[32:16])         : 50'sd0;
        ppl <= CULL ? ma * $signed({ 1'b0, mb[15:0] }) : 50'sd0;
        mp  <= $signed({ pph, 16'd0 }) + ppl;
    end

    // Pipelined divider, one division per clock: x, y, then z of each vertex.
    reg          dv_v;
    reg  [39:0]  d_num;
    reg  [24:0]  d_den;
    reg  [6:0]   dv_pay;                 // {vertex index, phase, z negative}
    wire         d_ov;
    wire [15:0]  d_q;
    wire [6:0]   d_pay;
    generate if (VP)
    begin : g_div
        ds_div #(.NW(40), .DW(25), .QW(16), .PW(7)) u_d (.clk(clk), .rst(rst), .in_valid(dv_v), .in_num(d_num),
            .in_den(d_den), .in_pay(dv_pay), .out_valid(d_ov), .out_q(d_q), .out_pay(d_pay));
    end
    else
    begin : g_nodiv
        assign d_ov = 1'b0; assign d_q = 16'd0; assign d_pay = 7'd0;
    end
    endgenerate

    localparam [3:0] S_IDLE = 4'd0, S_NM = 4'd1, S_NORM = 4'd2, S_DOT = 4'd3, S_DEC = 4'd4, S_WS = 4'd5,
                     S_VX = 4'd6, S_VW = 4'd7, S_FIN = 4'd8, S_SL = 4'd9, S_SLD = 4'd10, S_SLP = 4'd11, S_SLE = 4'd12;
    reg [3:0]  st;
    reg [3:0]  k;                       // product step / vertex index
    reg [3:0]  pn;
    reg        pwbuf;
    reg [31:0] pattr;
    reg signed [65:0] p_ab, p_cd, p_ce, p_fb, p_fd;
    reg signed [63:0] nx, ny, nz, dot;
    reg [4:0]  wsize;
    reg [7:0]  ybot;
    reg        anyw0;
    reg [3:0]  rc;                      // results written
    reg [1:0]  ph;                      // S_VX: the vertex's division being issued (0 x, 1 y, 2 z)

    // differences for the normal: int arithmetic in C (s32, wraps); products (s64)a * b; normal and dot s64 (wrap)
    wire signed [31:0] da = uy0 - uy1, db = uw2 - uw1, dc = uw0 - uw1;
    wire signed [31:0] dd = uy2 - uy1, de = ux2 - ux1, df = ux0 - ux1;
    function fits32; input signed [63:0] v; fits32 = (v[63:31] == {33{v[63]}}); endfunction

    function [7:0] c5x5; input [7:0] c8; reg [4:0] c5; begin c5 = c8[7:3]; c5x5 = { c5, c5[4:2] }; end endfunction
    // Bit length rounded up to a multiple of 4.
    function [4:0] wsz; input [23:0] w; integer b; begin wsz = 5'd0; for (b = 0; b < 24; b = b + 1) if (w[b]) wsz = ((b / 4) + 1) * 4; end endfunction
    // FinalZ = s32((q + 0x3FFF) * 0x200) clamped to [0, 0xFFFFFF]: only (q + 0x3FFF)'s low 23 bits reach the s32
    function [23:0] zclamp; input [22:0] s;
        zclamp = s[22] ? 24'd0 : ((s[21:15] != 7'd0) ? 24'hFFFFFF : { s[14:0], 9'd0 });
    endfunction
    wire [23:0] kw = cw[k][23:0];       // W size pass

    // Issue pipeline: P1 reads the vertex RAM, P2 forms the viewport operands, P3 the products, then the
    // division is issued with its range check.
    reg          p1_v, p2_v, p3_v;
    reg  [3:0]   p1_k, p2_k, p3_k;
    reg  [1:0]   p1_ph, p2_ph, p3_ph;
    reg  [31:0]  p1x, p1y, p1z;
    reg  [23:0]  p1w, p2w, p3w;
    reg  [31:0]  p2px, p2py;
    reg  [24:0]  p2den, p3den;
    reg  [45:0]  p2zm, p3zm;            // |z * 0x4000| < 2^45
    reg          p2zn, p3zn;            // z negative
    reg  [31:0]  p3mx, p3my;
    always @(posedge clk)
    begin : g_issue
        reg [31:0] px, py, az;
        reg        hf;
        p1_v <= (st == S_VX) && !rst; p1_k <= k; p1_ph <= ph; p2_ph <= p1_ph; p3_ph <= p2_ph;
        p1x <= cx[k]; p1y <= cy[k]; p1z <= cz[k]; p1w <= cw[k][23:0];
        px = p1x + { 8'd0, p1w };
        py = { 8'd0, p1w } - p1y;
        hf = p1w > 24'hFFFF;
        az = p1z[31] ? -p1z : p1z;
        p2_v <= p1_v && !rst; p2_k <= p1_k; p2w <= p1w;
        p2px <= hf ? { 1'b0, px[31:1] } : px;
        p2py <= hf ? { 1'b0, py[31:1] } : py;
        p2den <= { (hf ? { 1'b0, p1w[23:1] } : p1w), 1'b0 };
        p2zm <= { az, 14'd0 }; p2zn <= p1z[31];
        p3_v <= p2_v && !rst; p3_k <= p2_k; p3w <= p2w; p3den <= p2den; p3zm <= p2zm; p3zn <= p2zn;
        p3mx <= p2px * { 23'd0, vp4 };
        p3my <= p2py * { 24'd0, vp5 };
    end
    // does the division fit the pipelined dividers' 16 quotient bits? (w == 0: results forced; W-buffer: no FinalZ)
    wire         kbx = (p3w != 24'd0) && ((p3mx >> 16) >= { 7'd0, p3den });
    wire         kby = (p3w != 24'd0) && ((p3my >> 16) >= { 7'd0, p3den });
    wire         kbz = (p3w != 24'd0) && !pwbuf && ((p3zm >> 16) >= { 6'd0, p3w });

    // Result pipeline: R0 keeps the x / y quotients, R1 adds z and the vertex fields, R2 writes.
    wire [3:0]   rj  = d_pay[6:3];
    wire [1:0]   rph = d_pay[2:1];
    reg  [8:0]   r0_qx;
    reg  [7:0]   r0_qy;
    reg          r1_v;
    reg  [3:0]   r1_j;
    reg  [23:0]  r1_w;
    reg  [31:0]  r1_col, r1_st;
    reg  [8:0]   r1_qx;
    reg  [7:0]   r1_qy;
    reg  [22:0]  r1_s;                  // (+-q + 0x3FFF) mod 2^23
    always @(posedge clk)
    begin
        if (d_ov && (rph == 2'd0)) r0_qx <= d_q[8:0];
        if (d_ov && (rph == 2'd1)) r0_qy <= d_q[7:0];
        r1_v <= d_ov && (rph == 2'd2) && !rst;
        r1_j <= rj; r1_w <= cw[rj][23:0]; r1_col <= ccol[rj]; r1_st <= cst[rj];
        r1_qx <= r0_qx; r1_qy <= r0_qy;
        r1_s <= d_pay[0] ? 23'd16383 - { 7'd0, d_q } : 23'd16383 + { 7'd0, d_q };
    end
    wire [15:0]  rfw  = (wsize < 5'd16) ? (r1_w << (5'd16 - wsize)) : (r1_w >> (wsize - 5'd16));
    wire [23:0]  rwsh = (wsize < 5'd16) ? ({ 8'd0, rfw } >> (5'd16 - wsize)) : ({ 8'd0, rfw } << (wsize - 5'd16));
    wire [23:0]  rfz  = (r1_w == 24'd0) ? 24'h7FFE00 : zclamp(r1_s);
    wire [8:0]   rsx  = (r1_w == 24'd0) ? 9'd0 : (r1_qx + vp0);
    wire [7:0]   rsy  = (r1_w == 24'd0) ? 8'd0 : (r1_qy + vp3);

    // ---- slow path: a division the 16 bits cannot hold, redone full width afterwards ---------------------------
    reg  [2:0]   sbad [0:9];             // {z, y, x} to redo
    reg          anybad;
    reg  [1:0]   sf;                     // field being redone
    reg  [1:0]   sw;                     // wait for the issue pipeline
    reg          sd_start, sneg;
    reg  [45:0]  sd_num;
    reg  [24:0]  sd_den;
    reg  [22:0]  ss_s;                   // (+-q + 0x3FFF) mod 2^23
    wire         sd_busy, sd_done;
    wire [45:0]  sd_q;
    generate if (VP)
    begin : g_sdiv
        ds_idiv #(.NW(46), .DW(25)) u_sdiv (.clk(clk), .rst(rst), .start(sd_start), .wsel(2'd0), .num(sd_num),
                                         .den(sd_den), .busy(sd_busy), .done(sd_done), .q(sd_q), .rm());
    end
    else
    begin : g_nosdiv
        assign sd_busy = 1'b0; assign sd_done = 1'b0; assign sd_q = 46'd0;
    end
    endgenerate
    wire [7:0]   ssy = sd_q[7:0] + vp3;

    always @(posedge clk)
    begin
        done <= 1'b0;
        dv_v <= 1'b0;
        sd_start <= 1'b0;
        if (p3_v)
        begin   // issue vertex p3_k's phase-p3_ph division; flag (once per vertex) what the 16 bits cannot hold
            dv_v   <= 1'b1;
            case (p3_ph)
            2'd0:    begin d_num <= { 8'd0, p3mx }; d_den <= p3den; end
            2'd1:    begin d_num <= { 8'd0, p3my }; d_den <= p3den; end
            default: begin d_num <= p3zm[39:0];     d_den <= { 1'b0, p3w }; end
            endcase
            dv_pay <= { p3_k, p3_ph, p3zn };
            if (p3_ph == 2'd0)
            begin
                sbad[p3_k] <= { kbz, kby, kbx };
                if (p3_k == 4'd0) anybad <= kbx || kby || kbz; else if (kbx || kby || kbz) anybad <= 1'b1;
            end
        end
        // Results come out in issue order and are taken in any state. The S_SLE term never matters
        // logically; it lets synthesis share one write port with the slow path.
        if (r1_v && (st != S_SLE))
        begin
            if (!sbad[r1_j][1] && (rsy > ybot)) ybot <= rsy;
            ov_r[r1_j] <= { r1_st[31:16], r1_st[15:0], c5x5(r1_col[23:16]), c5x5(r1_col[15:8]),
                            c5x5(r1_col[7:0]), rfw };
            ov_z[r1_j] <= pwbuf ? rwsh : rfz;
            ov_y[r1_j] <= rsy;
            ov_x[r1_j] <= rsx;
            rc <= rc + 4'd1;
        end
        if (rst) st <= S_IDLE;
        else case (st)
        S_IDLE:
            if (go)
            begin
                pn <= n; pwbuf <= wbuf; pattr <= attr; k <= 4'd0;
                ma <= da; mb <= db;
                if (MODE == 2)
                begin   // viewport only: facing from the cull stage
                    facing <= facing_in; culled <= 1'b0; wsize <= 5'd0; ybot <= 8'd0; anyw0 <= 1'b0; st <= S_WS;
                end
                else st <= S_NM;
            end
        S_NM:   // the six normal products, one per clock (each read three clocks after its issue)
        begin
            k <= k + 4'd1;
            case (k)
            4'd0: begin ma <= dc; mb <= dd; end
            4'd1: begin ma <= dc; mb <= de; end
            4'd2: begin ma <= df; mb <= db; p_ab <= mp; end
            4'd3: begin ma <= df; mb <= dd; p_cd <= mp; end
            4'd4: begin ma <= da; mb <= de; p_ce <= mp; end
            4'd5: p_fb <= mp;
            4'd6: p_fd <= mp;
            default:
            begin
                nx <= p_ab - p_cd;
                ny <= p_ce - p_fb;
                nz <= p_fd - mp;            // a * e
                st <= S_NORM;
            end
            endcase
        end
        S_NORM: // >> 4 (arithmetic) while any component needs more than 32 bits
            if (!fits32(nx) || !fits32(ny) || !fits32(nz))
            begin nx <= nx >>> 4; ny <= ny >>> 4; nz <= nz >>> 4; end
            else begin k <= 4'd0; ma <= ux1; mb <= nx[32:0]; st <= S_DOT; end
        S_DOT:  // dot = v1.x nx + v1.y ny + v1.w nz
        begin
            k <= k + 4'd1;
            case (k)
            4'd0: begin ma <= uy1; mb <= ny[32:0]; end
            4'd1: begin ma <= uw1; mb <= nz[32:0]; end
            4'd2: dot <= mp[63:0];
            4'd3: dot <= dot + mp[63:0];
            default: begin dot <= dot + mp[63:0]; st <= S_DEC; end
            endcase
        end
        S_DEC:
        begin
            facing <= (dot <= 64'sd0);
            if (((dot < 64'sd0) && !pattr[7]) || ((dot > 64'sd0) && !pattr[6]))
            begin
                culled <= 1'b1; degen <= 1'b0; done <= 1'b1; st <= S_IDLE;
            end
            else
            begin
                culled <= 1'b0; k <= 4'd0; wsize <= 5'd0; ybot <= 8'd0; anyw0 <= 1'b0;
                if (MODE == 1) begin degen <= 1'b0; done <= 1'b1; st <= S_IDLE; end   // cull only
                else st <= S_WS;
            end
        end
        S_WS:   // wsize over the polygon (masked w)
        begin
            if (wsz(kw) > wsize) wsize <= wsz(kw);
            if (kw == 24'd0) anyw0 <= 1'b1;
            if (k == pn - 4'd1) begin k <= 4'd0; ph <= 2'd0; rc <= 4'd0; st <= S_VX; end
            else k <= k + 4'd1;
        end
        S_VX:   // vertex k into the issue pipeline for three clocks (its x, y, z divisions)
        begin
            if (ph == 2'd2)
            begin
                ph <= 2'd0;
                if (k == pn - 4'd1) st <= S_VW;
                else k <= k + 4'd1;
            end
            else ph <= ph + 2'd1;
        end
        S_VW:   // the rest of the results (written above); ends on the last one
            if (r1_v && (rc == pn - 4'd1)) begin k <= 4'd0; st <= anybad ? S_SL : S_FIN; end
        S_SL:   // next division to redo: vertex k, lowest flagged field
            if (k == pn) st <= S_FIN;
            else if (sbad[k] == 3'd0) k <= k + 4'd1;
            else begin sw <= 2'd2; st <= S_SLP; end
        S_SLP:  // the issue pipeline holds vertex k's operands after 3 clocks
            if (sw != 2'd0) sw <= sw - 2'd1;
            else
            begin
                sd_start <= 1'b1;
                if (sbad[k][0])      begin sf <= 2'd0; sd_num <= { 14'd0, p3mx }; sd_den <= p3den; sneg <= 1'b0; sbad[k][0] <= 1'b0; end
                else if (sbad[k][1]) begin sf <= 2'd1; sd_num <= { 14'd0, p3my }; sd_den <= p3den; sneg <= 1'b0; sbad[k][1] <= 1'b0; end
                else                 begin sf <= 2'd2; sd_num <= p3zm; sd_den <= { 1'b0, p3w }; sneg <= p3zn; sbad[k][2] <= 1'b0; end
                st <= S_SLD;
            end
        S_SLD:
            if (sd_done)
            begin
                ss_s <= sneg ? 23'd16383 - sd_q[22:0] : 23'd16383 + sd_q[22:0];
                st <= S_SLE;
            end
        S_SLE:  // patch the field
        begin
            case (sf)
            2'd0: ov_x[k] <= sd_q[8:0] + vp0;
            2'd1: begin ov_y[k] <= ssy; if (ssy > ybot) ybot <= ssy; end
            default: ov_z[k] <= zclamp(ss_s);
            endcase
            st <= S_SL;
        end
        S_FIN:
        begin
            degen <= anyw0 || (ybot > 8'd192);
            done <= 1'b1;
            st <= S_IDLE;
        end
        default: st <= S_IDLE;
        endcase
    end
endmodule
