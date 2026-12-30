// Cyclone Console - DS-style clip-space clipper
// The rules follow melonDS's software renderer (GPU3D.cpp), GPL-3.0-or-later, by the melonDS team.
// Clips a polygon against z, y, x (+w then -w for each) with the DS's integer rounding, including its
// colour fix-up after each plane. A polygon that crosses the far plane is dropped unless its attribute
// bit 12 is set.
// Two lanes, each with a multiplier and an iterative divider. Both vertex lists share one block RAM.
// Every vertex carries six outcode bits, so planes with nothing outside are skipped.
// IN   vertices 0..3 in order while idle: {x, y, z, w, r, g, b, {t16, s16}}; then go with n and attr
// OUT  done with rejected and n_out; vertices through out_idx while idle, one clock later
module ds_clip (
    input  wire          clk,
    input  wire          rst,
    input  wire          in_we,
    input  wire [3:0]    in_idx,
    input  wire [255:0]  in_v,
    input  wire          go,
    input  wire [3:0]    n,
    input  wire [31:0]   attr,
    output reg           done,
    output reg           rejected,
    output reg  [3:0]    n_out,
    input  wire [3:0]    out_idx,
    output wire [255:0]  out_v
);
    // word layout: [255:224] x, [223:192] y, [191:160] z, [159:128] w, [127:96] r, [95:64] g, [63:32] b, [31:0] st.
    // RAM entry: { outcode[5:0], word }; outcode bit { comp, pass } (comp 0 x, 1 y, 2 z): pass 0 c > w, pass 1 c < -w
    function signed [31:0] pc; input [255:0] v; input [1:0] c;   // position component c (0 x, 1 y, 2 z)
        case (c) 2'd0: pc = v[255:224]; 2'd1: pc = v[223:192]; default: pc = v[191:160]; endcase
    endfunction
    function signed [31:0] pw; input [255:0] v; pw = v[159:128]; endfunction
    function [5:0] ocmp; input [127:0] p; input [31:0] nwi;    // p = { x, y, z, w }; nwi = -w (s32: -(-2^31)
        reg signed [31:0] x, y, z, w, nw;                        // wraps, as C), computed a clock earlier
        begin
            x = p[127:96]; y = p[95:64]; z = p[63:32]; w = p[31:0]; nw = nwi;
            ocmp = { z < nw, z > w, y < nw, y > w, x < nw, x > w };
        end
    endfunction
    function [255:0] fix; input [255:0] v;                       // every colour: (c & ~0xFFF) + 0xFFF
        begin fix = v; fix[107:96] = 12'hFFF; fix[75:64] = 12'hFFF; fix[43:32] = 12'hFFF; end
    endfunction

    localparam [3:0] S_IDLE = 4'd0, S_PCHK = 4'd1, S_L0 = 4'd2, S_L1 = 4'd3, S_L2 = 4'd4, S_V = 4'd5, S_SEG0 = 4'd6,
                     S_MUL = 4'd7, S_MULW = 4'd8, S_DIV = 4'd9, S_DIVW = 4'd10, S_SEGE = 4'd11, S_PASS = 4'd12,
                     S_GO = 4'd13, S_MULW2 = 4'd14, S_L3 = 4'd15;
    reg  [3:0]   st;
    reg  [1:0]   comp;                   // 2, 1, 0
    reg          pass;                   // 0: +w plane, 1: -w plane
    reg          cc;                     // this coordinate's +w pass ran
    reg  [3:0]   cn, i, nd;              // list length, window position, destination count
    reg          a12;
    reg          src;                    // list being read
    reg  [5:0]   lor0, lor1;             // OR of the outcodes written to list 0 / 1
    reg  [261:0] P, C, N;                // window: L[i - 1], L[i], L[i + 1] (mod cn)
    reg          doprev, donext;         // crossings still to emit for C
    reg  [255:0] vout, nv;               // segment end (P or N), new vertex
    reg  signed [31:0] fnum, fden;
    reg  [3:0]   ak;                     // attribute step 0, 2, 4, 6
    reg  [127:0] tpos;                   // the crossing's {x, y, z, w} (clipped component = plane * w)
    reg  [31:0]  tnw;                    // its -w
    reg  [5:0]   toc;                    // its outcode
    reg          iv_we;                  // input write pipeline, stage 2
    reg  [3:0]   iv_idx;
    reg  [255:0] iv;
    reg  [31:0]  iv_nw;

    wire [5:0]   lsrc   = src ? lor1 : lor0;
    wire [2:0]   ob     = { comp, pass };
    wire [5:0]   coc    = C[261:256];
    // Outcode bit of each window vertex for the current plane, latched as it enters.
    reg          pb, cb, nb;
    wire         c_out  = cb;
    wire         p_out  = pb;
    wire         n_out_ = nb;
    wire [255:0] vin    = C[255:0];
    // Read-address operands kept in registers: cn - 1, cn == 1, and the next two vertex indices.
    reg  [3:0]   cnm1, i2, i2n;
    reg          cn1;
    wire [3:0]   i2i  = (cn == 4'd2) ? 4'd0 : 4'd2;                                   // i2 at a pass start
    wire [3:0]   i2ni = (cn == 4'd2) ? 4'd1 : ((cn == 4'd3) ? 4'd0 : 4'd3);           // i2n at a pass start

    // window advance after C is done with: the pass ends after the last vertex, else shift and read the one after next
    wire adv = ((st == S_V) && !c_out) || ((st == S_SEG0) && !doprev && !donext);

    // Block RAM with a registered read, so every read is issued one clock ahead:
    //   pass start   L[cn-1], L[0], L[1] into the prev / cur / next window
    //   during it    the vertex after next, so an advance always finds its data ready
    //   idle         the result, through out_idx
    // Reads and writes never hit the same list at the same time.
    (* ram_style = "block", no_rw_check *)
    reg  [261:0] mem [0:31];
    reg  [4:0]   ra;
    reg  [261:0] rd;
    always @*
        case (st)
        S_L0:         ra = { src, cnm1 };
        S_L1:         ra = { src, 4'd0 };
        S_L2:         ra = { src, 3'd0, !cn1 };
        S_L3:         ra = { src, i2i };
        S_IDLE:       ra = { src, out_idx };                     // idle: the result
        default:      ra = { src, adv ? i2n : i2 };              // the vertex after next, for the window advance
        endcase
    always @(posedge clk)
        rd <= mem[ra];
    assign out_v = rd[255:0];
    wire [5:0]   roc = rd[261:256];
    wire         rob = roc[ob];

    // the emitted crossing vertex: nv with the clipped component = plane * w
    reg  [255:0] t;
    reg  signed [31:0] cwv;
    always @*
    begin
        t = nv;
        cwv = pass ? -$signed(nv[159:128]) : $signed(nv[159:128]);
        case (comp) 2'd0: t[255:224] = cwv; 2'd1: t[223:192] = cwv; default: t[191:160] = cwv; endcase
    end
    // write port: the input load (idle), a copied vertex (S_V), a crossing (S_SEGE); the -w pass writes fixed colours
    reg          we;
    reg  [4:0]   wa;
    reg  [255:0] wword;
    reg  [5:0]   woc;
    always @*
    begin
        we = 1'b0; wa = { !src, nd }; wword = pass ? fix(vin) : vin; woc = coc;
        if (iv_we) begin we = 1'b1; wa = { 1'b0, iv_idx }; wword = iv; woc = ocmp(iv[255:128], iv_nw); end
        else if ((st == S_V) && !c_out) we = 1'b1;
        else if (st == S_SEGE) begin we = 1'b1; wword = pass ? fix({ tpos, nv[127:0] }) : { tpos, nv[127:0] }; woc = toc; end
    end
    always @(posedge clk)
        if (we) mem[wa] <= { woc, wword };

    // ---- the crossing arithmetic --------------------------------------------------------------------------------------
    // field f: 0 x 1 y 2 z 3 w 4 r 5 g 6 b 7 s 8 t, as s33
    function signed [32:0] fld; input [255:0] x; input [3:0] f;
        case (f)
        4'd0: fld = { x[255], x[255:224] };
        4'd1: fld = { x[223], x[223:192] };
        4'd2: fld = { x[191], x[191:160] };
        4'd3: fld = { x[159], x[159:128] };
        4'd4: fld = { x[127], x[127:96] };
        4'd5: fld = { x[95], x[95:64] };
        4'd6: fld = { x[63], x[63:32] };
        4'd7: fld = { {17{x[15]}}, x[15:0] };
        default: fld = { {17{x[31]}}, x[31:16] };
        endcase
    endfunction
    // the k-th interpolated field: the position fields other than comp (x, y, z order), then w, r, g, b, s, t
    function [3:0] fk; input [3:0] k; input [1:0] c;
        if (k < 4'd2) fk = (c == 2'd0) ? k + 4'd1 : ((c == 2'd1) ? ((k == 4'd0) ? 4'd0 : 4'd2) : k);
        else fk = k + 4'd1;   // 2 -> w (3), 3 -> r, ..., 7 -> t (8)
    endfunction
    // store field f of a vertex word: s32 wrap, or s16 for texcoords
    function [255:0] put; input [255:0] v; input [3:0] f; input [64:0] r;
        begin
            put = v;
            case (f)
            4'd0: put[255:224] = r[31:0];
            4'd1: put[223:192] = r[31:0];
            4'd2: put[191:160] = r[31:0];
            4'd3: put[159:128] = r[31:0];
            4'd4: put[127:96]  = r[31:0];
            4'd5: put[95:64]   = r[31:0];
            4'd6: put[63:32]   = r[31:0];
            4'd7: put[15:0]    = r[15:0];
            default: put[31:16] = r[15:0];
            endcase
        end
    endfunction

    // lane 1: attribute ak; lane 2: attribute ak + 1 (8 attributes per crossing -> 4 rounds)
    wire [3:0]         f_cur  = fk(ak, comp);
    wire [3:0]         f_cur2 = fk(ak + 4'd1, comp);
    wire signed [32:0] a0   = fld(vin, f_cur),  a1   = fld(vout, f_cur);
    wire signed [32:0] a0_2 = fld(vin, f_cur2), a1_2 = fld(vout, f_cur2);
    // C: s32 fields subtract in int (wrap to s32); s16 texcoords promote (no wrap)
    wire signed [32:0] dsub  = a1 - a0;
    wire signed [32:0] dd    = (f_cur >= 4'd7) ? dsub : { dsub[31], dsub[31:0] };
    wire signed [32:0] dsub2 = a1_2 - a0_2;
    wire signed [32:0] dd2   = (f_cur2 >= 4'd7) ? dsub2 : { dsub2[31], dsub2[31:0] };

    // Multipliers: (vout - vin) * fnum in two clocks, split into high and low halves.
    reg  signed [32:0] ma, ma2;
    reg  signed [31:0] mb;
    reg  signed [48:0] pph, pph2;
    reg  signed [49:0] ppl, ppl2;
    reg  signed [64:0] mp, mp2;
    always @(posedge clk)
    begin
        pph  <= ma  * $signed(mb[31:16]);
        ppl  <= ma  * $signed({ 1'b0, mb[15:0] });
        pph2 <= ma2 * $signed(mb[31:16]);
        ppl2 <= ma2 * $signed({ 1'b0, mb[15:0] });
        mp   <= ($signed({ pph,  16'd0 })) + ppl;
        mp2  <= ($signed({ pph2, 16'd0 })) + ppl2;
    end

    // Dividers: |product| / |fden| with the sign apart (truncation toward zero). Each round uses the
    // smallest quotient width that is exact for both lanes.
    reg          dv_start;
    reg  [63:0]  dv_num, dv2_num;
    reg  [31:0]  dv_den;
    reg          dv_neg, dv2_neg;
    wire         dv_busy, dv_done, dv2_busy, dv2_done;
    wire [63:0]  dv_q, dv2_q;
    wire [31:0]  dv_rm, dv2_rm;
    wire [63:0]  dvd = { 32'd0, dv_den };
    wire         f17 = ((dv_num >> 17) < dvd) && ((dv2_num >> 17) < dvd);
    wire         f25 = ((dv_num >> 25) < dvd) && ((dv2_num >> 25) < dvd);
    wire         f34 = ((dv_num >> 34) < dvd) && ((dv2_num >> 34) < dvd);
    wire [1:0]   dv_wsel = f17 ? 2'd1 : (f25 ? 2'd2 : (f34 ? 2'd0 : 2'd3));
    ds_idiv #(.NW(64), .DW(32), .QW(34), .QS(17), .QM(25)) u_div (.clk(clk), .rst(rst), .start(dv_start),
                                       .wsel(dv_wsel), .num(dv_num), .den(dv_den),
                                       .busy(dv_busy), .done(dv_done), .q(dv_q), .rm(dv_rm));
    ds_idiv #(.NW(64), .DW(32), .QW(34), .QS(17), .QM(25)) u_div2 (.clk(clk), .rst(rst), .start(dv_start),
                                        .wsel(dv_wsel), .num(dv2_num), .den(dv_den),
                                        .busy(dv2_busy), .done(dv2_done), .q(dv2_q), .rm(dv2_rm));
    wire signed [64:0] qs   = dv_neg ? -$signed({ 1'b0, dv_q }) : $signed({ 1'b0, dv_q });
    wire signed [64:0] res  = { {32{a0[32]}}, a0 } + qs;
    wire signed [64:0] qs2  = dv2_neg ? -$signed({ 1'b0, dv2_q }) : $signed({ 1'b0, dv2_q });
    wire signed [64:0] res2 = { {32{a0_2[32]}}, a0_2 } + qs2;

    // ---- control ---------------------------------------------------------------------------------------------------------
    always @(posedge clk)
    begin
        done <= 1'b0;
        dv_start <= 1'b0;
        if (we)
        begin
            if (wa[4]) lor1 <= lor1 | woc;
            else if (iv_we && (iv_idx == 4'd0)) lor0 <= woc;              // a new polygon's first vertex
            else lor0 <= lor0 | woc;
        end
        // input stage 1 (accepted while idle): the word and its -w; stage 2 = the write port
        iv_we <= in_we && (st == S_IDLE) && !rst;
        iv_idx <= in_idx; iv <= in_v; iv_nw <= -in_v[159:128];
        if (adv)
        begin
            if (i == cn - 4'd1) st <= S_PASS;
            else
            begin
                P <= C; C <= N; N <= rd; pb <= cb; cb <= nb; nb <= rob; i <= i + 4'd1; st <= S_V;
                i2 <= i2n;
                i2n <= (i2n + 4'd1 == cn) ? 4'd0 : i2n + 4'd1;
            end
        end
        if (rst) st <= S_IDLE;
        else case (st)
        S_IDLE:
            if (go)
            begin
                src <= 1'b0; cn <= n; cnm1 <= n - 4'd1; cn1 <= (n == 4'd1);
                a12 <= attr[12]; comp <= 2'd2; pass <= 1'b0; cc <= 1'b0;
                rejected <= 1'b0;
                st <= S_GO;
            end
        S_GO:   // the last input vertex's outcode is in lor0 now
            if (lor0 == 6'd0) begin n_out <= cn; done <= 1'b1; st <= S_IDLE; end   // nothing outside: as it is
            else st <= S_PCHK;
        S_PCHK: // does this pass have anything to do?
            if (!pass)
            begin
                if (lsrc[{ comp, 1'b0 }]) begin cc <= 1'b1; st <= S_L0; end
                else pass <= 1'b1;
            end
            else if (lsrc[{ comp, 1'b1 }] || cc) st <= S_L0;   // -w clips, or +w ran (its output needs the fix-up)
            else if (comp == 2'd0) begin n_out <= cn; done <= 1'b1; st <= S_IDLE; end
            else begin comp <= comp - 2'd1; pass <= 1'b0; cc <= 1'b0; end
        S_L0:   // pass start: the window (read one clock ahead), and the destination list's outcode OR cleared
        begin
            if (src) lor0 <= 6'd0; else lor1 <= 6'd0;
            st <= S_L1;
        end
        S_L1: begin P <= rd; pb <= rob; st <= S_L2; end
        S_L2: begin C <= rd; cb <= rob; st <= S_L3; end
        S_L3: begin N <= rd; nb <= rob; i <= 4'd0; i2 <= i2i; i2n <= i2ni; nd <= 4'd0; st <= S_V; end
        S_V:    // C against the plane: inside -> copied (the write port; adv moves on); outside -> its crossings
            if (!c_out) nd <= nd + 4'd1;
            else if ((comp == 2'd2) && !pass && !a12)
            begin
                rejected <= 1'b1; n_out <= 4'd0; done <= 1'b1; st <= S_IDLE;
            end
            else
            begin
                doprev <= !p_out;
                donext <= !n_out_;
                st <= S_SEG0;
            end
        S_SEG0: // next crossing of C: (C, prev) first, then (C, next); none left -> adv
            if (doprev || donext)
            begin
                vout <= doprev ? P[255:0] : N[255:0];
                if (doprev) doprev <= 1'b0; else donext <= 1'b0;
                // fnum = vin.w - plane * vin.c; fden = fnum - (vout.w - plane * vout.c) (s32 wraps)
                begin : fn
                    reg signed [31:0] fi, fo;
                    reg [255:0] vo;
                    vo = doprev ? P[255:0] : N[255:0];
                    fi = pass ? (pw(vin) + pc(vin, comp)) : (pw(vin) - pc(vin, comp));
                    fo = pass ? (pw(vo) + pc(vo, comp)) : (pw(vo) - pc(vo, comp));
                    fnum <= fi;
                    fden <= fi - fo;
                end
                ak <= 4'd0;
                st <= S_MUL;
            end
        S_MUL:
        begin
            ma <= dd; ma2 <= dd2; mb <= fnum;
            if (ak == 4'd4) begin tpos <= t[255:128]; tnw <= -nv[159:128]; end   // positions, w final
            st <= S_MULW;
        end
        S_MULW:
        begin
            if (ak == 4'd4) toc <= ocmp(tpos, tnw);
            st <= S_MULW2;
        end
        S_MULW2:  // the partial products summed into mp / mp2
            st <= S_DIV;
        S_DIV:
        begin
            dv_num  <= mp[64] ? -mp[63:0] : mp[63:0];
            dv2_num <= mp2[64] ? -mp2[63:0] : mp2[63:0];
            dv_den  <= fden[31] ? -fden : fden;
            dv_neg  <= mp[64] ^ fden[31];
            dv2_neg <= mp2[64] ^ fden[31];
            dv_start <= 1'b1;
            st <= S_DIVW;
        end
        S_DIVW:   // both dividers run the same width from the same start
            if (dv_done)
            begin
                nv <= put(put(nv, f_cur, res), f_cur2, res2);
                if (ak == 4'd6) st <= S_SEGE;
                else begin ak <= ak + 4'd2; st <= S_MUL; end
            end
        S_SEGE: // the crossing written by the write port
        begin
            nd <= nd + 4'd1;
            st <= S_SEG0;
        end
        S_PASS: // the pass's output becomes the list
        begin
            src <= !src; cn <= nd; cnm1 <= nd - 4'd1; cn1 <= (nd == 4'd1);
            if (nd == 4'd0)
            begin
                rejected <= 1'b1; n_out <= 4'd0; done <= 1'b1; st <= S_IDLE;
            end
            else if (!pass) begin pass <= 1'b1; st <= S_PCHK; end
            else if (comp == 2'd0) begin n_out <= nd; done <= 1'b1; st <= S_IDLE; end
            else begin comp <= comp - 2'd1; pass <= 1'b0; cc <= 1'b0; st <= S_PCHK; end
        end
        default: st <= S_IDLE;
        endcase
    end
endmodule
