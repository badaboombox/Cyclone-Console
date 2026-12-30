// Cyclone Console - DS-style polygon unit: clip-space polygons in, fragments out
//
// Four stages, each with its own polygon:
//   A  unpack the packet, facing cull
//   B  clipper
//   C  viewport, depth, then one of the walker's four vertex RAM banks and a descriptor
//   D  walker
// Packet: header {[12:4] first line of the strip, [3:0] vertex count (3 or 4)}, then per vertex clip
// x, y, z, w (s32), colour {a, b, g, r} and {t16, s16}. The polygon's alpha is vertex 0's.
// The per-polygon configuration (cfg_*) is sampled with the header.
module ds_poly (
    input  wire          clk,
    input  wire          rst,
    input  wire          pk_valid,
    output wire          pk_ready,
    input  wire [31:0]   pk_data,
    input  wire [31:0]   cfg_attr,       // POLYGON_ATTR: 6 / 7 render back / front, 12 far-plane crossers
    input  wire          cfg_wbuf,
    input  wire [8:0]    cfg_vp0,
    input  wire [7:0]    cfg_vp3,
    input  wire [8:0]    cfg_vp4,
    input  wire [7:0]    cfg_vp5,
    input  wire [8:0]    cfg_lines,      // strip height
    input  wire [9:0]    cfg_width,      // viewport width the walker clips x to (256 / 320)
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
    output wire [20:0]   f_cov,          // AA coverage word of the edge run, f_cstart a run's first fragment (ds_walk)
    output wire          f_cstart,
    output wire          idle,
    output wire [7:0]    dbg             // stall profile, sim only (see the assign at the end)
);
    function [7:0] x5; input [4:0] c; x5 = { c, c[4:2] }; endfunction

    // Metadata that travels with the polygon: alpha, attributes, W-buffer bit, viewport, strip, width.
    localparam MW = 103;

    // A: unpack + facing cull
    localparam [2:0] A_HDR = 3'd0, A_VTX = 3'd1, A_GO = 3'd2, A_WAIT = 3'd3, A_FULL = 3'd4;
    reg  [2:0]   a_st;
    reg  [3:0]   a_n, a_vi;
    reg  [2:0]   a_wi;
    reg  [31:0]  a_wb [0:4];             // the vertex's first five words
    reg  [191:0] a_v [0:3];              // local copy: {x, y, z, w, col, st}
    reg  [MW-1:0] a_m;
    reg          a_facing;
    wire         a_last_word = (a_st == A_VTX) && pk_valid && (a_wi == 3'd5);
    assign pk_ready = (a_st == A_HDR) || (a_st == A_VTX);

    wire         c1_done, c1_culled, c1_facing, c1_degen;
    reg          c1_go;
    ds_vtx #(.MODE(1)) u_cull (
        .clk(clk), .rst(rst),
        .in_we(a_last_word), .in_idx(a_vi),
        .in_x(a_wb[0]), .in_y(a_wb[1]), .in_z(a_wb[2]), .in_w(a_wb[3]), .in_col(a_wb[4]), .in_st(pk_data),
        .go(c1_go), .n(a_n), .attr(a_m[94:63]), .wbuf(1'b0), .vp0(9'd0), .vp3(8'd0), .vp4(9'd0), .vp5(8'd0),
        .facing_in(1'b0),
        .done(c1_done), .culled(c1_culled), .facing(c1_facing), .degen(c1_degen), .out_idx(4'd0), .out_v());

    wire         b_take;                 // stage B has copied A's polygon

    always @(posedge clk)
    begin
        c1_go <= 1'b0;
        if (rst) a_st <= A_HDR;
        else case (a_st)
        A_HDR:
            if (pk_valid)
            begin
                a_n  <= pk_data[3:0];
                a_m  <= { 8'd0, cfg_attr, cfg_wbuf, cfg_vp0, cfg_vp3, cfg_vp4, cfg_vp5, pk_data[12:4], cfg_lines,
                          cfg_width };
                a_vi <= 4'd0; a_wi <= 3'd0;
                a_st <= A_VTX;
            end
        A_VTX:
            if (pk_valid)
            begin
                if (a_wi == 3'd5)
                begin
                    a_v[a_vi[1:0]] <= { a_wb[0], a_wb[1], a_wb[2], a_wb[3], a_wb[4], pk_data };
                    a_wi <= 3'd0;
                    a_vi <= a_vi + 4'd1;
                    if (a_vi == a_n - 4'd1) a_st <= A_GO;
                end
                else
                begin
                    a_wb[a_wi] <= pk_data;
                    a_wi <= a_wi + 3'd1;
                    if ((a_vi == 4'd0) && (a_wi == 3'd4)) a_m[102:95] <= pk_data[31:24];   // the polygon's alpha
                end
            end
        A_GO:
        begin
            c1_go <= 1'b1;
            a_st  <= A_WAIT;
        end
        A_WAIT:
            if (c1_done)
            begin
                a_facing <= c1_facing;
                a_st <= c1_culled ? A_HDR : A_FULL;
            end
        A_FULL:
            if (b_take) a_st <= A_HDR;
        default: a_st <= A_HDR;
        endcase
    end

    // B: clipper
    localparam [2:0] B_IDLE = 3'd0, B_LOAD = 3'd1, B_GO = 3'd2, B_WAIT = 3'd3, B_FULL = 3'd4;
    reg  [2:0]   b_st;
    reg  [3:0]   b_n, b_i, b_nout;
    reg  [MW-1:0] b_m;
    reg          b_facing;
    reg          cl_go;
    wire         cl_done, cl_rej;
    wire [3:0]   cl_nout;
    wire [255:0] cl_out;
    wire [3:0]   c_rd_idx;
    wire         c_take;
    wire [191:0] b_src = a_v[b_i[1:0]];
    // clipper word: {x, y, z, w, r, g, b (5-bit colour << 12 | 0xFFF), st}
    wire [255:0] b_word = { b_src[191:64],
                            { 15'd0, b_src[39:35], 12'hFFF }, { 15'd0, b_src[47:43], 12'hFFF },
                            { 15'd0, b_src[55:51], 12'hFFF }, b_src[31:0] };
    assign b_take = (b_st == B_LOAD) && (b_i == b_n - 4'd1);
    ds_clip u_clip (
        .clk(clk), .rst(rst), .in_we(b_st == B_LOAD), .in_idx(b_i), .in_v(b_word),
        .go(cl_go), .n(b_n), .attr(b_m[94:63]),
        .done(cl_done), .rejected(cl_rej), .n_out(cl_nout), .out_idx(c_rd_idx), .out_v(cl_out));

    always @(posedge clk)
    begin
        cl_go <= 1'b0;
        if (rst) b_st <= B_IDLE;
        else case (b_st)
        B_IDLE:
            if (a_st == A_FULL)
            begin
                b_n <= a_n; b_m <= a_m; b_facing <= a_facing; b_i <= 4'd0;
                b_st <= B_LOAD;
            end
        B_LOAD:
        begin
            if (b_i == b_n - 4'd1) b_st <= B_GO;
            else b_i <= b_i + 4'd1;
        end
        B_GO:
        begin
            cl_go <= 1'b1;
            b_st  <= B_WAIT;
        end
        B_WAIT:
            if (cl_done)
            begin
                b_nout <= cl_nout;
                b_st <= cl_rej ? B_IDLE : B_FULL;
            end
        B_FULL:
            if (c_take) b_st <= B_IDLE;
        default: b_st <= B_IDLE;
        endcase
    end

    // C: viewport / W / Z, then the walker's RAM bank and descriptor
    localparam [2:0] C_IDLE = 3'd0, C_LOAD = 3'd1, C_GO = 3'd2, C_WAIT = 3'd3, C_BANK = 3'd4, C_COPY = 3'd5,
                     C_DESC = 3'd6;
    reg  [2:0]   c_st;
    reg  [3:0]   c_n, c_i;
    reg  [MW-1:0] c_m;
    reg          c_facing, c_degen;
    reg  [1:0]   c_bk;                   // walker bank to fill next (round robin)
    reg          vp_go;
    wire         vp_done, vp_culled, vp_facing, vp_degen;
    wire [112:0] vp_out;
    // The clipper's result is read one clock ahead, because its RAM read is registered.
    assign c_rd_idx = (c_st == C_LOAD) ? c_i + 4'd1 : 4'd0;
    assign c_take = (c_st == C_LOAD) && (c_i == c_n - 4'd1);
    ds_vtx #(.MODE(2)) u_vp (
        .clk(clk), .rst(rst),
        .in_we(c_st == C_LOAD), .in_idx(c_i),
        .in_x(cl_out[255:224]), .in_y(cl_out[223:192]), .in_z(cl_out[191:160]), .in_w(cl_out[159:128]),
        .in_col({ 8'd0, x5(cl_out[48:44]), x5(cl_out[80:76]), x5(cl_out[112:108]) }), .in_st(cl_out[31:0]),
        .go(vp_go), .n(c_n), .attr(c_m[94:63]), .wbuf(c_m[62]), .vp0(c_m[61:53]), .vp3(c_m[52:45]),
        .vp4(c_m[44:36]), .vp5(c_m[35:28]), .facing_in(c_facing),
        .done(vp_done), .culled(vp_culled), .facing(vp_facing), .degen(vp_degen), .out_idx(c_i), .out_v(vp_out));

    wire         w_pd_ready;
    wire [3:0]   w_bank_free;
    // 3-entry descriptor queue in front of the walker (4 RAM banks, round robin): C parks finished polygons here
    // and goes on (the walker only takes a descriptor when its generator is idle). Entry 0 is the head.
    reg  [1:0]   qc;                     // entries
    reg  [1:0]   q_bank [0:2];
    reg          q_facing [0:2], q_wbuf [0:2];
    reg  [3:0]   q_n [0:2];
    reg  [8:0]   q_y0 [0:2], q_y1 [0:2];
    reg  [9:0]   q_width [0:2];
    reg  [7:0]   q_alpha [0:2];
    wire         q_pop  = (qc != 2'd0) && w_pd_ready;
    wire         dq_free = (qc != 2'd3) || q_pop;
    wire         c_push = (c_st == C_DESC) && dq_free;
    wire [1:0]   q_wr   = qc - { 1'b0, q_pop };      // slot the push lands in
    wire         dq_valid = (qc != 2'd0);
    // bank b referenced by a queued polygon
    wire [3:0]   q_busy = { ((qc > 2'd0) && (q_bank[0] == 2'd3)) || ((qc > 2'd1) && (q_bank[1] == 2'd3)) || ((qc > 2'd2) && (q_bank[2] == 2'd3)),
                            ((qc > 2'd0) && (q_bank[0] == 2'd2)) || ((qc > 2'd1) && (q_bank[1] == 2'd2)) || ((qc > 2'd2) && (q_bank[2] == 2'd2)),
                            ((qc > 2'd0) && (q_bank[0] == 2'd1)) || ((qc > 2'd1) && (q_bank[1] == 2'd1)) || ((qc > 2'd2) && (q_bank[2] == 2'd1)),
                            ((qc > 2'd0) && (q_bank[0] == 2'd0)) || ((qc > 2'd1) && (q_bank[1] == 2'd0)) || ((qc > 2'd2) && (q_bank[2] == 2'd0)) };
    integer qi;
    always @(posedge clk)
        if (rst) qc <= 2'd0;
        else
        begin
            if (q_pop)
                for (qi = 0; qi < 2; qi = qi + 1)
                begin
                    q_bank[qi] <= q_bank[qi + 1]; q_facing[qi] <= q_facing[qi + 1]; q_wbuf[qi] <= q_wbuf[qi + 1];
                    q_n[qi] <= q_n[qi + 1]; q_y0[qi] <= q_y0[qi + 1]; q_y1[qi] <= q_y1[qi + 1]; q_width[qi] <= q_width[qi + 1];
                    q_alpha[qi] <= q_alpha[qi + 1];
                end
            if (c_push)
            begin
                q_bank[q_wr] <= c_bk; q_n[q_wr] <= c_n; q_facing[q_wr] <= c_facing; q_wbuf[q_wr] <= c_m[62];
                q_y0[q_wr] <= c_m[27:19]; q_y1[q_wr] <= c_m[27:19] + c_m[18:10]; q_width[q_wr] <= c_m[9:0];
                q_alpha[q_wr] <= c_m[102:95];
            end
            qc <= qc + { 1'b0, c_push } - { 1'b0, q_pop };
        end

    always @(posedge clk)
    begin
        vp_go <= 1'b0;
        if (rst) begin c_st <= C_IDLE; c_bk <= 2'd0; end
        else case (c_st)
        C_IDLE:
            if (b_st == B_FULL)
            begin
                c_n <= b_nout; c_m <= b_m; c_facing <= b_facing; c_i <= 4'd0;
                c_st <= C_LOAD;
            end
        C_LOAD:
            if (c_i == c_n - 4'd1) c_st <= C_GO;
            else c_i <= c_i + 4'd1;
        C_GO:
        begin
            vp_go <= 1'b1;
            c_st  <= C_WAIT;
        end
        C_WAIT:
            if (vp_done)
            begin
                c_degen <= vp_degen;
                c_i <= 4'd0;
                c_st <= vp_degen ? C_IDLE : C_BANK;   // degenerate: no fragment
            end
        C_BANK:   // the bank must be free: the walker done with it, and not the queued polygon's
            if (w_bank_free[c_bk] && !q_busy[c_bk]) c_st <= C_COPY;
        C_COPY:
            if (c_i == c_n - 4'd1) c_st <= C_DESC;
            else c_i <= c_i + 4'd1;
        C_DESC:
            if (dq_free)
            begin
                c_bk <= c_bk + 2'd1;
                c_st <= C_IDLE;
            end
        default: c_st <= C_IDLE;
        endcase
    end

    // D: walker
    wire w_idle;
    ds_walk u_walk (
        .clk(clk), .rst(rst),
        .vw_en(c_st == C_COPY), .vw_bank(c_bk), .vw_idx(c_i), .vw_data(vp_out),
        .pd_valid(dq_valid), .pd_ready(w_pd_ready), .pd_bank(q_bank[0]), .pd_n(q_n[0]), .pd_facing(q_facing[0]),
        .pd_wbuf(q_wbuf[0]), .pd_alpha(q_alpha[0]), .pd_degen(1'b0), .pd_y0s(q_y0[0]), .pd_y1s(q_y1[0]),
        .pd_width(q_width[0]), .bank_free(w_bank_free),
        .f_valid(f_valid), .f_ready(f_ready), .f_x(f_x), .f_y(f_y), .f_z(f_z), .f_r(f_r), .f_g(f_g), .f_b(f_b),
        .f_s(f_s), .f_t(f_t), .f_edge(f_edge), .f_part(f_part), .f_alpha(f_alpha), .f_cov(f_cov),
        .f_cstart(f_cstart), .idle(w_idle));

    // Per-stage busy and wait bits, for debugging.
    assign dbg = { dq_valid && !w_pd_ready, w_pd_ready && !dq_valid, c_st == C_BANK,
                   (c_st == C_LOAD) || (c_st == C_GO) || (c_st == C_WAIT), b_st == B_FULL,
                   (b_st == B_LOAD) || (b_st == B_GO) || (b_st == B_WAIT), a_st == A_FULL,
                   (a_st == A_VTX) || (a_st == A_GO) || (a_st == A_WAIT) };
    assign idle = (a_st == A_HDR) && (b_st == B_IDLE) && (c_st == C_IDLE) && !dq_valid && w_idle;
endmodule
