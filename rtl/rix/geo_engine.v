// Cyclone Console - geometry engine: geo_fetch -> geo_xform
//
// The MCU hands over an object (matrix, vertex and index addresses, count) and the engine sends its
// transformed polygons to tsu_cmd.

// Output stage: whole primitives only. Words are written speculatively and committed or rolled back
// when the primitive is complete. A primitive is dropped if
//   - a clip coordinate doesn't fit s32
//   - all its vertices are outside the same clip plane
//   - it faces away, with a clear margin
//   - it misses the current strip, with a 2-row margin
// The filters are conservative; the DS polygon unit makes the exact decision.
//
// Per vertex, 8 internal words: +0 screen {y, x} in 1/32 px, +1 flags, +2..+7 the polygon packet's
// 6 words, which are the only ones sent. m_axis_tuser = quad, tlast on the 18th or 24th word.
//
// Post-transform cache: transformed vertices are kept by index (direct-mapped, cleared at every start),
// so each vertex is transformed once per object.
module geo_engine #(
    parameter CACHE_IDX_BITS = 5,
    parameter OUT_DEPTH_LG   = 9,    // 512 words, ~28 triangles
    // Post-transform cache: 64 entries in one block RAM. Must match SRH_GEO_PC_ENTRIES in srh_geo.h.
    parameter PC_IDX_BITS    = 6,
    // Transform lanes: vertices in flight at once.
`ifdef SRH_XF_LANES1
    parameter XF_LANES       = 1
`else
    parameter XF_LANES       = 2
`endif
) (
    input  wire        aclk,
    input  wire        resetn,

    // Config window:
    //   0x00-0x15  clip matrix (row-major), viewport
    //   0x20-0x22  vertex base, index base, primitive count + flags
    //   0x23       record base (transform once)
    //   0x24       lit colour array
    // Fetch addresses are byte addresses, transform values are raw float bits.
    input  wire        cfg_we,
    input  wire [5:0]  cfg_addr,
    input  wire [31:0] cfg_data,

    input  wire        start,
    output wire        busy,
    // Low once the walk is over, even if finished triangles are still in the output buffer, so the next
    // object can already be set up.
    output wire        walk_busy,

    // Strip window for the out-of-strip reject, sampled at start. strip_lines = 0 turns it off.
    input  wire [10:0] strip_start,
    input  wire [10:0] strip_lines,

    // SDRAM, sdram_mux D-side protocol
    output wire        m_req,
    output wire        m_we,
    output wire        m_burst,
    output wire [21:0] m_addr,
    output wire [31:0] m_wdata,     // vertex store records
    input  wire        m_ready,
    input  wire [31:0] m_rdata,
    input  wire        m_rvalid,
    input  wire        m_wdone,

    // Whole primitives, 6 words per vertex. tlast marks the primitive's last word.
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,
    output wire        m_axis_tlast,
    output wire [31:0] m_axis_tdata,
    output wire        m_axis_tuser,    // DS: this word's primitive is a quad (24 words); 0 when DS = 0

    // Event counters (wrapping). Only dbg_outcoded is read in the SoC.
    output wire [15:0] dbg_xformed,
    output reg  [15:0] dbg_rejected,   // triangles dropped by the reject
    output reg  [15:0] dbg_culled,     // triangles dropped by the back-face cull
    output reg  [15:0] dbg_stripped,   // triangles dropped as outside the strip
    output reg  [15:0] dbg_outcoded    // DS: primitives dropped by the outcode trivial reject
);
    /* DS: a vertex is 8 internal words (0..KL) */
    localparam [2:0] KL = 3'd7;
    wire        v_tvalid, v_tready, v_tfirst, v_ttok, v_tflag, v_tquad;
    wire [31:0] v_tdata;
    wire [15:0] v_tindex;
    wire [4:0]  v_tslot;

    wire        fetch_busy, xform_busy;
    // geo_fetch's side of the run-ahead FIFO.
    wire        f_tvalid, f_tready, f_tfirst, f_ttok, f_tflag, f_tquad;
    wire [31:0] f_tdata;
    wire [15:0] f_tindex;
    wire [4:0]  f_tslot;
    // Matrix palette load, geo_fetch -> pal_ram.
    wire        f_pal_we;
    wire [8:0]  f_pal_wa;
    wire [31:0] f_pal_wd;
    // transform-once store queue -> geo_fetch's write client (below)
    wire        st_valid, st_take, st_wbusy;
    wire [53:0] st_head;

    // First word of each primitive. Not used here.
    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_tfirst = v_tfirst;
    /* verilator lint_on UNUSEDSIGNAL */

    geo_fetch #(.CACHE_IDX_BITS(CACHE_IDX_BITS), .PC_IDX_BITS(PC_IDX_BITS)) u_fetch (
        .aclk(aclk), .resetn(resetn),
        .cfg_we(cfg_we && cfg_addr[5]),
        .cfg_addr(cfg_addr[2:0]),         // 0x24 = lit colour word
        .cfg_data(cfg_data),
        .start(start),
        .busy(fetch_busy),
        .m_req(m_req), .m_we(m_we), .m_burst(m_burst), .m_addr(m_addr),
        .m_wdata(m_wdata),
        .m_ready(m_ready), .m_rdata(m_rdata), .m_rvalid(m_rvalid),
        .m_wdone(m_wdone),
        .wr_valid(st_valid), .wr_addr(st_head[53:32]), .wr_data(st_head[31:0]),
        .wr_take(st_take), .wr_busy(st_wbusy),
        .pal_we(f_pal_we), .pal_wa(f_pal_wa), .pal_wd(f_pal_wd),
        .m_axis_tvalid(f_tvalid),
        .m_axis_tready(f_tready),
        .m_axis_tdata(f_tdata),
        .m_axis_tfirst(f_tfirst),
        .m_axis_tindex(f_tindex),
        .m_axis_tslot(f_tslot),
        .m_axis_ttok(f_ttok),
        .m_axis_tflag(f_tflag),
        .m_axis_tquad(f_tquad),
        /* verilator lint_off PINCONNECTEMPTY */
        .dbg_sdwait(), .dbg_vertices(), .dbg_hits(), .dbg_misses()   // simulation only
        /* verilator lint_on PINCONNECTEMPTY */
    );

    // Run-ahead FIFO: the fetch keeps going while vertices are being transformed. The head is registered
    // for timing, with a bypass when the FIFO is empty.
    localparam FQ_LG = 4;
    reg  [56:0]    fq [0:(1 << FQ_LG) - 1];       // {tquad, tslot, ttok, tflag, tfirst, tindex, tdata}
    reg  [FQ_LG:0] fq_w, fq_r;
    reg  [56:0]    fq_head;
    reg            fq_hv;
    // Sized explicitly, so the difference wraps correctly.
    wire [FQ_LG:0] fq_cnt = fq_w - fq_r;
    wire fq_empty  = (fq_cnt == {(FQ_LG+1){1'b0}});
    wire fq_full   = fq_cnt[FQ_LG];
    wire fq_in     = f_tvalid && f_tready;
    wire fq_pop    = v_tvalid && v_tready;
    wire fq_hfree  = !fq_hv || fq_pop;            // the head may be (re)loaded
    wire fq_direct = fq_in && fq_empty && fq_hfree;
    wire fq_wr     = fq_in && !fq_direct;
    wire fq_rd     = !fq_empty && fq_hfree;
    wire fq_busy   = fq_hv || !fq_empty;
    assign f_tready = !fq_full;
    assign v_tvalid = fq_hv;
    assign {v_tquad, v_tslot, v_ttok, v_tflag, v_tfirst, v_tindex, v_tdata} = fq_head;

    always @(posedge aclk)
        if (fq_wr)
            fq[fq_w[FQ_LG-1:0]] <= {f_tquad, f_tslot, f_ttok, f_tflag, f_tfirst, f_tindex, f_tdata};

    always @(posedge aclk)
        if (!resetn)
        begin
            fq_w    <= {(FQ_LG+1){1'b0}};
            fq_r    <= {(FQ_LG+1){1'b0}};
            fq_hv   <= 1'b0;
            fq_head <= 57'd0;
        end
        else
        begin
            if (fq_wr) fq_w <= fq_w + 1'b1;
            if (fq_rd)
            begin
                fq_head <= fq[fq_r[FQ_LG-1:0]];
                fq_hv   <= 1'b1;
                fq_r    <= fq_r + 1'b1;
            end
            else if (fq_direct)
            begin
                fq_head <= {f_tquad, f_tslot, f_ttok, f_tflag, f_tfirst, f_tindex, f_tdata};
                fq_hv   <= 1'b1;
            end
            else if (fq_pop)
                fq_hv <= 1'b0;
        end

    // ---- output buffer state (declared ahead of the throttle that reads it)
    localparam DEPTH = 1 << OUT_DEPTH_LG;
    // wp = speculative write, cp = committed write, rp = read. One extra bit tells full from empty.
    reg  [OUT_DEPTH_LG:0] wp, cp, rp;
    reg                   ov;          // output register holds a word (odata: declared with the buffer, below)
    wire [OUT_DEPTH_LG:0] used = wp - rp;
    // Two transform lanes.
    //   Issue     takes the next vertex: a cache miss goes to a free lane, a hit is queued. Both enter an
    //             in-order completion queue.
    //   Complete  works through the queue in order: writes a miss to the output, the cache and the store
    //             queue, and reads a hit from the cache.
    // Replayed records and tokens run one at a time, with the queue empty.
    localparam NL = XF_LANES;
    localparam CQ_LG = 2;                                   // completion queue: 4 entries
    reg  [CQ_LG:0] cq_w, cq_r;
    wire [CQ_LG:0] cq_cnt   = cq_w - cq_r;
    wire           cq_full  = cq_cnt[CQ_LG];
    wire           cq_empty = (cq_cnt == {(CQ_LG+1){1'b0}});

    // Room check (registered, conservative): every queued entry's words, this vertex and one more.
    localparam [OUT_DEPTH_LG+1:0] ROOM_PAD = 18;
    wire [CQ_LG+3:0]        cq6       = {1'b0, cq_cnt, 2'b00} + {2'b00, cq_cnt, 1'b0};
    wire [OUT_DEPTH_LG+1:0] room_need = {1'b0, used} + {{(OUT_DEPTH_LG-CQ_LG-2){1'b0}}, cq6} + ROOM_PAD;
    reg                     room;
    always @(posedge aclk)
        room <= !resetn || (room_need <= {1'b0, DEPTH[OUT_DEPTH_LG:0]});

    // ---- post-transform cache (see the header) -----------------------------
    localparam PC_N = 1 << PC_IDX_BITS;
    localparam [2:0] PC_WAIT  = 3'd0,   // next vertex's word 0 from geo_fetch
                     PC_FEED  = 3'd1,   // miss: its 4 words into its lane
                     PC_XOUT  = 3'd2,   // (unused)
                     PC_DISC  = 3'd3,   // hit: drop its 4 raw words (the hit is already queued)
                     PC_HOUT  = 3'd4,   // REUSE token hit: 6 BRAM reads issued
                     PC_HLAST = 3'd5,   // REUSE token hit: the 6th word lands
                     PC_RIN   = 3'd6,   // REUSE miss: a stored record's 6 words -> buffer + cache
                     PC_PAL   = 3'd7;   // PALETTE miss, new slot: its matrix -> the lane's cfg 0-15
    reg  [2:0]             pc_st;
    reg  [1:0]             pc_k3;       // raw words fed / dropped, 0..3 (16 B vertex)
    reg  [2:0]             pc_k6;       // REUSE paths: words, 0..KL
    reg                    pc_q;        // REUSE paths: the vertex's primitive is a quad (DS)
    reg  [PC_IDX_BITS-1:0] pc_e;        // this vertex's entry
    reg  [15:0]            pc_idx;      // this vertex's index
    reg                    pc_lane;     // the lane this miss goes to (PC_PAL / PC_FEED)
    reg                    pc_rv;       // REUSE token hit: a BRAM word lands this cycle
    reg  [31:0]            pc_rd;       // BRAM read data (registered)
    reg  [PC_N-1:0]        pc_val;      // flops: cleared on every start
    reg  [31:0]            pc_data [0:PC_N*8-1];   // BRAM: {entry, word}
    reg  [15:0]            pc_tag  [0:PC_N-1];     // LUT-RAM

    wire [PC_IDX_BITS-1:0] v_e = v_tindex[PC_IDX_BITS-1:0];
    // The cache lookup is registered for timing. pc_hv says the result still belongs to the current head.
    reg  pc_hit, pc_hv;
    wire pc_head_new;                    // the fetch FIFO's head is (re)loaded this cycle (assigned below)
    wire pc_tag_wr;                      // a tag / valid bit changes at this cycle's edge (assigned below)

    // ---- lanes: who owes, who is free ----------------------------------------
    reg  [NL-1:0]   ln_owed;            // a miss went to the lane and its 6 words are not all taken yet
    wire [NL-1:0]   ln_ready, ln_busy, ln_ov;
    wire [33*NL-1:0] ln_head;           // each lane FIFO's head {user, data}
    wire [16*NL-1:0] ln_nv;             // each lane's vertex count
    wire            lane_free = !ln_owed[0] || ((NL > 1) && !ln_owed[NL-1]);
    wire            lane_pick = (NL > 1) && ln_owed[0];   // lane 0 if free, else lane 1

    // ---- completion side state (declared here: the issue side's accept reads it) --
    localparam [1:0] C_IDLE = 2'd0, C_MISS = 2'd1, C_HIT = 2'd2;
    reg  [1:0]             c_st;
    // Nothing queued or completing.
    wire                   c_idle = (c_st == C_IDLE) && cq_empty && !c_rv;

    // The issue side may accept the next vertex.
    reg  st_room;
    wire pc_accept = v_tvalid && room && !start &&
                     (reuse_on ? c_idle : (pc_hv && !cq_full && (pc_hit || (lane_free && (!store_on || st_room)))));
    assign pc_head_new = fq_rd || fq_direct;
    assign pc_tag_wr   = start
                      || ((pc_st == PC_WAIT) && pc_accept && !reuse_on && !pc_hit)   // a miss's tag + valid, at issue
                      || ((pc_st == PC_RIN) && v_tvalid);                            // a REUSE record's tag / valid
    always @(posedge aclk)
    begin
        pc_hit <= pc_val[v_e] && (pc_tag[v_e] == v_tindex);
        pc_hv  <= resetn && fq_hv && !pc_head_new && !pc_tag_wr;
    end
    assign v_tready = ((pc_st == PC_FEED) && ln_ready[pc_lane]) || (pc_st == PC_DISC)
                   || ((pc_st == PC_WAIT) && reuse_on && v_ttok && pc_accept)
                   || (pc_st == PC_RIN);

    // Transform once per frame: an object that spans several strips is walked once per strip. The first
    // walk (STORE) also writes each transformed vertex to SDRAM as a 32-byte record at
    // store_base + index * 32, and later walks (REUSE) read those instead of transforming again.
    // Config 0x22: [26] STORE, [27] REUSE. walk_busy holds until every record is written.
    reg        store_on, reuse_on, pal_on;
    reg [21:0] store_base_w;
    always @(posedge aclk)
        if (!resetn)
            { pal_on, reuse_on, store_on } <= 3'b000;
        else if (cfg_we && (cfg_addr == 6'h22))
            { pal_on, reuse_on, store_on } <= { cfg_data[25], cfg_data[27:26] };
    always @(posedge aclk)
        if (cfg_we && (cfg_addr == 6'h23))
            store_base_w <= cfg_data[23:2];

    localparam STQ_LG = 6;                // 64 words
    /* words per record pushed: the 8 internal words (DS: no flag word) */
    localparam REC_W = 8;
    localparam [STQ_LG:0] STQ_ROOM = (1 << STQ_LG) - REC_W * XF_LANES - 3;
    reg  [53:0] stq [0:(1 << STQ_LG) - 1];   // {word address, data}
    reg  [STQ_LG:0] stq_w, stq_r;
    wire [STQ_LG:0] stq_cnt = stq_w - stq_r;
    assign      st_valid = (stq_cnt != {(STQ_LG+1){1'b0}});
    assign      st_head  = stq[stq_r[STQ_LG-1:0]];
    // Registered and conservative: leaves room for the records of every miss in flight.
    always @(posedge aclk)
        st_room <= !resetn || (stq_cnt <= STQ_ROOM);

    // completion side: the cq head and the lane it waits for
    reg                    cq_k [0:(1 << CQ_LG) - 1];   // 1 = HIT, 0 = MISS
    reg                    cq_l [0:(1 << CQ_LG) - 1];   // MISS: its lane
    reg  [PC_IDX_BITS-1:0] cq_e [0:(1 << CQ_LG) - 1];   // the cache entry
    reg  [15:0]            cq_i [0:(1 << CQ_LG) - 1];   // MISS: its index (record address)
    reg                    cq_q [0:(1 << CQ_LG) - 1];   // DS: its primitive is a quad
    reg  [2:0]             c_k;                          // word, 0..KL
    reg                    c_l;
    reg                    c_q;
    reg  [PC_IDX_BITS-1:0] c_e;
    reg  [15:0]            c_i;
    reg                    c_rv;                         // a HIT's BRAM word lands this cycle
    wire [32:0]            c_lhead;
    wire                   c_lv;
    generate if (NL > 1) begin : g_csel2
        assign c_lhead = c_l ? ln_head[65:33] : ln_head[32:0];
        assign c_lv    = c_l ? ln_ov[1] : ln_ov[0];
    end else begin : g_csel1
        assign c_lhead = ln_head[32:0];
        assign c_lv    = ln_ov[0];
    end endgenerate
    wire                   c_mbeat = (c_st == C_MISS) && c_lv;   // a lane word -> the buffer this cycle
    wire [NL-1:0]          c_pop;                                // per lane: its FIFO head taken
    genvar gp;
    generate for (gp = 0; gp < NL; gp = gp + 1) begin : g_pop
        assign c_pop[gp] = c_mbeat && (c_l == gp);
    end endgenerate

    wire [21:0] st_rec   = store_base_w + {3'd0, c_i, 3'b000};
    wire        st_beat  = store_on && c_mbeat;
    always @(posedge aclk)
    begin
        if (st_beat)   // record word 1 + k (DS: word k, no flag word)
            stq[stq_w[STQ_LG-1:0]] <= { st_rec + {19'd0, c_k}, c_lhead[31:0] };
    end
    always @(posedge aclk)
        if (!resetn)
        begin
            stq_w    <= {(STQ_LG+1){1'b0}};
            stq_r    <= {(STQ_LG+1){1'b0}};
        end
        else
        begin
            if (st_beat) stq_w <= stq_w + 1'b1;   // one push a cycle
            if (st_take) stq_r <= stq_r + 1'b1;
        end

    // Matrix palette: a draw with 0x22 [25] can use up to 32 matrices, loaded from SDRAM before the walk.
    // Each vertex carries its slot, and a lane reloads its matrix when the slot changes.
    reg  [31:0] pal_ram [0:511];
    reg  [31:0] pal_rd;
    reg  [4:0]  pal_k;                    // PC_PAL: reads issued, 0..16
    reg         pal_rv;                   // pal_rd holds word pal_rk
    reg  [3:0]  pal_rk;
    reg  [4:0]  ln_slot [0:NL-1];         // the slot whose matrix each lane holds
    reg  [NL-1:0] ln_sv;                  // ln_slot is valid
    wire        pal_need = pal_on && (!ln_sv[lane_pick] || (ln_slot[lane_pick] != v_tslot));
    always @(posedge aclk)
        if (f_pal_we) pal_ram[f_pal_wa] <= f_pal_wd;
    always @(posedge aclk)
        pal_rd <= pal_ram[{v_tslot, pal_k[3:0]}];
    always @(posedge aclk)
        if (!resetn)
            pal_rv <= 1'b0;
        else
        begin
            pal_rv <= (pc_st == PC_PAL) && !pal_k[4];
            pal_rk <= pal_k[3:0];
        end

    // ---- ISSUE side --------------------------------------------------------------
    integer li;
    always @(posedge aclk)
    begin
        if (!resetn)
        begin
            pc_st       <= PC_WAIT;
            pc_val      <= {PC_N{1'b0}};
            pc_rv       <= 1'b0;
            ln_sv       <= {NL{1'b0}};
            ln_owed     <= {NL{1'b0}};
            cq_w        <= {(CQ_LG+1){1'b0}};
        end
        else
        begin
            pc_rv <= 1'b0;
            if (start)
            begin
                pc_val <= {PC_N{1'b0}};          // new object, new matrix
                ln_sv  <= {NL{1'b0}};            // its cfg write replaced the loaded ones
            end
            // the completion side frees a lane with its 6th word (never the lane this cycle's issue takes: that one is free)
            for (li = 0; li < NL; li = li + 1)
                if (c_pop[li] && (c_k == KL)) ln_owed[li] <= 1'b0;
            case (pc_st)
            PC_WAIT:
                if (pc_accept)
                begin
                    pc_e   <= v_e;
                    pc_idx <= v_tindex;
                    pc_k3  <= 2'd0;
                    pc_k6  <= 3'd0;
                    pc_q   <= v_tquad;
                    if (reuse_on && v_ttok)
                    begin
                        /* REUSE token, taken this cycle (v_tready): geo_fetch's
                         * shadow tags guarantee the hit */
                        pc_st       <= PC_HOUT;
                    end
                    else if (reuse_on)
                        pc_st <= PC_RIN;          // REUSE miss: the stored record
                    else if (pc_hit)
                    begin
                        cq_k[cq_w[CQ_LG-1:0]] <= 1'b1;
                        cq_e[cq_w[CQ_LG-1:0]] <= v_e;
                        cq_q[cq_w[CQ_LG-1:0]] <= v_tquad;
                        cq_w  <= cq_w + 1'b1;
                        pc_st <= PC_DISC;
                    end
                    else
                    begin
                        pc_lane              <= lane_pick;
                        ln_owed[lane_pick]   <= 1'b1;
                        pc_val[v_e]          <= 1'b1;          // a later reference hits (queued behind this miss)
                        cq_k[cq_w[CQ_LG-1:0]] <= 1'b0;
                        cq_l[cq_w[CQ_LG-1:0]] <= lane_pick;
                        cq_e[cq_w[CQ_LG-1:0]] <= v_e;
                        cq_i[cq_w[CQ_LG-1:0]] <= v_tindex;
                        cq_q[cq_w[CQ_LG-1:0]] <= v_tquad;
                        cq_w  <= cq_w + 1'b1;
                        if (pal_need)
                        begin
                            pal_k <= 5'd0;            // its matrix first (PC_PAL)
                            pc_st <= PC_PAL;
                        end
                        else
                            pc_st <= PC_FEED;
                    end
                end
            PC_PAL:
            begin
                // 16 reads; the last word is written in the cycle pal_k reaches 16.
                if (!pal_k[4])
                    pal_k <= pal_k + 5'd1;
                else
                begin
                    ln_slot[pc_lane] <= v_tslot;
                    ln_sv[pc_lane]   <= 1'b1;
                    pc_st            <= PC_FEED;
                end
            end
            PC_FEED:
                if (v_tvalid && ln_ready[pc_lane])
                begin
                    if (pc_k3 == 2'd3) pc_st <= PC_WAIT;   // the lane has it: the next vertex may issue
                    else pc_k3 <= pc_k3 + 2'd1;
                end
            PC_DISC:
                if (v_tvalid)
                begin
                    if (pc_k3 == 2'd3) pc_st <= PC_WAIT;
                    else pc_k3 <= pc_k3 + 2'd1;
                end
            PC_HOUT:
            begin
                pc_rv <= 1'b1;                   // word pc_k6 lands next cycle
                if (pc_k6 == KL) pc_st <= PC_HLAST;
                pc_k6 <= pc_k6 + 3'd1;
            end
            PC_HLAST:
                pc_st <= PC_WAIT;
            PC_RIN:
                if (v_tvalid)
                begin
                    if (pc_k6 == KL)
                    begin
                        pc_val[pc_e] <= 1'b1;    // complete: may hit from now on
                        pc_st        <= PC_WAIT;
                    end
                    pc_k6 <= pc_k6 + 3'd1;
                end
            default:
                pc_st <= PC_WAIT;
            endcase
        end
    end

    // ---- COMPLETION side ---------------------------------------------------------
    always @(posedge aclk)
    begin
        if (!resetn)
        begin
            c_st <= C_IDLE;
            cq_r <= {(CQ_LG+1){1'b0}};
            c_rv <= 1'b0;
        end
        else
        begin
            c_rv <= 1'b0;
            case (c_st)
            C_IDLE:
                if (!cq_empty)
                begin
                    c_e <= cq_e[cq_r[CQ_LG-1:0]];
                    c_l <= cq_l[cq_r[CQ_LG-1:0]];
                    c_i <= cq_i[cq_r[CQ_LG-1:0]];
                    c_q <= cq_q[cq_r[CQ_LG-1:0]];
                    c_k <= 3'd0;
                    if (cq_k[cq_r[CQ_LG-1:0]])
                    begin
                        c_st <= C_HIT;
                    end
                    else
                        c_st <= C_MISS;
                end
            C_MISS:
                if (c_lv)
                begin
                    if (c_k == KL)
                    begin
                        cq_r <= cq_r + 1'b1;
                        c_st <= C_IDLE;          // the next entry loads next cycle
                    end
                    c_k <= c_k + 3'd1;
                end
            C_HIT:
            begin
                c_rv <= 1'b1;                    // word c_k lands next cycle
                if (c_k == KL)
                begin
                    cq_r <= cq_r + 1'b1;
                    c_st <= C_IDLE;              // ... and the last word lands in C_IDLE (c_rv, see c_idle)
                end
                c_k <= c_k + 3'd1;
            end
            default:                             // unreachable (value 3)
                c_st <= C_IDLE;
            endcase
        end
    end

    /* tag: written at a miss's ISSUE (so a later reference hits, queued behind it) or with a REUSE record's
     * first word */
    always @(posedge aclk)
        if ((pc_st == PC_WAIT) && pc_accept && !reuse_on && !pc_hit)
            pc_tag[v_e] <= v_tindex;
        else if ((pc_st == PC_RIN) && v_tvalid && (pc_k6 == 3'd0))
            pc_tag[pc_e] <= pc_idx;

    // Cache data RAM: written by a completing miss or a record, read by a hit.
    always @(posedge aclk)
        if (c_mbeat)
            pc_data[{c_e, c_k}] <= c_lhead[31:0];
        else if ((pc_st == PC_RIN) && v_tvalid)
            pc_data[{pc_e, pc_k6}] <= v_tdata;
    always @(posedge aclk)
        pc_rd <= pc_data[(c_st == C_HIT) ? {c_e, c_k} : {pc_e, pc_k6}];

    // ---- the lanes -----------------------------------------------------------------
    /* cfg: the draw's own writes go to every lane; a PALETTE matrix (PC_PAL) only to the lane taking the miss */
    genvar gl;
    generate for (gl = 0; gl < NL; gl = gl + 1) begin : g_lane
        wire        x_v, x_u, x_rdy, x_bsy;
        wire [31:0] x_d;
        wire [15:0] x_nv;
        /* verilator lint_off UNUSEDSIGNAL */
        wire        x_last;              // the completion side counts its own words
        /* verilator lint_on UNUSEDSIGNAL */
        geo_xform u_geo (
            .aclk(aclk), .resetn(resetn),
            .cfg_we((cfg_we && !cfg_addr[5]) || (pal_rv && (pc_lane == gl))),
            .cfg_addr(pal_rv ? {1'b0, pal_rk} : cfg_addr[4:0]),
            .cfg_data(pal_rv ? pal_rd : cfg_data),
            // gating tvalid is enough: geo_xform loads on tvalid in ST_LOAD
            .s_axis_tvalid((pc_st == PC_FEED) && (pc_lane == gl) && v_tvalid),
            .s_axis_tready(x_rdy),
            .s_axis_tdata(v_tdata),
            .m_axis_tvalid(x_v),
            .m_axis_tlast(x_last),
            .m_axis_tdata(x_d),
            .m_axis_tuser(x_u),
            .busy(x_bsy),
            .dbg_vertices(x_nv)
        );
        // its output FIFO: 8 words, never more than one vertex (6; DS 8 = exactly full) in it
        reg  [32:0] lf [0:7];
        reg  [3:0]  lf_w, lf_r;
        always @(posedge aclk)
            if (x_v) lf[lf_w[2:0]] <= {x_u, x_d};
        always @(posedge aclk)
            if (!resetn)
            begin
                lf_w <= 4'd0;
                lf_r <= 4'd0;
            end
            else
            begin
                if (x_v)        lf_w <= lf_w + 4'd1;
                if (c_pop[gl])  lf_r <= lf_r + 4'd1;
            end
        assign ln_ready[gl]          = x_rdy;
        assign ln_busy[gl]           = x_bsy;
        assign ln_ov[gl]             = (lf_w != lf_r);
        assign ln_head[gl*33 +: 33]  = lf[lf_r[2:0]];
        assign ln_nv[gl*16 +: 16]    = x_nv;
    end endgenerate
    assign xform_busy  = |ln_busy;
    generate if (NL > 1) begin : g_nv2
        assign dbg_xformed = ln_nv[15:0] + ln_nv[31:16];
    end else begin : g_nv1
        assign dbg_xformed = ln_nv[15:0];
    end endgenerate

    // ---- output buffer: speculative write, commit or roll back per triangle (DS: per primitive)
    localparam OW = 33;   // DS: {quad, word}
    reg [OW-1:0] obuf [0:DEPTH-1];
    reg [2:0]  wv;          // word within vertex, 0..KL
    reg [1:0]  vn;          // vertex within triangle, 0..2 (DS quad 0..3)
    reg [4:0]  rIdx;        // word within triangle on the READ side, 0..17 (DS quad 0..23)

    /* The buffer's input: a completing miss's lane word, a completing hit's BRAM word, a REUSE record word or a
     * REUSE token hit's BRAM word. Exactly one source is live at a time. */
    wire        o_valid = c_mbeat || c_rv || ((pc_st == PC_RIN) && v_tvalid) || pc_rv;
    wire [31:0] o_data  = c_mbeat ? c_lhead[31:0] : (pc_st == PC_RIN) ? v_tdata : pc_rd;
    /* DS: the word's primitive is a quad (the completion side's entry, else the REUSE path's vertex) */
    wire        o_quad  = (c_mbeat || c_rv) ? c_q : pc_q;
    /* DS: internal words 0 (screen) and 1 (flags) stay here; 2..7 are the packet's and go into the buffer */
    wire        obw     = o_valid && (wv >= 3'd2);

    wire triEnd = (wv == KL) && (vn == (o_quad ? 2'd3 : 2'd2));

    /* DS: the primitive's flags, gathered from each vertex's word 1 (vertex 0 restarts them). Read at triEnd, at
     * least 6 beats after the last vertex's word 1. */
    reg        pBad, pKnown, pSafe;
    reg  [5:0] pOc;
    always @(posedge aclk)
        if (o_valid && (wv == 3'd1))
        begin
            pBad   <= ((vn == 2'd0) ? 1'b0 : pBad)   | o_data[0];
            pKnown <= ((vn == 2'd0) ? 1'b1 : pKnown) & o_data[1];
            pSafe  <= ((vn == 2'd0) ? 1'b1 : pSafe)  & o_data[2];
            pOc    <= ((vn == 2'd0) ? 6'h3F : pOc)   & o_data[8:3];
        end

    // Back-face pre-cull from the screen positions:
    //   area  = (x2-x0)(y1-y0) - (y2-y0)(x1-x0)
    //   front = CW ? area > 0 : area < 0
    // Settings come with the primitive count word: [28] cull back, [29] cull front, [30] front is CW.
    reg cullBack, cullFront, frontCW;
    always @(posedge aclk)
        if (!resetn)
            { frontCW, cullFront, cullBack } <= 3'b000;
        else if (cfg_we && (cfg_addr == 6'h22))
            { frontCW, cullFront, cullBack } <= cfg_data[30:28];

    // Vertex 2 is registered before the area is computed; it has settled before the primitive ends.
    reg  signed [15:0] cx0, cy0, cx1, cy1, cx2, cy2;
    reg  signed [15:0] cy3;              // DS: a quad's vertex 3 (strip test only; the DS culls on 0, 1, 2)
    reg                v2_go;
    reg  signed [16:0] dx1, dy1, dx2, dy2;
    reg  signed [33:0] pa, pb;
    reg  signed [34:0] area;
    wire        [15:0] ox = o_data[15:0], oy = o_data[31:16];
    always @(posedge aclk)
    begin
        if (!resetn)
            v2_go <= 1'b0;
        else
            v2_go <= o_valid && (wv == 3'd0) && (vn == 2'd2);
        if (o_valid && (wv == 3'd0))
        begin
            case (vn)
            2'd0:    begin cx0 <= ox; cy0 <= oy; end
            2'd1:    begin cx1 <= ox; cy1 <= oy; end
            2'd3:    cy3 <= oy;
            default: begin cx2 <= ox; cy2 <= oy; end
            endcase
        end
        if (v2_go)
        begin
            dx1 <= {cx1[15], cx1} - {cx0[15], cx0};
            dy1 <= {cy1[15], cy1} - {cy0[15], cy0};
            dx2 <= {cx2[15], cx2} - {cx0[15], cx0};
            dy2 <= {cy2[15], cy2} - {cy0[15], cy0};
        end
        pa   <= dx2 * dy1;
        pb   <= dy2 * dx1;
        area <= {pa[33], pa} - {pb[33], pb};
    end
    // Only culled when the area is clearly of the culled sign (more than 2 px^2). The polygon unit culls
    // exactly.
    wire dsPos   = (area > 35'sd2048);
    wire dsNeg   = (area < -35'sd2048);
    wire dsCull  = (cullBack && (frontCW ? dsNeg : dsPos)) || (cullFront && (frontCW ? dsPos : dsNeg));

    // Out-of-strip reject: primitives that miss the current strip are dropped here.
    function signed [15:0] gMin3;
        input signed [15:0] a, b, c;
        begin
            gMin3 = (a < b) ? ((a < c) ? a : c) : ((b < c) ? b : c);
        end
    endfunction
    function signed [15:0] gMax3;
        input signed [15:0] a, b, c;
        begin
            gMax3 = (a > b) ? ((a > c) ? a : c) : ((b > c) ? b : c);
        end
    endfunction

    reg [10:0] stripStartL, stripLinesL;
    always @(posedge aclk)
        if (!resetn)
            { stripStartL, stripLinesL } <= 22'd0;
        else if (start)
            { stripStartL, stripLinesL } <= { strip_start, strip_lines };

    // Rows [floor(minY) - 2, floor(maxY) + 2] against the strip. Settled 4 cycles after the last vertex.
    reg                dsl_go, dsl_q;
    always @(posedge aclk)
    begin
        dsl_go <= resetn && o_valid && (wv == 3'd0) && (vn == (o_quad ? 2'd3 : 2'd2));
        dsl_q  <= o_quad;
    end
    wire signed [15:0] cyL = dsl_q ? cy3 : cy2;
    reg  signed [15:0] dMinY, dMaxY;
    always @(posedge aclk)
        if (dsl_go)
        begin
            dMinY <= gMin3(gMin3(cy0, cy1, cy2), cyL, cyL);
            dMaxY <= gMax3(gMax3(cy0, cy1, cy2), cyL, cyL);
        end
    reg  signed [12:0] dRowS, dRowE;
    reg                dsIn;
    always @(posedge aclk)
    begin
        dRowS <= $signed({{2{dMinY[15]}}, dMinY[15:5]}) - 13'sd2;   // floor(minY / 32) - 2
        dRowE <= $signed({{2{dMaxY[15]}}, dMaxY[15:5]}) + 13'sd2;   // floor(maxY / 32) + 2
        dsIn  <= (dRowE >= $signed({2'b00, stripStartL}))
              && (dRowS <  $signed({2'b00, stripStartL} + {2'b00, stripLinesL}));
    end
    wire dsStripOut = (stripLinesL != 11'd0) && !dsIn;

    // Output buffer with a registered read, one block RAM. Deep enough to even out runs of culled and
    // visible triangles.
    always @(posedge aclk)
        if (obw)
            obuf[wp[OUT_DEPTH_LG-1:0]] <= {o_quad, o_data};

    /* the primitive's fate at triEnd: reject, outcode, cull, strip -- or commit */
    wire dropRej   = pBad;
    wire dropOc    = pSafe && (pOc != 6'd0);
    wire dropCull  = pKnown && dsCull;
    wire dropStrip = pKnown && dsStripOut;

    wire rbeat = m_axis_tvalid && m_axis_tready;
    wire oload = (rp != cp) && (!ov || rbeat);
    reg [OW-1:0] odata;
    always @(posedge aclk)
        if (oload)
            odata <= obuf[rp[OUT_DEPTH_LG-1:0]];

    always @(posedge aclk)
    begin
        if (!resetn)
        begin
            wp           <= {(OUT_DEPTH_LG+1){1'b0}};
            cp           <= {(OUT_DEPTH_LG+1){1'b0}};
            rp           <= {(OUT_DEPTH_LG+1){1'b0}};
            ov           <= 1'b0;
            wv           <= 3'd0;
            vn           <= 2'd0;
            rIdx         <= 5'd0;
            dbg_rejected <= 16'd0;
            dbg_culled   <= 16'd0;
            dbg_stripped <= 16'd0;
            dbg_outcoded <= 16'd0;
        end
        else
        begin
            if (o_valid)
            begin
                if (triEnd)
                begin
                    if (dropRej)
                    begin
                        wp           <= cp;                 // roll back
                        dbg_rejected <= dbg_rejected + 16'd1;
                    end
                    // DS: every vertex outside one plane (exact, see the header)
                    else if (dropOc)
                    begin
                        wp           <= cp;                 // roll back
                        dbg_outcoded <= dbg_outcoded + 16'd1;
                    end
                    /* An out-of-domain triangle is counted as a reject only:
                     * its x/y may be wrapped, so its winding means nothing. */
                    else if (dropCull)
                    begin
                        wp           <= cp;                 // roll back
                        dbg_culled   <= dbg_culled + 16'd1;
                    end
                    // outside this strip
                    else if (dropStrip)
                    begin
                        wp           <= cp;                 // roll back
                        dbg_stripped <= dbg_stripped + 16'd1;
                    end
                    else
                    begin
                        wp <= wp + 1'b1;
                        cp <= wp + 1'b1;                    // commit
                    end
                    wv     <= 3'd0;
                    vn     <= 2'd0;
                end
                else
                begin
                    if (obw) wp <= wp + 1'b1;
                    if (wv == KL)
                    begin
                        wv <= 3'd0;
                        vn <= vn + 2'd1;
                    end
                    else
                        wv <= wv + 3'd1;
                end
            end

            if (oload)
            begin
                rp <= rp + 1'b1;
                ov <= 1'b1;
            end
            else if (rbeat)
                ov <= 1'b0;
            if (rbeat)
                rIdx <= m_axis_tlast ? 5'd0 : rIdx + 5'd1;
        end
    end

    /* DS: the word's primitive is a quad -> 24 words, else 18 */
    wire oq = odata[OW-1];
    assign m_axis_tvalid = ov;
    assign m_axis_tdata  = odata[31:0];
    assign m_axis_tuser  = oq;
    assign m_axis_tlast  = (rIdx == (oq ? 5'd23 : 5'd17));

    // Busy covers the fetch, the run-ahead FIFO, the transforms and the output buffer.
    assign walk_busy = fetch_busy || xform_busy || (wp != cp)
                       || (pc_st != PC_WAIT)   // a hit replaying after the last fetch
                       || !c_idle || (|ln_owed) // the completion side: queued / completing entries, owed lane words
                       || fq_busy
                       || st_valid || st_wbusy;   // STORE records not yet in SDRAM
    assign busy = walk_busy || (cp != rp) || ov;
endmodule
