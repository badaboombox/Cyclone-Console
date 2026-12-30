// Cyclone Console - geometry fetch: index walk and vertex fetch from SDRAM
//
// Vertex, 16 bytes: {y, x} {matrix slot, z} (s16, 1/4096 units), RGBA8888, {t, s}.
// Shares the SDRAM mux's D side with the raster spill queue. That side has the lowest priority, so this
// unit prefetches indices and keeps a small direct-mapped vertex cache.
//
// A draw with QUADS set (count word bit 16) has four 16-bit indices per primitive; a fourth index of
// 0xFFFF means a triangle. Its index base must be word aligned. Other draws have three per triangle.
// On a REUSE walk, stored records are read instead of vertices.

module geo_fetch #(
    parameter CACHE_IDX_BITS = 5,                    // 32 entries
    localparam CACHE_N       = 1 << CACHE_IDX_BITS,
    /* geo_engine's post-transform cache: the REUSE walk's shadow tags must
     * map exactly like it (see the REUSE note) */
    parameter PC_IDX_BITS    = 6
) (
    input  wire        aclk,
    input  wire        resetn,

    // Object descriptor, written while idle.
    input  wire        cfg_we,
    // 0 = vertex base, 1 = index base, 2 = primitive count and flags, 3 = record base,
    // 4 = lit colours {count[31:22], word address[21:0]}, 5 = matrix palette {count[27:22], word address}
    input  wire [2:0]  cfg_addr,
    input  wire [31:0] cfg_data,

    input  wire        start,      // pulse: walk the configured object
    output wire        busy,

    // SDRAM request, held until ready.
    output reg         m_req,
    output wire        m_we,
    output wire        m_burst,
    output reg  [21:0] m_addr,
    output reg  [31:0] m_wdata,
    input  wire        m_ready,
    input  wire [31:0] m_rdata,
    input  wire        m_rvalid,
    input  wire        m_wdone,

    // Record writes of a STORE walk. This unit owns the SDRAM port, so it issues them. wr_busy stays high
    // until every write has completed.
    input  wire        wr_valid,
    input  wire [21:0] wr_addr,
    input  wire [31:0] wr_data,
    output wire        wr_take,
    output wire        wr_busy,

    // Matrix palette load: up to 32 matrices of 16 words, read before the walk starts.
    output wire        pal_we,
    output wire [8:0]  pal_wa,
    output wire [31:0] pal_wd,

    // ---- vertex stream out: 3 words, geo_fetch -> geo_xform --------------
    output reg         m_axis_tvalid,
    input  wire        m_axis_tready,
    output reg  [31:0] m_axis_tdata,
    output reg         m_axis_tfirst,   // first word of a TRIANGLE (vertex 0)
    // REUSE walks: ttok = a one-word token for a vertex already in the post-transform cache, otherwise the
    // vertex is a stored record.
    output reg         m_axis_ttok,
    output reg         m_axis_tflag,
    // The vertex's index, stable for all of its words.
    output wire [15:0] m_axis_tindex,
    /* the vertex's palette SLOT (its 16 B vertex's +6 field, low 5 bits),
     * valid with every word of a raw vertex; 0 for REUSE records / tokens */
    output reg  [4:0]  m_axis_tslot,
    /* DS mode: the primitive these words belong to is a QUAD (4 vertices);
     * constant over the primitive, 0 for every triangle and when DS = 0 */
    output reg         m_axis_tquad,
    // 1 while waiting on the SDRAM for an index or vertex word (busy split)
    output wire        dbg_sdwait,

    output reg  [15:0] dbg_vertices,
    output reg  [15:0] dbg_hits,
    output reg  [15:0] dbg_misses
);
    // Vertices and indices are read as aligned 8-word bursts.
    reg mb_burst;
    assign m_burst = mb_burst;

    reg [31:0] vtx_base;        // byte address
    reg [31:0] idx_base;        // byte address
    reg [15:0] tri_count;
    reg        reuse_on;        // this walk is a transform-once REUSE walk
    reg [21:0] store_base_w;    // its records, word address
    reg        col_on;          // this object has a lit colour array (tri word [31])
    reg [21:0] col_base_w;      // its word address, 8-word aligned
    reg [9:0]  col_cnt;         // its length, 1..1023
    reg        pal_on;          // this object is a PALETTE draw (tri word [25])
    reg [21:0] pal_base_w;      // its matrices' word address, 8-word aligned
    reg [5:0]  pal_cnt;         // its matrix count, 1..32
    reg        quads_on;        // DS: this draw's indices are 4 per primitive (tri word [16])

    always @(posedge aclk)
        if (cfg_we)
            case (cfg_addr)
            3'd0: vtx_base  <= cfg_data;
            3'd1: idx_base  <= cfg_data;
            /* the triangle word is written by EVERY draw form, so col_on and
             * pal_on can never carry over from the previous object */
            3'd2: begin tri_count <= cfg_data[15:0]; reuse_on <= cfg_data[27]; col_on <= cfg_data[31];
                        pal_on <= cfg_data[25]; quads_on <= cfg_data[16]; end
            3'd3: store_base_w <= cfg_data[23:2];
            3'd4: begin col_base_w <= cfg_data[21:0]; col_cnt <= cfg_data[31:22]; end
            3'd5: begin pal_base_w <= cfg_data[21:0]; pal_cnt <= cfg_data[27:22]; end
            default: ;
            endcase

    // Lit colours: the MCU can light an object's vertices and store only their colours. They are read
    // before the walk and replace the vertex's RGB. Alpha stays the vertex's. 1,024 entries in block RAM.
    reg [31:0] col_ram [0:1023];
    reg [31:0] col_q;
    reg [10:0] col_k;           // colour words fetched so far (multiple of 8)
    wire       col_use = col_on && ({6'd0, col_cnt} > idx);
    reg [9:0]  pal_k;           // palette words fetched so far (multiple of 8)

    // Shadow tags of the post-transform cache, so a REUSE walk knows which records it needs to fetch.
    localparam SH_N = 1 << PC_IDX_BITS;
    reg  [15:0] sh_tag [0:SH_N-1];
    reg  [SH_N-1:0] sh_val;
    reg  [3:0]  rbeat;           // record burst beat
    reg         rflag;           // the record's reject flag
    reg         tok_r;           // the vertex being emitted is a token

    // ---- cache ---------------------------------------------------------------
    /* Four parallel word arrays (three before the 16 B vertex) rather than one
     * 128-bit array: yosys maps these to distributed RAM cleanly. */
    reg [31:0] c_w0 [0:CACHE_N-1];
    reg [31:0] c_w1 [0:CACHE_N-1];
    reg [31:0] c_w2 [0:CACHE_N-1];
    reg [31:0] c_w3 [0:CACHE_N-1];   // {t, s}
    reg [15:CACHE_IDX_BITS] c_tag [0:CACHE_N-1];
    reg        c_val [0:CACHE_N-1];

    integer ci;
    initial for (ci = 0; ci < CACHE_N; ci = ci + 1) c_val[ci] = 1'b0;

    localparam [3:0] ST_IDLE   = 4'd0,
                     ST_IDXREQ = 4'd1,   // read the word holding 2 indices
                     ST_IDXW   = 4'd2,
                     ST_LOOK   = 4'd3,   // cache lookup for this index
                     ST_VREQ   = 4'd4,   // one 8-word burst (the 16 B vertex + its neighbour)
                     ST_VW     = 4'd5,
                     ST_FILL   = 4'd6,
                     ST_EMIT   = 4'd7,
                     ST_NEXT   = 4'd8,
                     ST_CREQ   = 4'd9,   // lit colours: one aligned 8-word burst
                     ST_CW     = 4'd10,
                     ST_PREQ   = 4'd11,  // matrix palette: one aligned 8-word burst
                     ST_PW     = 4'd12;

    reg [3:0]  state;
    reg [15:0] tri_i;            // triangle (DS QUADS draw: primitive) counter
    reg [1:0]  vtx_i;            // 0..2 within the triangle (0..3 in a DS quad)
    reg [15:0] idx;              // current vertex index
    reg [31:0] vw [0:3];
    reg [3:0]  emit_i;           // words of this vertex handed over so far
    reg [3:0]  emit_n;           // 4 raw words, 6 record words (8 in DS mode), or 1 token
    reg [31:0] ow [0:7];
    reg [4:0]  ow_slot;          // the vertex being emitted's palette slot
    /* DS QUADS draw: the primitive's later indices, kept at its first vertex,
     * and whether it is a quad (i3 != 0xFFFF) */
    reg [15:0] qi1, qi2, qi3;
    reg        q4;

    /* colour RAM (block RAM: its own write process, registered read) */
    wire       col_we = (state == ST_CW) && m_rvalid;
    always @(posedge aclk)
        if (col_we) col_ram[{col_k[9:3], rbeat[2:0]}] <= m_rdata;
    always @(posedge aclk)
        col_q <= col_ram[idx[9:0]];

    /* palette words straight to geo_engine's RAM (see the port note) */
    assign pal_we = (state == ST_PW) && m_rvalid;
    assign pal_wa = {pal_k[8:3], rbeat[2:0]};
    assign pal_wd = m_rdata;

    wire [CACHE_IDX_BITS-1:0] cset = idx[CACHE_IDX_BITS-1:0];
    wire                      chit = c_val[cset] && (c_tag[cset] == idx[15:CACHE_IDX_BITS]);
    wire [PC_IDX_BITS-1:0]    sset = idx[PC_IDX_BITS-1:0];
    wire                      shit = sh_val[sset] && (sh_tag[sset] == idx);
    wire [21:0]               rec_w = store_base_w + {3'd0, idx, 3'b000};   // 32-byte records

    // Index prefetch: aligned 8-word bursts into a 16-word queue, ahead of the walk. One transaction at a
    // time on the port, and a waiting vertex read goes first.
    reg [31:0] iq [0:15];
    reg [4:0]  iq_w, iq_r;
    wire [4:0] iq_cnt  = iq_w - iq_r;
    wire       iq_avail = (iq_cnt != 5'd0);
    reg        iq_half;             // walk side: next index is the HIGH half
    /* port: 0 idle, 1 vertex read, 2 index burst, 3 store write (request
     * pending; the write is posted once the mux takes it) */
    reg [1:0]  port;
    reg [4:0]  w_out;               // writes accepted, m_wdone not yet seen
    assign m_we    = (port == 2'd3);
    /* idle-port priority: a vertex read the walk waits on (ST_VREQ claims it
     * inside the case), then a store write, then an index burst */
    wire       wr_claim = (port == 2'd0) && (state != ST_VREQ) && (state != ST_CREQ) && (state != ST_PREQ)
                       && wr_valid && (w_out != 5'd31);
    assign wr_take = wr_claim;
    assign wr_busy = (w_out != 5'd0) || (port == 2'd3);
    reg [21:0] pf_addr;             // next burst word address, 8-aligned
    reg [17:0] pf_need;             // index words still to queue
    reg [2:0]  pf_drop;             // leading beats of the first burst to discard
    reg [3:0]  pf_beats;            // beats received in the burst in flight
    wire       pf_want = (pf_need != 18'd0) && (iq_cnt <= 5'd8);
    /* first/last index words of this object (for pf_need at start) */
    /* 6 bytes per triangle; 8 per primitive in a DS QUADS draw */
    wire [31:0] idx_bytes    = quads_on ? {13'd0, tri_count, 3'b000}
                                        : ({14'd0, tri_count, 2'b00} + {15'd0, tri_count, 1'b0});
    wire [31:0] idx_end_byte = idx_base + idx_bytes - 32'd2;
    /* full 22-bit word addresses: a truncated difference would wrap for an
     * index buffer crossing a power-of-two boundary */
    wire [21:0] idx_words_w  = idx_end_byte[23:2] - idx_base[23:2] + 22'd1;
    wire [17:0] idx_words    = idx_words_w[17:0];   /* <= 98,303 for 65,535 triangles */

    // Index k is at idx_base + 2*k, two per word. Only [23:2] and [1] are used.
    /* verilator lint_off UNUSEDSIGNAL */
    wire [31:0] vtx_byte = vtx_base + {12'd0, idx, 4'd0};      // idx * 16
    /* verilator lint_on UNUSEDSIGNAL */

    /* busy covers a burst still landing its surplus tail after the walk */
    assign busy = (state != ST_IDLE) || (port != 2'd0);
    assign m_axis_tindex = idx;
    /* DS QUADS draw: a primitive's first vertex takes BOTH its index words
     * (iq_r, iq_r + 1); its later vertices take kept indices, no queue word */
    wire       q_first  = quads_on && (vtx_i == 2'd0);
    wire       q_later  = quads_on && (vtx_i != 2'd0);
    wire [3:0] iq_r1    = iq_r[3:0] + 4'd1;
    wire       idx_rdy  = q_later || (q_first ? (iq_cnt >= 5'd2) : iq_avail);
    wire [1:0] vtx_last = q4 ? 2'd3 : 2'd2;
    assign dbg_sdwait = ((state == ST_IDXREQ) && !idx_rdy)
                     || (state == ST_VREQ)   || (state == ST_VW)
                     || (state == ST_CREQ)   || (state == ST_CW)
                     || (state == ST_PREQ)   || (state == ST_PW);

    always @(posedge aclk)
    begin
        if (!resetn)
        begin
            state         <= ST_IDLE;
            m_req         <= 1'b0;
            m_axis_tvalid <= 1'b0;
            m_axis_tfirst <= 1'b0;
            dbg_vertices  <= 16'd0;
            dbg_hits      <= 16'd0;
            dbg_misses    <= 16'd0;
            tri_i         <= 16'd0;
            vtx_i         <= 2'd0;
            mb_burst      <= 1'b0;
            port          <= 2'd0;
            w_out         <= 5'd0;
            m_axis_ttok   <= 1'b0;
            m_axis_tflag  <= 1'b0;
            m_axis_tslot  <= 5'd0;
            m_axis_tquad  <= 1'b0;
            q4            <= 1'b0;
            sh_val        <= {SH_N{1'b0}};
            tok_r         <= 1'b0;
            rflag         <= 1'b0;
            iq_w          <= 5'd0;
            iq_r          <= 5'd0;
            iq_half       <= 1'b0;
            pf_need       <= 18'd0;
            pf_drop       <= 3'd0;
            pf_beats      <= 4'd0;
        end
        else
        begin
            case (state)
            ST_IDLE:
            begin
                m_axis_tvalid <= 1'b0;
                if (start && (tri_count != 16'd0))
                begin
                    tri_i <= 16'd0;
                    vtx_i <= 2'd0;
                    q4    <= 1'b0;
                    /* the matrix palette first (ST_PREQ), then lit colours
                     * (ST_CREQ), then the walk; REUSE walks transform nothing */
                    col_k <= 11'd0;
                    pal_k <= 10'd0;
                    state <= (pal_on && !reuse_on && (pal_cnt != 6'd0)) ? ST_PREQ
                           : (col_on && !reuse_on && (col_cnt != 10'd0)) ? ST_CREQ : ST_IDXREQ;
                    // index prefetch for this object (port is idle: busy covers it)
                    iq_w    <= 5'd0;
                    iq_r    <= 5'd0;
                    iq_half <= idx_base[1];
                    pf_addr <= {idx_base[23:5], 3'b000};
                    pf_drop <= idx_base[4:2];
                    pf_need <= idx_words;
                    // Cleared for every object: the cache is keyed by index only.
                    for (ci = 0; ci < CACHE_N; ci = ci + 1)
                        c_val[ci] <= 1'b0;
                    sh_val <= {SH_N{1'b0}};   // as geo_engine clears pc_val on start
                end
            end

            // ---- next index, from the prefetch queue -----------------------
            ST_IDXREQ:
                if (q_later)
                begin                                      // DS quads: a kept index
                    idx   <= (vtx_i == 2'd1) ? qi1 : (vtx_i == 2'd2) ? qi2 : qi3;
                    state <= ST_LOOK;
                end
                else if (q_first)
                begin                                      // DS quads: both index words at once
                    if (iq_cnt >= 5'd2)
                    begin
                        idx   <= iq[iq_r[3:0]][15:0];
                        qi1   <= iq[iq_r[3:0]][31:16];
                        qi2   <= iq[iq_r1][15:0];
                        qi3   <= iq[iq_r1][31:16];
                        q4    <= (iq[iq_r1][31:16] != 16'hFFFF);
                        iq_r  <= iq_r + 5'd2;
                        state <= ST_LOOK;
                    end
                end
                else if (iq_avail)
                begin
                    idx     <= iq_half ? iq[iq_r[3:0]][31:16] : iq[iq_r[3:0]][15:0];
                    iq_half <= !iq_half;
                    if (iq_half) iq_r <= iq_r + 5'd1;
                    state   <= ST_LOOK;
                end

            // ---- cache lookup ---------------------------------------------
            ST_LOOK:
            begin
                emit_i <= 4'd0;
                if (reuse_on)
                begin
                    rflag   <= 1'b0;
                    ow_slot <= 5'd0;
                    if (shit)
                    begin                                  // a TOKEN: it will hit downstream
                        tok_r  <= 1'b1;
                        emit_n <= 4'd1;
                        state  <= ST_EMIT;
                    end
                    else
                    begin                                  // fetch the record; the slot is now its
                        sh_tag[sset] <= idx;
                        sh_val[sset] <= 1'b1;
                        tok_r        <= 1'b0;
                        rbeat        <= 4'd0;
                        state        <= ST_VREQ;
                    end
                end
                else if (chit)
                begin
                    ow[0]    <= c_w0[cset];
                    ow[1]    <= { 16'd0, c_w1[cset][15:0] };
                    ow_slot  <= c_w1[cset][20:16];
                    ow[2]    <= c_w2[cset];
                    ow[3]    <= c_w3[cset];
                    tok_r    <= 1'b0;
                    rflag    <= 1'b0;
                    emit_n   <= 4'd4;
                    dbg_hits <= dbg_hits + 16'd1;
                    state    <= ST_EMIT;
                end
                else
                begin
                    dbg_misses <= dbg_misses + 16'd1;
                    rbeat      <= 4'd0;
                    state      <= ST_VREQ;
                end
            end

            // ---- one aligned 8-word burst ----------------------------------
            // The 16-byte vertex is half of an aligned 8-word burst. The other half is dropped.
            ST_VREQ:
            begin
                /* claim the port only when it is idle: an index burst may own
                 * it (its request or its data still in flight) */
                if (port == 2'd0)
                begin
                    m_req    <= 1'b1;
                    // a REUSE walk reads the whole 32-byte record as one burst
                    m_addr   <= reuse_on ? rec_w : {vtx_byte[23:5], 3'b000};
                    mb_burst <= 1'b1;
                    port     <= 2'd1;
                end
                else if ((port == 2'd1) && m_req && m_ready)
                begin
                    m_req <= 1'b0;
                    state <= ST_VW;
                end
            end

            ST_VW:
                if (m_rvalid && reuse_on)
                begin
                    /* record beats: beat k = geo_engine's internal word k (all 8, no flag beat) */
                    ow[rbeat[2:0]] <= m_rdata;
                    rbeat <= rbeat + 4'd1;
                    if (rbeat == 4'd7)
                    begin
                        port   <= 2'd0;
                        emit_n <= 4'd8;
                        state  <= ST_EMIT;
                    end
                end
                else if (m_rvalid)
                begin
                    /* beats 0-3 = the lower vertex of the aligned pair, 4-7 the
                     * upper; vtx_byte[4] says which one is this index */
                    if (rbeat[2] == vtx_byte[4]) vw[rbeat[1:0]] <= m_rdata;
                    rbeat <= rbeat + 4'd1;
                    if (rbeat == 4'd7)
                    begin
                        port  <= 2'd0;
                        state <= ST_FILL;
                    end
                end

            // ---- fill the cache (16 B vertex: no unpack, see the header) ---
            ST_FILL:
            begin
                // The matrix slot leaves beside the words (m_axis_tslot).
                ow[0]   <= vw[0];
                ow[1]   <= { 16'd0, vw[1][15:0] };
                ow_slot <= vw[1][20:16];
                ow[2]   <= col_use ? {vw[2][31:24], col_q[23:0]} : vw[2];   // lit RGB, vertex alpha
                ow[3]   <= vw[3];
                tok_r  <= 1'b0;
                rflag  <= 1'b0;
                emit_n <= 4'd4;

                c_w0[cset]  <= vw[0];
                c_w1[cset]  <= vw[1];
                c_w2[cset]  <= col_use ? {vw[2][31:24], col_q[23:0]} : vw[2];
                c_w3[cset]  <= vw[3];
                c_tag[cset] <= idx[15:CACHE_IDX_BITS];
                c_val[cset] <= 1'b1;

                emit_i <= 4'd0;
                state  <= ST_EMIT;
            end

            // ---- stream the 3 words out -----------------------------------
            // Load the output register when it is empty or being taken. The pointer moves only when a word is
            // loaded, so the two can't drift apart.
            ST_EMIT:
            begin
                if (!m_axis_tvalid || m_axis_tready)
                begin
                    if (emit_i == emit_n)
                    begin
                        m_axis_tvalid <= 1'b0;
                        m_axis_tfirst <= 1'b0;
                        m_axis_ttok   <= 1'b0;
                        m_axis_tflag  <= 1'b0;
                        dbg_vertices  <= dbg_vertices + 16'd1;
                        state         <= ST_NEXT;
                    end
                    else
                    begin
                        m_axis_tvalid <= 1'b1;
                        m_axis_tfirst <= (emit_i == 4'd0) && (vtx_i == 2'd0);
                        m_axis_ttok   <= tok_r;
                        m_axis_tflag  <= rflag;
                        m_axis_tslot  <= ow_slot;
                        m_axis_tquad  <= q4;
                        m_axis_tdata  <= ow[emit_i[2:0]];
                        emit_i        <= emit_i + 4'd1;
                    end
                end
            end

            ST_NEXT:
            begin
                m_axis_tvalid <= 1'b0;
                m_axis_tfirst <= 1'b0;
                if (vtx_i == vtx_last)
                begin
                    vtx_i <= 2'd0;
                    if (tri_i + 16'd1 == tri_count) state <= ST_IDLE;
                    else begin tri_i <= tri_i + 16'd1; state <= ST_IDXREQ; end
                end
                else
                begin
                    vtx_i <= vtx_i + 2'd1;
                    state <= ST_IDXREQ;
                end
            end

            // ---- lit colours: aligned 8-word bursts into col_ram ------------
            ST_CREQ:
            begin
                // Claim the port only when it is idle.
                if (port == 2'd0)
                begin
                    m_req    <= 1'b1;
                    m_addr   <= col_base_w + {11'd0, col_k};
                    mb_burst <= 1'b1;
                    port     <= 2'd1;
                end
                else if ((port == 2'd1) && m_req && m_ready)
                begin
                    m_req <= 1'b0;
                    rbeat <= 4'd0;
                    state <= ST_CW;
                end
            end

            ST_CW:
                if (m_rvalid)
                begin
                    /* the beat goes to col_ram by its own process (col_we) */
                    rbeat <= rbeat + 4'd1;
                    if (rbeat == 4'd7)
                    begin
                        port  <= 2'd0;
                        col_k <= col_k + 11'd8;
                        state <= ((col_k + 11'd8) >= {1'b0, col_cnt}) ? ST_IDXREQ : ST_CREQ;
                    end
                end

            // ---- matrix palette: aligned 8-word bursts to geo_engine's RAM ---
            /* exactly as the colours: the port claimed only when idle; 16 words
             * per matrix, pal_cnt matrices; each beat goes out on pal_we */
            ST_PREQ:
            begin
                if (port == 2'd0)
                begin
                    m_req    <= 1'b1;
                    m_addr   <= pal_base_w + {12'd0, pal_k};
                    mb_burst <= 1'b1;
                    port     <= 2'd1;
                end
                else if ((port == 2'd1) && m_req && m_ready)
                begin
                    m_req <= 1'b0;
                    rbeat <= 4'd0;
                    state <= ST_PW;
                end
            end

            ST_PW:
                if (m_rvalid)
                begin
                    rbeat <= rbeat + 4'd1;
                    if (rbeat == 4'd7)
                    begin
                        port  <= 2'd0;
                        pal_k <= pal_k + 10'd8;
                        state <= ((pal_k + 10'd8) < {pal_cnt, 4'b0000}) ? ST_PREQ
                               : (col_on && (col_cnt != 10'd0)) ? ST_CREQ : ST_IDXREQ;
                    end
                end

            default: state <= ST_IDLE;
            endcase

            // Record write: the port is free again once the mux accepts it.
            if (wr_claim)
            begin
                m_req    <= 1'b1;
                m_addr   <= wr_addr;
                m_wdata  <= wr_data;
                mb_burst <= 1'b0;
                port     <= 2'd3;
            end
            if ((port == 2'd3) && m_req && m_ready)
            begin
                m_req <= 1'b0;
                port  <= 2'd0;
            end
            w_out <= w_out + {4'd0, ((port == 2'd3) && m_req && m_ready)} - {4'd0, m_wdone};

            // Index prefetch: when the port is idle, nobody else wants it and there is room for a burst.
            if ((port == 2'd0) && (state != ST_VREQ) && (state != ST_CREQ) && (state != ST_PREQ) && (state != ST_IDLE)
                && !wr_claim && pf_want)
            begin
                m_req    <= 1'b1;
                m_addr   <= pf_addr;
                mb_burst <= 1'b1;
                port     <= 2'd2;
                pf_beats <= 4'd0;
            end
            if (port == 2'd2)
            begin
                if (m_req && m_ready)
                begin
                    m_req   <= 1'b0;
                    pf_addr <= pf_addr + 22'd8;
                end
                if (m_rvalid)
                begin
                    if (pf_drop != 3'd0)
                        pf_drop <= pf_drop - 3'd1;
                    else if (pf_need != 18'd0)
                    begin
                        iq[iq_w[3:0]] <= m_rdata;
                        iq_w          <= iq_w + 5'd1;
                        pf_need       <= pf_need - 18'd1;
                    end
                    pf_beats <= pf_beats + 4'd1;
                    if (pf_beats == 4'd7) port <= 2'd0;
                end
            end
        end
    end
endmodule
