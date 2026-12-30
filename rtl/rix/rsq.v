// Cyclone Console - raster spill queue
//
// A FIFO between the setup unit and RasterIX that overflows into a ring in SDRAM, so the geometry
// engine can run ahead of the rasterizer.
//   s --> direct --------------------------------------------> H (2,048 words) --> m
//     \--> W (32 words) --burst writes--> ring in SDRAM --burst reads--> H
//                       \---------- W -> H when the ring is empty ------/
// Order: H holds the oldest words, then the ring, then W.
//   - a word goes straight into H only when W, the ring and everything in flight are empty
//   - W -> H only when the ring is empty and nothing is in flight
//   - ring -> H only if H has room for every beat in flight
// Write bursts push their 8 words into sdram_cdc's second write-data FIFO before the request.
// The 3D soft reset clears the queue. A started burst is padded with masked beats and completed first;
// `quiet` says that is done.
module rsq #(
    parameter        H_LG      = 11,          // log2 depth of the head FIFO (4 block RAMs)
    parameter        W_LG      = 5,           // write buffer (32 words, LUT RAM)
    parameter        RING_LG   = 12,          // ring size in 8-word BURSTS: 4,096 = 32K words = 128 KB
    parameter [21:0] RING_BASE = 22'h2A0000   // WORD address = byte 0xA80000 (srh_sdram_map.h SRH_SDRAM_RSQ_BASE)
) (
    input  wire        clk,
    input  wire        rst,        // global reset: the issuer and the in-flight counters
    input  wire        rst3d,      // 3D soft reset (rst included): the queue's contents
    output wire        quiet,      // no burst half-pushed or waiting for its command
    output wire        busy,       // words outside H, or SDRAM traffic of ours in flight

    input  wire [31:0] s_tdata,
    input  wire        s_tvalid,
    output wire        s_tready,

    output wire [31:0] m_tdata,
    output wire        m_tvalid,
    input  wire        m_tready,

    output wire        d_req,
    output wire        d_we,
    output wire        d_burst,
    output wire [21:0] d_addr,
    input  wire        d_ready,    // ours: the sub-arbiter routes it
    input  wire [31:0] d_rdata,
    input  wire        d_rvalid,   // ours
    input  wire        d_wdone,    // ours
    output wire        wd_wr,      // -> sdram_cdc write-data FIFO 2
    output wire [35:0] wd_wdata,   // {wbe, data}
    input  wire        wd_full,
    output wire        d_urgent,   // H running low with the ring holding data: win the D side

    output reg  [15:0] dbg_wbursts,   // bursts written (wrapping)
    output reg  [15:0] dbg_rbursts,   // bursts read (wrapping)
    output wire [15:0] dbg_fill,      // ring fill now, bursts
    output wire [15:0] dbg_starve     // cycles / 16 with H empty while words wait outside it (wrapping)
);
    localparam [H_LG:0]    H_DEPTH = 1 << H_LG;
    localparam [W_LG:0]    W_DEPTH = 1 << W_LG;
    localparam [H_LG:0]    H_LOW   = H_DEPTH >> 2;    // "urgent" below a quarter full
    localparam [H_LG:0]    BEATS8  = 8;
    localparam [H_LG:0]    BEATS7  = 7;
    localparam [H_LG:0]    BEATS9  = 9;

    // ---- issuer state (rst domain) --------------------------------------------------------------------------
    localparam [1:0] I_IDLE = 2'd0, I_PUSH = 2'd1, I_CMD = 2'd2, I_WAIT = 2'd3;
    reg  [1:0]  ist;
    reg  [2:0]  ik;              // words pushed, 0..7
    reg  [21:0] iaddr;           // this burst's word address

    // ---- in-flight counts (rst domain) ------------------------------------------------------------------------
    reg  [H_LG:0] r_infl;        // read beats requested, not yet landed
    reg  [3:0]    w_infl;        // write bursts accepted, d_wdone not yet seen

    // ---- ring (rst3d domain) ----------------------------------------------------------------------------------
    reg  [RING_LG-1:0] wr_b, rd_b;      // next burst slot to write / to read
    reg  [RING_LG:0]   ring_cnt;        // bursts accepted for writing, not yet accepted for reading
    wire               ring_full = ring_cnt[RING_LG];

    // ---- H (head) and W (write buffer) ------------------------------------------------------------------------
    reg         h_wen;
    reg  [31:0] h_wdata;
    wire        h_full, h_empty;
    wire [H_LG:0] h_free;
    srh_fifo #(.W(32), .LG(H_LG)) u_h (
        .clk(clk), .rst(rst3d),
        .wdata(h_wdata), .wen(h_wen), .full(h_full), .free(h_free), .empty(h_empty),
        .rdata(m_tdata), .rvalid(m_tvalid), .ren(m_tready)
    );

    // Input stage: 4 words with a registered ready, for timing.
    reg  [31:0] iq [0:3];
    reg  [2:0]  iq_w, iq_r;
    reg         iq_room;
    wire [2:0]  iq_cnt = iq_w - iq_r;
    wire        iq_v   = (iq_cnt != 3'd0);
    wire [31:0] iq_d   = iq[iq_r[1:0]];
    wire        c_ready;                                  // the core takes iq's head (below)
    /* gated with the reset itself (one gate from flops): in the reset's first cycle the flag still reads 1, and a
     * word taken then would be dropped by the reset at that edge */
    assign s_tready = iq_room && !rst3d;
    wire        iq_in  = s_tvalid && s_tready;
    wire        iq_out = iq_v && c_ready;
    wire [2:0]  iq_nxt = iq_cnt + {2'd0, iq_in} - {2'd0, iq_out};
    always @(posedge clk)
        if (iq_in) iq[iq_w[1:0]] <= s_tdata;
    always @(posedge clk)
        if (rst3d)
        begin
            iq_w    <= 3'd0;
            iq_r    <= 3'd0;
            iq_room <= 1'b0;
        end
        else
        begin
            if (iq_in)  iq_w <= iq_w + 3'd1;
            if (iq_out) iq_r <= iq_r + 3'd1;
            iq_room <= (iq_nxt <= 3'd2);
        end

    reg         w_wen, w_ren;
    wire        w_full, w_empty, w_rvalid;
    wire [W_LG:0] w_free;
    wire [31:0] w_rdata;
    srh_fifo #(.W(32), .LG(W_LG)) u_w (
        .clk(clk), .rst(rst3d),
        .wdata(iq_d), .wen(w_wen), .full(w_full), .free(w_free), .empty(w_empty),
        .rdata(w_rdata), .rvalid(w_rvalid), .ren(w_ren)
    );
    wire [W_LG:0]   w_mcnt = W_DEPTH - w_free;
    wire [W_LG+1:0] w_cnt  = {1'b0, w_mcnt} + {{(W_LG+1){1'b0}}, w_rvalid};   // RAM + output register

    // One registered SDRAM request, held until accepted.
    reg         pend, pend_we;
    reg  [21:0] pend_addr;
    wire        acc_w = pend && d_ready &&  pend_we;
    wire        acc_r = pend && d_ready && !pend_we;

    // ---- the order rule -----------------------------------------------------------------------------------
    /* r_infl counts read beats RESERVED (from the cycle a read is launched into `pend` until each lands), so a
     * pending read counts as in flight */
    wire inflight  = (r_infl != {(H_LG+1){1'b0}}) || (ist != I_IDLE);
    wire ring_any  = (ring_cnt != {(RING_LG+1){1'b0}}) || inflight;     // the ring, or a transfer, holds words
    wire spill_any = ring_any || !w_empty;                              // anything outside H
    wire beat      = d_rvalid;                                          // a read beat lands (always ours)
    wire drain     = !rst3d && !ring_any && w_rvalid && !h_full && !beat;    // W -> H
    wire direct    = !rst3d && !spill_any && !h_full && !beat;              // iq -> H

    assign c_ready = !rst3d && (direct || !w_full);

    // the issuer starts when W holds a burst and the words cannot go to H directly (ring busy, or H full)
    wire i_start = !rst3d && (ist == I_IDLE) && (w_cnt >= 8) && !ring_full && (ring_any || h_full);
    // a pushed word: W's head (normal), or a masked pad once W is in reset
    wire i_push  = (ist == I_PUSH) && !wd_full && (w_rvalid || rst3d);

    always @*
    begin
        h_wen   = 1'b0;
        h_wdata = iq_d;
        if (beat)
        begin
            h_wen   = 1'b1;
            h_wdata = d_rdata;
        end
        else if (drain)
        begin
            h_wen   = 1'b1;
            h_wdata = w_rdata;
        end
        else if (direct)
            h_wen = iq_v;

        w_wen = iq_v && c_ready && !direct;
        w_ren = drain || (i_push && !rst3d);
    end

    assign wd_wr    = i_push;
    assign wd_wdata = rst3d ? 36'd0 : {4'hF, w_rdata};

    /* launch: a read when the ring holds a written burst and H's free space covers it and every beat already
     * reserved; the issuer's write burst once its 8 words are pushed. Both -> one at a time into `pend`. */
    wire rd_want  = !rst3d && (ring_cnt != {(RING_LG+1){1'b0}}) && (h_free >= (r_infl + BEATS8));
    wire wr_want  = (ist == I_CMD);
    reg  urg_r;                                   // H below a quarter full (registered)
    reg  last_w;                                  // round-robin: the last accepted request was a write
    wire launch_r = !pend && rd_want && (!wr_want || urg_r || last_w);
    wire launch_w = !pend && wr_want && !launch_r;
    wire drop_r   = rst3d && pend && !pend_we && !d_ready;   // a read not yet taken when the 3D reset hits
    assign d_req    = pend;
    assign d_we     = pend_we;
    assign d_burst  = 1'b1;
    assign d_addr   = pend_addr;
    assign d_urgent = pend && !pend_we && urg_r;

    assign quiet    = (ist == I_IDLE);
    assign busy     = spill_any || (w_infl != 4'd0);
    reg  [RING_LG:0] fill_r;
    assign dbg_fill = {{(16-RING_LG-1){1'b0}}, fill_r};

    // ---- rst domain: issuer, the request, in-flight counts, telemetry ------------------------------------------
    reg [19:0] starve_cyc;
    assign dbg_starve = starve_cyc[19:4];
    always @(posedge clk)
        if (rst)
        begin
            ist         <= I_IDLE;
            ik          <= 3'd0;
            iaddr       <= 22'd0;
            pend        <= 1'b0;
            pend_we     <= 1'b0;
            pend_addr   <= 22'd0;
            r_infl      <= {(H_LG+1){1'b0}};
            w_infl      <= 4'd0;
            last_w      <= 1'b0;
            urg_r       <= 1'b0;
            fill_r      <= {(RING_LG+1){1'b0}};
            dbg_wbursts <= 16'd0;
            dbg_rbursts <= 16'd0;
            starve_cyc  <= 20'd0;
        end
        else
        begin
            case (ist)
                I_IDLE:
                    if (i_start)
                    begin
                        ist   <= I_PUSH;
                        ik    <= 3'd0;
                        iaddr <= RING_BASE + {{(22-RING_LG-3){1'b0}}, wr_b, 3'b000};
                    end
                I_PUSH:
                    if (i_push)
                    begin
                        ik <= ik + 3'd1;
                        if (ik == 3'd7) ist <= I_CMD;
                    end
                I_CMD:
                    if (launch_w) ist <= I_WAIT;
                I_WAIT:
                    if (acc_w) ist <= I_IDLE;
                default: ist <= I_IDLE;
            endcase

            if (pend)
            begin
                if (d_ready || drop_r) pend <= 1'b0;
            end
            else if (launch_r)
            begin
                pend      <= 1'b1;
                pend_we   <= 1'b0;
                pend_addr <= RING_BASE + {{(22-RING_LG-3){1'b0}}, rd_b, 3'b000};
            end
            else if (launch_w)
            begin
                pend      <= 1'b1;
                pend_we   <= 1'b1;
                pend_addr <= iaddr;
            end

            if (launch_r)    r_infl <= r_infl + (beat ? BEATS7 : BEATS8);
            else if (drop_r) r_infl <= r_infl - (beat ? BEATS9 : BEATS8);
            else if (beat)   r_infl <= r_infl - 1'b1;
            case ({acc_w, d_wdone})
                2'b10: w_infl <= w_infl + 4'd1;
                2'b01: w_infl <= w_infl - 4'd1;
                default: ;
            endcase
            if (acc_w || acc_r) last_w <= acc_w;
            urg_r  <= (h_free > (H_DEPTH - H_LOW));
            fill_r <= ring_cnt;
            if (acc_w) dbg_wbursts <= dbg_wbursts + 16'd1;
            if (acc_r) dbg_rbursts <= dbg_rbursts + 16'd1;
            if (!m_tvalid && spill_any) starve_cyc <= starve_cyc + 20'd1;
        end

    // ---- rst3d domain: ring pointers and count -------------------------------------------------------------
    // A read leaves the ring when it is launched; its beats are already reserved in H.
    always @(posedge clk)
        if (rst3d)
        begin
            wr_b     <= {RING_LG{1'b0}};
            rd_b     <= {RING_LG{1'b0}};
            ring_cnt <= {(RING_LG+1){1'b0}};
        end
        else
        begin
            if (i_start)  wr_b <= wr_b + 1'b1;
            if (launch_r) rd_b <= rd_b + 1'b1;
            case ({acc_w, launch_r})
                2'b10: ring_cnt <= ring_cnt + 1'b1;
                2'b01: ring_cnt <= ring_cnt - 1'b1;
                default: ;
            endcase
        end
endmodule

// rsq_slice: 2-register skid buffer between the queue and RasterIX, for timing.
/* verilator lint_off DECLFILENAME */
module rsq_slice #(
    parameter W = 32
) (
    input  wire         clk,
    input  wire         rst,
    input  wire [W-1:0] s_tdata,
    input  wire         s_tvalid,
    output wire         s_tready,
    output wire [W-1:0] m_tdata,
    output wire         m_tvalid,
    input  wire         m_tready
);
    reg  [W-1:0] o_d, k_d;   // output register, skid register
    reg          o_v, k_v;
    assign s_tready = !k_v;
    assign m_tdata  = o_d;
    assign m_tvalid = o_v;
    always @(posedge clk)
        if (rst)
        begin
            o_v <= 1'b0;
            k_v <= 1'b0;
        end
        else if (!o_v || m_tready)        // the output register is free or being taken
        begin
            if (k_v)
            begin
                o_d <= k_d;
                o_v <= 1'b1;
                k_v <= 1'b0;
            end
            else if (s_tvalid)
            begin
                o_d <= s_tdata;
                o_v <= 1'b1;
            end
            else
                o_v <= 1'b0;
        end
        else if (s_tvalid && !k_v)        // the output is held: park the incoming word
        begin
            k_d <= s_tdata;
            k_v <= 1'b1;
        end
endmodule
/* verilator lint_on DECLFILENAME */
