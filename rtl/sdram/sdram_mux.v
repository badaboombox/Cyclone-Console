// Cyclone Console - SDRAM client mux
//
// Three sides share one sdram_cdc port:
//   A  PPU reads and CPU uploads (highest priority)
//   B  RasterIX, through the AXI bridge
//   D  geometry engine and raster spill queue (lowest priority)
// Requests are held until they are consumed. Responses return in order, so a small owner FIFO
// routes each one back to its client.

// A wins, but B gets a turn after losing 255 rounds in a row. Up to two transactions are in
// flight at once.
module sdram_mux (
    input  wire        clk,
    input  wire        rst,

    // A side: CPU upload writes
    input  wire        up_wen,
    input  wire [21:0] up_addr,
    input  wire [31:0] up_wdata,

    // A side: PPU read port
    input  wire        p_arvalid,
    input  wire [31:0] p_araddr,
    input  wire        p_burst,
    output reg         p_arready,
    output wire [31:0] p_rdata,
    output wire        p_rvalid,

    // B side: RasterIX AXI bridge client
    input  wire        b_req,
    input  wire        b_we,
    input  wire        b_burst,
    input  wire [21:0] b_addr,
    input  wire [31:0] b_wdata,
    input  wire [3:0]  b_wbe,
    output wire        b_ready,
    output wire        b_rvalid,
    output wire        b_wdone,

    // D side: lowest priority. Wins when A and B are idle, or after losing d_starve_max rounds.
    input  wire [7:0]  d_starve_max,
    input  wire        d_req,
    input  wire        d_we,
    input  wire        d_burst,
    input  wire [21:0] d_addr,
    input  wire [31:0] d_wdata,
    // This burst write takes its data from sdram_cdc's second write-data FIFO.
    input  wire        d_wsel,
    output wire        d_ready,
    output wire        d_rvalid,
    output wire        d_wdone,

    // controller side (sdram_cdc host interface)
    output wire        c_req,
    output wire        c_we,
    output wire        c_burst,
    output wire        c_wsel,     // write data is in sdram_cdc's FIFO 2 (D side only)
    output wire [21:0] c_addr,
    output wire [31:0] c_wdata,
    output wire [3:0]  c_wbe,
    input  wire        c_ready,
    input  wire [31:0] c_rdata,
    input  wire        c_rvalid,
    input  wire        c_wdone,

    output wire        dbg_busy_lock,
    output wire        dbg_own_b,
    output wire [3:0]  dbg_own_beats,
    output wire        dbg_pend_rd,
    output wire        dbg_lock_wr,
    // A B or D transaction is still in flight. The 3D soft reset waits for this to stay low.
    output wire        os_3d
);

    reg         pend_rd, pend_wr;
    reg         burst_r;
    reg  [21:0] rd_addr_r;
    reg  [21:0] wr_addr_r;
    reg  [31:0] wdata_r;

    reg         busy_lock;
    reg         own_b;      // 1 = RasterIX bridge owns the in-flight txn
    reg         lock_wr;
    reg  [3:0]  own_beats;

    assign dbg_busy_lock = busy_lock;
    assign dbg_own_b     = own_b;
    assign dbg_own_beats = own_beats;
    assign dbg_pend_rd   = pend_rd;
    assign dbg_lock_wr   = lock_wr;

    wire a_want  = pend_rd || pend_wr;

    reg  [7:0] b_starve;
    wire       b_urgent = &b_starve;   // lost 255 issued rounds: goes first now

    // B wins when A is idle, or when it has waited long enough.
    wire sel_ab_b = b_req && (!a_want || b_urgent);

    /* D wins only when A and B are both idle, or when it has been starved d_starve_max issued rounds. */
    reg  [7:0] d_starve;
    wire       d_urgent = (d_starve >= d_starve_max);
    wire sel_d   = d_req && (d_urgent || (!a_want && !b_req));
    wire sel_b   = !sel_d && sel_ab_b;
    /* Outstanding-transaction queue (depth 2). Responses are in-order, so the
     * head names the owner currently receiving data. */
    reg  [1:0] os_cnt;
    reg  [1:0] os_own [0:1];     // 0 = A (PPU/upload), 1 = B (RasterIX), 2 = D
    reg        os_wr  [0:1];
    reg  [3:0] os_bts [0:1];
    reg        os_rd, os_wrp;    // head / tail pointers (1 bit: depth 2)

    wire can_issue = (os_cnt != 2'd2);   // at most two in flight
    wire issue   = (a_want || b_req || d_req) && c_ready && can_issue;
    // Must check !sel_b and !sel_d, or a PPU request would be dropped when another side wins.
    wire req_now = a_want && !sel_b && !sel_d && c_ready && can_issue;
    wire we_now  = sel_d ? d_we : (sel_b ? b_we : (!pend_rd && pend_wr));

    wire        burst_w = sel_d ? d_burst
                        : (sel_b ? b_burst : (we_now ? 1'b0 : burst_r));

    always @(posedge clk)
    begin
        p_arready <= 1'b0;

        if (rst)
        begin
            b_starve  <= 8'd0;
            d_starve  <= 8'd0;
            os_cnt    <= 2'd0;
            os_rd     <= 1'b0;
            os_wrp    <= 1'b0;
            pend_rd   <= 1'b0;
            pend_wr   <= 1'b0;
            busy_lock <= 1'b0;
        end
        else
        begin
            if (up_wen)
            begin
                pend_wr   <= 1'b1;
                wr_addr_r <= up_addr;
                wdata_r   <= up_wdata;
            end

            if (p_arvalid && !pend_rd && !p_arready)
            begin
                pend_rd   <= 1'b1;
                burst_r   <= p_burst;
                rd_addr_r <= p_araddr[21:0];
                p_arready <= 1'b1;
            end

            if (req_now)
            begin
                if (we_now)
                    pend_wr <= 1'b0;
                else
                    pend_rd <= 1'b0;
            end

            if (issue)
            begin
                /* push the new transaction onto the outstanding queue */
                os_own[os_wrp] <= {sel_d, sel_b};
                os_wr [os_wrp] <= we_now;
                os_bts[os_wrp] <= we_now ? 4'd0 : (burst_w ? 4'd8 : 4'd1);
                os_wrp         <= ~os_wrp;
                busy_lock <= 1'b1;          // kept for the dbg_* taps
                own_b     <= sel_b;
                lock_wr   <= we_now;
                own_beats <= we_now ? 4'd0 : (burst_w ? 4'd8 : 4'd1);
                // Count only issued rounds, and saturate instead of wrapping.
                if (sel_b)                       b_starve <= 8'd0;
                else if (b_req && !(&b_starve))  b_starve <= b_starve + 8'd1;
                if (sel_d)                       d_starve <= 8'd0;
                else if (d_req && !(&d_starve))  d_starve <= d_starve + 8'd1;
            end

            // A completion pops the oldest owner, also in the same cycle as a new issue.
            if (os_cnt != 2'd0)
            begin
                if (os_wr[os_rd] && c_wdone)
                begin
                    os_rd     <= ~os_rd;
                    busy_lock <= 1'b0;
                end
                else if (!os_wr[os_rd] && c_rvalid)
                begin
                    os_bts[os_rd] <= os_bts[os_rd] - 4'd1;
                    if (os_bts[os_rd] == 4'd1)
                    begin
                        os_rd     <= ~os_rd;
                        busy_lock <= 1'b0;
                    end
                end
            end

            /* outstanding count: +1 on issue, -1 on a completion */
            case ({issue, (os_cnt != 2'd0) &&
                          ((os_wr[os_rd] && c_wdone) ||
                           (!os_wr[os_rd] && c_rvalid && os_bts[os_rd] == 4'd1))})
                2'b10: os_cnt <= os_cnt + 2'd1;
                2'b01: os_cnt <= os_cnt - 2'd1;
                default: ;   // 00 idle, 11 one in one out
            endcase
        end
    end

    assign c_req   = issue;
    assign c_we    = we_now;
    assign c_burst = burst_w;
    assign c_wsel  = sel_d && d_wsel;
    assign c_addr  = sel_d ? d_addr  : (sel_b ? b_addr  : (we_now ? wr_addr_r : rd_addr_r));
    assign c_wdata = sel_d ? d_wdata : (sel_b ? b_wdata : wdata_r);
    assign c_wbe   = sel_d ? 4'hF    : (sel_b ? b_wbe   : 4'hF);

    wire [1:0] os_head = os_own[os_rd];
    wire os_busy    = (os_cnt != 2'd0);
    // either in-flight entry belongs to B or D
    assign os_3d = ((os_cnt != 2'd0) && (os_own[os_rd] != 2'd0))
                || ((os_cnt == 2'd2) && (os_own[~os_rd] != 2'd0));

    assign b_ready  = c_ready && sel_b && can_issue;
    assign b_rvalid = c_rvalid && os_busy && (os_head == 2'd1);
    assign b_wdone  = c_wdone  && os_busy && (os_head == 2'd1);

    assign p_rdata  = c_rdata;
    assign p_rvalid = c_rvalid && os_busy && (os_head == 2'd0);

    assign d_ready  = c_ready && sel_d && can_issue;
    assign d_rvalid = c_rvalid && os_busy && (os_head == 2'd2);
    assign d_wdone  = c_wdone  && os_busy && (os_head == 2'd2);

endmodule
