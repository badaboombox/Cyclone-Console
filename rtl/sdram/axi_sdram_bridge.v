// Cyclone Console - AXI slave to SDRAM bridge
//
// Connects RasterIX's 32-bit AXI memory port to the SDRAM request interface.
//   - Reads are split into 8-word bursts where aligned, single words otherwise. The next chunk is
//     requested as soon as the previous one is accepted, if the FIFO has room for it.
//   - Writes: aligned 8-beat groups go out as one burst, the rest as single words. The B response
//     waits until every write has finished.
//   - Reads win over writes when both are waiting.
// Assumes INCR bursts of 32-bit beats. IDs are returned, the response is always OKAY.
// m_req is held until m_req && m_ready (a pulse could be missed during a refresh).

module axi_sdram_bridge #(
    parameter ID_WIDTH = 8
) (
    input  wire                  clk,
    input  wire                  rst,

    // AXI slave: write address / data / response
    input  wire [ID_WIDTH-1:0]   s_awid,
    input  wire [31:0]           s_awaddr,
    input  wire [7:0]            s_awlen,
    input  wire                  s_awvalid,
    output reg                   s_awready,

    input  wire [31:0]           s_wdata,
    input  wire [3:0]            s_wstrb,
    input  wire                  s_wlast,
    input  wire                  s_wvalid,
    output wire                  s_wready,

    output reg  [ID_WIDTH-1:0]   s_bid,
    output wire [1:0]            s_bresp,
    output reg                   s_bvalid,
    input  wire                  s_bready,

    // AXI slave: read address / data
    input  wire [ID_WIDTH-1:0]   s_arid,
    input  wire [31:0]           s_araddr,
    input  wire [7:0]            s_arlen,
    input  wire                  s_arvalid,
    output reg                   s_arready,

    output reg  [ID_WIDTH-1:0]   s_rid,
    output wire [31:0]           s_rdata,
    output wire [1:0]            s_rresp,
    output wire                  s_rlast,
    output wire                  s_rvalid,
    input  wire                  s_rready,

    // SDRAM client port (word addressed)
    output wire                  m_req,
    output wire                  m_we,
    output wire                  m_burst,
    output wire [21:0]           m_addr,
    output wire [31:0]           m_wdata,
    output wire [3:0]            m_wbe,
    input  wire                  m_ready,
    input  wire [31:0]           m_rdata,
    input  wire                  m_rvalid,
    input  wire                  m_wdone,
    // Write-burst data for sdram_cdc's write-data FIFO.
    output wire                  m_wd_wr,
    output wire [35:0]           m_wd_data,   // {wstrb, wdata}
    input  wire                  m_wd_full,

    // 3D soft reset, first phase: accept no new bursts and pad a half-collected write burst with
    // masked beats. `quiet` means it is safe to hold the bridge in reset.
    input  wire                  quiesce,
    output wire                  quiet,

    output wire [2:0]            dbg_state
);

    assign s_bresp = 2'b00;
    assign s_rresp = 2'b00;

    assign dbg_state = state;

    localparam ST_IDLE    = 3'd0;
    localparam ST_RD_REQ  = 3'd1;
    localparam ST_RD_DATA = 3'd2;
    localparam ST_WR_BEAT = 3'd3;
    localparam ST_WR_ISSUE= 3'd4;
    localparam ST_WR_WAIT = 3'd5;   // wait for all writes before the B response
    localparam ST_WR_RESP = 3'd6;
    // Write burst: 8 beats go into the write-data FIFO, then one burst request follows, so the
    // controller writes them in a single open row.
    localparam ST_WB      = 3'd7;

    reg [2:0]  state;

    // transaction latches
    reg [21:0] addr_w;       // current word address
    reg [8:0]  req_left;     // read beats not yet requested
    reg [8:0]  drain_left;   // read beats not yet drained to R
    reg [4:0]  rd_infl;      // read beats ACCEPTED by the mux, not yet arrived (0..16)
    reg [3:0]  pend_n;       // beats of the read chunk being requested (1 or 8)
    reg        wlast_r;
    reg [31:0] wdata_r;
    reg [3:0]  wstrb_r;
    reg [8:0]  wbeats_left;  // write beats of this AXI burst not yet issued
    reg [2:0]  wb_cnt;       // beats pushed into the write-data FIFO, 0..7
    reg        wb_issue;     // ST_WB phase: 0 = collecting, 1 = requesting
    wire       wb_ok = (addr_w[2:0] == 3'd0) && (wbeats_left >= 9'd8);

    /* Writes issued to the mux but not yet reported done. Width 4 is ample:
     * the depth is capped by sdram_mux (2). */
    reg [3:0]  wr_out;
    reg        pend;         // level-held request toward the mux
    reg        pend_we;
    reg        pend_burst;

    // read data FIFO (16 x 32: two chunks)
    reg [31:0] rf [0:15];
    reg [4:0]  rwp, rrp;
    wire [4:0] rlevel     = rwp - rrp;
    wire       rf_empty   = (rlevel == 5'd0);

    assign s_rdata  = rf[rrp[3:0]];
    assign s_rvalid = !rf_empty;
    assign s_rlast  = (drain_left == 9'd1);
    // While quiescing, pad a started burst to 8 with masked beats.
    wire       wb_pad   = quiesce && (state == ST_WB) && !wb_issue && (wb_cnt != 3'd0);
    assign s_wready = !quiesce && (((state == ST_WR_BEAT) && !wb_ok)
                                || ((state == ST_WB) && !wb_issue && !m_wd_full));
    assign m_wd_wr   = (state == ST_WB) && !wb_issue && !m_wd_full && (quiesce ? wb_pad : s_wvalid);
    assign m_wd_data = wb_pad ? 36'd0 : {s_wstrb, s_wdata};
    assign quiet     = quiesce && !pend && !((state == ST_WB) && (wb_issue || (wb_cnt != 3'd0)));

    assign m_req   = pend;
    assign m_we    = pend_we;
    assign m_burst = pend_burst;
    assign m_addr  = addr_w;
    assign m_wdata = wdata_r;
    assign m_wbe   = wstrb_r;

    wire rd_chunk8 = (addr_w[2:0] == 3'd0) && (req_left >= 9'd8);
    // Credit check: the FIFO must have room for this chunk and everything already in flight,
    // because the read data can't be held off.
    wire [5:0] rd_need = {1'b0, rlevel} + {1'b0, rd_infl} + (rd_chunk8 ? 6'd8 : 6'd1);
    wire       rd_room = (rd_need <= 6'd16);
    wire       rd_acc  = pend && m_ready && !pend_we;           // a read chunk accepted this cycle
    wire       rd_arr  = m_rvalid && (rd_infl != 5'd0);          // a read beat arrives this cycle

    always @(posedge clk)
    begin
        s_awready <= 1'b0;
        s_arready <= 1'b0;

        if (rst)
        begin
            state    <= ST_IDLE;
            wr_out   <= 4'd0;
            pend     <= 1'b0;
            s_bvalid <= 1'b0;
            rwp      <= 5'd0;
            rrp      <= 5'd0;
            rd_infl  <= 5'd0;
        end
        else
        begin
            // Outstanding-write count, outside the FSM so an accept and a completion can share a cycle.
            case ({(((state == ST_WR_ISSUE) || ((state == ST_WB) && wb_issue)) && pend && m_ready),
                   m_wdone})
                2'b10: wr_out <= wr_out + 4'd1;
                2'b01: wr_out <= wr_out - 4'd1;
                default: ;   // 00 idle, 11 one in one out
            endcase

            // read data collection runs independent of the FSM state
            if (rd_arr)
            begin
                rf[rwp[3:0]] <= m_rdata;
                rwp          <= rwp + 5'd1;
            end
            /* beats in flight: + a chunk on its acceptance, - a beat on its
             * arrival; both can happen in one cycle */
            rd_infl <= rd_infl + (rd_acc ? {1'b0, pend_n} : 5'd0) - (rd_arr ? 5'd1 : 5'd0);

            // R channel drain
            if (s_rvalid && s_rready)
            begin
                rrp        <= rrp + 5'd1;
                drain_left <= drain_left - 9'd1;
            end

            case (state)
                ST_IDLE:
                begin
                    if (quiesce)
                        ;   // no new burst during a 3D soft reset
                    else if (s_arvalid && !s_arready)
                    begin
                        s_arready  <= 1'b1;
                        s_rid      <= s_arid;
                        addr_w     <= s_araddr[23:2];
                        req_left   <= {1'b0, s_arlen} + 9'd1;
                        drain_left <= {1'b0, s_arlen} + 9'd1;
                        state      <= ST_RD_REQ;
                    end
                    else if (s_awvalid && !s_awready)
                    begin
                        s_awready <= 1'b1;
                        s_bid     <= s_awid;
                        addr_w    <= s_awaddr[23:2];
                        wbeats_left <= {1'b0, s_awlen} + 9'd1;
                        state     <= ST_WR_BEAT;
                    end
                end

                // Request chunks back to back within the FIFO's credit. The address moves on acceptance.
                ST_RD_REQ:
                begin
                    if (pend)
                    begin
                        if (m_ready)
                        begin
                            pend   <= 1'b0;
                            addr_w <= addr_w + {18'd0, pend_n};
                            if (req_left == 9'd0)
                                state <= ST_RD_DATA;
                        end
                    end
                    else if (rd_room && !quiesce)   // no new read request while quiescing
                    begin
                        pend       <= 1'b1;
                        pend_we    <= 1'b0;
                        pend_burst <= rd_chunk8;
                        pend_n     <= rd_chunk8 ? 4'd8 : 4'd1;
                        req_left   <= req_left - (rd_chunk8 ? 9'd8 : 9'd1);
                    end
                end

                ST_RD_DATA:
                begin
                    // every chunk requested: done once all arrived and drained
                    if ((rd_infl == 5'd0) && (drain_left == 9'd0))
                        state <= ST_IDLE;
                end

                // ---- write: one controller write per W beat ----
                ST_WR_BEAT:
                begin
                    if (quiesce)
                        ;   // no new beat or burst while quiescing
                    else if (wb_ok)
                    begin
                        wb_cnt   <= 3'd0;
                        wb_issue <= 1'b0;
                        state    <= ST_WB;
                    end
                    else if (s_wvalid)
                    begin
                        wdata_r <= s_wdata;
                        wstrb_r <= s_wstrb;
                        wlast_r <= s_wlast;
                        state   <= ST_WR_ISSUE;
                    end
                end

                ST_WR_ISSUE:
                begin
                    if (!pend)
                    begin
                        pend       <= 1'b1;
                        pend_we    <= 1'b1;
                        pend_burst <= 1'b0;
                    end
                    else if (m_ready)
                    begin
                        /* ACCEPTED, not completed. Advance immediately; the
                         * outstanding count carries the completion debt. */
                        pend   <= 1'b0;
                        addr_w <= addr_w + 22'd1;
                        wbeats_left <= wbeats_left - 9'd1;
                        state  <= wlast_r ? ST_WR_WAIT : ST_WR_BEAT;
                    end
                end

                ST_WB:
                begin
                    if (!wb_issue)
                    begin
                        if (m_wd_wr)                       // this beat (or a masked pad beat) -> FIFO
                        begin
                            wb_cnt <= wb_cnt + 3'd1;
                            if (wb_cnt == 3'd7)
                            begin
                                wlast_r  <= quiesce ? 1'b1 : s_wlast;
                                wb_issue <= 1'b1;
                            end
                        end
                    end
                    else if (!pend)
                    begin
                        pend       <= 1'b1;
                        pend_we    <= 1'b1;
                        pend_burst <= 1'b1;
                    end
                    else if (m_ready)
                    begin
                        /* accepted; the outstanding count carries the wdone */
                        pend        <= 1'b0;
                        addr_w      <= addr_w + 22'd8;
                        wbeats_left <= wbeats_left - 9'd8;
                        state       <= wlast_r ? ST_WR_WAIT : ST_WR_BEAT;
                    end
                end

                // Wait for every issued write to complete before sending B.
                ST_WR_WAIT:
                begin
                    if (wr_out == 4'd0)
                    begin
                        s_bvalid <= 1'b1;
                        state    <= ST_WR_RESP;
                    end
                end

                ST_WR_RESP:
                begin
                    if (s_bready)
                    begin
                        s_bvalid <= 1'b0;
                        state    <= ST_IDLE;
                    end
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

endmodule
