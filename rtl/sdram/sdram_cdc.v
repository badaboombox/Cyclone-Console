// Cyclone Console - SDRAM controller with clock-domain crossing
//
// Runs sdram_ctrl in clk_sdram (133 MHz) and presents its host interface on clk_gpu (66.67 MHz).
// Async FIFOs with Gray pointers and 2-FF synchronisers:
//   command  (clk_gpu -> clk_sdram): {we, burst, addr, wdata, wbe}
//   response (clk_sdram -> clk_gpu): {is_wdone, rdata}
//   two write-data FIFOs for 8-word write bursts

module sdram_cdc #(
    parameter INIT_WAIT = 26600
) (
    input  wire        clk_gpu,
    input  wire        clk_sdram,
    input  wire        rst,          // async assert; synced into each domain

    // host interface (clk_gpu) — identical to sdram_ctrl
    input  wire        req,
    input  wire        we,
    input  wire        burst,
    input  wire [21:0] addr,
    input  wire [31:0] wdata,
    input  wire [3:0]  wbe,
    output wire        ready,
    output wire [31:0] rdata,
    output wire        rvalid,
    output wire        wdone,
    output wire        init_done,
    // Write-burst data: the AXI bridge pushes the 8 words before it issues the burst command.
    input  wire        wd_wr,
    input  wire [35:0] wd_wdata,   // {wbe[3:0], wdata[31:0]}
    output wire        wd_full,
    // Second write-data FIFO, for the raster spill queue. `wsel` says which FIFO a burst's data is
    // in; the order is kept, so the controller sees one in-order stream.
    input  wire        wd2_wr,
    input  wire [35:0] wd2_wdata,
    output wire        wd2_full,
    input  wire        wsel,        // with req && we && burst: 0 = wd_*, 1 = wd2_*

    // SDRAM PHY (clk_sdram)
    output wire        s_cke,
    output wire        s_cs_n,
    output wire        s_ras_n,
    output wire        s_cas_n,
    output wire        s_we_n,
    output wire [1:0]  s_ba,
    output wire [11:0] s_a,
    output wire [3:0]  s_dqm,
    input  wire [31:0] s_dq_i,
    output wire [31:0] s_dq_o,
    output wire        s_dq_oe,
    output wire [31:0] s_dq_t     // per-pin tristate control for the pads (sdram_ctrl)
);

    // ---- reset synchronizers (active-low per domain) ----
    reg [1:0] rstg_sync, rsts_sync;
    always @(posedge clk_gpu or posedge rst)
        if (rst) rstg_sync <= 2'b00; else rstg_sync <= {rstg_sync[0], 1'b1};
    always @(posedge clk_sdram or posedge rst)
        if (rst) rsts_sync <= 2'b00; else rsts_sync <= {rsts_sync[0], 1'b1};
    wire rstn_gpu   = rstg_sync[1];
    wire rstn_sdram = rsts_sync[1];
    wire rst_sdram  = !rstn_sdram;

    // ---- command FIFO: clk_gpu -> clk_sdram ----
    wire        cmd_wfull;
    wire        cmd_rempty;
    wire [59:0] cmd_rdata_w;
    wire        cmd_pop;

    /* host may issue when the cmd FIFO has room -- and the burst-source FIFO (it never fills in practice: it holds
     * one bit per burst write queued or in progress, <= 4 + 1, and is 8 deep; gated anyway) */
    wire src_wfull;
    assign ready = !cmd_wfull && !src_wfull;

    afifo #(.LGFIFO(2), .WIDTH(60)) u_cmd (
        .i_wclk(clk_gpu),   .i_wr_reset_n(rstn_gpu),
        .i_wr(req && ready), .i_wr_data({we, burst, addr, wdata, wbe}),
        .o_wr_full(cmd_wfull),
        .i_rclk(clk_sdram), .i_rd_reset_n(rstn_sdram),
        .i_rd(cmd_pop), .o_rd_data(cmd_rdata_w), .o_rd_empty(cmd_rempty)
    );

    wire        c_we    = cmd_rdata_w[59];
    wire        c_burst = cmd_rdata_w[58];
    wire [21:0] c_addr  = cmd_rdata_w[57:36];
    wire [31:0] c_wdata = cmd_rdata_w[35:4];
    wire [3:0]  c_wbe   = cmd_rdata_w[3:0];

    // ---- write-burst data FIFOs: clk_gpu -> clk_sdram ----
    wire        wd_rempty, wd2_rempty;
    wire [35:0] wd_rdata, wd2_rdata;
    wire        wd1_pop, wd2_pop;
    afifo #(.LGFIFO(4), .WIDTH(36)) u_wd (
        .i_wclk(clk_gpu),   .i_wr_reset_n(rstn_gpu),
        .i_wr(wd_wr && !wd_full), .i_wr_data(wd_wdata),
        .o_wr_full(wd_full),
        .i_rclk(clk_sdram), .i_rd_reset_n(rstn_sdram),
        .i_rd(wd1_pop), .o_rd_data(wd_rdata), .o_rd_empty(wd_rempty)
    );
    afifo #(.LGFIFO(4), .WIDTH(36)) u_wd2 (
        .i_wclk(clk_gpu),   .i_wr_reset_n(rstn_gpu),
        .i_wr(wd2_wr && !wd2_full), .i_wr_data(wd2_wdata),
        .o_wr_full(wd2_full),
        .i_rclk(clk_sdram), .i_rd_reset_n(rstn_sdram),
        .i_rd(wd2_pop), .o_rd_data(wd2_rdata), .o_rd_empty(wd2_rempty)
    );

    /* burst-source FIFO: one bit per burst-write command, pushed in the same clk_gpu cycle as the command, so it
     * crosses with the command's own latency (same afifo, same synchronisers) */
    wire src_rempty;
    wire src_rdata;
    wire src_pop;
    afifo #(.LGFIFO(3), .WIDTH(1)) u_src (
        .i_wclk(clk_gpu),   .i_wr_reset_n(rstn_gpu),
        .i_wr(req && ready && we && burst), .i_wr_data(wsel),
        .o_wr_full(src_wfull),
        .i_rclk(clk_sdram), .i_rd_reset_n(rstn_sdram),
        .i_rd(src_pop), .o_rd_data(src_rdata), .o_rd_empty(src_rempty)
    );

    // Merger: feeds the controller 8 words at a time from the oldest burst's FIFO, and only
    // once that burst's command has crossed.
    reg  [2:0]  mg_k;   // words of the current burst handed over, 0..7
    wire        wd_pop;
    wire        mg_valid = !src_rempty && (src_rdata ? !wd2_rempty : !wd_rempty);
    wire [35:0] mg_data  = src_rdata ? wd2_rdata : wd_rdata;
    assign wd1_pop = wd_pop && !src_rdata;
    assign wd2_pop = wd_pop &&  src_rdata;
    assign src_pop = wd_pop && (mg_k == 3'd7);
    always @(posedge clk_sdram)
        if (rst_sdram)   mg_k <= 3'd0;
        else if (wd_pop) mg_k <= mg_k + 3'd1;

    // ---- sdram_ctrl in the clk_sdram domain ----
    wire        ctrl_ready, ctrl_rvalid, ctrl_wdone, ctrl_init;
    wire [31:0] ctrl_rdata;

    // present a command while one is queued; the controller consumes it when
    // ready, and we pop the FIFO that same cycle
    wire ctrl_req = !cmd_rempty;
    assign cmd_pop = ctrl_req && ctrl_ready;

    sdram_ctrl #(
        .INIT_WAIT(INIT_WAIT)
    ) ctrl (
        .clk(clk_sdram), .rst(rst_sdram),
        .req(ctrl_req), .we(c_we), .burst(c_burst), .addr(c_addr),
        .wd_valid(mg_valid), .wd_data(mg_data), .wd_pop(wd_pop),
        .wdata(c_wdata), .wbe(c_wbe),
        .ready(ctrl_ready), .rdata(ctrl_rdata), .rvalid(ctrl_rvalid),
        .wdone(ctrl_wdone), .init_done(ctrl_init),
        .s_cke(s_cke), .s_cs_n(s_cs_n), .s_ras_n(s_ras_n),
        .s_cas_n(s_cas_n), .s_we_n(s_we_n),
        .s_ba(s_ba), .s_a(s_a), .s_dqm(s_dqm),
        .s_dq_i(s_dq_i), .s_dq_o(s_dq_o), .s_dq_oe(s_dq_oe), .s_dq_t(s_dq_t)
    );

    // ---- response FIFO: clk_sdram -> clk_gpu ----
    wire        rsp_wfull;
    wire        rsp_rempty;
    wire [32:0] rsp_rdata_w;

    afifo #(.LGFIFO(4), .WIDTH(33)) u_rsp (
        .i_wclk(clk_sdram), .i_wr_reset_n(rstn_sdram),
        .i_wr((ctrl_rvalid || ctrl_wdone) && !rsp_wfull),
        .i_wr_data({ctrl_wdone, ctrl_rdata}),
        .o_wr_full(rsp_wfull),
        .i_rclk(clk_gpu),   .i_rd_reset_n(rstn_gpu),
        .i_rd(!rsp_rempty), .o_rd_data(rsp_rdata_w), .o_rd_empty(rsp_rempty)
    );

    // one response consumed per gpu cycle it is available
    assign rvalid = !rsp_rempty && !rsp_rdata_w[32];
    assign wdone  = !rsp_rempty &&  rsp_rdata_w[32];
    assign rdata  = rsp_rdata_w[31:0];

    // ---- init_done level, synced to clk_gpu ----
    reg [1:0] init_sync;
    always @(posedge clk_gpu)
        init_sync <= {init_sync[0], ctrl_init};
    assign init_done = init_sync[1];

endmodule
