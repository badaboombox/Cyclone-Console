// Cyclone Console - SDR SDRAM controller
//
// 32-bit data bus: two 16-bit chips (4M x 16) in lockstep = 4M x 32-bit words.
// All banks closed between transactions, CL = 3, single words or 8-word bursts.
// Word address: {row[11:0], bank[1:0], col[7:0]}.

module sdram_ctrl #(
    // Timings in clocks at 133.33 MHz (7.5 ns). They must follow clk_sdram.
    parameter INIT_WAIT   = 26600, // 200 us @ 133 MHz
    parameter tRCD        = 3,     // 20 ns @ 7.5 ns/clk = 22.5 ns
    parameter tRP         = 3,
    parameter tRFC        = 9,     // 66 ns -> 67.5 ns
    parameter tMRD        = 2,
    parameter tWR         = 2,
    parameter CL          = 3,
    // Cycles from the RD command to the first sample of the data bus.
    // 1039 at 133 MHz. Must follow clk_sdram, or the refresh period leaves the SDRAM's spec.
    parameter REFRESH_DIV = 1039   // 7.8125 us @ 133 MHz
) (
    input  wire        clk,
    input  wire        rst,

    // host port (word granularity)
    input  wire        req,
    input  wire        we,
    // 8-word burst, address 8-aligned. A write burst opens the row once and takes its data and byte
    // enables from the write-data FIFO below, with one wdone for all 8.
    input  wire        burst,
    /* write-data FIFO head (first-word fall-through, from sdram_cdc):
     * {wbe[3:0], wdata[31:0]}; popped in the cycle its WRITE is issued */
    input  wire        wd_valid,
    input  wire [35:0] wd_data,
    output wire        wd_pop,
    input  wire [21:0] addr,
    input  wire [31:0] wdata,
    input  wire [3:0]  wbe,        // byte enables for writes

    output wire        ready,      // accepts req this cycle
    output reg  [31:0] rdata,
    output reg         rvalid,
    output reg         wdone,
    output reg         init_done,

    // SDRAM pins. syn_useioff packs each output register into its pad's IO cell, so clock-to-pad
    // doesn't depend on placement. Each flop may drive only its pad.
    (* syn_useioff = 1 *) output reg         s_cke,
    (* syn_useioff = 1 *) output reg         s_cs_n,
    (* syn_useioff = 1 *) output reg         s_ras_n,
    (* syn_useioff = 1 *) output reg         s_cas_n,
    (* syn_useioff = 1 *) output reg         s_we_n,
    (* syn_useioff = 1 *) output reg  [1:0]  s_ba,
    (* syn_useioff = 1 *) output reg  [11:0] s_a,
    (* syn_useioff = 1 *) output reg  [3:0]  s_dqm,
    input  wire [31:0] s_dq_i,
    (* syn_useioff = 1 *) output reg  [31:0] s_dq_o,
    /* The bus enable for simulation (sdram_model) and anything else that
     * wants one bit. The PADS use s_dq_t below. */
    output reg         s_dq_oe,
    // Per-pin tristate control, active high = Hi-Z, one IO-cell flop per pin.
    output wire [31:0] s_dq_t
);

    // command encodings {ras,cas,we} with cs asserted
    // NOP = all high (default assignment in the clocked block)
    localparam CMD_ACT  = 3'b011;
    localparam CMD_RD   = 3'b101;
    localparam CMD_WR   = 3'b100;
    localparam CMD_PALL = 3'b010;
    localparam CMD_REF  = 3'b001;
    localparam CMD_MRS  = 3'b000;

    task cmd;
        input [2:0] c;
        begin
            k_cs_n  <= 1'b0;
            k_ras_n <= c[2];
            k_cas_n <= c[1];
            k_we_n  <= c[0];
        end
    endtask

    localparam ST_INIT_WAIT = 4'd0;
    localparam ST_INIT_PALL = 4'd1;
    localparam ST_INIT_REF1 = 4'd2;
    localparam ST_INIT_REF2 = 4'd3;
    localparam ST_INIT_MRS  = 4'd4;
    localparam ST_IDLE      = 4'd5;
    localparam ST_REFRESH   = 4'd6;
    localparam ST_ACT       = 4'd7;
    localparam ST_RD_WAIT   = 4'd9;
    localparam ST_RD_PRE    = 4'd10;
    localparam ST_WR_WAIT   = 4'd11;
    localparam ST_WB        = 4'd12;   // write burst: 8 WRITEs in the open row

    reg [3:0]  state;
    // Output stage 1: the FSM's outputs in fabric flops. Stage 2 (the s_* ports) is a straight copy
    // in the IO cells.
    reg        k_cke, k_cs_n, k_ras_n, k_cas_n, k_we_n;
    reg [1:0]  k_ba;
    reg [11:0] k_a;
    reg [3:0]  k_dqm;
    reg [31:0] k_dq_o;
    reg        k_dq_oe;
    always @(posedge clk)
    begin
        s_cke   <= k_cke;
        s_cs_n  <= k_cs_n;
        s_ras_n <= k_ras_n;
        s_cas_n <= k_cas_n;
        s_we_n  <= k_we_n;
        s_ba    <= k_ba;
        s_a     <= k_a;
        s_dqm   <= k_dqm;
        s_dq_o  <= k_dq_o;
        s_dq_oe <= k_dq_oe;
    end
    reg [15:0] dly;
    // Registered copy of (dly == 0). Every load goes through dly_set(), which keeps it in step.
    reg        dly_z;
    task dly_set;
        input [15:0] v;
        begin
            dly   <= v;
            dly_z <= (v == 16'd0);
        end
    endtask
    reg [10:0] ref_cnt;
    reg        ref_due;

    reg        r_we;
    reg        r_burst;
    reg        r_wburst;   // this write is an 8-word burst
    reg [2:0]  r_k;        // write-burst word being issued, 0..7
    // One-word write-data prefetch, so the pad registers load from a nearby flop.
    reg        wq_v;
    reg [35:0] wq_d;
    wire       wq_take = (state == ST_WB) && wq_v;
    reg [21:0] r_addr;
    reg [31:0] r_wdata;
    reg [3:0]  r_wbe;
    // Read-capture delay after the RD command, measured on the board.
    localparam [2:0] RD_CAP_CYC = 3'd3;
    // read data return engine: wait CL+1 after RD hits the bus, then rv_cnt beats
    reg [3:0]  rv_wait;   // 4 bits: RD_CAP_CYC + 1 for the output stage
    reg [3:0]  rv_cnt;

    assign ready = init_done && (state == ST_IDLE) && !ref_due;

    always @(posedge clk)
    begin
        rvalid <= 1'b0;
        wdone  <= 1'b0;
        // default: NOP
        k_cs_n  <= 1'b0;
        k_ras_n <= 1'b1;
        k_cas_n <= 1'b1;
        k_we_n  <= 1'b1;
        k_dq_oe <= 1'b0;

        // read data return: command spends a cycle on the bus before the chip
        // registers it, so first data lands CL+1 cycles after we issue RD
        if (rv_wait != 4'd0)
        begin
            rv_wait <= rv_wait - 4'd1;
        end
        else if (rv_cnt != 4'd0)
        begin
            rdata  <= s_dq_i;
            rvalid <= 1'b1;
            rv_cnt <= rv_cnt - 4'd1;
        end

        if (rst)
        begin
            state     <= ST_INIT_WAIT;
            dly_set(INIT_WAIT[15:0]);
            init_done <= 1'b0;
            k_cke     <= 1'b1;
            k_dqm     <= 4'hF;
            ref_cnt   <= 11'd0;
            ref_due   <= 1'b0;
            rv_wait   <= 4'd0;
            rv_cnt    <= 4'd0;
        end
        else
        begin
            // refresh scheduling
            if (init_done)
            begin
                if (ref_cnt == REFRESH_DIV[10:0])
                begin
                    ref_cnt <= 11'd0;
                    ref_due <= 1'b1;
                end
                else
                begin
                    ref_cnt <= ref_cnt + 11'd1;
                end
            end

            case (state)
                ST_INIT_WAIT:
                begin
                    if (dly_z)
                    begin
                        cmd(CMD_PALL);
                        k_a[10] <= 1'b1;
                        dly_set(tRP[15:0]);
                        state   <= ST_INIT_PALL;
                    end
                    else
                    begin
                        dly_set(dly - 16'd1);
                    end
                end

                ST_INIT_PALL:
                begin
                    if (dly_z)
                    begin
                        cmd(CMD_REF);
                        dly_set(tRFC[15:0]);
                        state <= ST_INIT_REF1;
                    end
                    else dly_set(dly - 16'd1);
                end

                ST_INIT_REF1:
                begin
                    if (dly_z)
                    begin
                        cmd(CMD_REF);
                        dly_set(tRFC[15:0]);
                        state <= ST_INIT_REF2;
                    end
                    else dly_set(dly - 16'd1);
                end

                ST_INIT_REF2:
                begin
                    if (dly_z)
                    begin
                        cmd(CMD_MRS);
                        k_ba <= 2'b00;
                        k_a  <= 12'b00_1_00_011_0_011; // A9=1 single writes, CL=3, BL=8 seq
                        dly_set(tMRD[15:0]);
                        state <= ST_INIT_MRS;
                    end
                    else dly_set(dly - 16'd1);
                end

                ST_INIT_MRS:
                begin
                    if (dly_z)
                    begin
                        init_done <= 1'b1;
                        k_dqm     <= 4'h0;
                        state     <= ST_IDLE;
                    end
                    else dly_set(dly - 16'd1);
                end

                ST_IDLE:
                begin
                    if (ref_due)
                    begin
                        cmd(CMD_REF);
                        ref_due <= 1'b0;
                        dly_set(tRFC[15:0]);
                        state   <= ST_REFRESH;
                    end
                    else if (req)
                    begin
                        r_we    <= we;
                        r_burst <= burst && !we;
                        r_wburst <= burst && we;
                        r_addr  <= addr;
                        r_wdata <= wdata;
                        r_wbe   <= wbe;
                        cmd(CMD_ACT);
                        k_ba    <= addr[9:8];
                        k_a     <= addr[21:10];
                        dly_set(tRCD[15:0] - 16'd1);
                        state   <= ST_ACT;
                    end
                end

                ST_REFRESH:
                begin
                    if (dly_z) state <= ST_IDLE;
                    else dly_set(dly - 16'd1);
                end

                ST_ACT:
                begin
                    if (dly_z)
                    begin
                        if (r_we && r_wburst)
                        begin
                            /* tRCD is met: the first WRITE may go next cycle,
                             * as soon as its data word is in the FIFO */
                            r_k   <= 3'd0;
                            state <= ST_WB;
                        end
                        else if (r_we)
                        begin
                            cmd(CMD_WR);
                            k_ba    <= r_addr[9:8];
                            k_a     <= {4'b0100, r_addr[7:0]}; // A10=1 auto-precharge
                            k_dq_o  <= r_wdata;
                            k_dq_oe <= 1'b1;
                            k_dqm   <= ~r_wbe;
                            dly_set((tWR + tRP));
                            state   <= ST_WR_WAIT;
                        end
                        else
                        begin
                            // A10 = 0: no auto-precharge. The row stays open until the burst has finished, then it is
                            // precharged explicitly.
                            cmd(CMD_RD);
                            k_ba    <= r_addr[9:8];
                            k_a     <= {4'b0000, r_addr[7:0]};
                            /* +1: the READ reaches the pins a cycle later,
                             * through the output stage below */
                            rv_wait <= {1'b0, RD_CAP_CYC} + 4'd1;
                            rv_cnt  <= r_burst ? 4'd8 : 4'd1;
                            // The chip always streams 8 beats. Single reads drop beats 2-8.
                            // Let all 8 beats land before the precharge: CL + 8 beats + 2 register stages.
                            dly_set(CL[15:0] + 16'd10);
                            state   <= ST_RD_WAIT;
                        end
                    end
                    else dly_set(dly - 16'd1);
                end

                ST_RD_WAIT:
                begin
                    if (dly_z)
                    begin
                        cmd(CMD_PALL);              // PRE; A10=0 -> this bank only
                        k_ba  <= r_addr[9:8];
                        k_a   <= 12'b0;
                        dly_set(tRP[15:0]);
                        state <= ST_RD_PRE;
                    end
                    else dly_set(dly - 16'd1);
                end

                ST_RD_PRE:
                begin
                    if (dly_z) state <= ST_IDLE;
                    else dly_set(dly - 16'd1);
                end

                // One WRITE per data word, the 8th with auto-precharge. A late word just costs a NOP.
                ST_WB:
                begin
                    if (wq_take)
                    begin
                        cmd(CMD_WR);
                        k_ba    <= r_addr[9:8];
                        k_a     <= {1'b0, (r_k == 3'd7), 2'b00, r_addr[7:3], r_k};
                        k_dq_o  <= wq_d[31:0];
                        k_dq_oe <= 1'b1;
                        k_dqm   <= ~wq_d[35:32];
                        if (r_k == 3'd7)
                        begin
                            dly_set((tWR + tRP));
                            state <= ST_WR_WAIT;
                        end
                        else
                            r_k <= r_k + 3'd1;
                    end
                end

                ST_WR_WAIT:
                begin
                    // hold byte mask one extra cycle: the chip registers the
                    // WR command (and dqm) a cycle after we drive it
                    if (dly != (tWR[15:0] + tRP[15:0]))
                        k_dqm <= 4'h0;
                    if (dly_z)
                    begin
                        wdone <= 1'b1;
                        state <= ST_IDLE;
                    end
                    else dly_set(dly - 16'd1);
                end

                default: state <= ST_IDLE;
            endcase
        end
    end

    // Per-pin tristate flops, each in its own kept hierarchy so synthesis can't merge them.
    wire dq_t_next = !k_dq_oe;

    // prefetch refill: when empty, or in the cycle its word is consumed
    assign wd_pop = !rst && wd_valid && (!wq_v || wq_take);
    always @(posedge clk)
        if (rst)
            wq_v <= 1'b0;
        else if (wd_pop)
        begin
            wq_d <= wd_data;
            wq_v <= 1'b1;
        end
        else if (wq_take)
            wq_v <= 1'b0;

    genvar gi;
    generate
        for (gi = 0; gi < 32; gi = gi + 1)
        begin : g_dq_t
            sdram_io_ff #(.INIT(1'b1)) u_t (.clk(clk), .d(dq_t_next), .q(s_dq_t[gi]));
        end
    endgenerate

`ifndef SYNTHESIS
    // the pads' per-pin controls must be the bus enable, inverted, every cycle
    always @(posedge clk)
        if (!rst && (s_dq_oe === 1'b0 || s_dq_oe === 1'b1) && (s_dq_t !== {32{~s_dq_oe}}))
        begin
            $display("sdram_ctrl: s_dq_t %08x != ~s_dq_oe (%b) at %t", s_dq_t, s_dq_oe, $time);
            $stop;
        end
    // the registered zero flag must track the counter exactly
    always @(posedge clk)
        if (!rst && (dly_z !== (dly == 16'd0)))
        begin
            $display("sdram_ctrl: dly_z %b but dly %0d at %t", dly_z, dly, $time);
            $stop;
        end
`endif

endmodule

/* verilator lint_off DECLFILENAME */
/* verilator lint_off PROCASSINIT */
// One output register packed into its pad's IO cell. Plain Verilog for simulation.
(* keep_hierarchy *)
module sdram_io_ff #(
    parameter INIT = 1'b0
) (
    input  wire clk,
    input  wire d,
    output wire q
);
    // the initial value is the IOLOGIC flop's power-up state (INIT=1: Hi-Z)
    (* syn_useioff = 1 *) reg r = INIT;
    always @(posedge clk) r <= d;
    assign q = r;
endmodule
/* verilator lint_on PROCASSINIT */
/* verilator lint_on DECLFILENAME */
