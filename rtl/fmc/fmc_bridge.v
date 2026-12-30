// Cyclone Console - FMC bridge
//
// CPU side: STM32 FMC, async PSRAM-style slave, 16-bit data, 10-bit word address.
// Write strobes are captured in clk_fast and handed to the GPU clock domain.
//
// Windows (fmc_a[9:8]):
//   00 REGS     write a 16-bit register (rw_* bus, decoded in gpu_regfile)
//   01 STREAM   write pairs (low, high) -> 32-bit words into the command FIFO -> RasterIX
//   10 SDRAM_UP a[1:0] = 0 PTR_LO, 1 PTR_HI (word address), 2 DATA (pairs, auto-increment)
//   11 STATUS   reads, slot = fmc_a[6:0] (map at the read path below)

module fmc_bridge #(
    parameter FIFO_LG = 9   // 512 x 32 command FIFO
) (
    input  wire        clk,      // GPU domain, 66.67 MHz: dispatch and reads
    // Strobe capture domain (clk_sdram): the faster clock allows shorter FMC write timing.
    input  wire        clk_fast,
    input  wire        rst,

    // FMC pins
    input  wire        fmc_ne,
    input  wire        fmc_nwe,
    input  wire        fmc_noe,
    input  wire [9:0]  fmc_a,
    input  wire [15:0] fmc_d_i,
    output reg  [15:0] fmc_d_o,
    output wire        fmc_d_oe,

    // register write bus (SoC top decodes)
    output reg         rw_wen,
    output reg  [7:0]  rw_addr,
    output reg  [15:0] rw_wdata,

    // command stream out (AXIS-lite)
    output wire [31:0] cmd_tdata,
    output wire        cmd_tvalid,
    input  wire        cmd_tready,

    // SDRAM upload port (word writes, toward arbiter)
    output reg         up_wen,
    output reg  [21:0] up_addr,
    output reg  [31:0] up_wdata,

    // status flags readback, STATUS slot 1 (gpu_top.v packs the live bits; see the read path)
    input  wire [15:0] status_flags,

    // PPU line-overrun count, readable at STATUS slot 5 (byte 0x60A)
    input  wire [15:0] dbg_overrun,
    input  wire [15:0] dbg_swaps,      // slot 9: {2'b0, rix_swap_vs, rix_swapped, swap_pend[3:0], swap_cnt[7:0]}
    /* Die temperature (read slot 32): {sample_count[7:0], DTR code[7:0]}. */
    input  wire [15:0] dbg_die_temp,
    // Slots 44/45: geometry engine busy cycles, 32 bits, low / high.
    input  wire [31:0] dbg_geo_busy_cyc,
    // Slots 57-60: clk cycles with the command FIFO empty, and cycles the GPU waited on the MCU.
    input  wire [31:0] dbg_cyc_fempty,
    input  wire [31:0] dbg_cyc_starve,
    // Slots 62/63: swap tag checks from t3d_swap. Both read 0 on a healthy system.
    input  wire [15:0] dbg_swaptag,
    input  wire [15:0] dbg_swaptag2,
    // Slot 75: primitives dropped because every vertex was outside one clip plane.
    input  wire [15:0] dbg_geo_outcoded,

    // Wait request to the STM32 (NWAIT). Asserted while the command FIFO is nearly full,
    // so back-to-back stream writes slow down instead of getting lost.
    output wire        fmc_wait,

    // 3D soft reset: while high, the command FIFO is emptied and STREAM writes are dropped.
    input  wire        stream_flush
);

    // ---- CDC: sync controls, detect end-of-write strobe ---------------------

    reg [2:0] ne_s, nwe_s, noe_s;
    always @(posedge clk_fast)
    begin
        ne_s  <= {ne_s[1:0], fmc_ne};
        nwe_s <= {nwe_s[1:0], fmc_nwe};
        noe_s <= {noe_s[1:0], fmc_noe};
    end

    // Address, data and chip select are sampled on the synchronized falling edge of NWE,
    // where the FMC guarantees they are stable. The write strobe fires on the rising edge.
    // NWE low must last longer than about 3 clk_fast cycles.
    wire nwe_fall = !nwe_s[1] &&  nwe_s[2];
    wire nwe_rise =  nwe_s[1] && !nwe_s[2];

    reg  [9:0]  a_lat;
    reg  [15:0] d_lat;
    reg         sel_lat;

    always @(posedge clk_fast)
    begin
        if (nwe_fall)
        begin
            a_lat   <= fmc_a;
            d_lat   <= fmc_d_i;
            sel_lat <= !ne_s[1];   // selected at the START of the access
        end
    end

    // Ignore further strobes for about 30 ns after a write, to reject ringing on NWE.
    localparam [3:0] WR_HOLDOFF = 4'd4;
    reg  [3:0] holdoff;

    // At most one write per NE-low period: read cycles can cause false NWE edges.
    reg armed;

    wire raw_rise = nwe_rise && sel_lat;              // every qualified edge
    // Not a write if NOE was active, i.e. during a read cycle.
    wire wr_stb   = raw_rise && (holdoff == 4'd0) && armed && noe_s[1];

    // CDC: capture domain (clk_fast) -> dispatch domain (clk).
    reg  [9:0]  a_hold;             // clk_fast: payload, stable strobe-to-strobe
    reg  [15:0] d_hold;
    reg        wr_tgl;              // clk_fast: flips once per accepted write
    reg  [2:0] wr_tgl_s;            // clk: 2FF sync + edge detect
    always @(posedge clk)
        wr_tgl_s <= rst ? 3'b000 : {wr_tgl_s[1:0], wr_tgl};
    wire wr_stb_gpu = wr_tgl_s[2] ^ wr_tgl_s[1];

    always @(posedge clk_fast)
    begin
        if (rst)
        begin
            holdoff    <= 4'd0;
            armed      <= 1'b1;
            wr_tgl     <= 1'b0;
        end
        else
        begin
            if (wr_stb)            holdoff <= WR_HOLDOFF;
            else if (holdoff != 0) holdoff <= holdoff - 4'd1;

            // Cross to clk with a toggle. The payload gets its own register that only changes once
            // per accepted write, so it stays stable while the toggle crosses.
            if (wr_stb)
            begin
                a_hold <= a_lat;
                d_hold <= d_lat;
                wr_tgl <= ~wr_tgl;
            end

            // re-arm whenever the bridge is deselected; one write per access
            if (ne_s[1])          armed <= 1'b1;
            else if (wr_stb)      armed <= 1'b0;
        end
    end

    wire [1:0] win        = fmc_a[9:8];   // live — read path only
    wire [1:0] win_w      = a_hold[9:8];  // handed-off payload — write dispatch

    // ---- command FIFO --------------------------------------------------------

    reg [31:0] fifo [0:(1<<FIFO_LG)-1];
    reg [FIFO_LG:0] wptr, rptr;
    wire [FIFO_LG:0] level = wptr - rptr;
    wire fifo_full  = level[FIFO_LG];
    wire fifo_empty = (level == 0);
    wire [15:0] fifo_free = (16'd1 << FIFO_LG) - {{15-FIFO_LG{1'b0}}, level};

    // Only stream accesses wait. Register writes and status reads always go through,
    // even when the 3D pipeline is stuck.
    assign fmc_wait = (fifo_free < 16'd8) && (fmc_a[9:8] == 2'b01);

    assign cmd_tdata  = fifo[rptr[FIFO_LG-1:0]];
    assign cmd_tvalid = !fifo_empty;

    reg [15:0] pair_lo;
    reg        pair_have;

    // ---- upload pointer -------------------------------------------------------

    reg [21:0] up_ptr;
    reg [15:0] up_lo;
    reg        up_have;

    always @(posedge clk)
    begin
        rw_wen <= 1'b0;
        up_wen <= 1'b0;

        if (rst)
        begin
            wptr      <= {FIFO_LG+1{1'b0}};
            rptr      <= {FIFO_LG+1{1'b0}};
            pair_have <= 1'b0;
            up_have   <= 1'b0;
        end
        else
        begin
            // stream pop
            if (cmd_tvalid && cmd_tready)
            begin
                rptr <= rptr + 1'b1;
            end

            if (wr_stb_gpu)
            begin
                case (win_w)
                    2'b00: // REGS
                    begin
                        rw_wen   <= 1'b1;
                        rw_addr  <= a_hold[7:0];
                        rw_wdata <= d_hold;
                    end

                    2'b01: // STREAM (lo then hi)
                    begin
                        if (stream_flush)
                            ;   // dropped during a 3D soft reset
                        else if (!pair_have)
                        begin
                            pair_lo   <= d_hold;
                            pair_have <= 1'b1;
                        end
                        else
                        begin
                            if (!fifo_full)
                            begin
                                fifo[wptr[FIFO_LG-1:0]] <= {d_hold, pair_lo};
                                wptr <= wptr + 1'b1;
                            end
                            pair_have <= 1'b0;
                        end
                    end

                    2'b10: // SDRAM_UP
                    begin
                        case (a_hold[1:0])
                            2'd0: up_ptr[15:0]  <= d_hold;
                            2'd1: up_ptr[21:16] <= d_hold[5:0];
                            2'd2:
                            begin
                                if (!up_have)
                                begin
                                    up_lo   <= d_hold;
                                    up_have <= 1'b1;
                                end
                                else
                                begin
                                    up_wen   <= 1'b1;
                                    up_addr  <= up_ptr;
                                    up_wdata <= {d_hold, up_lo};
                                    up_ptr   <= up_ptr + 22'd1;
                                    up_have  <= 1'b0;
                                end
                            end
                            default: ;
                        endcase
                    end

                    default: ; // STATUS is read-only
                endcase
            end

            // 3D soft reset: empty the FIFO and drop a half-received word.
            if (stream_flush)
            begin
                rptr      <= wptr;
                pair_have <= 1'b0;
            end
        end
    end

    // Interface ID, STATUS slot 76. Raised whenever registers, status slots, stream commands or the
    // SDRAM map change. The firmware checks it at boot and won't start the 3D side on a mismatch.
    localparam [15:0] SRH_INTERFACE_ID = 16'h0002;

    // ---- read path (STATUS window only) ----------------------------------------

    assign fmc_d_oe = !ne_s[1] && !noe_s[1] && (win == 2'b11);

    // STATUS reads: slot = fmc_a[6:0]. Unlisted slots read 0.
    //    0     command FIFO free words
    //    1     flags: [0] SDRAM ready, [1] vsync, [2] core swap state, [7] 3D soft reset running
    //    5     PPU line overruns (wrapping)
    //    9     {2'b0, swap_vs, swapped, swap_pend, swap_cnt}
    //   32     die temperature {sample count, raw code}
    //   44/45  geometry engine busy cycles
    //   57/58  command FIFO empty cycles
    //   59/60  cycles spent waiting on the MCU
    //   62/63  swap tag checks
    //   75     trivially rejected primitives (wrapping)
    //   76     interface ID
    always @(posedge clk)
    begin
        if (fmc_a[6])   // slots 64..127: 75 and 76; the rest read 0
            fmc_d_o <= (fmc_a[5:0] == 6'd11) ? dbg_geo_outcoded
                     : (fmc_a[5:0] == 6'd12) ? SRH_INTERFACE_ID : 16'h0000;
        else
        case (fmc_a[5:0])
            6'd0:  fmc_d_o <= fifo_free;
            6'd1:  fmc_d_o <= status_flags;
            6'd5:  fmc_d_o <= dbg_overrun;
            6'd9:  fmc_d_o <= dbg_swaps;
            /* Slot 32 (byte 0x640): ECP5 DIE TEMPERATURE, raw DTR code in [7:0] plus a sample counter in [15:8], so a
             * frozen reading is distinguishable from a stable one. */
            6'd32: fmc_d_o <= dbg_die_temp;
            6'd44: fmc_d_o <= dbg_geo_busy_cyc[15:0];
            6'd45: fmc_d_o <= dbg_geo_busy_cyc[31:16];
            6'd57: fmc_d_o <= dbg_cyc_fempty[15:0];
            6'd58: fmc_d_o <= dbg_cyc_fempty[31:16];
            6'd59: fmc_d_o <= dbg_cyc_starve[15:0];
            6'd60: fmc_d_o <= dbg_cyc_starve[31:16];
            6'd62: fmc_d_o <= dbg_swaptag;
            6'd63: fmc_d_o <= dbg_swaptag2;
            default: fmc_d_o <= 16'h0000;
        endcase
    end

endmodule
