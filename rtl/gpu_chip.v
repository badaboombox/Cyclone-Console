// Cyclone Console - GPU chip top (board / synthesis)
//
// Maps gpu_top (SIM_SDRAM=0) to the ECP5 pins:
//   - bidirectional pads for the FMC and SDRAM data buses
//   - one PLL (clkgen): 66.67 MHz GPU clock, 133.33 MHz SDRAM clock from 50 MHz
//   - SDRAM clock forwarded through an ODDRX1F
// Reset is held until the PLL locks.

module gpu_chip (
    input  wire        clk_ref,      // 50 MHz reference oscillator
    input  wire        rst,

    // FMC (STM32) — data is a real bidirectional bus
    input  wire        fmc_ne,
    input  wire        fmc_nwe,
    input  wire        fmc_noe,
    input  wire [9:0]  fmc_a,
    inout  wire [15:0] fmc_d,
    output wire        fmc_nwait,
    output wire        cpu_irq,

    // RGB panel
    output wire        pclk,
    output wire        hsync,
    output wire        vsync,
    output wire        de,
    output wire [23:0] rgb,

    // SDRAM
    output wire        sdram_clk,    // forwarded 133 MHz to the SDRAM chips
    output wire        sdram_cke,
    output wire        sdram_cs_n,
    output wire        sdram_ras_n,
    output wire        sdram_cas_n,
    output wire        sdram_we_n,
    output wire [1:0]  sdram_ba,
    output wire [11:0] sdram_a,
    output wire [3:0]  sdram_dqm,
    inout  wire [31:0] sdram_dq
);

    // ---- clocks: 50 MHz ref -> PLL -> 66.67 (GPU) + 133.33 (SDRAM) ----
    wire clk_gpu, clk_sdram, pll_locked;
    clkgen u_clk (
        .clk_ref(clk_ref), .clk_gpu(clk_gpu), .clk_sdram(clk_sdram),
        .pll_locked(pll_locked)
    );
    // Reset asserts asynchronously and releases synchronously, so every flop leaves reset on
    // the same clock edge.
    wire rst_raw = rst || !pll_locked;

    // Only the clk_gpu domain here. sdram_cdc synchronises the reset for its own domains.
    reg [1:0] rst_gpu_sync;
    always @(posedge clk_gpu or posedge rst_raw)
        if (rst_raw) rst_gpu_sync <= 2'b11;
        else         rst_gpu_sync <= {rst_gpu_sync[0], 1'b0};

    wire rst_int = rst_gpu_sync[1];

    // Forward clk_sdram to the SDRAM pin through an ODDRX1F. D0/D1 are swapped, so the clock is
    // inverted: a half-period shift that centres the read data in the capture window.
    ODDRX1F u_sdram_clk (
        .SCLK (clk_sdram),
        .RST  (1'b0),
        .D0   (1'b0),
        .D1   (1'b1),
        .Q    (sdram_clk)
    );

    // ---- FMC data bus tristate ----
    wire [15:0] fmc_d_o;
    wire        fmc_d_oe;
    assign fmc_d = fmc_d_oe ? fmc_d_o : 16'bz;

    // SDRAM data pads: one BB per pin, so data and tristate flops pack into the IO cells.
    // T is active high.
    wire [31:0] sdram_dq_o;
    wire        sdram_dq_oe;   // simulation's one-bit enable; unused here
    wire [31:0] sdram_dq_t;
    wire [31:0] sdram_dq_in;
    genvar dqi;
    generate
        for (dqi = 0; dqi < 32; dqi = dqi + 1)
        begin : g_sdram_dq
            BB u_bb (.I(sdram_dq_o[dqi]), .T(sdram_dq_t[dqi]), .O(sdram_dq_in[dqi]), .B(sdram_dq[dqi]));
        end
    endgenerate

    // 66.67 MHz / 7 = 9.52 MHz pixel clock = 63.43 Hz refresh. CE_DIV must follow clk_gpu.
    gpu_top #(
        .SIM_SDRAM(0),
        .CE_DIV(7)   // 66.67/7 = 9.52 MHz pclk = 63.43 Hz
    ) core (
        .clk(clk_gpu), .clk_sdram(clk_sdram), .rst(rst_int),

        .fmc_ne(fmc_ne), .fmc_nwe(fmc_nwe), .fmc_noe(fmc_noe),
        .fmc_a(fmc_a),
        .fmc_d_i(fmc_d), .fmc_d_o(fmc_d_o), .fmc_d_oe(fmc_d_oe),
        .fmc_nwait(fmc_nwait), .cpu_irq(cpu_irq),

        .pclk(pclk), .hsync(hsync), .vsync(vsync), .de(de), .rgb(rgb),

        .sdram_cke(sdram_cke), .sdram_cs_n(sdram_cs_n),
        .sdram_ras_n(sdram_ras_n), .sdram_cas_n(sdram_cas_n),
        .sdram_we_n(sdram_we_n), .sdram_ba(sdram_ba), .sdram_a(sdram_a),
        .sdram_dqm(sdram_dqm),
        .sdram_dq_o(sdram_dq_o), .sdram_dq_oe(sdram_dq_oe), .sdram_dq_t(sdram_dq_t),
        .sdram_dq_i(sdram_dq_in),

        // sim-only debug taps: unconnected -> synthesis prunes the logic
        .dbg_ppu_line(), .dbg_ppu_outv(), .dbg_frame_done(),
        .dbg_fstate(), .dbg_done_seen(), .dbg_unit_en(),
        .dbg_spr_state(), .dbg_cache_state(), .dbg_arb(), .dbg_arb2(),
        .dbg_bg_states(), .dbg_done_cnt(), .dbg_c(),
        .dbg_swap_cnt(), .dbg_cmd_tready(), .dbg_axi()
    );

endmodule
