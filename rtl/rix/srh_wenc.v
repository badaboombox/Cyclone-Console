// Cyclone Console - W-buffer depth encoding
//
// Turns the per-pixel w (unsigned fixed point, FRAC fraction bits) into a 16-bit depth code that rises
// with w: {5-bit exponent, 11-bit mantissa}, like a small float.
//   below the window  -> 0x0000
//   above the window  -> 0xFFFF
// Relative precision 2^-11 over w in [2^-10, 2^21). Latency 4 clocks.
`default_nettype none
module srh_wenc #(
    parameter W_BITS = 48,
    parameter FRAC   = 27
)(
    input  wire                  clk,
    input  wire                  ce,
    input  wire [W_BITS - 1 : 0] w,
    output reg  [15 : 0]         enc
);
    localparam integer PMIN = FRAC - 10;
    /* verilator lint_off WIDTHTRUNC */
    localparam [5 : 0] PMIN6 = PMIN;          // 6-bit forms for the compares / shifts (lint-clean widths)
    localparam [5 : 0] TOP6  = W_BITS - 1;
    localparam [6 : 0] EOFF7 = PMIN - 1;      // e = p - (PMIN - 1)
    /* verilator lint_on WIDTHTRUNC */

    // 1: register the input
    reg [W_BITS - 1 : 0] r1_w;
    always @(posedge clk) if (ce) r1_w <= w;

    // 2: the leading one's position (and whether there is one)
    reg [W_BITS - 1 : 0] r2_w;
    reg [5 : 0]          r2_p;
    reg                  r2_nz;
    integer i;
    reg [5 : 0] p_c;
    reg         nz_c;
    always @* begin
        p_c = 6'd0;
        nz_c = 1'b0;
        for (i = 0; i < W_BITS; i = i + 1)
            if (r1_w[i]) begin
                p_c = i[5 : 0];
                nz_c = 1'b1;
            end
    end
    always @(posedge clk) if (ce) begin
        r2_w  <= r1_w;
        r2_p  <= p_c;
        r2_nz <= nz_c;
    end

    // 3: normalise (the leading one to the top) and the exponent
    reg [W_BITS - 1 : 0] r3_n;
    reg [6 : 0]          r3_e;     // p - PMIN + 1, may be out of 1..31
    reg                  r3_zero;  // no leading one, or below the window
    always @(posedge clk) if (ce) begin
        r3_n    <= r2_w << (TOP6 - r2_p);
        r3_e    <= {1'b0, r2_p} - EOFF7;
        r3_zero <= !r2_nz || (r2_p < PMIN6);
    end

    // 4: pack
    always @(posedge clk) if (ce) begin
        if (r3_zero)
            enc <= 16'h0000;
        else if (r3_e > 7'd31)
            enc <= 16'hFFFF;
        else
            enc <= {r3_e[4 : 0], r3_n[W_BITS - 2 -: 11]};
    end
endmodule
`default_nettype wire
