// Cyclone Console - float32 to s32, floor(in x 2^SHIFT), one conversion per clock
//
// Exact for |in x 2^SHIFT| < 2^31. ovf = 1 (and out = 0) if it doesn't fit or is inf / NaN.
// Zero and subnormals give 0. Two pipeline stages.
module srh_ffloor #(
    parameter SHIFT = 12
) (
    input  wire        clk,
    input  wire [31:0] in,
    output reg  [31:0] out,
    output reg         ovf
);
    // E = e - EBIAS = the value's unbiased exponent after the x 2^SHIFT
    localparam signed [9:0] EBIAS = 10'sd127 - SHIFT[9:0];

    wire        s    = in[31];
    wire [7:0]  e    = in[30:23];
    wire [23:0] mant = { 1'b1, in[22:0] };
    wire signed [9:0] E = $signed({ 2'b00, e }) - EBIAS;
    wire        zero  = (e == 8'd0);
    wire        big   = (e == 8'hFF) || (E >= 10'sd31);
    wire        tiny  = !zero && (E < 10'sd0);
    // 0 <= E <= 30: the leading one lands at bit 23 + E; integer part = bits 53..23, fraction = bits 22..0
    wire [4:0]  sh    = E[4:0];
    wire [54:0] al    = { 31'd0, mant } << sh;

    reg         s1_s, s1_zero, s1_tiny, s1_big, s1_frac;
    reg  [30:0] s1_int;
    always @(posedge clk)
    begin
        s1_s     <= s;
        s1_zero  <= zero;
        s1_tiny <= tiny;
        s1_big   <= big;
        s1_int   <= al[53:23];
        s1_frac  <= |al[22:0];
    end

    /* negative: floor(-(i + f)) = -i - (f != 0) = ~i + (f == 0)  (two's complement: -i = ~i + 1) */
    wire [31:0] i32 = { 1'b0, s1_int };
    always @(posedge clk)
    begin
        ovf <= s1_big;
        if (s1_big || s1_zero)
            out <= 32'd0;
        else if (s1_tiny)
            out <= s1_s ? 32'hFFFF_FFFF : 32'd0;
        else if (s1_s)
            out <= ~i32 + { 31'd0, !s1_frac };
        else
            out <= i32;
    end
endmodule
