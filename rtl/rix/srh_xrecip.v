// Cyclone Console - pipelined reciprocal for the perspective correction
//
// Copies of XRecip, ComputeRecip and NewtonRaphsonIteration(Init) from the Float library
// (https://github.com/ToNi3141/Float, GPL-3.0, Copyright (c) 2024 ToNi3141), with every multiply spread
// over two clocks for timing. The output is bit-identical, only later: XRecip takes 9 + 5 ITR clocks
// instead of 7 + 3 ITR.
`default_nettype none

// P = A * B, exact, two clocks. The operands are split into 17-bit halves: four partial products first,
// then their sum.
module srh_mul2c #(
    parameter AW = 25,
    parameter BW = 25,
    parameter A_SIGNED = 1,
    parameter B_SIGNED = 1,
    parameter PW = 50
)(
    input  wire              clk,
    input  wire              ce,
    input  wire [AW - 1 : 0] a,
    input  wire [BW - 1 : 0] b,
    output reg  [PW - 1 : 0] p
);
    wire               a_ext = (A_SIGNED != 0) ? a[AW - 1] : 1'b0;
    wire               b_ext = (B_SIGNED != 0) ? b[BW - 1] : 1'b0;
    wire [33 : 0]      ax = { { (34 - AW) { a_ext } }, a };
    wire [33 : 0]      bx = { { (34 - BW) { b_ext } }, b };
    wire signed [16:0] ah = ax[33 : 17];
    wire signed [17:0] al = { 1'b0, ax[16 : 0] };
    wire signed [16:0] bh = bx[33 : 17];
    wire signed [17:0] bl = { 1'b0, bx[16 : 0] };

    reg  signed [33:0] p_hh;
    reg  signed [34:0] p_hl;
    reg  signed [34:0] p_lh;
    reg  signed [35:0] p_ll;
    always @(posedge clk)
    if (ce) begin
        p_hh <= ah * bh;
        p_hl <= ah * bl;
        p_lh <= al * bh;
        p_ll <= al * bl;
    end

    wire signed [67:0] s = ($signed({ { 34 { p_hh[33] } }, p_hh }) <<< 34)
                         + ($signed({ { 33 { p_hl[34] } }, p_hl }) <<< 17)
                         + ($signed({ { 33 { p_lh[34] } }, p_lh }) <<< 17)
                         +  $signed({ { 32 { p_ll[35] } }, p_ll });
    always @(posedge clk)
    if (ce) begin
        p <= s[PW - 1 : 0];
    end
endmodule

// NewtonRaphsonIteration: x1 = x0 * (2 - x0 * D) = x0 * (x0 * -D + 2). Clocks: 5 (original 3).
module srh_newton_iter #(
    parameter MS = 25 // S1.23
)(
    input  wire                                 clk,
    input  wire                                 ce,
    input  wire signed [MS - 1 : 0]             x0, // S1.23
    input  wire signed [MS - 1 : 0]             Dn, // S1.23
    output wire signed [(MS - 1) + MS - 1 : 0]  x1  // S1.x
);
    localparam [(MS + 2) - 1 : 0] TWO = { 3'b0_10, { ((MS + 2) - 3) { 1'b0 } } }; // signed 2.0 as S2.24

    // STEP 0: x1 = x0 * -D (2 clocks; original: signed * signed into a signed 2*MS register)
    wire [MS + MS - 1 : 0]      step0_p;
    srh_mul2c #(.AW(MS), .BW(MS), .A_SIGNED(1), .B_SIGNED(1), .PW(MS + MS))
        step0_mul (.clk(clk), .ce(ce), .a(x0), .b(Dn), .p(step0_p));
    reg  signed [MS - 1 : 0]    step0a_x0;
    reg  signed [MS - 1 : 0]    step0_x0;
    always @(posedge clk)
    if (ce) begin
        step0a_x0 <= x0;
        step0_x0  <= step0a_x0;
    end
    wire signed [MS + MS - 1 : 0] step0_x1 = step0_p; // S2.x

    // STEP 1: x1 = x1 + 2.0 (1 clock, as in the original)
    reg  signed [MS - 1 : 0]    step1_x0; // S1.23
    reg         [MS - 1 : 0]    step1_x1; // Q2.x
    always @(posedge clk)
    if (ce) begin : step1
        reg signed [(MS + 3) - 1 : 0] x1t;
        x1t = $signed(step0_x1[(MS - 2) +: (MS + 2)]) + $signed(TWO);
        step1_x0 <= step0_x0;
        step1_x1 <= x1t[0 +: MS];
    end

    // STEP 2: x1 = x0 * x1 (2 clocks; original: signed * UNSIGNED, so an unsigned product of the bit patterns)
    wire [MS + MS - 1 : 0]      step2_x1; // Q3.x
    srh_mul2c #(.AW(MS), .BW(MS), .A_SIGNED(0), .B_SIGNED(0), .PW(MS + MS))
        step2_mul (.clk(clk), .ce(ce), .a(step1_x0), .b(step1_x1), .p(step2_x1));
    assign x1 = { 1'b0, step2_x1[0 +: (MS - 1) + MS - 1] }; // Q3.x -> S1.x
endmodule

// NewtonRaphsonIterationInit: x0 = a*D^2 + b*D + c (as (a*D + b) * D + c). Clocks: 6 (original 4).
module srh_newton_init #(
    parameter MS = 25 // S1.23
)(
    input  wire                         clk,
    input  wire                         ce,
    input  wire signed [17 : 0]         a, // S3.14
    input  wire signed [17 : 0]         b, // S3.14
    input  wire signed [17 : 0]         c, // S3.14
    input  wire signed [MS - 1 : 0]     D, // S1.23
    output reg  signed [MS - 1 : 0]     x0 // S1.23
);
    localparam FS = 18;

    // STEP 0: x0 = a * D (2 clocks; original: signed * signed into a signed FS+MS register)
    wire [FS + MS - 1 : 0]      step0_p;
    srh_mul2c #(.AW(FS), .BW(MS), .A_SIGNED(1), .B_SIGNED(1), .PW(FS + MS))
        step0_mul (.clk(clk), .ce(ce), .a(a), .b(D), .p(step0_p));
    reg  signed [FS - 1 : 0]    step0a_b, step0_b;
    reg  signed [FS - 1 : 0]    step0a_c, step0_c;
    reg  signed [MS - 1 : 0]    step0a_x, step0_x;
    always @(posedge clk)
    if (ce) begin
        step0a_b <= b;        step0_b <= step0a_b;
        step0a_c <= c;        step0_c <= step0a_c;
        step0a_x <= D;        step0_x <= step0a_x;
    end
    wire signed [FS + MS - 1 : 0] step0_x0 = step0_p; // S4.38
    // ConvertFStoMS: the FS bits at the top of MS bits (MS > FS here: MS = CALC_PRECISION = 25)
    wire signed [MS - 1 : 0]    step0_b_ms = { step0_b, { (MS - FS) { 1'b0 } } };

    // STEP 1: x0 = x0 + b (1 clock, as in the original)
    reg  signed [FS - 1 : 0]    step1_c;
    reg  signed [MS - 1 : 0]    step1_x;
    reg  signed [MS - 1 : 0]    step1_x0; // S4.x
    always @(posedge clk)
    if (ce) begin
        step1_c  <= step0_c;
        step1_x  <= step0_x;
        step1_x0 <= $signed(step0_x0[(FS + MS) - MS +: MS]) + (step0_b_ms >>> 1);
    end

    // STEP 2: x0 = x0 * D (2 clocks; original: signed * signed into a signed 2*MS register)
    wire [MS + MS - 1 : 0]      step2_p;
    srh_mul2c #(.AW(MS), .BW(MS), .A_SIGNED(1), .B_SIGNED(1), .PW(MS + MS))
        step2_mul (.clk(clk), .ce(ce), .a(step1_x), .b(step1_x0), .p(step2_p));
    reg  signed [FS - 1 : 0]    step2a_c, step2_c;
    always @(posedge clk)
    if (ce) begin
        step2a_c <= step1_c;
        step2_c  <= step2a_c;
    end
    wire signed [MS + MS - 1 : 0] step2_x0 = step2_p; // S5.x
    wire signed [MS - 1 : 0]    step2_c_ms = { step2_c, { (MS - FS) { 1'b0 } } };

    // STEP 3: x0 = x0 + c, then S5.x -> S1.x (1 clock, as in the original)
    always @(posedge clk)
    if (ce) begin : step3
        reg signed [MS - 1 : 0] tmp; // S5.x
        tmp = $signed(step2_x0[MS +: MS]) + (step2_c_ms >>> 2);
        x0 <= $signed({ tmp[0 +: MS - 4], 4'b0 });
    end
endmodule

// ComputeRecip: 1 / d for a normalised d (1.0 .. 1.999). Clocks: 6 + 5 * ITR (original 4 + 3 * ITR).
module srh_compute_recip #(
    parameter MS = 25,
    parameter ITR = 2
)(
    input  wire                                 clk,
    input  wire                                 ce,
    input  wire signed [MS - 1 : 0]             d, // S1.23
    output wire signed [(MS - 1) + MS - 1 : 0]  v  // S1.46
);
    localparam INIT_LAT = 6;
    localparam ITER_LAT = 5;

    wire signed [MS - 1 : 0]  step0_mantissa;
    wire signed [MS - 1 : 0]  step0_mantissaDenumerator;

    srh_newton_init #(
        .MS(MS)
    ) newtonIterationInit (
        .clk(clk),
        .ce(ce),
        .a(18'b0_010_10100111110011), // 2.65548
        .b(18'b1_010_00010010011111), // -5.92781
        .c(18'b0_100_01001000101011), // 4.28387
        .D(d),
        .x0(step0_mantissa)
    );

    ValueDelay #(.VALUE_SIZE(MS), .DELAY(INIT_LAT))
        step0mantissaNegative (.clk(clk), .ce(ce), .in(~d + { { ( MS - 1) { 1'b0 } }, 1'b1 }), .out(step0_mantissaDenumerator));

    wire signed [((MS - 1) + MS) - 1 : 0]   step1_mantissa[ITR : 0];
    wire signed [MS - 1 : 0]                step1_mantissaDenumerator[ITR : 0];

    assign step1_mantissa[0] = { step0_mantissa, { (MS - 1) { 1'b0 } } };
    assign step1_mantissaDenumerator[0] = step0_mantissaDenumerator;

    generate
        genvar i;
        for (i = 0; i < ITR; i = i + 1)
        begin : iter
            srh_newton_iter #(
                .MS(MS)
            ) newtonIteration (
                .clk(clk),
                .ce(ce),
                .x0(step1_mantissa[i][MS - 1 +: MS]),
                .Dn(step1_mantissaDenumerator[i]),
                .x1(step1_mantissa[i + 1])
            );

            ValueDelay #(.VALUE_SIZE(MS), .DELAY(ITER_LAT))
                step1mantissaNegative (.clk(clk), .ce(ce), .in(step1_mantissaDenumerator[i]), .out(step1_mantissaDenumerator[i + 1]));
        end
    endgenerate

    assign v = step1_mantissa[ITR];
endmodule

// XRecip: integer reciprocal with normalisation. Q10.0 in -> Q0.20 out (see XRecip.v).
// Clocks: 9 + 5 * ITERATIONS (original 7 + 3 * ITERATIONS).
module srh_xrecip #(
    parameter NUMBER_WIDTH = 24,
    parameter ITERATIONS = 2
)(
    input  wire                                         clk,
    input  wire                                         ce,
    input  wire [NUMBER_WIDTH - 1 : 0]                  in,
    output reg  [NUMBER_WIDTH + NUMBER_WIDTH - 1 : 0]   out
);
    localparam SIGNED_NUMBER_WIDTH = NUMBER_WIDTH + 1;
    localparam EXPONENT_SIZE = $clog2(NUMBER_WIDTH) + 1;
    localparam CR_LAT = 6 + (ITERATIONS * 5);   // srh_compute_recip

    // STEP 0: find the exponent (1 clock)
    reg  [NUMBER_WIDTH - 1 : 0]     step0_number;
    reg  [EXPONENT_SIZE - 1 : 0]    step0_exponent;
    wire [EXPONENT_SIZE - 1 : 0]    exponent;
    FindExponent #(
        .EXPONENT_SIZE(EXPONENT_SIZE),
        .VALUE_SIZE(NUMBER_WIDTH)
    ) findExponent (
        .value(in),
        .exponent(exponent)
    );
    always @(posedge clk)
    if (ce) begin
        step0_number <= in;
        step0_exponent <= exponent;
    end

    // STEP 1: normalise (1 clock)
    reg  [SIGNED_NUMBER_WIDTH - 1 : 0]  step1_number;
    reg  [EXPONENT_SIZE - 1 : 0]        step1_exponent;
    always @(posedge clk)
    if (ce) begin
        step1_exponent <= step0_exponent;
        step1_number <= { 1'b0, step0_number << (NUMBER_WIDTH[0 +: EXPONENT_SIZE] - step0_exponent - 1) };
    end

    // STEP 2: compute (CR_LAT clocks)
    wire [(SIGNED_NUMBER_WIDTH * 2) - 2 : 0]    step2_number;
    wire [EXPONENT_SIZE - 1 : 0]                step2_exponent;
    srh_compute_recip #(
        .MS(SIGNED_NUMBER_WIDTH),
        .ITR(ITERATIONS)
    ) step2recip (
        .clk(clk),
        .ce(ce),
        .d(step1_number),
        .v(step2_number)
    );
    ValueDelay #(.VALUE_SIZE(EXPONENT_SIZE), .DELAY(CR_LAT))
        step2exponent (.clk(clk), .ce(ce), .in(step1_exponent), .out(step2_exponent));

    // STEP 3: denormalise (1 clock)
    always @(posedge clk)
    if (ce) begin
        out <= step2_number[0 +: NUMBER_WIDTH + NUMBER_WIDTH] >> step2_exponent;
    end
endmodule

`default_nettype wire
