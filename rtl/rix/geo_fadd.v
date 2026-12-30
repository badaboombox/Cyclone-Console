// Float
// https://github.com/ToNi3141/Float
// Copyright (c) 2021 ToNi3141
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

// Float adder for the geometry engine, forked from RasterIX's FloatAdd.v with the middle stage split
// in two for timing: rounding and negates first, then the sum. Results are bit-identical, the latency
// is 5 instead of 4. Upstream fixes to FloatAdd.v must be carried over by hand.
module geo_fadd
# (
    parameter MANTISSA_SIZE = 23,
    parameter EXPONENT_SIZE = 8,
    parameter ENABLE_OPTIMIZATION = 0,
    localparam FLOAT_SIZE = 1 + EXPONENT_SIZE + MANTISSA_SIZE
)
(
    input  wire                      clk,
    input  wire                      ce,
    input  wire [FLOAT_SIZE - 1 : 0] aIn,
    input  wire [FLOAT_SIZE - 1 : 0] bIn,
    output reg  [FLOAT_SIZE - 1 : 0] sum
);
    localparam MANTISSA_POS = 0;
    localparam EXPONENT_POS = MANTISSA_SIZE;
    localparam SIGN_POS = EXPONENT_POS + EXPONENT_SIZE;

    localparam MANTISSA_CALC_SIZE = MANTISSA_SIZE + 3; // Adding sign, first digit, one bit for overflow
    localparam MANTISSA_CALC_SIGN_POS = MANTISSA_CALC_SIZE - 1;
    localparam MANTISSA_CALC_ONE_POS = MANTISSA_SIZE + 1;
    localparam MANTISSA_WIDTH_LOG2 = $clog2(MANTISSA_SIZE);
    localparam MANTISSA_ONE_POS_SIZE = $clog2(MANTISSA_SIZE) + 1;
    localparam EXPONENT_INVALID_VALUE = (2 ** MANTISSA_ONE_POS_SIZE) - 1;

    reg  [MANTISSA_CALC_SIZE - 1 : 0] two_mantissaSum;
    wire [MANTISSA_ONE_POS_SIZE - 1 : 0] exponentCorrection;
    FindExponent #(.EXPONENT_SIZE(MANTISSA_ONE_POS_SIZE), .VALUE_SIZE(MANTISSA_CALC_SIZE)) findExponent (two_mantissaSum, exponentCorrection);

    // ---- stage one: unpack and adapt (as in FloatAdd.v) --------------------
    reg                               one_bigNumberSign;
    reg                               one_smallNumberSign;
    reg  [EXPONENT_SIZE - 1 : 0]      one_bigNumberExponent;
    reg  [EXPONENT_SIZE - 1 : 0]      one_smallNumberExponent;
    reg  [MANTISSA_CALC_SIZE - 1 : 0] one_bigNumberMantissa;
    reg  [MANTISSA_CALC_SIZE - 1 : 0] one_smallNumberMantissa;
    reg  [EXPONENT_SIZE - 1 : 0]      one_exponentDiff;
    reg  [MANTISSA_CALC_SIZE - 1 : 0] one_smallNumberMantissaDenormalized;
    reg                               one_exponentDiffGreaterZero;
    always @(posedge clk)
    if (ce) begin : UnpackAndAdapt
        reg  [FLOAT_SIZE - 1 : 0] bigNumber;
        reg  [FLOAT_SIZE - 1 : 0] smallNumber;
        reg                       expSmallGreaterThanZero;
        reg                       expBigGreaterThanZero;

        if (aIn[EXPONENT_POS +: EXPONENT_SIZE] < bIn[EXPONENT_POS +: EXPONENT_SIZE])
        begin
            bigNumber = bIn;
            smallNumber = aIn;
        end
        else
        begin
            bigNumber = aIn;
            smallNumber = bIn;
        end
        one_bigNumberExponent = bigNumber[EXPONENT_POS +: EXPONENT_SIZE];
        one_smallNumberExponent = smallNumber[EXPONENT_POS +: EXPONENT_SIZE];

        expSmallGreaterThanZero = one_smallNumberExponent > 0;
        expBigGreaterThanZero = one_bigNumberExponent > 0;

        one_bigNumberMantissa = {2'b0, expBigGreaterThanZero, bigNumber[MANTISSA_POS +: MANTISSA_SIZE]};

        one_exponentDiff = one_bigNumberExponent - one_smallNumberExponent;
        if (one_exponentDiff >= MANTISSA_SIZE[0 +: EXPONENT_SIZE])
        begin
            one_smallNumberMantissa = 0;
            one_smallNumberMantissaDenormalized = 0;
        end
        else
        begin
            one_smallNumberMantissa = {2'b0, expSmallGreaterThanZero, smallNumber[MANTISSA_POS +: MANTISSA_SIZE]};
            one_smallNumberMantissaDenormalized = one_smallNumberMantissa >>> one_exponentDiff[0 +: MANTISSA_WIDTH_LOG2];
        end

        one_exponentDiffGreaterZero = one_exponentDiff > 0;
        one_bigNumberSign <= bigNumber[SIGN_POS];
        one_smallNumberSign <= smallNumber[SIGN_POS];
    end

    // ---- stage 2a (NEW SPLIT): round the shifted small mantissa, then make
    // both operands signed. As in FloatAdd.v, with the middle stage split here.
    reg  [MANTISSA_CALC_SIZE - 1 : 0] twoa_bigSigned;
    reg  [MANTISSA_CALC_SIZE - 1 : 0] twoa_smallSigned;
    reg  [EXPONENT_SIZE - 1 : 0]      twoa_bigNumberExponent;
    reg  [EXPONENT_SIZE - 1 : 0]      twoa_smallNumberExponent;
    always @(posedge clk)
    if (ce) begin : SignedOperands
        reg  [MANTISSA_CALC_SIZE - 1 : 0] smallNumberMantissaDenormalized;

        // We should round when we shift the mantissa (which is done in the previous step)
        // But we can also omit that and save logic and latency (when the rounding error can be accepted)
        if (ENABLE_OPTIMIZATION || !one_exponentDiffGreaterZero)
        begin
            smallNumberMantissaDenormalized = one_smallNumberMantissaDenormalized;
        end
        else
        begin
            smallNumberMantissaDenormalized = one_smallNumberMantissaDenormalized + {{(MANTISSA_CALC_SIZE - 1){1'b0}}, one_smallNumberMantissa[one_exponentDiff - 1]};
        end

        // Convert unsigned number into a signed
        if (one_bigNumberSign)
            twoa_bigSigned <= $signed(~one_bigNumberMantissa) + 1;
        else
            twoa_bigSigned <= one_bigNumberMantissa;

        if (one_smallNumberSign)
            twoa_smallSigned <= $signed(~smallNumberMantissaDenormalized) + 1;
        else
            twoa_smallSigned <= smallNumberMantissaDenormalized;

        twoa_bigNumberExponent <= one_bigNumberExponent;
        twoa_smallNumberExponent <= one_smallNumberExponent;
    end

    // ---- stage 2b: sum and back to unsigned (as in FloatAdd.v) -------------
    reg                               two_mantissaSumSign;
    reg  [EXPONENT_SIZE - 1 : 0]      two_bigNumberExponent;
    reg  [EXPONENT_SIZE - 1 : 0]      two_smallNumberExponent;
    always @(posedge clk)
    if (ce) begin : Calc
        reg  [MANTISSA_CALC_SIZE - 1 : 0] sumMantissa;
        reg                               sumSign;

        sumMantissa = $signed(twoa_bigSigned) + $signed(twoa_smallSigned);
        sumSign = sumMantissa[MANTISSA_CALC_SIGN_POS];
        two_mantissaSumSign <= sumSign;
        if (sumSign)
            two_mantissaSum <= ~sumMantissa + 1;
        else
            two_mantissaSum <= sumMantissa;
        two_bigNumberExponent <= twoa_bigNumberExponent;
        two_smallNumberExponent <= twoa_smallNumberExponent;
    end

    // ---- stage three (as in FloatAdd.v) -------------------------------------
    reg  [EXPONENT_SIZE - 1 : 0]            three_bigNumberExponent;
    reg  [EXPONENT_SIZE - 1 : 0]            three_smallNumberExponent;
    reg  [MANTISSA_CALC_SIZE - 1 : 0]       three_sumMantissa;
    reg                                     three_sumMantissaSign;
    reg  [MANTISSA_ONE_POS_SIZE - 1 : 0]    three_exponentCorrection;
    always @(posedge clk)
    if (ce) begin
        three_bigNumberExponent <= two_bigNumberExponent;
        three_smallNumberExponent <= two_smallNumberExponent;
        three_sumMantissa <= two_mantissaSum;
        three_sumMantissaSign <= two_mantissaSumSign;
        three_exponentCorrection <= exponentCorrection;
    end

    // ---- pack (as in FloatAdd.v) ---------------------------------------------
    always @(posedge clk)
    if (ce) begin : Pack
        reg  [EXPONENT_SIZE - 1 : 0] sumExponent;
        reg  [MANTISSA_SIZE - 1 : 0] normalizedMantissa;
        reg  [MANTISSA_CALC_SIZE - 1 : 0] normalizedMantissaCalc;

        if ((three_exponentCorrection == EXPONENT_INVALID_VALUE)
            || ((three_bigNumberExponent == 0) && (three_smallNumberExponent == 0) && (three_exponentCorrection < MANTISSA_SIZE[0 +: MANTISSA_ONE_POS_SIZE])))
        begin
            sumExponent = 0;
        end
        else if ((three_bigNumberExponent == 0) && (three_smallNumberExponent == 0) && (three_exponentCorrection == MANTISSA_SIZE[0 +: MANTISSA_ONE_POS_SIZE]))
        begin
            sumExponent = 1;
        end
        else if (three_exponentCorrection < MANTISSA_SIZE[0 +: MANTISSA_ONE_POS_SIZE])
        begin
            sumExponent = three_bigNumberExponent - {{(EXPONENT_SIZE - MANTISSA_ONE_POS_SIZE){1'h0}}, (MANTISSA_SIZE[0 +: MANTISSA_ONE_POS_SIZE] - three_exponentCorrection)};
        end
        else
        begin
            sumExponent = three_bigNumberExponent + {{(EXPONENT_SIZE - 1){1'b0}}, three_sumMantissa[MANTISSA_CALC_ONE_POS]};
        end

        if ((three_smallNumberExponent == 0) && (three_exponentCorrection < MANTISSA_SIZE[0 +: MANTISSA_ONE_POS_SIZE]))
        begin
            normalizedMantissaCalc = three_sumMantissa;
        end
        else if (three_exponentCorrection == EXPONENT_INVALID_VALUE)
        begin
            normalizedMantissaCalc = three_sumMantissa;
        end
        else if (three_exponentCorrection < (MANTISSA_SIZE[0 +: MANTISSA_ONE_POS_SIZE] + 1))
        begin
            normalizedMantissaCalc = three_sumMantissa << (MANTISSA_SIZE[0 +: MANTISSA_WIDTH_LOG2] - three_exponentCorrection[0 +: MANTISSA_WIDTH_LOG2]);
        end
        else
        begin
            normalizedMantissaCalc = three_sumMantissa >> 1;
        end
        normalizedMantissa = normalizedMantissaCalc[0 +: MANTISSA_SIZE];

        sum <= {three_sumMantissaSign, sumExponent, normalizedMantissa};
    end
endmodule
