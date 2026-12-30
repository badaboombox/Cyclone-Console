// Cyclone Console - pipelined unsigned divider with a payload
//
// q = floor(num / den), QW bits. The caller guarantees num < den << QW; den == 0 gives 0.
// One stage per quotient bit, latency QW + 1, one division per clock, no stall.
module ds_div #(
    parameter NW = 34,      // numerator bits
    parameter DW = 25,      // denominator bits
    parameter QW = 9,       // quotient bits
    parameter PW = 1        // payload bits
) (
    input  wire            clk,
    input  wire            rst,
    input  wire            in_valid,
    input  wire [NW-1:0]   in_num,
    input  wire [DW-1:0]   in_den,
    input  wire [PW-1:0]   in_pay,
    output wire            out_valid,
    output wire [QW-1:0]   out_q,
    output wire [PW-1:0]   out_pay
);
    localparam RW = NW;     // remainder width (the remainder never exceeds the numerator)

    reg            v   [0:QW];
    reg [RW-1:0]   rem [0:QW];
    reg [DW-1:0]   den [0:QW];
    reg [QW-1:0]   q   [0:QW];
    reg            dz  [0:QW];
    reg [PW-1:0]   pay [0:QW];

    always @(posedge clk)
    begin
        v[0]   <= rst ? 1'b0 : in_valid;
        rem[0] <= in_num;
        den[0] <= in_den;
        q[0]   <= {QW{1'b0}};
        dz[0]  <= (in_den == {DW{1'b0}});
        pay[0] <= in_pay;
    end

    genvar s;
    generate
        for (s = 0; s < QW; s = s + 1)
        begin : g_stage
            // stage s decides quotient bit QW-1-s: subtract den << (QW-1-s) if it fits
            localparam B = QW - 1 - s;
            wire [RW+QW:0] dsh  = { {(RW+QW+1-DW){1'b0}}, den[s] } << B;
            wire [RW+QW:0] sub  = { {(QW+1){1'b0}}, rem[s] } - dsh;
            wire           fits = !sub[RW+QW];
            always @(posedge clk)
            begin
                v[s+1]   <= rst ? 1'b0 : v[s];
                rem[s+1] <= fits ? sub[RW-1:0] : rem[s];
                den[s+1] <= den[s];
                q[s+1]   <= fits ? (q[s] | ({{(QW-1){1'b0}}, 1'b1} << B)) : q[s];
                dz[s+1]  <= dz[s];
                pay[s+1] <= pay[s];
            end
        end
    endgenerate

    assign out_valid = v[QW];
    assign out_q     = dz[QW] ? {QW{1'b0}} : q[QW];
    assign out_pay   = pay[QW];
endmodule
