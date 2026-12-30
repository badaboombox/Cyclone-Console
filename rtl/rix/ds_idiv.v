// Cyclone Console - iterative unsigned divider, one quotient bit per clock
//
// start with num / den; done pulses with q and the remainder rm, which hold until the next start.
// den == 0 gives 0. wsel picks the quotient width per division (0 QW, 1 QS, 2 QM, 3 NW); the caller
// guarantees num < den << width.
module ds_idiv #(
    parameter NW = 34,
    parameter DW = 25,
    parameter QW = NW,
    parameter QS = QW,
    parameter QM = QW
) (
    input  wire          clk,
    input  wire          rst,
    input  wire          start,
    input  wire [1:0]    wsel,
    input  wire [NW-1:0] num,
    input  wire [DW-1:0] den,
    output reg           busy,
    output reg           done,
    output wire [NW-1:0] q,
    output wire [DW-1:0] rm
);
    reg [NW-1:0] n;      // numerator bits still to bring down (MSB first)
    reg [DW:0]   r;      // partial remainder (< d after every step)
    reg [DW-1:0] d;
    reg          dz;
    reg [NW-1:0] qr;
    reg [6:0]    cnt;

    wire [DW:0]   r2  = { r[DW-1:0], n[NW-1] };
    // preloaded remainders (the numerator's top bits; < den by the caller's guarantee, so DW + 1 bits hold them)
    wire [NW-1:0] pw_w = num >> QW, pw_s = num >> QS, pw_m = num >> QM;
    wire [DW+1:0] sub = { 1'b0, r2 } - { 2'b0, d };

    assign q  = dz ? {NW{1'b0}} : qr;
    assign rm = dz ? {DW{1'b0}} : r[DW-1:0];

    always @(posedge clk)
        if (rst)
        begin
            busy <= 1'b0;
            done <= 1'b0;
            dz   <= 1'b0;
            qr   <= {NW{1'b0}};
            r    <= {(DW+1){1'b0}};
        end
        else
        begin
            done <= 1'b0;
            if (!busy)
            begin
                if (start)
                begin
                    busy <= 1'b1;
                    case (wsel)
                    2'd0: begin n <= num << (NW - QW); r <= pw_w[DW:0]; cnt <= QW[6:0]; end
                    2'd1: begin n <= num << (NW - QS); r <= pw_s[DW:0]; cnt <= QS[6:0]; end
                    2'd2: begin n <= num << (NW - QM); r <= pw_m[DW:0]; cnt <= QM[6:0]; end
                    default: begin n <= num; r <= {(DW+1){1'b0}}; cnt <= NW[6:0]; end
                    endcase
                    d    <= den;
                    dz   <= (den == {DW{1'b0}});
                    qr   <= {NW{1'b0}};
                end
            end
            else
            begin
                n <= { n[NW-2:0], 1'b0 };
                if (!sub[DW+1])
                begin
                    r  <= sub[DW:0];
                    qr <= { qr[NW-2:0], 1'b1 };
                end
                else
                begin
                    r  <= r2;
                    qr <= { qr[NW-2:0], 1'b0 };
                end
                cnt <= cnt - 7'd1;
                if (cnt == 7'd1)
                begin
                    busy <= 1'b0;
                    done <= 1'b1;
                end
            end
        end
endmodule
