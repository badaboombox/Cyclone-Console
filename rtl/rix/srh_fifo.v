// Cyclone Console - block-RAM FIFO, registered first-word fall-through, 1 word per cycle
// `ren` only matters while rvalid. `wen` is ignored while full, so callers check `full`.

module srh_fifo #(
    parameter W  = 32,
    parameter LG = 9
) (
    input  wire          clk,
    input  wire          rst,
    input  wire [W-1:0]  wdata,
    input  wire          wen,       // ignored while full: callers check `full`
    output wire          full,
    output wire [LG:0]   free,      // RAM slots free (excludes the output reg)
    output wire          empty,     // nothing in RAM or output register
    output reg  [W-1:0]  rdata,
    output reg           rvalid,    // first-word fall-through
    input  wire          ren        // pop; only meaningful while rvalid
);
    localparam [LG:0] DEPTH = 1 << LG;

    reg  [W-1:0] mem [0:(1 << LG) - 1];
    reg  [LG:0]  wp, rp;
    wire [LG:0]  mcount = wp - rp;
    wire         mempty = (mcount == {(LG + 1){1'b0}});
    wire         load   = !mempty && (!rvalid || ren);

    assign full  = mcount[LG];          // count == DEPTH
    assign free  = DEPTH - mcount;
    assign empty = mempty && !rvalid;

    always @(posedge clk)
    begin
        if (wen && !full) mem[wp[LG-1:0]] <= wdata;
        if (load)         rdata <= mem[rp[LG-1:0]];
    end

    always @(posedge clk)
    begin
        if (rst)
        begin
            wp     <= {(LG + 1){1'b0}};
            rp     <= {(LG + 1){1'b0}};
            rvalid <= 1'b0;
        end
        else
        begin
            if (wen && !full) wp <= wp + 1'b1;
            if (load)
            begin
                rp     <= rp + 1'b1;
                rvalid <= 1'b1;
            end
            else if (ren)
                rvalid <= 1'b0;
        end
    end
endmodule
