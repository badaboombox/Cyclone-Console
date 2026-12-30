// Cyclone Console - anti-aliasing plane
// The rules follow melonDS's software renderer (GPU3D_Soft.cpp), GPL-3.0-or-later, by the melonDS team.
// Per pixel: the second "pixel underneath" layer and the top pixel's coverage.
//   [14:0] colour RGB555, [30:15] depth, [35:31] top coverage, [41:36] translucent ID,
//   [42] translucent flag, [43] alpha > 0, [44] valid
// Organised like the attribute plane, one RAM per lane, and read in lockstep with it. The strip clear
// zeroes it (valid = 0: no blend there). The commit peek hands a whole beat to the edge marker.
// Coverage isn't saved to SDRAM, so pixels drawn before an overflow flush get no AA.
module aa_planes #(
    parameter PIXEL_ADDR_WIDTH = 14,
    parameter PIXEL_PER_BEAT = 2,
    parameter AA_WIDTH = 45,
    localparam PPB_LG = $clog2(PIXEL_PER_BEAT),
    localparam MEM_ADDR_WIDTH = PIXEL_ADDR_WIDTH - PPB_LG,
    localparam MEM_WIDTH = PIXEL_PER_BEAT * AA_WIDTH
) (
    input  wire                             clk,

    // fragment read (the attribute reader's address; data 2 clocks later)
    input  wire [PIXEL_ADDR_WIDTH - 1 : 0]  araddr,
    output reg  [AA_WIDTH - 1 : 0]          rdata,

    // fragment write
    input  wire                             fragEnable,
    input  wire                             wvalid,
    input  wire [PIXEL_ADDR_WIDTH - 1 : 0]  waddr,
    input  wire [AA_WIDTH - 1 : 0]          wdata,

    // the attribute plane's command-port writes
    input  wire                             clrEnable,
    input  wire [MEM_ADDR_WIDTH - 1 : 0]    clrAddr,

    // commit peek
    input  wire                             peekEnable,
    input  wire [MEM_ADDR_WIDTH - 1 : 0]    peekAddr,
    output wire [MEM_WIDTH - 1 : 0]         peekData
);
    wire [MEM_ADDR_WIDTH - 1 : 0]   rAddr = peekEnable ? peekAddr : araddr[PIXEL_ADDR_WIDTH - 1 -: MEM_ADDR_WIDTH];
    wire [MEM_ADDR_WIDTH - 1 : 0]   wAddr = clrEnable ? clrAddr : waddr[PIXEL_ADDR_WIDTH - 1 -: MEM_ADDR_WIDTH];
    wire [MEM_WIDTH - 1 : 0]        rd;
    // the lane of a pixel address (0 with one pixel per beat; PIXEL_PER_BEAT is a power of two)
    localparam [PIXEL_ADDR_WIDTH - 1 : 0] LANE_MASK = PIXEL_PER_BEAT - 1;
    function [PIXEL_ADDR_WIDTH - 1 : 0] laneOf;
        input [PIXEL_ADDR_WIDTH - 1 : 0] a;
        begin
            laneOf = a & LANE_MASK;
        end
    endfunction

    genvar i;
    generate
        for (i = 0; i < PIXEL_PER_BEAT; i = i + 1)
        begin : g_lane
            reg  [AA_WIDTH - 1 : 0] mem [0 : (1 << MEM_ADDR_WIDTH) - 1];
            reg  [AA_WIDTH - 1 : 0] q;
            wire                    we = clrEnable || (fragEnable && wvalid && (laneOf(waddr) == i));
            always @(posedge clk)
            begin
                if (we)
                    mem[wAddr] <= clrEnable ? { AA_WIDTH { 1'b0 } } : wdata;
                q <= mem[rAddr];
            end
            assign rd[i * AA_WIDTH +: AA_WIDTH] = q;
        end
    endgenerate

    assign peekData = rd;

    reg [PIXEL_ADDR_WIDTH - 1 : 0] araddrD;
    always @(posedge clk)
    begin
        araddrD <= araddr;
        rdata <= rd[laneOf(araddrD) * AA_WIDTH +: AA_WIDTH];
    end
endmodule
