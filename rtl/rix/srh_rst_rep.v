// Cyclone Console - one reset replica: a single flip-flop
//
// Each block takes its reset from its own copy, placed next to its loads. The copies are fed one clock
// early, so all blocks leave reset together. keep_hierarchy stops synthesis from merging them.
`default_nettype none

(* keep_hierarchy *)
module srh_rst_rep (
    input  wire clk,
    input  wire d,
    output reg  q
);
    always @(posedge clk)
        q <= d;
endmodule

`default_nettype wire
