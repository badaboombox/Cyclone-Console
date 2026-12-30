// Cyclone Console - per-line scroll / origin table fetcher
//
// Lets each scanline have its own scroll (text layers) or origin (affine layers), for wave and
// heat effects. The table is in SDRAM: line y uses the 8 words at base + 8*y, an X and a Y for each
// of the 4 layers. One 8-word burst per line.
// ppu_top asks for the next line while the current one renders. `inval` at the frame boundary makes
// line 0 fetch fresh data after the vsync register commit.
`default_nettype none

module ppu_line_tab (
    input  wire         clk,
    input  wire         rst,

    input  wire [31:0]  base,        // SDRAM word address of this frame's table (8-word aligned)
    input  wire         want,        // level: the entry for want_line is needed
    input  wire [8:0]   want_line,
    input  wire         inval,       // pulse: frame boundary -- forget the held entry

    output reg          ent_ok,
    output reg  [8:0]   ent_line,
    output reg  [143:0] ent,         // 8 x 18 b: word k at [k*18 +: 18] (k = 2*layer + {0: X, 1: Y})

    // memory read port (ppu_top's uncached arbiter, arb2)
    output reg  [31:0]  m_araddr,
    output reg          m_arvalid,
    output wire         m_burst,
    input  wire         m_arready,
    input  wire [31:0]  m_rdata,
    input  wire         m_rvalid
);
    assign m_burst = 1'b1;

    reg         busy;
    reg  [8:0]  fl_line;     // the line of the fetch in flight
    reg  [2:0]  beat;
    reg         fl_dead;     // an inval arrived while it was in flight: do not keep it
    reg  [125:0] acc;        // the first 7 beats (shifted in at the top)

    wire held = ent_ok && !inval && (ent_line == want_line);

    always @(posedge clk)
    begin
        if (rst)
        begin
            ent_ok    <= 1'b0;
            busy      <= 1'b0;
            m_arvalid <= 1'b0;
            fl_dead   <= 1'b0;
        end
        else
        begin
            if (inval)
                ent_ok <= 1'b0;

            if (!busy)
            begin
                if (want && !held)
                begin
                    m_araddr  <= base + {20'd0, want_line, 3'd0};
                    m_arvalid <= 1'b1;
                    fl_line   <= want_line;
                    beat      <= 3'd0;
                    fl_dead   <= 1'b0;
                    busy      <= 1'b1;
                end
            end
            else
            begin
                if (inval)
                    fl_dead <= 1'b1;
                if (m_arvalid && m_arready)
                    m_arvalid <= 1'b0;
                if (m_rvalid)
                begin
                    acc  <= {m_rdata[17:0], acc[125:18]};
                    beat <= beat + 3'd1;
                    if (beat == 3'd7)
                    begin
                        busy <= 1'b0;
                        if (!fl_dead && !inval)
                        begin
                            ent      <= {m_rdata[17:0], acc};
                            ent_line <= fl_line;
                            ent_ok   <= 1'b1;
                        end
                    end
                end
            end
        end
    end
endmodule

`default_nettype wire
