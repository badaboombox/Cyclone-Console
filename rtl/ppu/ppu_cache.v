// Cyclone Console - PPU shared read cache
//
// 4-way set-associative, 512 lines x 8 words = 16 KB, tree pseudo-LRU, XOR-rotate set hash.
// A miss issues one 8-word burst and refills the whole line. The wanted word returns early.
// A hit takes two cycles: tag compare, then one block-RAM read at {way, set, word}, which keeps the
// compare out of the block RAM's path. `flush` invalidates everything.

module ppu_cache #(
    parameter LINES = 512           // total lines; 4 ways x LINES/4 sets
) (
    input  wire        clk,
    input  wire        rst,
    input  wire        flush,

    // requester side (single-word reads from the renderer arbiter)
    input  wire [31:0] s_araddr,
    input  wire        s_arvalid,
    output wire        s_arready,
    output wire [31:0] s_rdata,
    output reg         s_rvalid,

    // memory side (8-word burst fills)
    output reg  [31:0] m_araddr,
    output reg         m_arvalid,
    output wire        m_burst,
    input  wire        m_arready,
    input  wire [31:0] m_rdata,
    input  wire        m_rvalid,

    // stats
    output reg  [31:0] stat_hits,
    output reg  [31:0] stat_misses,
    output wire [1:0]  dbg_state
);

    localparam WAYS  = 4;
    localparam SETS  = LINES / WAYS;
    localparam IDXW  = $clog2(SETS);   // sized from the parameter
    localparam OFFW  = 3;              // 8 words per line
    // Tags are sized to the SDRAM: word addresses of a 16 MB part are 22 bits, so the upper 10 bits of the 32-bit
    // address are always zero (v2: halving the tag width freed a DP16KD and 3.8 MHz).
    localparam ADDRW = 22;
    localparam LINEW = ADDRW - OFFW;   // line address width
    localparam TAGW  = LINEW - IDXW;   // the full line address above the (unhashed) index

    // Set index: the three address slices XORed with a rotate. The tag is the whole address above the
    // index, so different lines never alias.
    wire [LINEW-1:0] line = s_araddr[ADDRW-1:OFFW];
    wire [IDXW-1:0]  f1   = line[IDXW +: IDXW];
    wire [LINEW-1:0] sh2  = line >> (2 * IDXW);
    wire [IDXW-1:0]  set  = line[IDXW-1:0] ^ {f1[IDXW-4:0], f1[IDXW-1:IDXW-3]} ^ sh2[IDXW-1:0];
    wire [TAGW-1:0]  atag = line[LINEW-1:IDXW];
    wire [OFFW-1:0]  off  = s_araddr[OFFW-1:0];

    // ---- storage --------------------------------------------------------------------------------------------------
    // data: block RAM, the dbank slices below the FSM registers. Tags / valid / PLRU: LUT RAM and flip-flops.
    (* ram_style = "distributed" *) reg [TAGW-1:0] tag0 [0:SETS-1];
    (* ram_style = "distributed" *) reg [TAGW-1:0] tag1 [0:SETS-1];
    (* ram_style = "distributed" *) reg [TAGW-1:0] tag2 [0:SETS-1];
    (* ram_style = "distributed" *) reg [TAGW-1:0] tag3 [0:SETS-1];
    reg [SETS-1:0] valid0, valid1, valid2, valid3;
    // tree PLRU per set: [0] root (1 = the next victim is in ways 2/3), [1] ways 0/1, [2] ways 2/3
    (* ram_style = "distributed" *) reg [2:0] plru [0:SETS-1];

    // ---- stage A: lookup (combinational, registered at accept) ------------------------------------------------------
    wire hit0 = valid0[set] && (tag0[set] == atag);
    wire hit1 = valid1[set] && (tag1[set] == atag);
    wire hit2 = valid2[set] && (tag2[set] == atag);
    wire hit3 = valid3[set] && (tag3[set] == atag);
    wire hit  = hit0 | hit1 | hit2 | hit3;
    wire [1:0] hway = hit3 ? 2'd3 : hit2 ? 2'd2 : hit1 ? 2'd1 : 2'd0;
    wire [2:0] pl   = plru[set];
    wire [1:0] victim = pl[0] ? {1'b1, pl[2]} : {1'b0, pl[1]};

    // point the tree AWAY from way u (it becomes the most recently used)
    function [2:0] touch;
        input [2:0] p;
        input [1:0] u;
        begin
            touch    = p;
            touch[0] = ~u[1];
            if (u[1]) touch[2] = ~u[0];
            else      touch[1] = ~u[0];
        end
    endfunction

    assign m_burst = 1'b1;

    localparam C_IDLE = 2'd0;
    localparam C_MISS = 2'd1;
    localparam C_FILL = 2'd2;
    localparam C_HIT  = 2'd3;

    reg [1:0]      state;
    assign dbg_state = state;
    reg [IDXW-1:0] r_set;              // the accepted request: set, word, tag, way (hit way or victim)
    reg [OFFW-1:0] r_off;
    reg [TAGW-1:0] r_tag;
    reg [1:0]      r_way;
    reg [OFFW-1:0] fill_off;           // beats received

    assign s_arready = (state == C_IDLE);

    // Memory response, registered at the input for timing: +1 clock per miss.
    reg        mr_valid;
    reg [31:0] mr_data;
    always @(posedge clk)
    begin
        mr_valid <= m_rvalid && !rst;
        mr_data  <= m_rdata;
    end

    // Data RAM as eight 4-bit slices, each read every cycle into its own register. This maps to 8
    // block RAMs with registered outputs. s_rdata is only valid together with s_rvalid.
    wire [IDXW+4:0] rd_a  = {r_way, r_set, r_off};
    wire [IDXW+4:0] wr_a  = {r_way, r_set, fill_off};
    wire            wr_en = (state == C_FILL) && mr_valid;
    wire [31:0]     rd_q;
    genvar gb;
    generate
        for (gb = 0; gb < 8; gb = gb + 1)
        begin : dbank
            (* no_rw_check *) reg [3:0] mem [0:LINES*8-1];
            reg [3:0] q;
            always @(posedge clk)
            begin
                if (wr_en) mem[wr_a] <= mr_data[gb*4 +: 4];
                q <= mem[rd_a];
            end
            assign rd_q[gb*4 +: 4] = q;
        end
    endgenerate
    // the returned word: the block RAM's (a hit, read in C_HIT) or the registered early-returned beat (a miss)
    reg [31:0] fill_q;
    reg        use_fill;
    assign s_rdata = use_fill ? fill_q : rd_q;

    // hit / miss counters, one cycle behind the accept (a pulse register between the compare and the 32-bit adders)
    reg ev_hit, ev_miss;
    always @(posedge clk)
    begin
        if (rst)
        begin
            stat_hits   <= 32'd0;
            stat_misses <= 32'd0;
        end
        else
        begin
            if (ev_hit)  stat_hits   <= stat_hits + 32'd1;
            if (ev_miss) stat_misses <= stat_misses + 32'd1;
        end
    end

    always @(posedge clk)
    begin
        s_rvalid <= 1'b0;
        ev_hit   <= 1'b0;
        ev_miss  <= 1'b0;

        if (rst)
        begin
            state       <= C_IDLE;
            valid0      <= {SETS{1'b0}};
            valid1      <= {SETS{1'b0}};
            valid2      <= {SETS{1'b0}};
            valid3      <= {SETS{1'b0}};
            m_arvalid   <= 1'b0;
        end
        else
        begin
            // flush runs in PARALLEL with the FSM: an `else if` here once swallowed an in-flight request when vsync
            // raced a handshake (deadlock). A line filled this same cycle re-validates after.
            if (flush)
            begin
                valid0 <= {SETS{1'b0}};
                valid1 <= {SETS{1'b0}};
                valid2 <= {SETS{1'b0}};
                valid3 <= {SETS{1'b0}};
            end
            case (state)
                C_IDLE:
                begin
                    if (s_arvalid)
                    begin
                        // Load everything that can load on any accept, so the compare result drives little logic.
                        // m_araddr only counts with m_arvalid, fill_off only in C_FILL.
                        r_set    <= set;
                        r_off    <= off;
                        r_tag    <= atag;
                        m_araddr <= {s_araddr[31:OFFW], {OFFW{1'b0}}};
                        fill_off <= {OFFW{1'b0}};
                        r_way     <= hit ? hway : victim;
                        m_arvalid <= !hit;
                        state     <= hit ? C_HIT : C_MISS;
                        ev_hit    <= hit;
                        ev_miss   <= !hit;
                    end
                end

                C_HIT:
                begin
                    // dbank reads {r_way, r_set, r_off} at this edge: rd_q is the word next cycle, with s_rvalid
                    use_fill    <= 1'b0;
                    s_rvalid    <= 1'b1;
                    plru[r_set] <= touch(plru[r_set], r_way);
                    state       <= C_IDLE;
                end

                C_MISS:
                begin
                    if (m_arready)
                    begin
                        m_arvalid <= 1'b0;
                        state     <= C_FILL;
                    end
                end

                C_FILL:
                begin
                    if (mr_valid)
                    begin
                        // (dbank writes the beat at {r_way, r_set, fill_off})
                        if (fill_off == r_off)
                        begin
                            fill_q   <= mr_data;
                            use_fill <= 1'b1;
                            s_rvalid <= 1'b1;   // early return of the hot word
                        end
                        if (fill_off == {OFFW{1'b1}})
                        begin
                            case (r_way)
                                2'd0:    begin tag0[r_set] <= r_tag; valid0[r_set] <= 1'b1; end
                                2'd1:    begin tag1[r_set] <= r_tag; valid1[r_set] <= 1'b1; end
                                2'd2:    begin tag2[r_set] <= r_tag; valid2[r_set] <= 1'b1; end
                                default: begin tag3[r_set] <= r_tag; valid3[r_set] <= 1'b1; end
                            endcase
                            plru[r_set] <= touch(plru[r_set], r_way);
                            state       <= C_IDLE;
                        end
                        fill_off <= fill_off + {{OFFW-1{1'b0}}, 1'b1};
                    end
                end

                default: state <= C_IDLE;
            endcase
        end
    end

endmodule
