// Cyclone Console - polygon packer (setup stage of tsu_cmd)
//
// Takes a polygon's 6 words per vertex (3 vertices, or 4 with s_quad) and sends the packet for the DS
// polygon unit: header {n, first line of the strip}, then the same words one cycle behind the input.
// The output has no back-pressure; tsu_cmd reserves a buffer first.
// The words are also kept, so op 7 can send the polygon again for the next strip.

module ds_pack #(
    parameter SCREEN_POS_WIDTH = 11
) (
    input  wire        aclk,
    input  wire        resetn,

    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,
    input  wire [31:0] s_axis_tdata,
    input  wire        s_quad,           // sampled with a polygon's FIRST word: 4 vertices (24 words), else 3 (18)

    input  wire [SCREEN_POS_WIDTH - 1 : 0] lineStart,
    input  wire        reemit,           // one-cycle pulse, only while idle and holding a polygon (tsu_cmd rule 3)

    output reg         m_axis_tvalid,
    output reg         m_axis_tlast,
    output reg  [31:0] m_axis_tdata,

    output wire        busy,
    output reg         tri_done,
    output reg         tri_emitted,
    output wire        setup_held,
    output reg  [15:0] dbg_triangles,    // packets sent (fed + re-emitted)
    output wire [15:0] dbg_rejected
);
    reg  [31:0] hold [0:31];             // the last polygon's words (LUT-RAM)
    reg  [4:0]  inCnt;                   // words of the polygon being fed
    reg         dV, dLast;               // a word waiting to go out (the output runs one cycle behind)
    reg  [31:0] dData;
    reg         held;                    // hold[] has a complete polygon
    reg  [2:0]  heldN, curN;
    reg  [4:0]  heldLast;                // index of the held polygon's last word (6n - 1)
    reg         rAct;                    // re-emitting hold[]
    reg  [4:0]  rCnt;

    /* No input while re-emitting, on the reemit cycle itself, or while the last word of the previous polygon still
     * has to go out (its flush cycle has no room for the next polygon's header). */
    assign s_axis_tready = !rAct && !reemit && !(dV && dLast);
    wire   beat          = s_axis_tvalid && s_axis_tready;

    assign busy          = dV || rAct || (inCnt != 5'd0);
    assign setup_held    = held;
    assign dbg_rejected  = 16'd0;

    wire [2:0] n0 = s_quad ? 3'd4 : 3'd3;

    // ds_poly's packet header: [3:0] vertex count, [12:4] the strip's first line
    function [31:0] header(input [2:0] n, input [SCREEN_POS_WIDTH - 1 : 0] ls);
        header = { 19'd0, ls[8:0], 1'b0, n };
    endfunction

    always @(posedge aclk)
        if (beat)
            hold[inCnt] <= s_axis_tdata;

    always @(posedge aclk)
    begin
        if (!resetn)
        begin
            inCnt         <= 5'd0;
            dV            <= 1'b0;
            dLast         <= 1'b0;
            dData         <= 32'd0;
            held          <= 1'b0;
            heldN         <= 3'd3;
            curN          <= 3'd3;
            heldLast      <= 5'd17;
            rAct          <= 1'b0;
            rCnt          <= 5'd0;
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
            m_axis_tdata  <= 32'd0;
            tri_done      <= 1'b0;
            tri_emitted   <= 1'b0;
            dbg_triangles <= 16'd0;
        end
        else
        begin
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
            tri_done      <= 1'b0;
            tri_emitted   <= 1'b0;
            if (beat)
            begin
                // first word: the header goes out (the word waits a cycle); later words push the previous one out
                m_axis_tvalid <= 1'b1;
                m_axis_tdata  <= (inCnt == 5'd0) ? header(n0, lineStart) : dData;
                if (inCnt == 5'd0)
                begin
                    curN <= n0;
                    held <= 1'b0;                // hold[] is being overwritten
                end
                dV    <= 1'b1;
                dData <= s_axis_tdata;
                dLast <= s_axis_tlast;
                if (s_axis_tlast)
                begin
                    inCnt    <= 5'd0;
                    held     <= 1'b1;
                    heldN    <= (inCnt == 5'd0) ? n0 : curN;
                    heldLast <= inCnt;
                end
                else
                    inCnt <= inCnt + 5'd1;
            end
            else if (dV && dLast)
            begin
                // the polygon's last word
                m_axis_tvalid <= 1'b1;
                m_axis_tlast  <= 1'b1;
                m_axis_tdata  <= dData;
                tri_done      <= 1'b1;
                tri_emitted   <= 1'b1;
                dbg_triangles <= dbg_triangles + 16'd1;
                dV            <= 1'b0;
                dLast         <= 1'b0;
            end
            else if (reemit && held)
            begin
                // op 7: the held polygon under the new strip's header
                m_axis_tvalid <= 1'b1;
                m_axis_tdata  <= header(heldN, lineStart);
                rAct          <= 1'b1;
                rCnt          <= 5'd0;
            end
            else if (rAct)
            begin
                m_axis_tvalid <= 1'b1;
                m_axis_tdata  <= hold[rCnt];
                rCnt          <= rCnt + 5'd1;
                if (rCnt == heldLast)
                begin
                    m_axis_tlast  <= 1'b1;
                    tri_done      <= 1'b1;
                    tri_emitted   <= 1'b1;
                    dbg_triangles <= dbg_triangles + 16'd1;
                    rAct          <= 1'b0;
                end
            end
        end
    end

endmodule
