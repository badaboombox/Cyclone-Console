// Cyclone Console - colour-buffer swap for the 3D layer (triple buffering)
//
// Decides when the core may continue after a swap request and which buffer the display shows.
//   rot_idx    buffer the core renders into, by count
//   done_idx   buffer completed at the last request
//   swap_pend  completed buffers waiting for display; one is retired at each vblank
// A swap is acknowledged at once while at most one completed frame waits, otherwise at the next vblank.
// Frames are shown once each, in order, and the core never renders into the displayed buffer.
// fb_swapped is idle high: 0 = swap in progress, the 0 -> 1 edge is the acknowledge.
//
// tsu_cmd tags each swap with that frame's buffer. The tags queue here in order, so the display follows
// the real buffer; a swap without a tag falls back to the count. No tag may be lost, so tag_room stops
// tsu_cmd before the queue fills.
module t3d_swap (
    input  wire       clk,
    input  wire       rst,
    input  wire       rix_swap,     // core's swap request; the rising edge is the request
    input  wire       vsync_irq,    // one cycle at the start of vblank
    input  wire       tag_push,     // tsu_cmd: a swap command went past ...
    input  wire       tag_ok,       // ... its frame's buffer is one of the three
    input  wire [1:0] tag_idx,      // ... which one
    output reg        tag_room,     // tsu_cmd may pass another swap command (registered; see the header)
    output wire [3:0] tag_depth,    // tags waiting (STATUS, diagnosis)
    output reg  [7:0] dbg_untagged,
    output reg  [7:0] dbg_tag_ovf,
    output reg        rix_swapped,
    output reg  [3:0] swap_pend,
    output reg  [7:0] swap_cnt,
    output reg  [1:0] rot_idx,
    output reg  [1:0] done_idx,
    output reg  [1:0] front_idx,    // buffer on display (meaningful once use_rix_fb)
    output reg        use_rix_fb,
    output reg        swapped_flag,
    output wire       req_edge
);
    reg swap_d;
    reg req_seen;

    assign req_edge = rix_swap && !swap_d;
    wire ret    = (swap_pend != 4'd0) && vsync_irq;

    /* ---- swap tags (option 3): tq holds {ok, idx} per swap command not yet requested by the core, 8 deep ---- */
    reg  [2:0] tq [0:7];
    reg  [3:0] tq_w, tq_r;
    wire [3:0] tq_cnt  = tq_w - tq_r;
    wire       tq_have = (tq_cnt != 4'd0);
    assign     tag_depth = tq_cnt;
    wire [2:0] tq_head = tq[tq_r[2:0]];
    /* this request's buffer: its tag, else the count */
    wire       req_tag = tq_have && tq_head[2];
    wire [1:0] req_idx = req_tag ? tq_head[1:0] : rot_idx;

    /* ---- completed buffers waiting for display, oldest first; as many as swap_pend ---- */
    reg  [1:0] dq [0:3];
    reg  [1:0] dq_r;

    always @(posedge clk)
    begin
        if (rst)
        begin
            swap_d       <= 1'b0;
            req_seen     <= 1'b0;
            rix_swapped  <= 1'b1;
            swap_pend    <= 4'd0;
            swap_cnt     <= 8'd0;
            rot_idx      <= 2'd0;
            done_idx     <= 2'd0;
            front_idx    <= 2'd0;
            use_rix_fb   <= 1'b0;
            swapped_flag <= 1'b0;
            tq_w         <= 4'd0;
            tq_r         <= 4'd0;
            tag_room     <= 1'b1;
            dq_r         <= 2'd0;
            dbg_untagged <= 8'd0;
            dbg_tag_ovf  <= 8'd0;
        end
        else
        begin
            swap_d <= rix_swap;

            /* tags: in at tsu_cmd's pulse, out at the request they belong to (a push and a pop in one cycle are
             * fine: the push lands at tq_w, the pop reads tq_r) */
            if (tag_push)
            begin
                if ((tq_cnt != 4'd8) || req_edge)
                begin
                    tq[tq_w[2:0]] <= {tag_ok, tag_idx};
                    tq_w          <= tq_w + 4'd1;
                end
                else if (dbg_tag_ovf != 8'hFF)
                    dbg_tag_ovf <= dbg_tag_ovf + 8'd1;
            end
            tag_room <= (tq_cnt <= 4'd5);
            if (req_edge)
            begin
                if (tq_have) tq_r <= tq_r + 4'd1;
                if (!req_tag && (dbg_untagged != 8'hFF)) dbg_untagged <= dbg_untagged + 8'd1;
                /* queue it for display behind the swap_pend frames already waiting */
                dq[dq_r + swap_pend[1:0]] <= req_idx;
            end
            if (ret) dq_r <= dq_r + 2'd1;

            // A request and a retire in the same cycle cancel out.
            swap_pend <= swap_pend + {3'd0, req_edge} - {3'd0, ret};

            if (req_edge)
            begin
                done_idx <= req_idx;    // the tagged buffer, or the count (fallback)
                rot_idx  <= (rot_idx == 2'd2) ? 2'd0 : (rot_idx + 2'd1);
            end

            if (ret)
            begin
                front_idx    <= dq[dq_r];   // the oldest completed frame
                use_rix_fb   <= 1'b1;
                swap_cnt     <= swap_cnt + 8'd1;
                swapped_flag <= 1'b1;
            end

            // A request always drops the acknowledge for at least one cycle. It returns once at most one frame
            // waits, or at the vblank that makes room.
            if (req_edge)
            begin
                rix_swapped <= 1'b0;
                req_seen    <= 1'b1;
            end
            else if (req_seen && (swap_pend <= 4'd1))
            begin
                rix_swapped <= 1'b1;
                req_seen    <= 1'b0;
            end
            else if (ret)
            begin
                rix_swapped <= 1'b1;
                req_seen    <= 1'b0;
            end
        end
    end
endmodule
