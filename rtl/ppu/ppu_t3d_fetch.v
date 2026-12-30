// Cyclone Console - 3D framebuffer line fetcher
// Fetches one source line (src_words words) in 8-word bursts. Scaling happens in ppu_top.

module ppu_t3d_fetch (
    input  wire        clk,
    input  wire        rst,

    input  wire        start,
    output reg         done,
    input  wire [8:0]  line_y,
    input  wire [8:0]  src_words,     // words per SOURCE line (160 for 320 wide), a multiple of 8
    input  wire [31:0] base,          // word address of framebuffer

    output reg  [31:0] m_araddr,
    output reg         m_arvalid,
    output wire        m_burst,
    input  wire        m_arready,
    input  wire [31:0] m_rdata,
    input  wire        m_rvalid,

    // line buffer write: two pixels per beat
    output reg  [7:0]  lb_word,
    output reg  [31:0] lb_data,
    output reg         lb_wen,

    // Words written for the last completed line.
    output reg  [8:0]  dbg_words
);

    // Always bursts. The line width is the src_words input.

    assign m_burst = 1'b1;

    localparam T_IDLE = 2'd0;
    localparam T_AR   = 2'd1;
    localparam T_R    = 2'd2;
    localparam T_DONE = 2'd3;

    reg [1:0] state;
    reg [7:0] wx;        // word index within line
    reg [2:0] beat;
    reg [8:0] wcnt;   // writes issued this line

    // The read beat is registered first for timing. Safe because this side never stalls and only one
    // burst is in flight. Costs one clock per burst.
    reg        r_v;
    reg [31:0] r_d;
    always @(posedge clk)
    begin
        r_v <= rst ? 1'b0 : m_rvalid;
        r_d <= m_rdata;
    end

    always @(posedge clk)
    begin
        done   <= 1'b0;
        lb_wen <= 1'b0;

        if (rst)
        begin
            state     <= T_IDLE;
            m_arvalid <= 1'b0;
        end
        else
        begin
            case (state)
                T_IDLE:
                begin
                    if (start)
                    begin
                        wx    <= 8'd0;
                        wcnt  <= 9'd0;
                        state <= T_AR;
                    end
                end

                T_AR:
                begin
                    m_araddr  <= base + ({23'd0, line_y} * {23'd0, src_words}) + {24'd0, wx};
                    m_arvalid <= 1'b1;
                    beat      <= 3'd0;
                    if (m_arvalid && m_arready)
                    begin
                        m_arvalid <= 1'b0;
                        state     <= T_R;
                    end
                end

                T_R:
                begin
                    if (r_v)
                    begin
                        lb_word <= wx + {5'd0, beat};
                        lb_data <= r_d;
                        lb_wen  <= 1'b1;
                        wcnt    <= wcnt + 9'd1;
                        if (beat == 3'd7)
                        begin
                            if (wx == src_words[7:0] - 8'd8)
                            begin
                                state <= T_DONE;
                            end
                            else
                            begin
                                wx    <= wx + 8'd8;
                                state <= T_AR;
                            end
                        end
                        else
                        begin
                            beat <= beat + 3'd1;
                        end
                    end
                end

                T_DONE:
                begin
                    dbg_words <= wcnt;
                    done  <= 1'b1;
                    state <= T_IDLE;
                end

                default: state <= T_IDLE;
            endcase
        end
    end

endmodule
