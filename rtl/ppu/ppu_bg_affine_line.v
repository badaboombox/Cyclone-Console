// Cyclone Console - affine background scanline renderer
//
// Rotates and scales a 512x512 px world made of the same maps and tiles as the text layers.
// Source coordinates step per output pixel (pa..pd s8.8, ox/oy s10.8):
//   u(x) = ox + pb*line_y + pa*x
//   v(x) = oy + pd*line_y + pc*x
//   bpp8     8 bpp tiles; the map entry's flips apply too
//   ext_pal  8 bpp pixels use palette bank entry[13:12]
//   nowrap   outside the map is transparent and fetches nothing

module ppu_bg_affine_line #(
    parameter LINE_W = 480
) (
    input  wire        clk,
    input  wire        rst,

    input  wire        start,
    output reg         done,
    input  wire [8:0]  line_y,

    // affine params
    input  wire signed [15:0] pa,
    input  wire signed [15:0] pb,
    input  wire signed [15:0] pc,
    input  wire signed [15:0] pd,
    input  wire signed [17:0] ox,       // s10.8 world origin
    input  wire signed [17:0] oy,
    // ox / oy are this line's origin (from the per-line table): pb*line_y / pd*line_y aren't added.
    input  wire               line_abs,

    input  wire [31:0] map_base,
    input  wire [31:0] tile_base,
    input  wire        bpp8,         // R1
    input  wire        ext_pal,      // R1
    input  wire        nowrap,       // R1

    // palette preload ({bank, colour})
    input  wire        pal_wen,
    input  wire [9:0]  pal_waddr,
    input  wire [15:0] pal_wdata,

    // memory read port
    output reg  [31:0] m_araddr,
    output reg         m_arvalid,
    input  wire        m_arready,
    input  wire [31:0] m_rdata,
    input  wire        m_rvalid,

    // line buffer write port
    output reg  [8:0]  lb_waddr,
    output reg  [15:0] lb_wdata,
    output reg         lb_wopaque,
    output reg         lb_wen
);

    reg [15:0] palette [0:1023];
    always @(posedge clk)
    begin
        if (pal_wen)
        begin
            palette[pal_waddr] <= pal_wdata;
        end
    end

    // DDA accumulators (s11.8; integer part wraps 0..511 unless nowrap)
    reg signed [19:0] u;
    reg signed [19:0] v;
    reg [8:0] px;

    wire [8:0] wx = u[16:8];  // world x (wraps 512)
    wire [8:0] wy = v[16:8];
    // Integer u or v outside 0..511.
    wire       outside = nowrap && ((u[19:17] != 3'd0) || (v[19:17] != 3'd0));

    wire [5:0]  tx        = wx[8:3];
    wire [5:0]  ty        = wy[8:3];
    wire [11:0] map_index = {ty, tx};

    // one-entry caches
    reg  [31:0] mapw_addr;  reg mapw_ok;  reg [31:0] mapw;
    reg  [31:0] tilw_addr;  reg tilw_ok;  reg [31:0] tilw;

    wire [31:0] want_mapw = map_base + {21'd0, map_index[11:1]};
    wire [15:0] entry     = map_index[0] ? mapw[31:16] : mapw[15:0];
    // An 8 bpp layer honours the map entry's flips.
    wire [2:0]  fx        = wx[2:0] ^ {3{bpp8 & entry[10]}};
    wire [2:0]  fy        = wy[2:0] ^ {3{bpp8 & entry[11]}};
    wire [31:0] want_tilw = bpp8 ? tile_base + {18'd0, entry[9:0], fy, fx[2]}
                                 : tile_base + {19'd0, entry[9:0], wy[2:0]};

    reg [3:0] nibble;
    always @(*)
    begin
        case (wx[2:0])
            3'd0: nibble = tilw[3:0];
            3'd1: nibble = tilw[7:4];
            3'd2: nibble = tilw[11:8];
            3'd3: nibble = tilw[15:12];
            3'd4: nibble = tilw[19:16];
            3'd5: nibble = tilw[23:20];
            3'd6: nibble = tilw[27:24];
            default: nibble = tilw[31:28];
        endcase
    end
    reg [7:0] byte8;
    always @(*)
    begin
        case (fx[1:0])
            2'd0: byte8 = tilw[7:0];
            2'd1: byte8 = tilw[15:8];
            2'd2: byte8 = tilw[23:16];
            default: byte8 = tilw[31:24];
        endcase
    end
    wire [9:0] pal_addr = bpp8 ? {(ext_pal ? entry[13:12] : 2'b00), byte8}
                               : {2'b00, entry[15:12], nibble};
    wire       pix_opq  = !outside && (bpp8 ? (byte8 != 8'd0) : (nibble != 4'd0));

    localparam S_IDLE   = 4'd0;
    localparam S_SETUP  = 4'd1;
    localparam S_SETUP2 = 4'd8;
    localparam S_CHKMAP = 4'd2;
    localparam S_MAPR   = 4'd3;
    localparam S_CHKTIL = 4'd4;
    localparam S_TILR   = 4'd5;
    localparam S_EMIT   = 4'd6;
    localparam S_DONE   = 4'd7;

    reg [3:0] state;
    reg signed [26:0] mU, mV; // line-origin products

    always @(posedge clk)
    begin
        lb_wen <= 1'b0;
        done   <= 1'b0;

        if (rst)
        begin
            state     <= S_IDLE;
            m_arvalid <= 1'b0;
            mapw_ok   <= 1'b0;
            tilw_ok   <= 1'b0;
        end
        else
        begin
            case (state)
                S_IDLE:
                begin
                    if (start)
                    begin
                        state <= S_SETUP;
                    end
                end

                S_SETUP:
                begin
                    // per-line origin, stage 1: products
                    mU    <= pb * $signed({1'b0, line_y});
                    mV    <= pd * $signed({1'b0, line_y});
                    state <= S_SETUP2;
                end

                S_SETUP2:
                begin
                    // Stage 2: sums. With line_abs the table's origin is used as is.
                    u     <= line_abs ? {{2{ox[17]}}, ox} : {{2{ox[17]}}, ox} + mU[19:0];
                    v     <= line_abs ? {{2{oy[17]}}, oy} : {{2{oy[17]}}, oy} + mV[19:0];
                    px    <= 9'd0;
                    state <= S_CHKMAP;
                end

                S_CHKMAP:
                begin
                    // Outside the map: no fetches.
                    if (outside)
                    begin
                        state <= S_EMIT;
                    end
                    else if (mapw_ok && (mapw_addr == want_mapw))
                    begin
                        state <= S_CHKTIL;
                    end
                    else
                    begin
                        m_araddr  <= want_mapw;
                        m_arvalid <= 1'b1;
                        if (m_arvalid && m_arready)
                        begin
                            m_arvalid <= 1'b0;
                            state     <= S_MAPR;
                        end
                    end
                end

                S_MAPR:
                begin
                    if (m_rvalid)
                    begin
                        mapw      <= m_rdata;
                        mapw_addr <= want_mapw;
                        mapw_ok   <= 1'b1;
                        state     <= S_CHKTIL;
                    end
                end

                S_CHKTIL:
                begin
                    if (tilw_ok && (tilw_addr == want_tilw))
                    begin
                        state <= S_EMIT;
                    end
                    else
                    begin
                        m_araddr  <= want_tilw;
                        m_arvalid <= 1'b1;
                        if (m_arvalid && m_arready)
                        begin
                            m_arvalid <= 1'b0;
                            state     <= S_TILR;
                        end
                    end
                end

                S_TILR:
                begin
                    if (m_rvalid)
                    begin
                        tilw      <= m_rdata;
                        tilw_addr <= want_tilw;
                        tilw_ok   <= 1'b1;
                        state     <= S_EMIT;
                    end
                end

                S_EMIT:
                begin
                    lb_waddr   <= px;
                    lb_wdata   <= palette[pal_addr];
                    lb_wopaque <= pix_opq;
                    lb_wen     <= 1'b1;
                    u <= u + {{4{pa[15]}}, pa};
                    v <= v + {{4{pc[15]}}, pc};
                    if (px == LINE_W[8:0] - 9'd1)
                    begin
                        state <= S_DONE;
                    end
                    else
                    begin
                        px    <= px + 9'd1;
                        state <= S_CHKMAP;
                    end
                end

                S_DONE:
                begin
                    done  <= 1'b1;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
