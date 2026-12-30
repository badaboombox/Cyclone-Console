// Cyclone Console - text background scanline renderer
//
// Renders one line of one tile layer. Per 8 px column: fetch the map entry, fetch the tile row,
// unpack 8 pixels, look up the palette.
//   map entry: [9:0] tile, [10] hflip, [11] vflip, [15:12] palette (64x64 entries)
//   4 bpp tile: 8 rows of one 32-bit word, low nibble leftmost; colour 0 is transparent
//   bpp8     8 bpp tiles, a row is 2 words
//   ext_pal  8 bpp pixels use palette bank entry[13:12]
//   nowrap   outside the 512x512 map is transparent and fetches nothing
// Palette: 1,024 x RGB565 (4 banks of 256) in one block RAM.

module ppu_bg_line #(
    parameter LINE_W = 480
) (
    input  wire        clk,
    input  wire        rst,

    // control
    input  wire        start,        // pulse: render line_y with current cfg
    output reg         done,
    input  wire [8:0]  line_y,

    // layer config (static during a line)
    input  wire [9:0]  scroll_x,
    input  wire [9:0]  scroll_y,     // bit 9 only matters with nowrap
    input  wire [31:0] map_base,     // word address of tilemap
    input  wire [31:0] tile_base,    // word address of tileset
    input  wire        bpp8,         // R1
    input  wire        ext_pal,      // R1
    input  wire        nowrap,       // R1

    // palette preload (1,024 x RGB565; {bank(2b), colour(8b)})
    input  wire        pal_wen,
    input  wire [9:0]  pal_waddr,
    input  wire [15:0] pal_wdata,

    // memory read port (word addresses)
    output reg  [31:0] m_araddr,
    output reg         m_arvalid,
    input  wire        m_arready,
    input  wire [31:0] m_rdata,
    input  wire        m_rvalid,

    // Line buffer write port. Every pixel in the window is written each line, so no stale opacity.
    output reg  [8:0]  lb_waddr,
    output reg  [15:0] lb_wdata,
    output reg         lb_wopaque,
    output reg         lb_wen,
    output wire [2:0]  dbg_state
);

    // palette RAM (infers BRAM/distributed)
    reg [15:0] palette [0:1023];
    always @(posedge clk)
    begin
        if (pal_wen)
        begin
            palette[pal_waddr] <= pal_wdata;
        end
    end

    // derived source coordinates (world mod 1024; the map repeats every 512 unless nowrap)
    wire [9:0] y_src   = {1'b0, line_y} + scroll_y;
    wire [5:0] ty      = y_src[8:3];
    wire [2:0] row     = y_src[2:0];
    wire [2:0] fine_x  = scroll_x[2:0];
    wire [6:0] tx0     = scroll_x[9:3]; // tilemap is 64 wide; wraps (bit 6 = world x >= 512)

    localparam COLS = (LINE_W / 8) + 1; // +1 column covers fine scroll spill

    localparam S_IDLE    = 3'd0;
    localparam S_MAP_AR  = 3'd1;
    localparam S_MAP_R   = 3'd2;
    localparam S_TILE_AR = 3'd3;
    localparam S_TILE_R  = 3'd4;
    localparam S_PIX     = 3'd5;
    localparam S_DONE    = 3'd6;

    reg [2:0]  state;
    assign dbg_state = state;
    reg [6:0]  col;           // 0 .. COLS-1
    reg [15:0] entry;
    // One map word holds two entries, so the last word is kept and every other request is skipped.
    reg [31:0] mapw;
    reg [10:0] mapw_a;        // map_index[11:1] of mapw
    reg        mapw_ok;
    reg [63:0] tile_row;      // 4 bpp: [31:0]; 8 bpp: {second word, first word}
    reg        half;          // 8 bpp: fetching the row's second word
    reg [2:0]  k;             // pixel within tile row
    reg signed [10:0] out_x;  // starts at -fine_x

    wire [6:0]  tcol7     = tx0 + col;
    wire [5:0]  tcol      = tcol7[5:0];
    wire [11:0] map_index = {ty, tcol};             // ty*64 + tcol
    wire [2:0]  eff_row   = entry[11] ? (3'd7 - row) : row; // vflip
    // This column (x) or the whole line (y) lies outside the 512x512 map.
    wire        col_out   = nowrap && (y_src[9] || tcol7[6]);

    // pixel select with hflip
    wire [2:0]  nib_sel = entry[10] ? (3'd7 - k) : k;
    reg  [3:0]  nibble;
    always @(*)
    begin
        case (nib_sel)
            3'd0: nibble = tile_row[3:0];
            3'd1: nibble = tile_row[7:4];
            3'd2: nibble = tile_row[11:8];
            3'd3: nibble = tile_row[15:12];
            3'd4: nibble = tile_row[19:16];
            3'd5: nibble = tile_row[23:20];
            3'd6: nibble = tile_row[27:24];
            default: nibble = tile_row[31:28];
        endcase
    end
    reg  [7:0]  byte8;
    always @(*)
    begin
        case (nib_sel)
            3'd0: byte8 = tile_row[7:0];
            3'd1: byte8 = tile_row[15:8];
            3'd2: byte8 = tile_row[23:16];
            3'd3: byte8 = tile_row[31:24];
            3'd4: byte8 = tile_row[39:32];
            3'd5: byte8 = tile_row[47:40];
            3'd6: byte8 = tile_row[55:48];
            default: byte8 = tile_row[63:56];
        endcase
    end

    wire [9:0] pal_addr = bpp8 ? {(ext_pal ? entry[13:12] : 2'b00), byte8}
                               : {2'b00, entry[15:12], nibble};
    wire       pix_opq  = bpp8 ? (byte8 != 8'd0) : (nibble != 4'd0);

    always @(posedge clk)
    begin
        lb_wen <= 1'b0;
        done   <= 1'b0;

        if (rst)
        begin
            state     <= S_IDLE;
            m_arvalid <= 1'b0;
            col       <= 7'd0;
        end
        else
        begin
            case (state)
                S_IDLE:
                begin
                    if (start)
                    begin
                        col     <= 7'd0;
                        out_x   <= -{8'd0, fine_x};
                        mapw_ok <= 1'b0;
                        state   <= S_MAP_AR;
                    end
                end

                S_MAP_AR:
                begin
                    // m_arvalid is low on entry; only the first cycle may take the kept word
                    if (!m_arvalid && col_out)
                    begin
                        // Outside the map: no fetches, 8 transparent pixels.
                        tile_row <= 64'd0;
                        k        <= 3'd0;
                        state    <= S_PIX;
                    end
                    else if (!m_arvalid && mapw_ok && (mapw_a == map_index[11:1]))
                    begin
                        entry <= map_index[0] ? mapw[31:16] : mapw[15:0];
                        half  <= 1'b0;
                        state <= S_TILE_AR;
                    end
                    else
                    begin
                        m_araddr  <= map_base + {21'd0, map_index[11:1]};
                        m_arvalid <= 1'b1;
                    end
                    if (m_arvalid && m_arready)
                    begin
                        m_arvalid <= 1'b0;
                        state     <= S_MAP_R;
                    end
                end

                S_MAP_R:
                begin
                    if (m_rvalid)
                    begin
                        mapw    <= m_rdata;
                        mapw_a  <= map_index[11:1];
                        mapw_ok <= 1'b1;
                        entry   <= map_index[0] ? m_rdata[31:16] : m_rdata[15:0];
                        half    <= 1'b0;
                        state   <= S_TILE_AR;
                    end
                end

                S_TILE_AR:
                begin
                    // 4 bpp: one word per row (tile*8 + row); 8 bpp: two (tile*16 + row*2 + half)
                    m_araddr  <= bpp8 ? tile_base + {18'd0, entry[9:0], eff_row, half}
                                      : tile_base + {19'd0, entry[9:0], eff_row};
                    m_arvalid <= 1'b1;
                    if (m_arvalid && m_arready)
                    begin
                        m_arvalid <= 1'b0;
                        state     <= S_TILE_R;
                    end
                end

                S_TILE_R:
                begin
                    if (m_rvalid)
                    begin
                        if (bpp8 && !half)
                        begin
                            tile_row[31:0] <= m_rdata;
                            half           <= 1'b1;
                            state          <= S_TILE_AR;
                        end
                        else
                        begin
                            if (bpp8) tile_row[63:32] <= m_rdata;
                            else      tile_row[31:0]  <= m_rdata;
                            k     <= 3'd0;
                            state <= S_PIX;
                        end
                    end
                end

                S_PIX:
                begin
                    if ((out_x >= 0) && (out_x < LINE_W))
                    begin
                        lb_waddr   <= out_x[8:0];
                        lb_wdata   <= palette[pal_addr];
                        lb_wopaque <= pix_opq;
                        lb_wen     <= 1'b1;
                    end
                    out_x <= out_x + 11'sd1;
                    if (k == 3'd7)
                    begin
                        if (col == COLS[6:0] - 7'd1)
                        begin
                            state <= S_DONE;
                        end
                        else
                        begin
                            col   <= col + 7'd1;
                            state <= S_MAP_AR;
                        end
                    end
                    else
                    begin
                        k <= k + 3'd1;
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
