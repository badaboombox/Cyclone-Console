// Cyclone Console - command unit in front of RasterIX
//
// Sits in the render-command stream. Header: {op[31:28], immediate[27:0]}.
//   op 6  one clip-space polygon: 18 words, or 24 with imm[27] (quad); imm[10:0] = strip's first line
//   op 7  send the held polygon again for another strip, no payload
//   op 8  GEO_DRAW: engine configuration words; starts the geometry engine and forwards its polygons
// All three come out as OP_TRIANGLE_STREAM commands with a packet for the DS polygon unit (header +
// 6 words per vertex). Every other command passes through unchanged and in order.
//
// The engine's configuration travels in the stream, so it can't overtake queued draws. The driver sends
// one GEO_DRAW per object and strip. A primitive count of zero draws nothing.

module tsu_cmd #(
    parameter SCREEN_POS_WIDTH = 11,
    localparam PAYLOAD_WORDS = 18
) (
    input  wire        aclk,
    input  wire        resetn,

    // upstream command stream
    input  wire [31:0] s_tdata,
    input  wire        s_tvalid,
    output wire        s_tready,

    // downstream command stream (to RasterIX s_cmd_axis)
    output reg  [31:0] m_tdata,
    output reg         m_tvalid,
    input  wire        m_tready,

    // geometry engine, op 8 (see the header)
    output reg         geo_cfg_we,
    output reg  [5:0]  geo_cfg_addr,
    output reg  [31:0] geo_cfg_data,
    output reg         geo_start,
    input  wire        geo_busy,
    input  wire        geo_walk_busy,  // busy minus a draining output buffer
    input  wire        geo_tvalid,
    output wire        geo_tready,
    input  wire [31:0] geo_tdata,
    // The word belongs to a quad (24 words, else 18).
    input  wire        geo_tuser,
    // Strip window for the engine's out-of-strip reject, sampled at geo_start.
    output wire [SCREEN_POS_WIDTH - 1 : 0] geo_line_start,
    output wire [SCREEN_POS_WIDTH - 1 : 0] geo_lines,

    output wire [15:0] dbg_triangles,
    output wire [15:0] dbg_rejected,
    output reg  [15:0] dbg_vertex_cmds,
    output reg  [15:0] dbg_reemit_cmds,
    output reg  [15:0] dbg_geo_draws,
    // Swap tags: one pulse per swap command that is forwarded, with that frame's colour-buffer address.
    // swap_tag_room low holds the command back until t3d_swap has room.
    input  wire        swap_tag_room,
    output reg         swap_tag_push,
    output reg  [31:0] swap_tag_addr
);
    localparam [3:0] OP_TRIANGLE_STREAM = 4'd3;
    localparam [3:0] OP_TRIANGLE_VERTEX = 4'd6;
    localparam [3:0] OP_TRIANGLE_REEMIT = 4'd7;
    localparam [3:0] OP_GEO_DRAW        = 4'd8;
    // Matrix 0-15, viewport 16-21, texture coordinates 22-25, vertex base, index base, count, record base.
    localparam [4:0] GEO_CFG_WORDS      = 5'd29;

    // The immediate of OP_TRIANGLE_STREAM is the packet's size in BYTES (OP_TIRANGLE_STREAM_SIZE_POS = 0).

    // Input and output run at the same time:
    //   input  (pst)  headers, payloads, engine configuration and polygons
    //   output (fst)  finished packets from a two-deep result buffer
    // Rules that keep the stream in order:
    //   1. a polygon starts only if a result buffer is free for it
    //   2. a passed-through command waits until nothing is pending
    //   3. op 7 waits for the packer to be idle; with nothing held it is dropped
    localparam [2:0] P_HDR      = 3'd0,  // accept a command header
                     P_PASS     = 3'd1,  // forward a foreign command's payload
                     P_VERTEX   = 3'd2,  // feed 18 words to the setup unit
                     P_DISPATCH = 3'd3,  // a header waiting for its condition
                     P_GEOCFG   = 3'd6,  // op 8: 25 config words -> engine
                     P_GEORUN   = 3'd7;  // op 8: engine triangles -> setup unit

    localparam [1:0] F_IDLE = 2'd0,      // output side: nothing to forward
                     F_HDR  = 2'd1,      // our own OP_TRIANGLE_STREAM header
                     F_BODY = 2'd2;      // 39 parameter words

    // ---- op 8 state ---------------------------------------------------------
    reg [4:0] geoCfgCnt;
    // GEO_DRAW variants, by header immediate:
    //   imm[27] REUSE    3 words: index base, count, record base
    //   imm[26] STORE    also writes the transformed vertices to the record base
    //   imm[25] COLOUR   31 words: the normal 29 + record base or 0 + lit colour word
    //   imm[24] PALETTE  32 words: the COLOUR form + matrix palette word
    reg       geoReuse;
    reg [4:0] geoLast;      // index of the last config word
    reg [4:0] geoTriAt;     // index of the triangle-count word
    reg       geoTriZero;
    reg       geoStarted;   // start issued (one cycle AFTER the last cfg write)
    reg       geoSawBusy;   // the engine's walk went busy (its fall then means done)
    reg [4:0] geoLoadCnt;   // words of the engine triangle being fed into the packer

    reg [2:0]  pst;
    reg [27:0] passCnt;                 // remaining words of a foreign payload
    reg [4:0]  loadCnt;
    reg        vtxQuad;                 // DS: this op 6 carries 4 vertices (imm[27])
    // index of the last payload word: op 6 (18, or 24 for a DS quad) / the engine's polygons (18, or 24 for a DS quad)
    wire [4:0] vtxLastIdx = vtxQuad ? 5'd23 : PAYLOAD_WORDS[4:0] - 5'd1;
    wire       geoQuad    = geo_tuser;
    wire [4:0] geoLastIdx = geoQuad ? 5'd23 : PAYLOAD_WORDS[4:0] - 5'd1;
    reg [31:0] hdr;                     // a header held in P_DISPATCH

    reg [SCREEN_POS_WIDTH - 1 : 0] lineStartReg;
    reg                            reemitPulse;

    // Strip height, read from the RENDER_RESOLUTION writes that pass by (register index 9), so it always
    // matches what the core was told. Payload: {5'x, y[10:0], 5'x, x[10:0]}.
    localparam [27:0] CFG_RENDER_RESOLUTION = 28'd9;    // register INDEX, not 9*32
    reg [SCREEN_POS_WIDTH - 1 : 0] yResolution;
    assign geo_line_start = lineStartReg;
    assign geo_lines      = yResolution;
    // set when the register write being forwarded is the resolution, consumed
    // in P_PASS when its value word goes past
    reg                            cfgIsResolution;
    /* the same for the colour-buffer address (register INDEX 16,
     * OP_RENDER_CONFIG_COLOR_BUFFER_ADDR / 32; ColorBufferAddrReg::getAddr()) */
    localparam [27:0] CFG_COLOR_BUFFER_ADDR = 28'd16;
    reg                            cfgIsColorAddr;
    reg [31:0]                     colorAddrSnoop;

    // The header being decided. Feeds registers only, so s_tready doesn't depend on the data.
    wire [31:0] cur      = (pst == P_DISPATCH) ? hdr : s_tdata;
    wire [3:0]  op       = cur[31:28];
    wire [27:0] imm      = cur[27:0];
    wire        isVertex = (op == OP_TRIANGLE_VERTEX);
    wire        isReemit = (op == OP_TRIANGLE_REEMIT);
    wire        isGeo    = (op == OP_GEO_DRAW);
    wire        isSwapTag = (op == 4'd2) && imm[2] && imm[4];   // a swap the core will request

    // ---- the setup unit -------------------------------------------------------
    wire        tsu_s_tready;
    wire        tsu_m_tvalid;
    wire        tsu_m_tlast;
    wire [31:0] tsu_m_tdata;
    wire        tsu_busy;
    wire        tsu_done, tsu_emitted, tsu_held;

    // Result buffers, two deep. wbuf is being filled, rbuf forwarded, full[] marks finished ones.
    reg [31:0] emitBuf [0 : 127];
    reg [5:0]  emitFill;
    reg        wbuf, rbuf;
    reg [1:0]  full;
    reg [1:0]  fst;
    reg [5:0]  fCnt;
    reg [1:0]  tsuPend;                 // polygons fed to the packer, not yet done
    /* DS: a packet's length varies (19 or 25 words), so each result buffer records its own */
    reg [5:0]  bufLen0, bufLen1;
    wire [5:0] rWords = rbuf ? bufLen1 : bufLen0;

    wire [1:0] nFull   = {1'b0, full[0]} + {1'b0, full[1]};
    wire       canFeed = ({1'b0, tsuPend} + {1'b0, nFull}) < 3'd2;      // rule 1
    wire       drained = (tsuPend == 2'd0) && (full == 2'b00) && (fst == F_IDLE);

    // geoQuiet: nothing left in the engine and nothing half fed. Needed before op 6, op 7, passed-through
    // commands and GEO_DRAWs for another strip. Draws for the same strip may overlap the previous drain.
    wire geoQuiet = !geo_busy && (geoLoadCnt == 5'd0);
    wire geoFeed  = (pst != P_VERTEX) && ((geoLoadCnt != 5'd0) || canFeed);
    assign geo_tready = geoFeed && tsu_s_tready;

    wire        u_s_tvalid = ((pst == P_VERTEX) && s_tvalid) || (geoFeed && geo_tvalid);
    wire        u_s_tlast  = geoFeed ? (geoLoadCnt == geoLastIdx) : (loadCnt == vtxLastIdx);
    wire [31:0] u_s_tdata  = geoFeed ? geo_tdata : s_tdata;

    // Setup stage.
    ds_pack #(.SCREEN_POS_WIDTH(SCREEN_POS_WIDTH)) u_pack (
        .aclk(aclk),
        .resetn(resetn),
        .s_axis_tvalid(u_s_tvalid),
        .s_axis_tready(tsu_s_tready),
        .s_axis_tlast(u_s_tlast),
        .s_axis_tdata(u_s_tdata),
        .s_quad(geoFeed ? geoQuad : vtxQuad),
        .lineStart(lineStartReg),
        .reemit(reemitPulse),
        .m_axis_tvalid(tsu_m_tvalid),
        .m_axis_tlast(tsu_m_tlast),
        .m_axis_tdata(tsu_m_tdata),
        .busy(tsu_busy),
        .tri_done(tsu_done),
        .tri_emitted(tsu_emitted),
        .setup_held(tsu_held),
        .dbg_triangles(dbg_triangles),
        .dbg_rejected(dbg_rejected)
    );

    /* verilator lint_off UNUSEDSIGNAL */
    wire unused_tsu = tsu_busy ^ tsu_m_tlast;    // completion is tri_done now
    /* verilator lint_on UNUSEDSIGNAL */

    wire outFree = !m_tvalid || m_tready;

    // P_HDR takes every header; conditions are checked in P_DISPATCH. P_PASS takes words only while some
    // remain. P_GEORUN takes nothing from upstream.
    assign s_tready = (pst == P_HDR)
                   || ((pst == P_PASS) && outFree && (passCnt != 28'd0))
                   || ((pst == P_VERTEX) && tsu_s_tready)
                   || (pst == P_GEOCFG);

    wire beat    = s_tvalid && s_tready;
    wire geoBeat = geo_tvalid && geo_tready;

    // the decision is taken on an accepted header (P_HDR) or a held one
    wire decide = ((pst == P_HDR) && beat) || (pst == P_DISPATCH);

    // a polygon enters the packer (last word fed, or a reemit issued) / leaves it
    wire vtxIn  = (pst == P_VERTEX) && beat && (loadCnt == vtxLastIdx);
    wire geoIn  = geoBeat && (geoLoadCnt == geoLastIdx);
    wire remIn  = decide && isReemit && drained && tsu_held;
    wire triIn  = vtxIn || geoIn || remIn;

    always @(posedge aclk)
    begin
        if (!resetn)
        begin
            pst             <= P_HDR;
            passCnt         <= 28'd0;
            loadCnt         <= 5'd0;
            vtxQuad         <= 1'b0;
            bufLen0         <= 6'd0;
            bufLen1         <= 6'd0;
            hdr             <= 32'd0;
            emitFill        <= 6'd0;
            wbuf            <= 1'b0;
            rbuf            <= 1'b0;
            full            <= 2'b00;
            fst             <= F_IDLE;
            fCnt            <= 6'd0;
            tsuPend         <= 2'd0;
            lineStartReg    <= {SCREEN_POS_WIDTH{1'b0}};
            reemitPulse     <= 1'b0;
            // 48 lines until the driver sets it. With 0, every polygon would miss its strip.
            yResolution     <= 11'd48;
            cfgIsResolution <= 1'b0;
            cfgIsColorAddr  <= 1'b0;
            colorAddrSnoop  <= 32'd0;
            swap_tag_push   <= 1'b0;
            swap_tag_addr   <= 32'd0;
            m_tvalid        <= 1'b0;
            m_tdata         <= 32'd0;
            dbg_vertex_cmds <= 16'd0;
            dbg_reemit_cmds <= 16'd0;
            dbg_geo_draws   <= 16'd0;

            geo_cfg_we      <= 1'b0;
            geo_cfg_addr    <= 6'd0;
            geo_cfg_data    <= 32'd0;
            geo_start       <= 1'b0;
            geoCfgCnt       <= 5'd0;
            geoReuse        <= 1'b0;
            geoLast         <= GEO_CFG_WORDS - 5'd1;
            geoTriAt        <= 5'd28;
            geoTriZero      <= 1'b0;
            geoStarted      <= 1'b0;
            geoSawBusy      <= 1'b0;
            geoLoadCnt      <= 5'd0;
        end
        else
        begin
            reemitPulse   <= 1'b0;
            geo_cfg_we    <= 1'b0;
            geo_start     <= 1'b0;
            swap_tag_push <= 1'b0;

            // engine triangle framing, in whatever state the input side is in
            if (geoBeat)
                geoLoadCnt <= (geoLoadCnt == geoLastIdx)
                              ? 5'd0 : geoLoadCnt + 5'd1;

            // ---- capture the unit's unstoppable output ---------------------
            if (tsu_m_tvalid)
            begin
                emitBuf[{wbuf, emitFill}] <= tsu_m_tdata;
                emitFill                  <= emitFill + 6'd1;
            end
            // Arrives with the last word: close the result buffer.
            if (tsu_done)
            begin
                emitFill <= 6'd0;
                if (tsu_emitted)
                begin
                    full[wbuf] <= 1'b1;
                    wbuf       <= ~wbuf;
                    // DS: this buffer's length (the last word is written this cycle at emitFill)
                    if (wbuf) bufLen1 <= emitFill + 6'd1;
                    else      bufLen0 <= emitFill + 6'd1;
                end
            end
            tsuPend <= tsuPend + {1'b0, triIn} - {1'b0, tsu_done};

            if (m_tvalid && m_tready)
                m_tvalid <= 1'b0;

            // ---- output side: forward finished triangles in order ----------
            case (fst)
            F_IDLE:
                if (full[rbuf])
                    fst <= F_HDR;
            F_HDR:
                if (outFree)
                begin
                    m_tdata  <= {OP_TRIANGLE_STREAM, 20'd0, rWords, 2'b00};
                    m_tvalid <= 1'b1;
                    fCnt     <= 6'd0;
                    fst      <= F_BODY;
                end
            F_BODY:
                if (outFree)
                begin
                    m_tdata  <= emitBuf[{rbuf, fCnt}];
                    m_tvalid <= 1'b1;
                    if (fCnt == rWords - 6'd1)
                    begin
                        full[rbuf] <= 1'b0;
                        rbuf       <= ~rbuf;
                        fst        <= F_IDLE;
                    end
                    else
                        fCnt <= fCnt + 6'd1;
                end
            default:
                fst <= F_IDLE;
            endcase

            // ---- input side --------------------------------------------------
            case (pst)

            P_HDR, P_DISPATCH:
            begin
                if (decide)
                begin
                    if (isVertex)
                    begin
                        if (canFeed && geoQuiet)
                        begin
                            lineStartReg    <= imm[SCREEN_POS_WIDTH - 1 : 0];
                            loadCnt         <= 5'd0;
                            vtxQuad         <= imm[27];                  // DS: a 4-vertex polygon (24 words)
                            dbg_vertex_cmds <= dbg_vertex_cmds + 16'd1;
                            pst             <= P_VERTEX;
                        end
                        else
                        begin
                            hdr <= cur;
                            pst <= P_DISPATCH;
                        end
                    end
                    else if (isReemit)
                    begin
                        if (drained && geoQuiet)
                        begin
                            dbg_reemit_cmds <= dbg_reemit_cmds + 16'd1;
                            if (tsu_held)
                            begin
                                lineStartReg <= imm[SCREEN_POS_WIDTH - 1 : 0];
                                /* One cycle later, so lineStartReg is already
                                 * updated when the unit samples it. */
                                reemitPulse  <= 1'b1;
                            end
                            // nothing held: dropped
                            pst <= P_HDR;
                        end
                        else
                        begin
                            hdr <= cur;
                            pst <= P_DISPATCH;
                        end
                    end
                    else if (isGeo)
                    begin
                        // op 8 isn't forwarded. Same-strip draws may start while the last one drains.
                        if (geoQuiet || (imm[SCREEN_POS_WIDTH - 1 : 0] == lineStartReg))
                        begin
                            lineStartReg  <= imm[SCREEN_POS_WIDTH - 1 : 0];
                            geoCfgCnt     <= 5'd0;
                            geoReuse      <= imm[27];
                            // Payload length by variant.
                            geoLast       <= imm[27] ? 5'd2 : (imm[24] ? 5'd31 : (imm[25] ? 5'd30
                                           : (imm[26] ? 5'd29 : GEO_CFG_WORDS - 5'd1)));
                            geoTriAt      <= imm[27] ? 5'd1 : 5'd28;
                            geoTriZero    <= 1'b0;
                            dbg_geo_draws <= dbg_geo_draws + 16'd1;
                            pst           <= P_GEOCFG;
                        end
                        else
                        begin
                            hdr <= cur;
                            pst <= P_DISPATCH;
                        end
                    end
                    else if (drained && outFree && geoQuiet              // rule 2
                             && (!isSwapTag || swap_tag_room))
                    begin
                        // Pass-through: forward the header, then the payload. Only the stream commands carry a length: op 3 and
                        // op 4 in bytes, op 5 in pages (= words).
                        m_tdata  <= cur;
                        m_tvalid <= 1'b1;
                        // OP_RENDER_CONFIG carries one payload word.
                        case (op)
                        4'd1:    passCnt <= 28'd1;                    // reg write
                        4'd3:    passCnt <= {18'd0, imm[9:0]}  >> 2;  // triangle
                        4'd4:    passCnt <= {19'd0, imm[8:0]}  >> 2;  // fog LUT
                        4'd5:    passCnt <= {9'd0, imm[18:0]};        // texture: WORDS
                        default: passCnt <= 28'd0;
                        endcase
                        // Remember whether this write sets the render resolution.
                        cfgIsResolution <= (op == 4'd1)
                                        && (imm == CFG_RENDER_RESOLUTION);
                        cfgIsColorAddr  <= (op == 4'd1)
                                        && (imm == CFG_COLOR_BUFFER_ADDR);
                        /* OP_FRAMEBUFFER (2) with SWAP (2) + COLOR_BUFFER_SELECT
                         * (4): tag it with the buffer the frame went into */
                        if (isSwapTag)
                        begin
                            swap_tag_push <= 1'b1;
                            swap_tag_addr <= colorAddrSnoop;
                        end
                        pst <= (op == 4'd1) || (op == 4'd3)
                            || (op == 4'd4) || (op == 4'd5)
                                   ? P_PASS : P_HDR;
                    end
                    else
                    begin
                        hdr <= cur;
                        pst <= P_DISPATCH;
                    end
                end
            end

            P_PASS:
            begin
                // beat already implies outFree, see the s_tready assignment
                if (passCnt == 28'd0)
                    pst <= P_HDR;
                else if (beat)
                begin
                    m_tdata  <= s_tdata;
                    m_tvalid <= 1'b1;
                    passCnt  <= passCnt - 28'd1;
                    // Read the strip height as it goes by; the word is still forwarded.
                    if (cfgIsResolution)
                    begin
                        yResolution     <= s_tdata[26:16];
                        cfgIsResolution <= 1'b0;
                    end
                    if (cfgIsColorAddr)
                    begin
                        colorAddrSnoop <= s_tdata;
                        cfgIsColorAddr <= 1'b0;
                    end
                    if (passCnt == 28'd1)
                        pst <= P_HDR;
                end
            end

            P_VERTEX:
            begin
                if (beat)
                begin
                    if (loadCnt == vtxLastIdx)
                    begin
                        loadCnt <= 5'd0;
                        pst     <= P_HDR;     // no wait: the output side forwards it
                    end
                    else
                        loadCnt <= loadCnt + 5'd1;
                end
            end

            // ---- op 8: config words -> engine ------------------------------
            P_GEOCFG:
            begin
                if (beat)
                begin
                    // Words 0-25 go to 0x00-0x19, 26-29 to 0x20-0x23. A REUSE draw's 3 words go to 0x21-0x23.
                    geo_cfg_we   <= 1'b1;
                    geo_cfg_addr <= geoReuse              ? {1'b0, geoCfgCnt} + 6'd33
                                  : (geoCfgCnt < 5'd26)   ? {1'b0, geoCfgCnt}
                                  :                         {1'b0, geoCfgCnt} + 6'd6;
                    geo_cfg_data <= s_tdata;
                    if (geoCfgCnt == geoTriAt)
                        geoTriZero <= (s_tdata[15:0] == 16'd0);
                    if (geoCfgCnt == geoLast)
                    begin
                        // Zero primitives: don't start, the engine would never go busy. Only the low 16 bits are the count.
                        if ((geoCfgCnt == geoTriAt) ? (s_tdata[15:0] == 16'd0) : geoTriZero)
                        begin
                            pst             <= P_HDR;
                        end
                        else
                        begin
                            /* geoLoadCnt is NOT reset: the previous object's
                             * last triangle may be half fed right now. */
                            geoStarted <= 1'b0;
                            geoSawBusy <= 1'b0;
                            pst        <= P_GEORUN;
                        end
                    end
                    else
                        geoCfgCnt <= geoCfgCnt + 5'd1;
                end
            end

            // ---- op 8: engine triangles -> setup unit ----------------------
            P_GEORUN:
            begin
                // Start one cycle after entry, once the last config write has reached the engine.
                if (!geoStarted)
                begin
                    geo_start  <= 1'b1;
                    geoStarted <= 1'b1;
                end
                if (geo_walk_busy)
                    geoSawBusy <= 1'b1;

                // The engine's walk has finished. Its buffer may still drain while the next header is handled.
                if (geoStarted && geoSawBusy && !geo_walk_busy)
                    pst <= P_HDR;
            end

            default: pst <= P_HDR;
            endcase
        end
    end

endmodule
