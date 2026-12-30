// Cyclone Console - geometry transform datapath
//
// Input vertex, 4 words:
//   +0 {y, x}   +1 {-, z}   model space, signed S3.12 (range -8..+7.9998; scale goes in the matrix)
//   +2 {a, b, g, r}         +3 {t, s} texels x 16
// Steps per vertex:
//   1. convert to float         2. clip = M * (x, y, z, 1)
//   3. 1/w (seed + 2 Newton)    4. perspective divide
//   5. viewport, 1/32 px        6. emit
// The order of the float operations matches the driver's, so both give the same bits.
// The arithmetic cores have a fixed latency (PIPE) and hold a result for one cycle only, so operations
// are issued back to back on a fixed schedule.

// Output vertex, 8 words. The first two are for geo_engine only:
//   +0      {y, x}  screen position in 1/32 px, y down
//   +1      flags   [0] REJECT a clip coordinate doesn't fit s32, or inf / NaN
//                   [1] KNOWN  the screen position can be used for culling
//                   [2] SAFE   the outcodes can be used
//                   [8:3]      outcodes for x, y, z against +w / -w, with a margin
//   +2..+5  clip x, y, z, w = floor(clip * 4096), s32
//   +6      {a, b, g, r}
//   +7      {t16, s16}  texcoords after the per-draw scale and offset

module geo_xform #(
    // FloatAdd option: 1 skips the guard-bit rounding (faster, slightly less accurate).
    parameter FADD_FAST = 0
) (
    input  wire        aclk,
    input  wire        resetn,

    // Configuration, written while idle: 0-15 clip matrix (row-major), 16-21 viewport (VP_*).
    input  wire        cfg_we,
    input  wire [4:0]  cfg_addr,
    input  wire [31:0] cfg_data,

    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire [31:0] s_axis_tdata,

    output reg         m_axis_tvalid,
    output reg         m_axis_tlast,
    output reg  [31:0] m_axis_tdata,
    // Held for all words of a vertex: a clip coordinate overflowed.
    output reg         m_axis_tuser,

    output wire        busy,
    output reg  [15:0] dbg_vertices
);
    // ---- configuration storage ------------------------------------------------
    localparam VP_WHALF32 = 5'd16,  // viewportWidthHalf  * 32
               VP_X32     = 5'd17,  // viewportX          * 32
               VP_HHALF32 = 5'd18,  // viewportHeightHalf * 32
               VP_Y32     = 5'd19,  // viewportY          * 32
               VP_DSCALE  = 5'd20,  // depthRangeScale
               VP_DOFFSET = 5'd21;  // depthRangeOffset

    // 32 entries for the 5-bit address, so no write goes out of bounds.
    reg [31:0] cfg [0:31];
    always @(posedge aclk)
        if (cfg_we) cfg[cfg_addr] <= cfg_data;

    localparam [31:0] FLOAT_ONE    = 32'h3F80_0000;  // 1.0f
    localparam [31:0] FLOAT_HALF   = 32'h3F00_0000;  // 0.5f
    localparam [31:0] FLOAT_TWO    = 32'h4000_0000;  // 2.0f
    // Smallest usable clip w. The reciprocal is only valid for positive input.
    localparam [30:0] FLOAT_W_MIN  = 31'h3D4C_CCCD;  // 0.05f
    // 65534 / 65536
    localparam [31:0] FLOAT_ZTRIM  = 32'h3F7F_FE00;
    // Reciprocal seed: an integer subtract on the float bits gives ~1/sqrt(x), and its square ~1/x to 5%.
    // Two Newton steps bring that to about 6e-6.
    localparam [31:0] RCP_MAGIC    = 32'hbe6e_b3be;

    // All four cores run at latency 5, so one schedule fits them all.
    localparam MUL_LATENCY = 5, ADD_LATENCY = 5, I2F_LATENCY = 5, F2I_LATENCY = 5;
    localparam PIPE = MUL_LATENCY + 1;

    // ---- shared arithmetic cores ----------------------------------------------
    reg  [31:0] mulA, mulB, addA, addB;
    wire [31:0] mulOut, addOut;
    reg  [31:0] i2fIn;
    reg  signed [7:0] i2fOffset;
    wire [31:0] i2fOut;
    reg  [31:0] f2iIn;
    // Screen position in 16 bits. f2iOvf marks a coordinate that didn't fit.
    wire [31:0] f2iOut;
    wire        f2iOvf = (f2iOut[31:15] != {17{f2iOut[15]}});
    // w <= 0.05, negative or not a number.
    wire        wOut;

    FloatMul #(.MANTISSA_SIZE(23), .EXPONENT_SIZE(8), .DELAY(3)) fmul (
        .clk(aclk), .ce(1'b1), .facAIn(mulA), .facBIn(mulB), .prod(mulOut));

    geo_fadd #(.MANTISSA_SIZE(23), .EXPONENT_SIZE(8),
               .ENABLE_OPTIMIZATION(FADD_FAST)) fadd (
        .clk(aclk), .ce(1'b1), .aIn(addA), .bIn(addB), .sum(addOut));

    IntToFloat #(.MANTISSA_SIZE(23), .EXPONENT_SIZE(8), .INT_SIZE(32)) i2f (
        .clk(aclk), .ce(1'b1), .offset(i2fOffset), .in(i2fIn), .out(i2fOut));
    // IntToFloat has no DELAY knob: one register brings it to latency 5
    reg  [31:0] i2fOutR;
    always @(posedge aclk) i2fOutR <= i2fOut;

    FloatToInt #(.MANTISSA_SIZE(23), .EXPONENT_SIZE(8), .INT_SIZE(32), .DELAY(3)) f2i (
        .clk(aclk), .ce(1'b1), .offset(8'sd0), .in(f2iIn), .out(f2iOut));

    // ---- state ----------------------------------------------------------------
    localparam [3:0] ST_LOAD  = 4'd0,
                     ST_CONV  = 4'd1,
                     ST_MUL   = 4'd2,   // 16 products
                     ST_SUM1  = 4'd3,   // 8 first-level sums
                     ST_SUM2  = 4'd4,   // 4 second-level sums
                     ST_RECIP = 4'd5,
                     ST_NDC   = 4'd6,
                     ST_VIEW  = 4'd7,
                     ST_QUANT = 4'd8,   // unused, merged into ST_VIEW
                     ST_EMIT  = 4'd9;

    reg [3:0]  state;
    reg [5:0]  cnt;        // issue counter
    reg [5:0]  ret;        // retire counter
    reg [2:0]  loadCnt;

    reg signed [15:0] mx, my, mz;      // model space, S3.12
    reg        [31:0] mcol;
    reg        [31:0] fv [0:3];        // float model vertex, fv[3] = 1.0

    // Texture coordinates, per draw (cfg 22-25):
    //   22 {scaleT, scaleS} signed Q4.12     23 offS, 24 offT
    //   25 exponents for a scale of 8 or more
    // One 16 x 16 multiplier, s then t.
    localparam CFG_UV_SCALE = 5'd22, CFG_UV_OFFS = 5'd23, CFG_UV_OFFT = 5'd24, CFG_UV_SHIFT = 5'd25;
    // Own registers for these four words, so the matrix RAM keeps few read ports.
    reg [31:0] uvScaleR, uvOffSR, uvOffTR, uvShiftR;
    always @(posedge aclk)
        if (cfg_we)
            case (cfg_addr)
            CFG_UV_SCALE: uvScaleR <= cfg_data;
            CFG_UV_OFFS:  uvOffSR  <= cfg_data;
            CFG_UV_OFFT:  uvOffTR  <= cfg_data;
            CFG_UV_SHIFT: uvShiftR <= cfg_data;
            default: ;
            endcase
    reg signed [15:0] ms, mt;          // texcoords, texel x 16
    reg signed [15:0] uvA, uvB;        // the shared multiplier's operands
    reg signed [31:0] uvP;             // ... and its product
    reg signed [31:0] uvPs;            // DS: the product << k (its own stage: no shifter before the adder)
    reg signed [31:0] sInt, tInt;      // scaled + offset, fixed point
    reg        [31:0] prod [0:15];     // matmul products
    reg        [31:0] lvl1 [0:7];      // first-level sums
    reg        [31:0] clip [0:3];
    assign wOut = clip[3][31] || (clip[3][30:0] <= FLOAT_W_MIN)
               || (clip[3][30:23] == 8'hFF);
    reg        [31:0] inv;             // 1/clip.w
    reg        [31:0] ndc [0:2];
    reg        [31:0] sx32, sy32;      // screen, pre-quantisation (x,y already x32)
    reg signed [15:0] qx, qy;

    assign busy = (state != ST_LOAD);
    assign s_axis_tready = (state == ST_LOAD);

    /* Product p holds M[row][col] * v[col] with row = p[3:2], col = p[1:0],
     * and the matrix is row-major, so the matrix index IS p. */
    wire [4:0] mulIdx = { 1'b0, cnt[3:0] };

    // Level-1 sums: products 0+1 and 2+3 of each row.
    wire [3:0] s1a = { cnt[2:1], cnt[0], 1'b0 };
    wire [3:0] s1b = { cnt[2:1], cnt[0], 1'b1 };
    wire [2:0] s2a = { cnt[1:0], 1'b0 };
    wire [2:0] s2b = { cnt[1:0], 1'b1 };

    // Reciprocal schedule, as named cycles.
    localparam R_SEED  = 6'd1,            // issue t0*t0
               R_AS1   = R_SEED + PIPE,   // retire s, issue a*s
               R_SUB1  = R_AS1  + PIPE,   // issue 2 - a*s
               R_NEW1  = R_SUB1 + PIPE,   // issue s*(2 - a*s)
               R_AS2   = R_NEW1 + PIPE,   // retire s, issue a*s
               R_SUB2  = R_AS2  + PIPE,
               R_NEW2  = R_SUB2 + PIPE,
               R_DONE  = R_NEW2 + PIPE;

    // Viewport schedule, see ST_VIEW.
    localparam V_X1 = 6'd0,           V_Y1 = 6'd1,
               V_X2 = PIPE,           V_Y2 = PIPE + 1,
               V_X3 = 2*PIPE,         V_Y3 = 2*PIPE + 1,
               V_XU = 3*PIPE,         V_XB = 3*PIPE + 1,
               V_YU = 3*PIPE + 2,     V_YB = 3*PIPE + 3,
               V_NX = 4*PIPE,         V_FX = 4*PIPE + 1,
               V_NY = 4*PIPE + 2,     V_FY = 4*PIPE + 3,
               V_QX = 5*PIPE + 1,     V_QY = 5*PIPE + 3;

    reg negX, negY;
    reg ovfX;           // x wrapped
    reg ovfScr;         // DS: x or y wrapped (the screen word only)

    // ---- DS output: floor(clip x 4096), range and outcodes (see the DS OUTPUT header) -----------------------------
    localparam [5:0] FL_PIPE = 6'd3;      // srh_ffloor: operand register written at c, result read at c + 3
    localparam [5:0] EMIT_LAST = 6'd7;    // the vertex's last output word
    reg  [31:0] flIn;
    wire [31:0] flOut;
    wire        flOvf;
    srh_ffloor #(.SHIFT(12)) u_floor (.clk(aclk), .in(flIn), .out(flOut), .ovf(flOvf));
    reg  [31:0] clipI [0:3];
    reg         clipOvf;                  // a component did not fit (REJECT)
    reg         fit25, fit30;
    reg  signed [33:0] dxp, sxw, dyp, syw, dzp, szw;   // x - w, x + w, ...
    reg  [5:0]  ocR;
    function fits;                        // v fits s(n + 1): bits 31..n all equal
        input [31:0] v;
        input integer n;
        integer b;
        begin
            fits = 1'b1;
            for (b = 0; b < 32; b = b + 1)
                if ((b > n) && (v[b] != v[n])) fits = 1'b0;
        end
    endfunction
    wire signed [33:0] cx34 = { {2{clipI[0][31]}}, clipI[0] };
    wire signed [33:0] cy34 = { {2{clipI[1][31]}}, clipI[1] };
    wire signed [33:0] cz34 = { {2{clipI[2][31]}}, clipI[2] };
    wire signed [33:0] cw34 = { {2{clipI[3][31]}}, clipI[3] };
    // An overflowed component reads 0, so KNOWN also needs !clipOvf.
    wire        dsKnown = !clipOvf && !wOut && !ovfScr && fit25;
    wire [31:0] dsFlags = { 23'd0, ocR, fit30, dsKnown, clipOvf };

    // The schedule only works if all four cores have the same latency, so check it at build time.
    generate
        if ((ADD_LATENCY != MUL_LATENCY) || (I2F_LATENCY != MUL_LATENCY)
            || (F2I_LATENCY != MUL_LATENCY))
        begin : gen_latency_mismatch
            initial
            begin
                $display("geo_xform: float core latencies diverged (mul=%0d add=%0d i2f=%0d f2i=%0d); per-core pipe depths required",
                         MUL_LATENCY, ADD_LATENCY, I2F_LATENCY, F2I_LATENCY);
                $finish;
            end
        end
    endgenerate

    always @(posedge aclk)
    begin
        if (!resetn)
        begin
            state         <= ST_LOAD;
            cnt           <= 6'd0;
            ret           <= 6'd0;
            loadCnt       <= 3'd0;
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
            m_axis_tuser  <= 1'b0;
            dbg_vertices  <= 16'd0;
        end
        else
        begin
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;

            case (state)
            // -----------------------------------------------------------------
            ST_LOAD:
            begin
                if (s_axis_tvalid)
                begin
                    /* 4 words: the 16-byte vertex {y,x} {joint,z}
                     * rgba {t,s} (geo_fetch drops the joint half) */
                    case (loadCnt)
                    3'd0: begin mx <= s_axis_tdata[15:0];
                                my <= s_axis_tdata[31:16]; end
                    3'd1: begin mz <= s_axis_tdata[15:0];   end
                    3'd2: begin mcol <= s_axis_tdata;       end
                    3'd3: begin ms <= s_axis_tdata[15:0];
                                mt <= s_axis_tdata[31:16]; end
                    default: ;
                    endcase

                    if (loadCnt == 3'd3)
                    begin
                        loadCnt <= 3'd0;
                        cnt     <= 6'd0;
                        ret     <= 6'd0;
                        state   <= ST_CONV;
                    end
                    else
                        loadCnt <= loadCnt + 3'd1;
                end
            end

            // -----------------------------------------------------------------
            // S3.12 to float: sign-extend, then convert with an exponent offset of -12.
            ST_CONV:
            begin
                i2fOffset <= -8'sd12;
                case (cnt)
                6'd0: i2fIn <= { {16{mx[15]}}, mx };
                6'd1: i2fIn <= { {16{my[15]}}, my };
                6'd2: i2fIn <= { {16{mz[15]}}, mz };
                default: ;
                endcase

                if (cnt < 6'd3) cnt <= cnt + 6'd1;

                // s product at cnt 1, t at cnt 2.
                uvP <= uvA * uvB;
                case (cnt)
                6'd0: begin uvA <= ms; uvB <= $signed(uvScaleR[15:0]);  end
                6'd1: begin uvA <= mt; uvB <= $signed(uvScaleR[31:16]); end
                default: ;
                endcase
                // Apply the exponent, one cycle later.
                case (ret)
                6'd2: uvPs <= uvP <<< uvShiftR[19:16];
                6'd3: begin sInt <= uvPs + $signed(uvOffSR);
                            uvPs <= uvP <<< uvShiftR[23:20]; end
                6'd4: tInt <= uvPs + $signed(uvOffTR);
                default: ;
                endcase

                if (ret >= PIPE)
                begin
                    case (ret - PIPE)
                    6'd0: fv[0] <= i2fOutR;
                    6'd1: fv[1] <= i2fOutR;
                    6'd2: fv[2] <= i2fOutR;
                    default: ;
                    endcase
                end
                ret <= ret + 6'd1;

                if (ret == PIPE + 6'd2)
                begin
                    fv[3] <= FLOAT_ONE;     // the implicit homogeneous 1
                    cnt   <= 6'd0;
                    ret   <= 6'd0;
                    state <= ST_MUL;
                end
            end

            // -----------------------------------------------------------------
            // 16 products M[r][c] * v[c], issued one per cycle.
            ST_MUL:
            begin
                if (cnt < 6'd16)
                begin
                    mulA <= cfg[mulIdx];
                    mulB <= fv[cnt[1:0]];
                    cnt  <= cnt + 6'd1;
                end

                // Texture coordinate conversions, while the converter is idle.
                case (cnt)
                6'd0: i2fIn     <= sInt;
                6'd1: i2fIn     <= tInt;
                6'd2: i2fOffset <= $signed(uvShiftR[7:0]);
                6'd3: i2fOffset <= $signed(uvShiftR[15:8]);
                default: ;
                endcase

                if (ret >= PIPE) prod[ret - PIPE] <= mulOut;
                ret <= ret + 6'd1;

                if (ret == PIPE + 6'd15)
                begin
                    cnt   <= 6'd0;
                    ret   <= 6'd0;
                    state <= ST_SUM1;
                end
            end

            // -----------------------------------------------------------------
            // Level 1: (p0 + p1) and (p2 + p3) for each row.
            ST_SUM1:
            begin
                if (cnt < 6'd8)
                begin
                    addA <= prod[s1a];
                    addB <= prod[s1b];
                    cnt  <= cnt + 6'd1;
                end

                if (ret >= PIPE) lvl1[ret - PIPE] <= addOut;
                ret <= ret + 6'd1;

                if (ret == PIPE + 6'd7)
                begin
                    cnt   <= 6'd0;
                    ret   <= 6'd0;
                    state <= ST_SUM2;
                end
            end

            // -----------------------------------------------------------------
            ST_SUM2:
            begin
                if (cnt < 6'd4)
                begin
                    addA <= lvl1[s2a];
                    addB <= lvl1[s2b];
                    cnt  <= cnt + 6'd1;
                end

                if (ret >= PIPE) clip[ret - PIPE] <= addOut;
                ret <= ret + 6'd1;

                if (ret == PIPE + 6'd3)
                begin
                    cnt   <= 6'd0;
                    ret   <= 6'd0;
                    state <= ST_RECIP;
                end
            end

            // -----------------------------------------------------------------
            // inv = 1 / clip.w:
            //   t0 = (RCP_MAGIC - w) >> 1,  s = t0 * t0,  then twice s = s * (2 - w * s)
            ST_RECIP:
            begin
                cnt <= cnt + 6'd1;
                /* DS: the four floor conversions on their own unit (issued at cnt 0..3, read at cnt 3..6), then the
                 * range checks / sums (cnt 7) and the outcodes (cnt 8) -- all long before R_DONE (43) */
                if (cnt < 6'd4) flIn <= clip[cnt[1:0]];
                if ((cnt >= FL_PIPE) && (cnt < FL_PIPE + 6'd4))
                begin
                    clipI[cnt[1:0] - FL_PIPE[1:0]] <= flOut;
                    clipOvf <= ((cnt == FL_PIPE) ? 1'b0 : clipOvf) | flOvf;
                end
                if (cnt == FL_PIPE + 6'd4)
                begin
                    fit25 <= fits(clipI[0], 24) && fits(clipI[1], 24) && fits(clipI[2], 24) && fits(clipI[3], 24);
                    fit30 <= fits(clipI[0], 29) && fits(clipI[1], 29) && fits(clipI[2], 29) && fits(clipI[3], 29);
                    dxp <= cx34 - cw34;  sxw <= cx34 + cw34;
                    dyp <= cy34 - cw34;  syw <= cy34 + cw34;
                    dzp <= cz34 - cw34;  szw <= cz34 + cw34;
                end
                if (cnt == FL_PIPE + 6'd5)
                    ocR <= { (szw <= -34'sd16), (dzp >= 34'sd16), (syw <= -34'sd16), (dyp >= 34'sd16),
                             (sxw <= -34'sd16), (dxp >= 34'sd16) };
                case (cnt)
                // Integer subtract, so no pipeline delay.
                6'd0:   inv  <= (RCP_MAGIC - clip[3]) >> 1;
                R_SEED: begin mulA <= inv;      mulB <= inv;     end  // s = t0*t0
                R_AS1:  begin inv  <= mulOut;                         // s
                              mulA <= clip[3];  mulB <= mulOut;  end  // a*s
                /* 2 - a*s: FloatAdd with the sign bit of a*s flipped. A float
                 * negate IS just the sign bit, so this costs no subtractor. */
                R_SUB1: begin addA <= FLOAT_TWO;
                              addB <= { ~mulOut[31], mulOut[30:0] };  end
                R_NEW1: begin mulA <= inv;      mulB <= addOut;  end  // s*(2-a*s)
                R_AS2:  begin inv  <= mulOut;
                              mulA <= clip[3];  mulB <= mulOut;  end
                R_SUB2: begin addA <= FLOAT_TWO;
                              addB <= { ~mulOut[31], mulOut[30:0] };  end
                R_NEW2: begin mulA <= inv;      mulB <= addOut;  end
                R_DONE: begin inv  <= mulOut;
                              cnt  <= 6'd0; ret <= 6'd0; state <= ST_NDC; end
                default: ;
                endcase
            end

            // -----------------------------------------------------------------
            // ndc = clip.xyz * inv. The driver also OVERWRITES w with inv.
            ST_NDC:
            begin
                if (cnt < 6'd3)
                begin
                    mulA <= clip[cnt[1:0]];
                    mulB <= inv;
                    cnt  <= cnt + 6'd1;
                end

                if (ret >= PIPE) ndc[ret - PIPE] <= mulOut;
                ret <= ret + 6'd1;

                if (ret == PIPE + 6'd2)
                begin
                    cnt   <= 6'd0;
                    ret   <= 6'd0;
                    state <= ST_VIEW;
                end
            end

            // -----------------------------------------------------------------
            // Viewport and quantisation, with x, y and z interleaved on the shared cores:
            //   x32 = (ndc.x + 1) * wHalf32 + vpX32
            //   y32 = (ndc.y + 1) * hHalf32 + vpY32
            //   z   = (dScale * ndc.z + dOffset) * ZTRIM
            //   cycle  adder            multiplier        convert / capture
            //   0      X1 = x + 1       Z1 = dScale * z
            //   1      Y1 = y + 1
            //   P      Z2 = Z1 + dOff   X2 = X1 * wHalf
            //   P+1                     Y2 = Y1 * hHalf
            //   2P     X3 = X2 + vpX    Z3 = Z2 * ZTRIM
            //   2P+1   Y3 = Y2 + vpY
            //   3P     XU = X3 + 0.5                      sx32 = X3, sz = Z3
            //   3P+1   XB = sx32 + 1                      sy32 = Y3
            //   3P+2   YU = sy32 + 0.5
            //   3P+3   YB = sy32 + 1
            //   4P..   convert x, then y
            // Quantised as trunc(v + 0.5), like the driver. The converter rounds, so negative values use v + 1.
            ST_VIEW:
            begin
                cnt <= cnt + 6'd1;
                case (cnt)
                V_X1: begin addA <= ndc[0]; addB <= FLOAT_ONE;
                            mulA <= cfg[VP_DSCALE]; mulB <= ndc[2]; end
                V_Y1: begin addA <= ndc[1]; addB <= FLOAT_ONE; end
                V_X2: begin mulA <= addOut; mulB <= cfg[VP_WHALF32];
                            addA <= mulOut; addB <= cfg[VP_DOFFSET]; end
                V_Y2: begin mulA <= addOut; mulB <= cfg[VP_HHALF32]; end
                V_X3: begin addA <= mulOut; addB <= cfg[VP_X32];
                            mulA <= addOut; mulB <= FLOAT_ZTRIM; end
                V_Y3: begin addA <= mulOut; addB <= cfg[VP_Y32]; end
                V_XU: begin sx32 <= addOut;
                            addA <= addOut; addB <= FLOAT_HALF; end    // u = v*32 + 0.5
                V_XB: begin sy32 <= addOut;
                            addA <= sx32;   addB <= FLOAT_ONE;  end    // always form v*32 + 1
                V_YU: begin addA <= sy32;   addB <= FLOAT_HALF; end
                V_YB: begin addA <= sy32;   addB <= FLOAT_ONE;  end
                V_NX:       negX  <= addOut[31];
                V_FX:       f2iIn <= negX ? addOut : sx32;
                V_NY:       negY  <= addOut[31];
                V_FY:       f2iIn <= negY ? addOut : sy32;
                V_QX: begin qx    <= f2iOut[15:0];
                            ovfX  <= f2iOvf; end
                V_QY: begin qy    <= f2iOut[15:0];
                            // clip[] is written only by MATMUL: still valid
                            ovfScr <= ovfX | f2iOvf;
                            cnt   <= 6'd0; state <= ST_EMIT; end
                default: ;
                endcase
            end

            // -----------------------------------------------------------------
            ST_EMIT:
            begin
                m_axis_tvalid <= 1'b1;
                /* the DS OUTPUT (header): screen, flags, clip x / y / z / w, colour, {t16, s16} */
                m_axis_tuser <= clipOvf;
                case (cnt)
                6'd0: m_axis_tdata <= { qy, qx };
                6'd1: m_axis_tdata <= dsFlags;
                6'd2: m_axis_tdata <= clipI[0];
                6'd3: m_axis_tdata <= clipI[1];
                6'd4: m_axis_tdata <= clipI[2];
                6'd5: m_axis_tdata <= clipI[3];
                6'd6: m_axis_tdata <= mcol;
                default: m_axis_tdata <= { tInt[27:12], sInt[27:12] };
                endcase

                m_axis_tlast <= (cnt == EMIT_LAST);

                if (cnt == EMIT_LAST)
                begin
                    cnt          <= 6'd0;
                    state        <= ST_LOAD;
                    dbg_vertices <= dbg_vertices + 16'd1;
                end
                else
                    cnt <= cnt + 6'd1;
            end

            default: state <= ST_LOAD;
            endcase
        end
    end
endmodule
