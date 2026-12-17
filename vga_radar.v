// =============================================================================
// vga_radar.v  --  VGA video generator for the radar screen
// -----------------------------------------------------------------------------
// Produces 640x480 @ 60 Hz video (800x525 total timing, 25.125 MHz pixel
// clock) with 1-bit-per-channel colour (8 colours) and draws:
//   * the radar picture from the framebuffer (192x96 cells, each shown as a
//     3x3 pixel block = 576x288 pixels, brightness shown by dithering),
//   * a green grid on top: range rings at 50/100/150/200 cm, a baseline and
//     spokes every 30/45/60/90 degrees,
//   * HUD text: "RNG nnn CM" (top left), "ANG nnn" (top right) and a status
//     label SCAN / PAUSED / CARD (bottom centre).
//
// Everything is computed with counters, shifts and adds (no multipliers or
// dividers) and the pixel path is a 4-stage pipeline so it meets 25 MHz timing.
//
// Ports:
//   clk       : pixel clock (25.125 MHz)
//   fb_raddr  : framebuffer read address for the pixel being prepared
//   fb_rdata  : framebuffer data (2-bit brightness) returned one clock later
//   rng_bcd   : range in cm as 3 BCD digits;  rng_valid: 0 shows "---"
//   ang_bcd   : servo angle as 3 BCD digits
//   status    : 0 = SCAN, 1 = PAUSED, 2 = CARD (waiting for a card tap)
//   r, g, b   : 1-bit colour outputs;  hs, vs: sync pulses (active low)
// =============================================================================
module vga_radar (
    input clk,
    output [14:0] fb_raddr, input [1:0] fb_rdata,
    input [11:0] rng_bcd, input rng_valid, input [11:0] ang_bcd, input [1:0] status,
    output reg r = 0, output reg g = 0, output reg b = 0,
    output reg hs = 1, output reg vs = 1
);
    // Top-left pixel of the radar picture on the 640x480 screen
    // (576x288 picture -> 32 px side margins, 112 px above it)
    localparam X0 = 32, Y0 = 112;

    // ---------- timing generator ----------
    // hc/vc = current pixel column/row. hn/vn = the values they take on the
    // NEXT clock; most logic below is keyed to hn/vn so that the derived
    // registers line up exactly with hc/vc.

    reg [9:0] hc = 0, vc = 0;
    wire [9:0] hn = (hc == 799) ? 10'd0 : hc + 10'd1;
    wire [9:0] vn = (hc == 799) ? ((vc == 524) ? 10'd0 : vc + 10'd1) : vc;
    always @(posedge clk) begin hc <= hn; vc <= vn; end
    wire active = (hc < 640) && (vc < 480);                 // visible area
    // Sync pulses (negative polarity): HS at columns 656..751, VS at lines 490..491
    wire hsync = ~((hc >= 656) && (hc < 752));
    wire vsync = ~((vc >= 490) && (vc < 492));

    // ---------- framebuffer addressing ----------
    // Walks the 192x96 cell grid in step with the beam. Each cell is 3x3
    // pixels, so sx/sy count 0..2 inside a cell and cx/cy advance after that.
    //   in_x/in_y : beam is inside the picture;  cx/cy : current cell
    //   row_base  : address of the first cell of the current cell row (cy*192)
    reg in_x = 0, in_y = 0; reg [1:0] sx = 0, sy = 0; reg [7:0] cx = 0; reg [6:0] cy = 0;
    reg [14:0] row_base = 0;
    always @(posedge clk) begin
        if (hn == X0) begin in_x <= 1; sx <= 0; cx <= 0; end
        else if (hn == X0 + 576) in_x <= 0;
        else if (in_x) begin
            if (sx == 2) begin sx <= 0; cx <= cx + 1; end else sx <= sx + 1;
        end
        if (hn == 0) begin
            if (vn == Y0) begin in_y <= 1; sy <= 0; cy <= 0; row_base <= 0; end
            else if (vn == Y0 + 288) in_y <= 0;
            else if (in_y) begin
                if (sy == 2) begin sy <= 0; cy <= cy + 1; row_base <= row_base + 15'd192; end
                else sy <= sy + 1;
            end
        end
    end
    wire in_cells = in_x & in_y;
    // RAM address of the current cell (the RAM answers one clock later)
    assign fb_raddr = row_base + {7'd0, cx};

    // ---------- distance from the radar origin (for rings and spokes) ----------
    // dx, dy = pixel offset from the origin (screen x=321, y=399; dy positive
    // = up). dxsq, dysq = their squares. Squares are updated incrementally
    // instead of multiplying:  (n+1)^2 = n^2 + 2n + 1  and  (n-1)^2 = n^2 - 2n + 1.
    // dx restarts at -321 on each line, dy decreases by 1 each line.
    reg signed [10:0] dx = 0, dy = 0;
    reg [19:0] dxsq = 0, dysq = 0;
    wire signed [20:0] dx2 = {{9{dx[10]}}, dx, 1'b0};
    wire signed [20:0] dy2 = {{9{dy[10]}}, dy, 1'b0};
    always @(posedge clk) begin
        if (hn == 0) begin
            dx <= -11'sd321; dxsq <= 20'd103041;
            if (vn == 0) begin dy <= 11'sd399; dysq <= 20'd159201; end
            else begin dy <= dy - 11'sd1; dysq <= dysq - dy2[19:0] + 20'd1; end
        end else begin
            dx <= dx + 11'sd1; dxsq <= dxsq + dx2[19:0] + 20'd1;
        end
    end


    // ---------- text region flags ----------
    wire [9:0] x = hc, y = vc;
    // region flags are tracked incrementally (set/clear on equality) to keep paths short
    reg h1 = 0, h2 = 0, h3 = 0, v12 = 0, v3 = 0;
    always @(posedge clk) begin
        if (hn == 32)  h1 <= 1; else if (hn == 192) h1 <= 0;
        if (hn == 496) h2 <= 1; else if (hn == 608) h2 <= 0;
        if (hn == 272) h3 <= 1; else if (hn == 368) h3 <= 0;
        if (hn == 0) begin
            if (vn == 24)  v12 <= 1; else if (vn == 44)  v12 <= 0;
            if (vn == 432) v3  <= 1; else if (vn == 452) v3  <= 0;
        end
    end
    // Three text boxes (all 20 px tall, characters 16 px apart):
    //   l1 = range readout (x 32..191, y 24..43)   l2 = angle readout (x 496..607, same rows)
    //   l3 = status label  (x 272..367, y 432..451)
    wire in_l1 = v12 & h1;
    wire in_l2 = v12 & h2;
    wire in_l3 = v3 & h3;
    // xi = character column (16 px wide); i1/i2/i3 = character index inside each box.
    // Rows are 4 px high (y/4); row12/row3 = glyph row 0..4 inside the box.
    wire [5:0] xi = x[9:4];
    wire [5:0] i1 = xi - 6'd2, i2 = xi - 6'd31, i3 = xi - 6'd17;
    wire [7:0] row12_f = y[9:2] - 8'd6;
    wire [2:0] row12 = row12_f[2:0];
    wire [7:0] row3_f = y[9:2] - 8'd108;
    wire [2:0] row3 = row3_f[2:0];
    // Character codes: 0-9 digits, 10.. letters (cA..cU), 21 = '-', 22 = space
    localparam SP = 5'd22, DASH = 5'd21;
    localparam cA = 5'd10, cC = 5'd11, cD = 5'd12, cE = 5'd13, cG = 5'd14, cM = 5'd15,
               cN = 5'd16, cP = 5'd17, cR = 5'd18, cS = 5'd19, cU = 5'd20;
    // Character selection: which character, which glyph row and what colour
    // (3'b{R,G,B}: 011 cyan, 010 green, 110 yellow, 101 magenta) belong to the
    // current pixel. Default is a blank space.
    reg [4:0] chr; reg [2:0] row; reg [2:0] tcol;
    always @* begin
        chr = SP; row = row12; tcol = 3'b010;
        if (in_l1) begin
            tcol = 3'b011;               // cyan: "RNG ddd CM"; shows --- when no valid reading
            case (i1[3:0])
            0: chr = cR; 1: chr = cN; 2: chr = cG;
            4: chr = rng_valid ? {1'b0, rng_bcd[11:8]} : DASH;
            5: chr = rng_valid ? {1'b0, rng_bcd[7:4]}  : DASH;
            6: chr = rng_valid ? {1'b0, rng_bcd[3:0]}  : DASH;
            8: chr = cC; 9: chr = cM;
            default: chr = SP;
            endcase
        end else if (in_l2) begin       // "ANG ddd"
            tcol = 3'b010;
            case (i2[3:0])
            0: chr = cA; 1: chr = cN; 2: chr = cG;
            4: chr = {1'b0, ang_bcd[11:8]}; 5: chr = {1'b0, ang_bcd[7:4]}; 6: chr = {1'b0, ang_bcd[3:0]};
            default: chr = SP;
            endcase
        end else if (in_l3) begin       // status label; colour: yellow = PAUSED, magenta = CARD, green = SCAN
            row = row3;
            tcol = (status == 2'd1) ? 3'b110 : (status == 2'd2) ? 3'b101 : 3'b010;
            case (status)
            2'd1: case (i3[2:0]) 0: chr = cP; 1: chr = cA; 2: chr = cU; 3: chr = cS; 4: chr = cE; 5: chr = cD; default: chr = SP; endcase
            2'd2: case (i3[2:0]) 1: chr = cC; 2: chr = cA; 3: chr = cR; 4: chr = cD; default: chr = SP; endcase
            default: case (i3[2:0]) 1: chr = cS; 2: chr = cC; 3: chr = cA; 4: chr = cN; default: chr = SP; endcase
            endcase
        end
    end

    // 3x5 pixel font: 15 bits = 5 rows of 3 bits (top row first, MSB = left).
    function [14:0] glyph(input [4:0] c);
        case (c)
        5'd0: glyph = 15'b111_101_101_101_111;  5'd1: glyph = 15'b010_110_010_010_111;
        5'd2: glyph = 15'b111_001_111_100_111;  5'd3: glyph = 15'b111_001_111_001_111;
        5'd4: glyph = 15'b101_101_111_001_001;  5'd5: glyph = 15'b111_100_111_001_111;
        5'd6: glyph = 15'b111_100_111_101_111;  5'd7: glyph = 15'b111_001_001_001_001;
        5'd8: glyph = 15'b111_101_111_101_111;  5'd9: glyph = 15'b111_101_111_001_111;
        5'd10: glyph = 15'b010_101_111_101_101; // A
        5'd11: glyph = 15'b011_100_100_100_011; // C
        5'd12: glyph = 15'b110_101_101_101_110; // D
        5'd13: glyph = 15'b111_100_110_100_111; // E
        5'd14: glyph = 15'b011_100_101_101_011; // G
        5'd15: glyph = 15'b101_111_111_101_101; // M
        5'd16: glyph = 15'b110_101_101_101_101; // N
        5'd17: glyph = 15'b111_101_111_100_100; // P
        5'd18: glyph = 15'b110_101_110_101_101; // R
        5'd19: glyph = 15'b011_100_010_001_110; // S
        5'd20: glyph = 15'b101_101_101_101_111; // U
        5'd21: glyph = 15'b000_000_111_000_000; // -
        default: glyph = 15'd0;
        endcase
    endfunction
    // Pick the 3-bit row of the glyph for this pixel's row (chr_1/row_1 are the
    // pipeline-1 registered copies of chr/row).
    wire [14:0] gl = glyph(chr_1);
    reg [2:0] grow;
    always @* case (row_1)
        3'd0: grow = gl[14:12]; 3'd1: grow = gl[11:9]; 3'd2: grow = gl[8:6];
        3'd3: grow = gl[5:3];   3'd4: grow = gl[2:0];  default: grow = 3'd0;
    endcase
    wire text_en0 = in_l1 | in_l2 | in_l3;       // pixel lies in some text box

    // ---------- pixel pipeline registers (suffix = stage number) ----------
    // Stage 1: register inputs and the squared distance
    // Stage 2: compute ring and 30/60-degree spoke tests, look up glyph bit row
    // Stage 3: combine into the grid decision
    // Stage 4: final colour decision, registered into r/g/b/hs/vs

    reg [19:0] d2_1 = 0; reg [9:0] adx_1 = 0; reg signed [10:0] dy_1 = 0;
    reg [1:0] lvl_1 = 0;  // from RAM (registered inside RAM)
    reg [4:0] chr_1 = 0; reg [2:0] row_1 = 0; reg [2:0] glyph_2 = 0; reg [1:0] tcs_2 = 0; reg ten_2 = 0; reg [1:0] tcs_1 = 0; reg ten_1 = 0; reg [2:0] tcol_1 = 0;
    // side_N carries the signals that just need to be delayed to stay aligned:
    reg [7:0] side_1 = 0;   // {in_cells, sx, sy, active, hsync, vsync}  (see below)
    reg mask_1 = 0;
    // stage 2
    reg ring_2 = 0; reg signed [19:0] p30_2 = 0, p60_2 = 0; reg [9:0] adx_2 = 0; reg signed [10:0] dy_2 = 0;
    reg [19:0] d2_2 = 0; reg [2:0] tcol_2 = 0; reg [1:0] lvl_2 = 0;
    reg [7:0] side_2 = 0; reg mask_2 = 0;
    // stage 3
    reg grid_3 = 0; reg [2:0] tcol_3 = 0; reg [1:0] lvl_3 = 0; reg [7:0] side_3 = 0; reg mask_3 = 0;
    reg text_4 = 0; reg grid_4 = 0; reg [2:0] tcol_4 = 0; reg [1:0] lvl_4 = 0; reg [7:0] side_4 = 0; reg mask_4 = 0;
    reg [2:0] tcol_2b = 0; reg [2:0] tcol_1b = 0;

    // |dx| (absolute value): the grid is left/right symmetric about the origin
    wire [9:0] adx0 = dx[10] ? (~dx[9:0] + 10'd1) : dx[9:0];
    always @(posedge clk) begin
        // stage 1
        d2_1 <= dxsq + dysq; adx_1 <= adx0; dy_1 <= dy;
        lvl_1 <= fb_rdata;
        chr_1 <= chr; row_1 <= row; tcs_1 <= x[3:2]; ten_1 <= text_en0; tcol_1 <= tcol;
        side_1 <= {in_cells, sx, sy, active, hsync, vsync};
        mask_1 <= x[0] ^ y[1];
        // stage 2
        d2_2 <= d2_1; adx_2 <= adx_1; dy_2 <= dy_1; side_2 <= side_1; mask_2 <= mask_1;
        lvl_2 <= lvl_1; tcol_2 <= tcol_1;
        // Range rings: upper half only (dy >= 0). d^2 is tested against a narrow
        // band around r^2 for r = 72, 144, 216, 288 px (= 50, 100, 150, 200 cm).
        ring_2 <= (dy_1 >= 0) && (
            (d2_1 >= 20'd5112  && d2_1 <= 20'd5256)  ||   
            (d2_1 >= 20'd20592 && d2_1 <= 20'd20880) ||   
            (d2_1 >= 20'd46440 && d2_1 <= 20'd46872) ||   
            (d2_1 >= 20'd82656 && d2_1 <= 20'd83232));    
        // Spoke tests without multipliers (111/64 = tan 60 deg, 64/111 = tan 30 deg):
        //   p30 = dy*111 - adx*64 ~ 0  on the 30-degree lines
        //   p60 = dy*64 - adx*111 ~ 0  on the 60-degree lines
        p30_2 <= ({{9{dy_1[10]}}, dy_1} <<< 7) - ({{9{dy_1[10]}}, dy_1} <<< 4) - {{9{dy_1[10]}}, dy_1}
                 - ({10'd0, adx_1} <<< 6);
        p60_2 <= ({{9{dy_1[10]}}, dy_1} <<< 6)
                 - (({10'd0, adx_1} <<< 7) - ({10'd0, adx_1} <<< 4) - {10'd0, adx_1});
        glyph_2 <= grow; tcs_2 <= tcs_1; ten_2 <= ten_1;
        // stage 3
        side_3 <= side_2; mask_3 <= mask_2; lvl_3 <= lvl_2; tcol_3 <= tcol_2;
        text_4 <= ten_2 && (tcs_2 != 2'd3) && glyph_2[2 - tcs_2];
        side_4 <= side_3; mask_4 <= mask_3; lvl_4 <= lvl_3; tcol_4 <= tcol_3; grid_4 <= grid_3;
        // Grid = anything inside the outer ring that is a ring, the baseline
        // (dy==0), the vertical (adx==0), a 45-degree line (adx==dy) or a 30/60-degree line.
        grid_3 <= (d2_2 <= 20'd83232) && (
            ring_2 ||
            (dy_2 == 0) ||
            (dy_2 > 0 && (adx_2 == 0 || {1'b0, adx_2} == dy_2[10:0] ||
                          (p30_2 >= -20'sd64 && p30_2 <= 20'sd64) ||
                          (p60_2 >= -20'sd64 && p60_2 <= 20'sd64))));
    end

    // ---------- final colour decision ----------
    // Unpack the delayed side signals.
    wire s_in = side_4[7]; wire [1:0] s_sx = side_4[6:5]; wire [1:0] s_sy = side_4[4:3];
    wire s_act = side_4[2]; wire s_hs = side_4[1]; wire s_vs = side_4[0];
    // 3x3 ordered-dither threshold for the position inside a cell (0..8, 15 = unused).
    // Lower brightness lights fewer of the 9 pixels, giving shades from 1 bit/channel.
    reg [3:0] th;
    always @* case ({s_sy, s_sx})
        4'b0000: th = 0; 4'b0001: th = 5; 4'b0010: th = 2;
        4'b0100: th = 7; 4'b0101: th = 3; 4'b0110: th = 8;
        4'b1000: th = 4; 4'b1001: th = 1; 4'b1010: th = 6;
        default: th = 15;
    endcase
    // brightness 3 = all pixels, 2 = 6 of 9, 1 = 3 of 9, 0 = none
    wire dith = (lvl_4 == 2'd3) ? 1'b1 : (lvl_4 == 2'd2) ? (th < 6) : (lvl_4 == 2'd1) ? (th < 3) : 1'b0;
    wire phos = s_in && dith;
    // Output register. Priority: outside visible area -> black, text, radar
    // pixel (white for newest echoes, green for the rest), dotted grid, black.
    always @(posedge clk) begin
        hs <= s_hs; vs <= s_vs;
        if (!s_act)       {r, g, b} <= 3'b000;
        else if (text_4)  {r, g, b} <= tcol_4;
        else if (phos)    {r, g, b} <= (lvl_4 == 2'd3) ? 3'b111 : 3'b010;
        else if (grid_4 && mask_4) {r, g, b} <= 3'b010;
        else              {r, g, b} <= 3'b000;
    end
endmodule
