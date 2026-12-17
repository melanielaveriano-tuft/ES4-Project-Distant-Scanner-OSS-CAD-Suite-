// =============================================================================
// fb_engine.v  --  radar framebuffer RAM + drawing engine
// -----------------------------------------------------------------------------
// Radar framebuffer: 192 x 96 cells, 2 bits (phosphor brightness 0..3) each.
// Two identical RAM copies are written together: one is read by this engine
// (read-modify-write), the other by the VGA scan-out.
//
// Brightness levels:  0 = off, 1 = dim (sweep line, or an echo that has
//                     almost faded), 2 = fading echo, 3 = freshly detected
//                     obstacle (bright). Decay steps 3 -> 2 -> 1 -> 0.
// Cell address = y * 192 + x (row-major), 0 <= x < 192, 0 <= y < 96.
// The radar origin (the sensor) is at the bottom centre of the buffer.
// =============================================================================

// -----------------------------------------------------------------------------
// fb_ram: simple dual-port RAM (one write port, one read port, one clock).
//   clk          : clock for both ports
//   we/waddr/wdata : write enable, address and 2-bit data
//   raddr/rdata  : read address and data (rdata is registered: the value for
//                  `raddr` appears ONE clock later)
// Maps onto the iCE40 block RAM. In simulation it is cleared at time 0.
// -----------------------------------------------------------------------------
module fb_ram #(parameter DEPTH = 18432) (   // 192 * 96 cells
    input clk, input we, input [14:0] waddr, input [1:0] wdata,
    input [14:0] raddr, output reg [1:0] rdata
);
    reg [1:0] mem [0:DEPTH-1];
`ifdef SIM
    integer i;
    initial for (i = 0; i < DEPTH; i = i + 1) mem[i] = 2'd0;
`endif
    always @(posedge clk) begin
        if (we) mem[waddr] <= wdata;
        rdata <= mem[raddr];
    end
endmodule

// -----------------------------------------------------------------------------
// fb_engine: owns all writes to the framebuffer. Three jobs, in priority order:
//   1. CLEAR : wipe every cell to 0 (at power-up and on the clear button)
//   2. RAY   : draw the two rays of a measurement (sweep line + obstacle blob)
//   3. DECAY : dim every cell by one level (phosphor fade)
//   Jobs arrive as one-clock requests and are latched into *_pend flags.
//
// Ports:
//   clk         : system clock
//   clear_req   : request a full clear
//   decay_tick  : request one fade step over the whole screen
//   ray_req     : request drawing of rays th0 and th1 (latched when accepted)
//   th0, th1    : ray angles in degrees (0..180); 0 = right, 90 = up, 180 = left
//   n_hit       : obstacle distance in cells along the ray
//   hit         : 1 = also draw a 3x3 obstacle blob at n_hit
//   ray_ready   : high when a new ray_req will be accepted
//   we/waddr/wdata : write port driving BOTH fb_ram copies
//   raddr/rdata : read port of the engine's own RAM copy (1-clock latency)
//
// How a ray is drawn: starting at the origin we walk RMAX (=96) unit steps
// along the ray direction. The step vector (cos, sin) comes from trig_rom in
// Q10 fixed point (1024 = 1.0), so X and Y are kept as cell*1024 and the
// top bits [17:10] are the cell coordinate. Each visited cell is raised to
// brightness 1; at step n_hit, if `hit`, a 3x3 block of brightness 3 is drawn.
// -----------------------------------------------------------------------------
module fb_engine #(parameter DEPTH = 18432) (
    input clk,
    input clear_req, input decay_tick,
    input ray_req, input [7:0] th0, input [7:0] th1,
    input [6:0] n_hit, input hit,
    output ray_ready,
    output reg we = 1'b0, output reg [14:0] waddr = 0, output reg [1:0] wdata = 0,
    output reg [14:0] raddr = 0, input [1:0] rdata
);
    localparam RMAX = 96;               // ray length in cells (= radar radius)
    localparam [17:0] X0 = 18'd98816;   // 96.5 cells * 1024 (origin x: centre of 192 columns)
    localparam [17:0] Y0 = 18'd98304;   // 96.0 cells * 1024 (origin y: bottom edge)

    // Latched requests. The buffer is cleared once at power-up (clr_pend = 1).
    reg clr_pend = 1'b1, dec_pend = 1'b0, ray_pend = 1'b0;
    reg [7:0] r_th0 = 0, r_th1 = 0; reg [6:0] r_n = 0; reg r_hit = 0;   // copy of the ray request
    assign ray_ready = !ray_pend;

    // --- read-modify-write unit ---
    // Changes one cell based on its old value. Sequence (rm state):
    //   0: idle / present the read address   1: wait for RAM read latency
    //   2: compute new value and write it     3: recovery cycle, back to 0
    // rm_mode 1 = "plot": keep the brighter of old and new (max)
    // rm_mode 0 = "decay": subtract 1, stopping at 0
    reg [1:0] rm = 0; reg rm_start = 0; reg [14:0] rm_addr = 0; reg rm_mode = 0; reg [1:0] rm_val = 0;
    wire rm_busy = (rm != 0) || rm_start;

    // --- plot unit (bounds check + address) ---
    // Accepts a signed (x,y) so rays that leave the screen are simply ignored,
    // converts (x,y) into a RAM address and hands it to the RMW unit.
    reg [1:0] pl = 0; reg pl_go = 0;
    reg signed [9:0] pl_x = 0, pl_y = 0; reg [1:0] pl_val = 0;
    wire pl_busy = pl_go || (pl != 0);

    // --- ray state ---
    // Main FSM states:
    //   M_CLR   : write 0 to all cells            M_IDLE  : pick the next job
    //   M_DEC   : decay all cells                 M_RINIT : select ray th0 or th1
    //   M_RLUT  : load cos/sin, reset to origin   M_RSTEP : advance one cell along the ray
    //   M_RCELL : plot the sweep-line cell        M_RWAIT : wait for plot; start blob if at the hit
    //   M_BENT  : plot one cell of the 3x3 blob   M_BWAIT : wait, step to next blob cell
    //   M_RNEXT : second ray, or finish the job
    localparam M_CLR = 0, M_IDLE = 1, M_DEC = 2, M_RINIT = 3, M_RLUT = 4, M_RSTEP = 5,
               M_RCELL = 6, M_RWAIT = 7, M_BENT = 8, M_BWAIT = 9, M_RNEXT = 10;
    reg [3:0] ms = M_CLR;
    reg [14:0] cnt = 0;        // address counter for clear / decay
    reg ray_idx = 0;           // 0 = drawing th0, 1 = drawing th1
    reg [7:0] th_cur = 0;      // angle currently looked up in the trig ROM
    wire [11:0] rom_c; wire [10:0] rom_s;
    trig_rom rom (.th(th_cur), .c(rom_c), .s(rom_s));
    reg signed [11:0] ray_c = 0; reg [10:0] ray_s = 0;   // step vector (cos signed, sin >= 0), Q10
    reg [17:0] X = 0, Y = 0;                              // current position, cells * 1024
    reg [7:0] k = 0;                                      // step number along the ray (0..RMAX)
    reg [7:0] hit_x = 0; reg [6:0] hit_y = 0;             // cell of the most recent step (hit location)
    reg [1:0] bxo = 0, byo = 0;                           // blob cell offsets (0..2 each)
    wire [7:0] cur_x = X[17:10];                          // current cell column
    wire [6:0] cur_y = (Y[17:10] > 8'd95) ? 7'd95 : Y[16:10];  // current cell row, clamped to the buffer
    wire signed [9:0] hx = {2'b00, hit_x};
    wire signed [9:0] hy = {3'b000, hit_y};
    wire signed [9:0] bx_s = {8'b0, bxo};
    wire signed [9:0] by_s = {8'b0, byo};
    wire [6:0] py7 = pl_y[6:0];

    always @(posedge clk) begin
        we <= 1'b0; rm_start <= 1'b0; pl_go <= 1'b0;   // default: no write, no new requests

        // read-modify-write
        case (rm)
        0: if (rm_start) begin raddr <= rm_addr; rm <= 1; end
        1: rm <= 2;
        2: begin
            waddr <= rm_addr;
            if (rm_mode) wdata <= (rdata > rm_val) ? rdata : rm_val;   // max()
            else         wdata <= (rdata == 2'd0) ? 2'd0 : rdata - 2'd1; // decay
            we <= 1'b1; rm <= 3;
        end
        3: rm <= 0;
        endcase

        // plot
        case (pl)
        0: if (pl_go) pl <= 1;
        1: begin
            // Inside the 192x96 buffer? Then address = y*192 + x  (y*128 + y*64 + x)
            // and start a "max" write of pl_val. Otherwise drop the pixel.
            if (pl_x >= 0 && pl_x < 192 && pl_y >= 0 && pl_y < 96) begin
                rm_addr <= {1'b0, py7, 7'b0} + {2'b0, py7, 6'b0} + {7'b0, pl_x[7:0]};
                rm_mode <= 1'b1; rm_val <= pl_val; rm_start <= 1'b1; pl <= 2;
            end else pl <= 0;
        end
        2: if (!rm_busy) pl <= 0;
        endcase

        // main FSM
        case (ms)
        // Power-up / button clear: write 0 to every address in turn.
        M_CLR: begin
            we <= 1'b1; waddr <= cnt; wdata <= 2'd0; cnt <= cnt + 1;
            if (cnt == DEPTH - 1) ms <= M_IDLE;
        end
        // Choose the next job: clear first, then rays, then decay.
        M_IDLE: begin
            cnt <= 0;
            if (clr_pend)      begin clr_pend <= 1'b0; ms <= M_CLR; end
            else if (ray_pend) begin ray_idx <= 1'b0; ms <= M_RINIT; end
            else if (dec_pend) begin dec_pend <= 1'b0; ms <= M_DEC; end
        end
        // Decay: run every address through the RMW unit in "decay" mode.
        M_DEC: if (!rm_busy) begin
            if (cnt == DEPTH) ms <= M_IDLE;
            else begin rm_addr <= cnt; rm_mode <= 1'b0; rm_start <= 1'b1; cnt <= cnt + 1; end
        end
        // Select which of the two angles to draw, present it to the trig ROM.
        M_RINIT: begin th_cur <= ray_idx ? r_th1 : r_th0; ms <= M_RLUT; end
        // Latch cos/sin for this angle and reset the walker to the origin.
        M_RLUT: begin ray_c <= rom_c; ray_s <= rom_s; X <= X0; Y <= Y0; k <= 0; ms <= M_RSTEP; end
        // Step one cell along the ray (x += cos, y -= sin since y grows downward).
        M_RSTEP: begin
            if (k == RMAX) ms <= M_RNEXT;
            else begin
                X <= X + {{6{ray_c[11]}}, ray_c};
                Y <= Y - {7'd0, ray_s};
                k <= k + 1; ms <= M_RCELL;
            end
        end
        // Plot the sweep line (brightness 1) and remember this cell as the potential hit.
        M_RCELL: begin
            pl_x <= {2'b00, cur_x}; pl_y <= {3'b000, cur_y}; pl_val <= 2'd1; pl_go <= 1'b1;
            hit_x <= cur_x; hit_y <= cur_y; ms <= M_RWAIT;
        end
        // After the plot finishes: at the hit distance start the blob, else keep walking.
        M_RWAIT: if (!pl_busy) begin
            if (r_hit && k == {1'b0, r_n}) begin bxo <= 0; byo <= 0; ms <= M_BENT; end
            else ms <= M_RSTEP;
        end
        // Obstacle blob: 3x3 cells centred on the hit cell, brightness 3.
        M_BENT: begin
            pl_x <= hx + bx_s - 10'sd1; pl_y <= hy + by_s - 10'sd1; pl_val <= 2'd3;
            pl_go <= 1'b1; ms <= M_BWAIT;
        end
        M_BWAIT: if (!pl_busy) begin
            if (bxo == 2 && byo == 2) ms <= M_RSTEP;     // all 9 cells done
            else begin
                if (bxo == 2) begin bxo <= 0; byo <= byo + 1; end else bxo <= bxo + 1;
                ms <= M_BENT;
            end
        end
        // Finished one ray: do the second one (th1), or finish the request.
        M_RNEXT: begin
            if (!ray_idx) begin ray_idx <= 1'b1; ms <= M_RINIT; end
            else begin ray_pend <= 1'b0; ms <= M_IDLE; end
        end
        default: ms <= M_IDLE;
        endcase

        // request latches (set wins over FSM clear)
        // These sit last so a new request arriving while the FSM clears the
        // same flag is not lost.
        if (clear_req) clr_pend <= 1'b1;
        if (decay_tick) dec_pend <= 1'b1;
        if (ray_req && !ray_pend) begin
            ray_pend <= 1'b1; r_th0 <= th0; r_th1 <= th1; r_n <= n_hit; r_hit <= hit;
        end
    end
endmodule
