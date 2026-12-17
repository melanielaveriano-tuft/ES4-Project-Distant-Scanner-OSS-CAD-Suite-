// =============================================================================
// scan_ctrl.v  --  sweep sequencer / measurement-to-ray converter
// -----------------------------------------------------------------------------
// Runs the repeating scan cycle and hands finished measurements to the
// framebuffer engine. One "step" (STEP_US long) looks like this:
//
//   t=0        servo has just been moved to a new angle
//   t=SETTLE   servo has settled -> pulse `start_meas` (HC-SR04 fires)
//   ...        hcsr04 answers with `meas_done` -> a ray is queued for drawing
//   t=STEP_US  move to the next angle (2 degrees further) and restart
//
// The angle sweeps 0 -> 180 -> 0 -> ... forever while `run` is high.
//
// Parameters:
//   STEP_US   : time spent at each angle (us)
//   SETTLE_US : delay after the move before measuring (servo settle time, us)
//   ANG_STEP  : degrees moved per step
//   FLIP      : 1 = mirror the displayed angle (180 - angle)
//
// Ports:
//   clk, us_tick, run : clock, 1 us enable, and "sweep enabled" (armed & !paused)
//   angle             : current servo angle in degrees (to servo + HUD)
//   start_meas        : one-clock pulse telling hcsr04 to measure
//   meas_done/valid/cm: result handshake from hcsr04
//   ray_req           : one-clock request to fb_engine to draw a ray pair
//   th0, th1          : the two ray angles to draw (th0 = in-between, th1 = current)
//   n_hit             : distance to the obstacle, in framebuffer cells
//   hit               : 1 = draw an obstacle blob at n_hit, 0 = nothing detected
//   ray_ready         : fb_engine can accept a new ray request
//   last_cm/last_valid: most recent range reading (for the on-screen HUD)
// =============================================================================
module scan_ctrl #(
    parameter STEP_US   = 60000,   // time per angle step
    parameter SETTLE_US = 30000,   // servo settle time before measuring
    parameter ANG_STEP  = 2,       // degrees per step
    parameter FLIP      = 0        // mirror display left/right
) (
    input clk, input us_tick, input run,
    output reg [7:0] angle = 8'd0,
    output reg start_meas = 1'b0,
    input meas_done, input meas_valid, input [8:0] meas_cm,
    output reg ray_req = 1'b0,
    output reg [7:0] th0 = 0, output reg [7:0] th1 = 0,
    output reg [6:0] n_hit = 0, output reg hit = 0,
    input ray_ready,
    output reg [8:0] last_cm = 0, output reg last_valid = 1'b0
);
    reg [16:0] t_us = 0;          // microseconds elapsed within the current step
    reg dir_down = 1'b0;          // sweep direction: 0 = angle increasing, 1 = decreasing
    reg [1:0] dp = 0;             // ray-dispatch state: 0 idle, 1 prepare outputs, 2 wait+send
    reg draw_ok = 1'b0;           // remembers whether `run` was set when the measurement finished
    reg [15:0] prod = 0;          // distance in cm * 123 (fixed point, see below)

    // Angle shown on screen (optionally mirrored).
    function [7:0] disp(input [7:0] a); disp = FLIP ? (8'd180 - a) : a; endfunction
    // Angle one degree "behind" the current one. Servo steps are 2 degrees, so
    // drawing a second ray here fills the gap and avoids a gappy fan pattern.
    wire [7:0] mid_a = dir_down ? ((angle == 8'd180) ? angle : angle + 8'd1)
                                : ((angle == 8'd0)   ? angle : angle - 8'd1);

    always @(posedge clk) begin
        start_meas <= 1'b0; ray_req <= 1'b0;     // both are one-clock pulses

        // ---- step timer and sweep logic ----
        if (us_tick) begin
            t_us <= t_us + 1;
            if (t_us == SETTLE_US) start_meas <= 1'b1;   // servo settled -> measure
            if (t_us == STEP_US - 1) begin                // end of step
                t_us <= 0;
                if (run) begin                            // only move while running
                    if (!dir_down) begin                  // sweeping up
                        if (angle + ANG_STEP >= 180) begin angle <= 8'd180; dir_down <= 1'b1; end
                        else angle <= angle + ANG_STEP;
                    end else begin                        // sweeping down
                        if (angle <= ANG_STEP) begin angle <= 8'd0; dir_down <= 1'b0; end
                        else angle <= angle - ANG_STEP;
                    end
                end
            end
        end

        // ---- a measurement just finished: remember it and start the dispatch ----
        if (meas_done) begin
            last_valid <= meas_valid; last_cm <= meas_cm;
            // cells = cm * 123 / 256 (~0.48 cell/cm), so the 96-cell radar
            // radius equals 200 cm. prod[15:8] is the result (divide by 256).
            prod <= {7'd0, meas_cm} * 7'd123;
            draw_ok <= run;
            dp <= 2'd1;
        end
        // ---- ray dispatch: set up the request outputs, then wait for the engine ----
        case (dp)
        2'd1: begin
            th1 <= disp(angle); th0 <= disp(mid_a);
            // distance in cells (at least 1 so the blob lands on a valid cell)
            n_hit <= (prod[15:8] == 0) ? 7'd1 : prod[14:8];
            // obstacle counts only if reading is valid, >= 2 cm (sensor dead
            // zone) and inside the radar radius (< 96 cells)
            hit   <= last_valid && (last_cm >= 9'd2) && (prod[15:8] < 8'd96);
            dp <= draw_ok ? 2'd2 : 2'd0;     // paused/disarmed -> skip drawing
        end
        2'd2: if (ray_ready) begin ray_req <= 1'b1; dp <= 2'd0; end  // send when engine is free
        default: ;
        endcase
    end
endmodule
