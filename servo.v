// =============================================================================
// servo.v  --  hobby-servo PWM generator (SG90)
// -----------------------------------------------------------------------------
// Generates the standard 50 Hz servo signal: a 20 ms frame that starts with a
// high pulse whose width encodes the angle:
//     pulse (us) = MIN_US + angle * US_PER_DEG      e.g. 0 deg = 600 us,
//                                                        90 deg = 1500 us,
//                                                       180 deg = 2400 us
// Ports:
//   clk     : system clock
//   us_tick : 1 us enable pulse; all timing counts microseconds
//   angle   : requested angle in degrees, 0..180
//   pwm     : servo signal output
// The angle is only sampled at the start of each 20 ms frame, so the pulse
// width never changes in the middle of a pulse (avoids servo jitter).
// =============================================================================
module servo #(parameter MIN_US = 600, parameter US_PER_DEG = 10) (
    input clk, input us_tick, input [7:0] angle,
    output reg pwm = 1'b0
);
    reg [14:0] t = 0;                               // microseconds into the 20 ms frame
    reg [14:0] pulse = MIN_US + 90 * US_PER_DEG;    // current pulse width (starts centred, 90 deg)
    // angle * 10 computed with shifts (x8 + x2) to avoid a multiplier
    wire [14:0] a10 = ({7'd0, angle} << 3) + ({7'd0, angle} << 1); // angle*10
    always @(posedge clk) if (us_tick) begin
        if (t == 15'd19999) begin
            // end of frame: restart, latch the new pulse width, raise the signal
            t <= 0; pulse <= MIN_US + a10; pwm <= 1'b1;
        end else begin
            t <= t + 1;
            if (t + 1 == pulse) pwm <= 1'b0;        // pulse width reached -> drop the signal
        end
    end
endmodule
