// =============================================================================
// hcsr04.v  --  HC-SR04 ultrasonic distance sensor driver
// -----------------------------------------------------------------------------
// HC-SR04 protocol: a >=10 us pulse on TRIG makes the module emit an
// ultrasonic burst; it then raises ECHO for a time equal to the round-trip
// travel time of the sound. Sound covers ~1 cm per 58.3 us round trip, so
//     distance (cm) = echo width (us) / 58.3
//
// Ports:
//   clk      : system clock
//   us_tick  : 1 us enable pulse (all timing is counted in microseconds)
//   start    : one-clock request to begin a measurement (ignored if busy)
//   echo_raw : ECHO pin (asynchronous; synchronized inside)
//   trig     : TRIG pin output
//   done     : one-clock pulse when the measurement attempt has finished
//   valid    : with `done`: 1 = dist_cm is a real reading, 0 = timeout / no echo
//   dist_cm  : measured distance in centimetres (held until the next result)
//
// State machine:  IDLE -> TRIG -> WAITR -> MEAS -> CALC -> IDLE
//   IDLE  : wait for `start`, then raise TRIG
//   TRIG  : hold TRIG high ~12 us, then lower it
//   WAITR : wait for ECHO to rise (give up after WAIT_RISE_US -> invalid)
//   MEAS  : count microseconds while ECHO is high (give up after MAX_ECHO_US)
//   CALC  : convert the count to centimetres
// =============================================================================
module hcsr04 (
    input clk, input us_tick, input start, input echo_raw,
    output reg trig = 1'b0,
    output reg done = 1'b0, output reg valid = 1'b0,
    output reg [8:0] dist_cm = 9'd0
);
    parameter MAX_ECHO_US = 23000;   // ~395 cm  (longest echo we accept)
    parameter WAIT_RISE_US = 6000;   // max time to wait for ECHO to go high
    // Two-flip-flop synchronizer: ECHO is asynchronous to clk (e2 is safe to use)
    reg e1 = 0, e2 = 0;
    always @(posedge clk) begin e1 <= echo_raw; e2 <= e1; end

    localparam IDLE = 0, TRIG = 1, WAITR = 2, MEAS = 3, CALC = 4;   // state encoding
    reg [2:0] st = IDLE;
    reg [15:0] cnt = 0;      // microsecond counter, reused by every state
    reg [23:0] prod = 0;     // echo time * 281 (scaled distance, see CALC)
    always @(posedge clk) begin
        done <= 1'b0;        // `done` is a one-clock pulse, default low
        case (st)
        // Start a new measurement: raise TRIG and begin timing it.
        IDLE: if (start) begin trig <= 1'b1; cnt <= 0; st <= TRIG; end
        // Keep TRIG high for 12+ us (sensor needs >= 10 us), then release it.
        TRIG: if (us_tick) begin
                cnt <= cnt + 1;
                if (cnt == 12) begin trig <= 1'b0; cnt <= 0; st <= WAITR; end
              end
        // Wait for the echo pulse to start; report "invalid" if it never does.
        WAITR: if (e2) begin cnt <= 0; st <= MEAS; end
               else if (us_tick) begin
                   cnt <= cnt + 1;
                   if (cnt >= WAIT_RISE_US) begin valid <= 1'b0; done <= 1'b1; st <= IDLE; end
               end
        // Measure the echo width. When ECHO falls, multiply the microsecond
        // count by 281 using shifts+adds (256+16+8+1 = 281) -- no multiplier.
        MEAS: if (!e2) begin
                  prod <= ({8'd0, cnt} << 8) + ({8'd0, cnt} << 4) + ({8'd0, cnt} << 3) + {8'd0, cnt};
                  st <= CALC;
              end else if (us_tick) begin
                  cnt <= cnt + 1;
                  if (cnt >= MAX_ECHO_US) begin valid <= 1'b0; done <= 1'b1; st <= IDLE; end
              end
        CALC: begin // us * 281 / 16384 = us / 58.3  -> cm
                // +8192 (half of 16384) rounds to nearest; >>14 divides by 16384
                dist_cm <= (prod + 24'd8192) >> 14; valid <= 1'b1; done <= 1'b1; st <= IDLE;
              end
        endcase
    end
endmodule
