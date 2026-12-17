// =============================================================================
// util.v  --  small shared helper modules
//   tick_gen   : 1 MHz (1 us) enable pulse from the 25.125 MHz clock
//   pullup_in  : input pin with internal pull-up (for push buttons)
//   button     : synchronizer + debouncer, outputs a one-clock press pulse
//   bin2bcd    : 9-bit binary -> 3-digit BCD (double-dabble algorithm)
// =============================================================================

// -----------------------------------------------------------------------------
// tick_gen: fractional clock divider.
// Produces a single-clock-wide pulse at a rate of clk * NUM / DEN.
// With the defaults: 25.125 MHz * 8 / 201 = 1.000 MHz  -> one tick per us.
// A phase accumulator adds NUM every clock; each time it reaches DEN it wraps
// (subtracting DEN) and fires a tick. This gives an exact average rate even
// though 25.125 is not an integer multiple of 1 MHz.
//   clk  : system clock
//   tick : high for exactly one clk cycle every ~1 us
// -----------------------------------------------------------------------------
module tick_gen #(parameter NUM = 8, parameter DEN = 201) (
    input clk,
    output reg tick = 1'b0
);
    reg [8:0] acc = 9'd0;   // phase accumulator (always < DEN)
    always @(posedge clk) begin
        if (acc + NUM >= DEN) begin acc <= acc + NUM - DEN; tick <= 1'b1; end
        else                  begin acc <= acc + NUM;       tick <= 1'b0; end
    end
endmodule

// -----------------------------------------------------------------------------
// pullup_in: reads an external pin with the iCE40's internal pull-up enabled,
// so an unpressed button reads 1 and a button shorted to GND reads 0.
//   pin : bidirectional package pin (used here as input only)
//   din : value seen on the pin
// In simulation (`SIM) the SB_IO primitive is not available, so the pin is
// passed straight through; the testbench supplies its own pull-up.
// -----------------------------------------------------------------------------
module pullup_in (inout pin, output din);
`ifdef SIM
    assign din = pin;
`else
    // PIN_TYPE 000001 = simple registered-less input, PULLUP enabled
    SB_IO #(.PIN_TYPE(6'b000001), .PULLUP(1'b1)) io (
        .PACKAGE_PIN(pin), .D_IN_0(din));
`endif
endmodule

// -----------------------------------------------------------------------------
// button: debounces an active-low button and emits one `press` pulse per press.
//   clk     : system clock
//   us_tick : 1 us enable pulse (debounce timer counts microseconds)
//   pin_n   : raw button input, 0 = pressed (asynchronous to clk)
//   press   : one-clock pulse when a stable press (high -> low) is detected
// How it works: the input is first passed through two flip-flops (s1, s2) to
// avoid metastability. `state` holds the last accepted (debounced) level. If
// the synchronized input differs from `state` for DEBOUNCE_US in a row, the
// new level is accepted; bouncing resets the counter. Only a press (new
// level = 0) generates the pulse, releases are ignored.
// -----------------------------------------------------------------------------
module button (
    input clk, input us_tick, input pin_n,
    output reg press = 1'b0
);
    parameter DEBOUNCE_US = 10000;          // input must be stable for 10 ms
    reg s1 = 1'b1, s2 = 1'b1, state = 1'b1; // 2-FF synchronizer, debounced level
    reg [14:0] cnt = 0;                     // microseconds the input has disagreed with `state`
    always @(posedge clk) begin
        s1 <= pin_n; s2 <= s1;
        press <= 1'b0;                      // default: no pulse
        if (s2 == state) cnt <= 0;          // input agrees with state -> restart timer
        else if (us_tick) begin
            cnt <= cnt + 1;
            if (cnt == DEBOUNCE_US) begin   // stable long enough -> accept new level
                state <= s2; cnt <= 0;
                if (!s2) press <= 1'b1;     // new level is "pressed"
            end
        end
    end
endmodule

// -----------------------------------------------------------------------------
// bin2bcd: converts a 9-bit binary number (0..511) into three BCD digits
// using the sequential "double dabble" (shift-and-add-3) algorithm.
//   clk : system clock
//   bin : binary input
//   bcd : {hundreds, tens, ones}, 4 bits each; refreshed every 10 clocks
// Each conversion takes 10 clocks: one to load `bin`, then 9 shift steps (one
// per input bit). Before every left shift, any BCD digit >= 5 gets +3 so that
// the shift carries correctly into the next decimal digit. It runs
// continuously, so the output simply tracks the input a few clocks late.
// -----------------------------------------------------------------------------
module bin2bcd (
    input clk, input [8:0] bin,
    output reg [11:0] bcd = 12'd0
);
    reg [20:0] sh = 21'd0;   // {12-bit BCD accumulator, 9-bit binary shift register}
    reg [3:0] n = 4'd0;      // steps remaining (0 = load a new value)
    // add-3 correction for one BCD digit
    function [3:0] add3(input [3:0] d); add3 = (d >= 4'd5) ? d + 4'd3 : d; endfunction
    // `sh` with the add-3 correction applied to each of the 3 BCD digits
    wire [20:0] adj = {add3(sh[20:17]), add3(sh[16:13]), add3(sh[12:9]), sh[8:0]};
    always @(posedge clk) begin
        if (n == 0) begin sh <= {12'd0, bin}; n <= 4'd9; end   // load input, start 9 steps
        else begin
            sh <= {adj[19:0], 1'b0};          // correct, then shift left by one
            n  <= n - 1;
            if (n == 1) bcd <= adj[19:8];     // final step: publish result
        end
    end
endmodule
