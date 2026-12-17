// =============================================================================
// distant_scanner.v  --  TOP-LEVEL MODULE
// -----------------------------------------------------------------------------
// Distant Scanner: ultrasonic radar on a UPduino v3.1 (iCE40 UP5K).
// HC-SR04 on an SG90 servo sweeps 0..180 deg, VGA shows a phosphor-style radar.
// RC522 card tap = arm/disarm the scanner, BTN_PAUSE = pause, BTN_CLEAR = wipe.
//
// SYSTEM OVERVIEW (data flow, left to right):
//
//   scan_ctrl --angle--> servo --PWM--> SG90 servo (physically aims the sensor)
//       |  start_meas                         |
//       v                                     v
//     hcsr04 <--echo-- HC-SR04 ultrasonic sensor
//       | dist_cm / valid / done
//       v
//   scan_ctrl (converts cm -> radar "cells", picks the 2 ray angles to draw)
//       | ray_req, th0, th1, n_hit, hit
//       v
//   fb_engine (+ trig_rom) --writes--> fb_ram A and fb_ram B (identical copies)
//                                          |                     |
//                                 read by fb_engine      read by vga_radar
//                                 (read-modify-write)    (pixel scan-out)
//
//   Side blocks: rc522 (RFID card -> arm/disarm), button (debounced push
//   buttons), bin2bcd (numbers for the on-screen text), tick_gen (1 us tick).
//
// CLOCKING: every module runs on the single 25.125 MHz pixel clock `clk`.
// Slow events are timed by counting 1 us enable pulses (`us_tick`) instead of
// creating extra clocks, so the whole design is one synchronous clock domain.
// =============================================================================
module distant_scanner #(
    parameter REQUIRE_CARD = 0,     // 1: scanner stays idle until a card is tapped
    parameter DECAY_MS     = 1500,  // phosphor fade step (ms between brightness-1 decays)
    parameter STEP_US      = 60000, // time spent at each servo angle (us)
    parameter SETTLE_US    = 30000, // servo settle time before the sensor fires (us)
    parameter FLIP         = 0      // 1: mirror the display left<->right
) (
    input  gpio_20,                 // 12 MHz on-board oscillator
    output gpio_23, input gpio_25,  // HC-SR04 TRIG / ECHO (via divider)
    output gpio_26, input gpio_27, output gpio_32, output gpio_31, output gpio_37, // RC522 RST, MISO, MOSI, SCK, SS
    output gpio_2, output gpio_46, output gpio_47, output gpio_45, output gpio_48, // VGA R G B HS VS
    output gpio_34,                 // servo PWM
    inout  gpio_43, inout gpio_36   // BTN_CLEAR, BTN_PAUSE (to GND)
);
    // ---------- clock: 12 MHz -> 25.125 MHz ----------
    // The iCE40 PLL makes the VGA pixel clock:
    //   f_out = 12 MHz * (DIVF+1) / (2^DIVQ * (DIVR+1)) = 12 * 67 / 32 = 25.125 MHz
    // (about 0.2 % off the nominal 25.175 MHz, which VGA monitors tolerate).
    // In simulation (`SIM defined) the PLL primitive does not exist, so the
    // testbench drives the clock pin directly and `locked` is tied high.
    wire clk, locked;
`ifdef SIM
    assign clk = gpio_20; assign locked = 1'b1;
`else
    SB_PLL40_CORE #(.FEEDBACK_PATH("SIMPLE"), .DIVR(4'b0000), .DIVF(7'b1000010),
                    .DIVQ(3'b101), .FILTER_RANGE(3'b001)) pll (
        .LOCK(locked), .RESETB(1'b1), .BYPASS(1'b0),
        .REFERENCECLK(gpio_20), .PLLOUTGLOBAL(clk));
`endif
    // 1 MHz enable pulse (one clk wide, once per microsecond) used as the
    // time base by the servo, sensor, RFID, scan and button logic.
    wire us_tick;
    tick_gen tg (.clk(clk), .tick(us_tick));

    // ---------- buttons ----------
    // Buttons are wired to GND, so the pin idles high (internal pull-up) and
    // reads low while pressed. `pullup_in` handles the pin, `button` debounces
    // it and outputs a single-clock `press` pulse on each new press.
    wire clr_raw, pause_raw, clear_press, pause_press;
    pullup_in pi_clr (.pin(gpio_43), .din(clr_raw));
    pullup_in pi_pau (.pin(gpio_36), .din(pause_raw));
    button b_clr (.clk(clk), .us_tick(us_tick), .pin_n(clr_raw),   .press(clear_press));
    button b_pau (.clk(clk), .us_tick(us_tick), .pin_n(pause_raw), .press(pause_press));
    // Pause button toggles the `paused` flag on every press.
    reg paused = 1'b0;
    always @(posedge clk) if (pause_press) paused <= ~paused;

    // ---------- RFID: tap toggles armed ----------
    // rc522 polls the card reader over SPI and pulses `card_event` when a card
    // answers. Each tap flips `armed`. With REQUIRE_CARD=0 the scanner starts
    // armed; with REQUIRE_CARD=1 it starts disarmed until the first tap.
    wire card_event;
    rc522 rfid (.clk(clk), .us_tick(us_tick), .miso(gpio_27), .sck(gpio_31), .mosi(gpio_32),
                .ss_n(gpio_37), .rst_n(gpio_26), .card_event(card_event));
    reg armed = (REQUIRE_CARD == 0);
    always @(posedge clk) if (card_event) armed <= ~armed;
    // The servo only sweeps and new rays are only drawn while `run` is high.
    wire run = armed & ~paused;

    // ---------- sensor + servo + sweep ----------
    // scan_ctrl owns the sweep: it chooses `angle` (fed to the servo), tells
    // the HC-SR04 driver when to measure, and turns each finished measurement
    // into a ray-draw request for the framebuffer engine.
    wire start_meas, meas_done, meas_valid; wire [8:0] meas_cm;
    hcsr04 sonar (.clk(clk), .us_tick(us_tick), .start(start_meas), .echo_raw(gpio_25),
                  .trig(gpio_23), .done(meas_done), .valid(meas_valid), .dist_cm(meas_cm));
    wire [7:0] angle;
    servo srv (.clk(clk), .us_tick(us_tick), .angle(angle), .pwm(gpio_34));

    wire ray_req, ray_ready, hit; wire [7:0] th0, th1; wire [6:0] n_hit;
    wire [8:0] last_cm; wire last_valid;
    scan_ctrl #(.STEP_US(STEP_US), .SETTLE_US(SETTLE_US), .FLIP(FLIP)) sc (
        .clk(clk), .us_tick(us_tick), .run(run), .angle(angle), .start_meas(start_meas),
        .meas_done(meas_done), .meas_valid(meas_valid), .meas_cm(meas_cm),
        .ray_req(ray_req), .th0(th0), .th1(th1), .n_hit(n_hit), .hit(hit), .ray_ready(ray_ready),
        .last_cm(last_cm), .last_valid(last_valid));

    // ---------- phosphor decay tick ----------
    // Emits a one-clock `decay_tick` every DECAY_MS milliseconds (counted in
    // microseconds). fb_engine uses it to dim every pixel by one level, which
    // produces the fading-phosphor look of an old radar screen.
    reg [21:0] dcnt = 0; reg decay_tick = 1'b0;
    always @(posedge clk) begin
        decay_tick <= 1'b0;
        if (us_tick) begin
            dcnt <= dcnt + 1;
            if (dcnt == DECAY_MS * 1000 - 1) begin dcnt <= 0; decay_tick <= 1'b1; end
        end
    end

    // ---------- framebuffer ----------
    // 192x96 cells x 2 bits. Two identical RAMs receive the same writes so
    // that the engine (read-modify-write) and the VGA scan-out each get their
    // own read port without ever fighting over one.
    wire we; wire [14:0] waddr, raddr_a, raddr_b; wire [1:0] wdata, rdata_a, rdata_b;
    fb_engine eng (.clk(clk), .clear_req(clear_press), .decay_tick(decay_tick),
                   .ray_req(ray_req), .th0(th0), .th1(th1), .n_hit(n_hit), .hit(hit),
                   .ray_ready(ray_ready), .we(we), .waddr(waddr), .wdata(wdata),
                   .raddr(raddr_a), .rdata(rdata_a));
    fb_ram ram_a (.clk(clk), .we(we), .waddr(waddr), .wdata(wdata), .raddr(raddr_a), .rdata(rdata_a));
    fb_ram ram_b (.clk(clk), .we(we), .waddr(waddr), .wdata(wdata), .raddr(raddr_b), .rdata(rdata_b));

    // ---------- HUD ----------
    // Heads-up display: convert the latest range (cm) and the servo angle to
    // BCD digits so vga_radar can print them as text. `status` selects the
    // bottom label: 0 = SCAN (running), 1 = PAUSED, 2 = CARD (waiting for tap).
    wire [11:0] rng_bcd, ang_bcd;
    bin2bcd c1 (.clk(clk), .bin(last_cm), .bcd(rng_bcd));
    bin2bcd c2 (.clk(clk), .bin({1'b0, angle}), .bcd(ang_bcd));
    wire [1:0] status = !armed ? 2'd2 : paused ? 2'd1 : 2'd0;

    vga_radar vga (.clk(clk), .fb_raddr(raddr_b), .fb_rdata(rdata_b),
                   .rng_bcd(rng_bcd), .rng_valid(last_valid), .ang_bcd(ang_bcd), .status(status),
                   .r(gpio_2), .g(gpio_46), .b(gpio_47), .hs(gpio_45), .vs(gpio_48));
endmodule
