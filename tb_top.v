// =============================================================================
// tb_top.v  --  full-system testbench for distant_scanner
// -----------------------------------------------------------------------------
// Wraps the whole design and models the outside world:
//   * HC-SR04 : after each TRIG pulse, waits 500 us, then raises ECHO for
//               5.83 ms (an obstacle at ~100 cm)
//   * RC522   : a tiny SPI slave that answers every CommIrqReg read with
//               "reply received" (0x20), so a card tap is seen right away
//   * buttons : released (pulled up)
// It prints each servo pulse width, each distance measurement and each card
// event, and after 200 ms reports the number of measurements and framebuffer
// writes. Timing parameters are shortened so the simulation stays fast.
//
// Run:  iverilog -DSIM -o tb_top tb_top.v distant_scanner.v util.v servo.v \
//               hcsr04.v scan_ctrl.v rc522.v fb_engine.v trig_rom.v vga_radar.v
//       vvp tb_top
// =============================================================================
`timescale 1ns/1ps
module tb_top;
    // ~25.1 MHz clock; in SIM the design uses this pin directly as its clock
    reg clk = 0; always #19.9 clk = ~clk;   // ~25.1 MHz
    // ---- signals between testbench and design ----
    wire trig, rfid_rst, mosi, sck, ss_n, servo, vr, vg, vb, vhs, vvs;
    reg echo = 0, miso = 0;
    // Buttons: pull-up resistors model released buttons (the design sees 1 = not pressed)
    wire btn_clr = 1'b1, btn_pau = 1'b1;
    pullup(btn_clr_w); pullup(btn_pau_w);
    wire btn_clr_w, btn_pau_w;

    // Device under test, with short timings: 20 ms per step, 2 ms settle, 50 ms decay
    distant_scanner #(.STEP_US(20000), .SETTLE_US(2000), .DECAY_MS(50)) dut (
        .gpio_20(clk), .gpio_23(trig), .gpio_25(echo),
        .gpio_26(rfid_rst), .gpio_27(miso), .gpio_32(mosi), .gpio_31(sck), .gpio_37(ss_n),
        .gpio_2(vr), .gpio_46(vg), .gpio_47(vb), .gpio_45(vhs), .gpio_48(vvs),
        .gpio_34(servo), .gpio_43(btn_clr_w), .gpio_36(btn_pau_w));


    // ---- HC-SR04 model ----
    real t_rise;
    always @(posedge trig) begin #500000; echo = 1; #(100.0*58300.0/1.0*0.9999); echo = 0; end  // ns

    // ---- servo monitor: print the width of every servo pulse (us) ----
    real ts;
    always @(posedge servo) ts = $realtime;
    always @(negedge servo) $display("[%0t] servo pulse %0d us", $time, ($realtime - ts)/1000.0);

    // ---- RC522 SPI slave model ----
    // Collects the first byte of each transaction; if it is a read (bit 7) of
    // register 0x04 (CommIrqReg) it answers 0x20 (RxIRq set), otherwise 0x00.
    // The response is shifted out on MISO during the second byte.
    integer nr = 0; reg [15:0] rxs = 0; reg [7:0] resp = 0;
    always @(negedge ss_n) nr = 0;
    always @(posedge sck) begin
        rxs = {rxs[14:0], mosi}; nr = nr + 1;
        if (nr == 8) resp = rxs[7] ? ((rxs[6:1] == 6'h04) ? 8'h20 : 8'h00) : 8'h00;
    end
    always @(negedge sck) if (nr >= 8 && nr < 16) miso <= resp[15-nr];
    always @(posedge dut.rfid.card_event) $display("[%0t] card_event -> armed toggles (armed=%b)", $time, dut.armed);

    // ---- monitors / report ----
    integer meas = 0;
    always @(posedge dut.meas_done) begin
        meas = meas + 1;
        $display("[%0t] meas valid=%b cm=%0d angle=%0d", $time, dut.meas_valid, dut.meas_cm, dut.angle);
    end
    // count framebuffer writes made while the engine is drawing (not clearing)
    integer writes = 0; always @(posedge clk) if (dut.we && dut.eng.ms != 0) writes = writes + 1;
    // End of test: run 200 ms of simulated time, then print the summary
    initial begin
        #200_000_000;   // 200 ms
        $display("measurements=%0d fb_writes=%0d armed=%b", meas, writes, dut.armed);
        $finish;
    end
endmodule
