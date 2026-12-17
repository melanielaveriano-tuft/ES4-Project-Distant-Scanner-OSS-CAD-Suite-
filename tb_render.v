// =============================================================================
// tb_render.v  --  testbench for the drawing path (fb_engine + fb_ram + vga_radar)
// -----------------------------------------------------------------------------
// Skips the sensor, servo and RFID. Instead it feeds fb_engine a synthetic
// sweep (angles 0..180 in 2-degree steps) over a made-up scene with four
// "obstacles", lets the VGA module scan out one frame, and saves that frame
// as frame.ppm so the result can be inspected as an image.
//
// Run (simulation needs -DSIM so the PLL / SB_IO primitives are bypassed):
//   iverilog -DSIM -o tb_render tb_render.v fb_engine.v trig_rom.v vga_radar.v
//   vvp tb_render        -> writes frame.ppm, prints "frame written"
// =============================================================================
`timescale 1ns/1ps
module tb_render;
    // 25 MHz clock (40 ns period)
    reg clk = 0; always #20 clk = ~clk;
    // ---- stimulus into fb_engine ----
    reg clear_req = 0, decay_tick = 0, ray_req = 0;
    reg [7:0] th0 = 0, th1 = 0; reg [6:0] n_hit = 0; reg hit = 0;
    wire ray_ready, we; wire [14:0] waddr, ra_a, ra_b; wire [1:0] wdata, rd_a, rd_b;
    // Device under test: the drawing engine, with two RAM copies as in the real design
    // (engine reads copy a, VGA reads copy b)
    fb_engine eng (.clk(clk), .clear_req(clear_req), .decay_tick(decay_tick), .ray_req(ray_req),
        .th0(th0), .th1(th1), .n_hit(n_hit), .hit(hit), .ray_ready(ray_ready),
        .we(we), .waddr(waddr), .wdata(wdata), .raddr(ra_a), .rdata(rd_a));
    fb_ram a (.clk(clk), .we(we), .waddr(waddr), .wdata(wdata), .raddr(ra_a), .rdata(rd_a));
    fb_ram b (.clk(clk), .we(we), .waddr(waddr), .wdata(wdata), .raddr(ra_b), .rdata(rd_b));
    // VGA generator with fixed HUD values (range 123 cm, angle 90, status SCAN)
    wire r, g, bl, hs, vs;
    vga_radar vga (.clk(clk), .fb_raddr(ra_b), .fb_rdata(rd_b),
        .rng_bcd(12'h123), .rng_valid(1'b1), .ang_bcd(12'h090), .status(2'd0),
        .r(r), .g(g), .b(bl), .hs(hs), .vs(vs));

    integer ang, cm;
    // send: wait until the engine is ready, then issue one ray request for
    // angle `a` (rays a-1 and a, like scan_ctrl) with an obstacle at `dcm` cm.
    // cm -> cells uses the same *123/256 scaling as scan_ctrl.
    task send(input integer a, input integer dcm);
        integer cells;
        begin
            wait (ray_ready);
            @(posedge clk);
            th1 = a; th0 = (a==0)?0:a-1;
            cells = (dcm*123)>>8; n_hit = (cells==0)?1:cells; hit = (cells<96) && dcm>=2;
            ray_req = 1; @(posedge clk); ray_req = 0;
        end
    endtask
    // scene: fake environment. Returns the distance (cm) the sensor would see at angle `a`.
    // 400 = nothing in range.
    function integer scene(input integer a);
        begin
            if (a>=50 && a<=70)       scene = 120;
            else if (a>=128 && a<=142) scene = 60;
            else if (a>=100 && a<=118) scene = 175;
            else if (a>=20 && a<=26)   scene = 30;
            else scene = 400;
        end
    endfunction
    // Stimulus: wait for the power-up clear, sweep 0..180 in 2-degree steps,
    // fire two decay ticks mid-sweep (to show fading), then let the VGA finish a frame.
    initial begin
        repeat (30000) @(posedge clk);   // power-up clear
        for (ang = 0; ang <= 180; ang = ang + 2) begin
            send(ang, scene(ang));
            if (ang == 70 || ang == 130) begin @(posedge clk); decay_tick = 1; @(posedge clk); decay_tick = 0; end
            repeat (200) @(posedge clk);
        end
        wait (ray_ready); repeat (80000) @(posedge clk);
    end

    // ---- frame grabber ----
    // Watches hs/vs/r/g/b exactly like a monitor would, stores each pixel of a
    // frame in `img`, and writes it out as a PPM image at the end of a frame
    // once the drawing has had time to finish (> 150 ms).
    integer fd, hcnt = 0, line = -1, px, started = 0, frames = 0;
    reg hs_d = 1, vs_d = 1;
    reg [2:0] img [0:640*480-1];
    integer i;
    always @(posedge clk) begin
        hs_d <= hs; vs_d <= vs;
        if (vs_d && !vs) begin line = -35; end   // 2 sync + 33 back porch
        if (hs_d && !hs) begin hcnt = 0; line = line + 1; end else hcnt = hcnt + 1;
        if (frames >= 1 && line >= 0 && line < 480 && hcnt >= 144 && hcnt < 784)
            img[line*640 + hcnt-144] = {r, g, bl};
        if (!vs_d && vs) begin
            if (frames >= 1 && $time > 150000000) begin
                fd = $fopen("frame.ppm", "w");
                $fwrite(fd, "P3\n640 480\n1\n");
                for (i = 0; i < 640*480; i = i + 1) $fwrite(fd, "%0d %0d %0d\n", img[i][2], img[i][1], img[i][0]);
                $fclose(fd); $display("frame written t=%0t", $time); $finish;
            end
            frames = frames + 1;
        end
    end
endmodule
