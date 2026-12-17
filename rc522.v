// =============================================================================
// rc522.v  --  RFID card detector (MFRC522 over SPI)
//   spi16 : 16-bit SPI master (address byte + data byte)
//   rc522 : configures the reader, repeatedly sends a card "wake-up" request
//           (REQA) and pulses `card_event` whenever a card answers
// =============================================================================

// -----------------------------------------------------------------------------
// spi16: SPI master, mode 0 (clock idles low, data sampled on rising edge),
// MSB first, one 16-bit frame per `start`. The RC522 expects
//   byte 1 = {R/W, 6-bit register address, 0}      byte 2 = data
// so a register write sends both bytes and a read returns data in the 2nd byte.
//
// Parameter:  HALF = clk cycles per half SCK period
//             (SCK = 25.125 MHz / (2*16) ~= 785 kHz)
// Ports:
//   clk   : system clock
//   start : one-clock pulse to begin a transfer
//   tx    : 16 bits to send
//   miso  : serial data from the slave
//   sck, mosi, ss_n : SPI clock, data out, active-low chip select
//   rx    : low 8 bits received (the data byte of a register read)
//   done  : one-clock pulse when the transfer (incl. SS hold time) is finished
//   busy  : high from `start` until the transfer ends
// States:  0 idle | 1 shift 16 bits | 2 hold, then release SS | 3 SS-high gap
// -----------------------------------------------------------------------------
module spi16 #(parameter HALF = 16) (
    input clk, input start, input [15:0] tx, input miso,
    output reg sck = 1'b0, output reg mosi = 1'b0, output reg ss_n = 1'b1,
    output reg [7:0] rx = 8'd0, output reg done = 1'b0, output busy
);
    reg [15:0] sh = 0, rxsh = 0;   // transmit shift register, receive shift register
    reg [4:0] bits = 0;            // bits left to send
    reg [5:0] div = 0;             // clock-divider counter (counts up to HALF-1)
    reg [1:0] st = 0;              // state (see header)
    reg ms = 0;                    // MISO registered once to avoid metastability
    assign busy = (st != 0) || start;
    always @(posedge clk) begin
        done <= 1'b0; ms <= miso;
        case (st)
        // Idle: on start, load the data, put the first bit on MOSI, assert SS.
        0: if (start) begin sh <= tx; mosi <= tx[15]; ss_n <= 1'b0; sck <= 1'b0;
                            bits <= 16; div <= 0; st <= 1; end
        // Shifting: every HALF clocks toggle SCK.
        //   rising edge  -> sample MISO into rxsh
        //   falling edge -> shift out the next MOSI bit and count the bit
        1: if (div == HALF - 1) begin
               div <= 0;
               if (!sck) begin sck <= 1'b1; rxsh <= {rxsh[14:0], ms}; end
               else begin
                   sck <= 1'b0; sh <= {sh[14:0], 1'b0}; mosi <= sh[14];
                   bits <= bits - 1;
                   if (bits == 1) st <= 2;     // that was the last bit
               end
           end else div <= div + 1;
        // Hold for one half-period, then release SS and publish the received byte.
        2: if (div == HALF - 1) begin div <= 0; ss_n <= 1'b1; rx <= rxsh[7:0]; st <= 3; end
           else div <= div + 1;
        // Keep SS high for one more half-period (minimum gap), then signal done.
        3: if (div == HALF - 1) begin div <= 0; done <= 1'b1; st <= 0; end
           else div <= div + 1;
        endcase
    end
endmodule

// -----------------------------------------------------------------------------
// rc522: card-presence detector.
// Sequence: hold reset low, release it, write a short register script that
// sets up the timer / antenna / framing, then loop forever:
//   send REQA (the ISO14443A "is any card there?" command) -> poll the IRQ
//   register until a reply or timeout -> read the error register ->
//   if a reply arrived with no errors, pulse `card_event` -> wait, repeat.
// It never reads the card's ID: any valid answer counts as a "tap".
//
// Parameter:  POLL_GAP_US = pause between two REQA attempts (100 ms)
// Ports:
//   clk, us_tick : system clock and 1 us enable
//   miso, sck, mosi, ss_n : SPI pins to the RC522
//   rst_n        : RC522 hardware reset (active low)
//   card_event   : one-clock pulse each time a card is detected
// -----------------------------------------------------------------------------
module rc522 #(parameter POLL_GAP_US = 100000) (
    input clk, input us_tick, input miso,
    output sck, output mosi, output ss_n,
    output reg rst_n = 1'b0,
    output reg card_event = 1'b0
);
    // SPI master used for every register access
    reg spi_start = 0; reg [15:0] spi_tx = 0;
    wire [7:0] spi_rx; wire spi_done, spi_busy;
    spi16 spi (.clk(clk), .start(spi_start), .tx(spi_tx), .miso(miso),
               .sck(sck), .mosi(mosi), .ss_n(ss_n), .rx(spi_rx), .done(spi_done), .busy(spi_busy));

    // Register "script" ROM, indexed by program counter `pc`:
    // script: {rw, addr[5:0], data[7:0]}   (rw = 1 means read)
    //   pc 0-7   : one-time configuration (timer, ASK, CRC, antenna on)
    //   pc 8-13  : load REQA into the FIFO and start the transmission
    //   pc 14    : read CommIrqReg (polled until a reply or timeout)
    //   pc 15    : read ErrorReg (checked before accepting the reply)
    function [14:0] script(input [3:0] pc);
        case (pc)
        4'd0:  script = {1'b0, 6'h2A, 8'h8D};  // TModeReg: TAuto, prescaler hi
        4'd1:  script = {1'b0, 6'h2B, 8'h3E};  // TPrescalerReg
        4'd2:  script = {1'b0, 6'h2D, 8'h1E};  // TReloadRegL = 30 (~25 ms)
        4'd3:  script = {1'b0, 6'h2C, 8'h00};  // TReloadRegH
        4'd4:  script = {1'b0, 6'h15, 8'h40};  // TxASKReg: 100% ASK
        4'd5:  script = {1'b0, 6'h11, 8'h3D};  // ModeReg: CRC preset 0x6363
        4'd6:  script = {1'b0, 6'h14, 8'h83};  // TxControlReg: antenna on
        4'd7:  script = {1'b0, 6'h0E, 8'h00};  // CollReg
        4'd8:  script = {1'b0, 6'h0D, 8'h07};  // BitFramingReg: 7 bits (REQA)
        4'd9:  script = {1'b0, 6'h04, 8'h7F};  // CommIrqReg: clear
        4'd10: script = {1'b0, 6'h0A, 8'h80};  // FIFOLevelReg: flush
        4'd11: script = {1'b0, 6'h09, 8'h26};  // FIFODataReg: REQA
        4'd12: script = {1'b0, 6'h01, 8'h0C};  // CommandReg: Transceive
        4'd13: script = {1'b0, 6'h0D, 8'h87};  // BitFramingReg: StartSend
        4'd14: script = {1'b1, 6'h04, 8'h00};  // read CommIrqReg (poll)
        default: script = {1'b1, 6'h06, 8'h00};// read ErrorReg
        endcase
    endfunction

    // Main FSM states:
    //   RSTL  : hold the chip in reset (2 ms)
    //   RSTH  : release reset and wait for the chip to start up (50 ms)
    //   ISSUE : start one SPI transfer from the script
    //   WAITX : wait for it to finish, then decide what comes next
    //   GAP   : idle between two REQA attempts
    localparam RSTL = 0, RSTH = 1, ISSUE = 2, WAITX = 3, GAP = 4;
    reg [2:0] st = RSTL;
    reg [3:0] pc = 0;          // script program counter
    reg [16:0] wcnt = 0;       // microsecond wait counter (reset / gap)
    reg [12:0] polls = 0;      // number of IRQ polls so far in this attempt
    reg [7:0] irq = 0;         // last CommIrqReg value read
    wire [14:0] sc = script(pc);   // script entry currently selected
    always @(posedge clk) begin
        spi_start <= 1'b0; card_event <= 1'b0;   // one-clock pulses
        case (st)
        RSTL: begin rst_n <= 1'b0;
                if (us_tick) begin wcnt <= wcnt + 1; if (wcnt == 2000) begin wcnt <= 0; st <= RSTH; end end end
        RSTH: begin rst_n <= 1'b1;
                if (us_tick) begin wcnt <= wcnt + 1; if (wcnt == 50000) begin wcnt <= 0; pc <= 0; st <= ISSUE; end end end
        // Build the 16-bit SPI word {rw, addr, 0, data} from the script entry and send it.
        ISSUE: begin spi_tx <= {sc[14], sc[13:8], 1'b0, sc[7:0]}; spi_start <= 1'b1; st <= WAITX; end
        WAITX: if (spi_done) begin
            if (pc == 4'd14) begin
                // Just polled CommIrqReg. Bit 5 (0x20) = RxIRq (reply received),
                // bit 0 (0x01) = TimerIRq (no reply in time). Either one, or
                // 4000 polls, ends the wait and moves on to the ErrorReg read.
                irq <= spi_rx;
                if ((spi_rx & 8'h21) != 0 || polls == 13'd4000) begin pc <= 4'd15; polls <= 0; end
                else polls <= polls + 1;
                st <= ISSUE;
            end else if (pc == 4'd15) begin
                // Just read ErrorReg. Accept the card only if a reply arrived
                // (irq bit 5) and no protocol / parity / buffer-overflow error
                // (mask 0x13) is flagged. Then wait before the next attempt.
                if (irq[5] && ((spi_rx & 8'h13) == 0)) card_event <= 1'b1;
                pc <= 4'd8; wcnt <= 0; st <= GAP;
            end else begin
                // Normal script step: go to the next entry (pc 7 flows into the
                // REQA sequence at pc 8). The configuration entries 0-7 run only
                // once, because every later attempt restarts at pc 8.
                pc <= pc + 1;
                if (pc == 4'd7) begin pc <= 4'd8; end
                st <= ISSUE;
            end
        end
        // Wait POLL_GAP_US between REQA attempts, then restart at pc 8.
        GAP: if (us_tick) begin wcnt <= wcnt + 1;
                if (wcnt >= POLL_GAP_US) begin wcnt <= 0; st <= ISSUE; end end
        endcase
    end
endmodule
