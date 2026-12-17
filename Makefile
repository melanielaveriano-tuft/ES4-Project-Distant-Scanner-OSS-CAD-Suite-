# =============================================================================
# Makefile -- build and flash the Distant Scanner for the UPduino v3.1
#                                                       (iCE40 UP5K, SG48 package)
# -----------------------------------------------------------------------------
# Expected folder layout:
#     Makefile
#     src/*.v               all Verilog design files (+ testbenches tb_*.v)
#     src/distant_scanner.pcf   pin assignments
#
# Open-source toolchain flow:
#     yosys        synthesis      (Verilog -> netlist .json)
#     nextpnr-ice40  place & route (.json + .pcf -> bitstream text .asc)
#     icepack      pack           (.asc -> binary bitstream .bin)
#     iceprog      program the board's flash
#
# Targets:
#     make          build distant_scanner.bin   (same as `make all`)
#     make flash    build, then program the board over USB
#     make clean    delete generated files
# =============================================================================

TOP = distant_scanner
# All design sources. Testbenches (tb_*.v) use simulation-only constructs and
# are not part of the hardware, so they are filtered out of synthesis.
SRC = $(filter-out src/tb_%.v,$(wildcard src/*.v))

all: $(TOP).bin

# Step 1: synthesize to an iCE40 netlist (-sv = accept SystemVerilog syntax, -q = quiet)
$(TOP).json: $(SRC)
	yosys -q -p "read_verilog -sv $(SRC); synth_ice40 -top $(TOP) -json $@"

# Step 2: place and route; --freq 25.125 makes nextpnr check timing against our pixel clock
$(TOP).asc: $(TOP).json src/$(TOP).pcf
	nextpnr-ice40 --up5k --package sg48 --json $< --pcf src/$(TOP).pcf --asc $@ --freq 25.125

# Step 3: pack the bitstream into the binary file the programmer loads
$(TOP).bin: $(TOP).asc
	icepack $< $@

# Program the FPGA flash (board must be connected over USB)
flash: $(TOP).bin
	iceprog $<

clean:
	rm -f $(TOP).json $(TOP).asc $(TOP).bin
.PHONY: all flash clean
