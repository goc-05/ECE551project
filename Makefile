IVERILOG ?= iverilog
VVP ?= vvp
VSIM ?= vsim
DC_SHELL ?= dc_shell
SAED32_DB ?= /srv/auto/apps/saed32_edk/2023/lib/stdcell_rvt/db_nldm/saed32rvt_tt0p85v25c.db
SAED32_VERILOG ?=
NETLIST := build/synthesis/Segway.vg

RTL_SOURCES := $(sort $(wildcard RTL/*.sv))
TEST_SOURCES := $(sort $(wildcard TB/*.sv))
QUESTA_RUN := onerror {quit -code 1}; do Simulation/compile.do; run -all; quit -code 0

.PHONY: test test-questa synth gate verify
test: build/segway_rtl.vvp
	"$(VVP)" -N -i $<

build/segway_rtl.vvp: $(RTL_SOURCES) $(TEST_SOURCES)
	mkdir -p build
	"$(IVERILOG)" -g2012 -s Segway_tb -o $@ $(RTL_SOURCES) $(TEST_SOURCES)

test-questa:
	@command -v "$(VSIM)" >/dev/null || { echo "Questa vsim is unavailable. Load the B555 course environment."; exit 1; }
	mkdir -p build
	SEGWAY_SIM_MODE=rtl "$(VSIM)" -c -onfinish stop -l build/rtl.log -do '$(QUESTA_RUN)'
	@grep -Eq '(^|[[:space:]])PASS Segway_tb[[:space:]]*$$' build/rtl.log

synth:
	@command -v "$(DC_SHELL)" >/dev/null || { echo "Design Compiler is unavailable. Load the B555 course environment."; exit 1; }
	@test -f "$(SAED32_DB)" || { echo "Set SAED32_DB to the course RVT .db file."; exit 1; }
	mkdir -p build
	(cd Synthesis && SAED32_DB="$(SAED32_DB)" "$(DC_SHELL)" -f Segway.dc) > build/dc.log 2>&1 || \
		{ tail -n 35 build/dc.log; exit 1; }
	@test -s "$(NETLIST)" && grep -qx PASS build/synthesis/status.txt || \
		{ echo "Synthesis did not pass. See build/dc.log and build/synthesis/status.txt."; exit 1; }

gate:
	@command -v "$(VSIM)" >/dev/null || { echo "Questa vsim is unavailable. Load the B555 course environment."; exit 1; }
	@test -s "$(NETLIST)" || { echo "Missing $(NETLIST). Run make synth first."; exit 1; }
	@grep -Eq '^(PASS|FAIL)$$' build/synthesis/status.txt || \
		{ echo "Incomplete synthesis run. See build/dc.log."; exit 1; }
	@test -f "$(SAED32_VERILOG)" || { echo "Set SAED32_VERILOG to the course RVT simulation model."; exit 1; }
	@for source in $(RTL_SOURCES) Synthesis/Segway.dc; do \
		if [ "$$source" -nt "$(NETLIST)" ]; then echo "Netlist is older than $$source. Run make synth again."; exit 1; fi; \
	done
	SEGWAY_SIM_MODE=gate SAED32_VERILOG="$(SAED32_VERILOG)" SEGWAY_NETLIST="$(NETLIST)" \
		"$(VSIM)" -c -onfinish stop -l build/gate.log -do '$(QUESTA_RUN)'
	@grep -Eq '(^|[[:space:]])PASS Segway_tb[[:space:]]*$$' build/gate.log

verify:
	$(MAKE) test-questa
	$(MAKE) synth
	$(MAKE) gate
