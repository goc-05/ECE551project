ECE551 Segway final project

Run these commands from the project root on CAE Linux.

RTL simulation

  mkdir -p build
  module load mentor/suite
  SEGWAY_SIM_MODE=rtl mentor-run vsim -c -onfinish stop -l build/rtl.log \
    -do 'onerror {quit -code 1}; do Simulation/compile.do; run -all; quit -code 0'

Synthesis and reports

  module load synopsys/suite
  module load saed32_edk
  (cd Synthesis && synopsys-run dc_shell -f Segway.dc </dev/null)
  grep -m 1 'slack (' build/synthesis/timing_max.rpt
  grep -m 1 'slack (' build/synthesis/timing_min.rpt
  grep '^Total area:' build/synthesis/area.rpt
  cat build/synthesis/constraint_violations.rpt

Post-synthesis simulation

  SEGWAY_SIM_MODE=gate \
  SAED32_VERILOG=/srv/auto/apps/saed32_edk/2023/lib/stdcell_rvt/verilog/saed32nm.v \
  SEGWAY_NETLIST=build/synthesis/Segway.vg \
  mentor-run vsim -c -onfinish stop -l build/gate.log \
    -do 'onerror {quit -code 1}; do Simulation/compile.do; run -all; quit -code 0'

Look for PASS gate smoke and PASS Segway_tb in build/gate.log.

The RTL and testbench are from Exercise/Project. Auth_blk and UART_rx
are in separate RTL files to match the structured project layout.
The synthesis script applies a 3.0 ns clock and a 50 fF output load.
Use the top-level fast_sim parameter of 0 for the separate DE0-Nano build.
