ECE 551 Segway final project
============================

Run the demo in one ordinary CAE Linux shell. The commands invoke the
course tools directly and use the project root as their working directory.

1. Set up the CAE environment
-----------------------------

  cd /userspace/ychen2546/ECE551/finalProject
  pwd
  module load mentor/suite
  module load synopsys/suite
  module load saed32_edk
  mkdir -p build
  test -f modelsim.ini || mentor-run vmap -c

2. Review the design and run the RTL testbench
----------------------------------------------

Have the project report ready. Use RTL/Segway.sv to explain how inertial
measurements reach the balance controller and how the motor driver turns
its commands into PWM. In TB/Segway_tb.sv, show the tilt-and-release test
and how it checks that the platform settles. The suite also checks sensor
startup, UART commands, steering, warnings, and overcurrent protection.

  test -d build/segway_rtl || mentor-run vlib build/segway_rtl
  mentor-run vmap segway_rtl build/segway_rtl
  mentor-run vlog -work segway_rtl -sv -timescale 1ns/1ps RTL/*.sv TB/*.sv &&
    mentor-run vsim -c -voptargs=+acc -onfinish stop -l build/rtl.log \
      segway_rtl.Segway_tb -do 'onerror {quit -code 1}; run -all; quit -code 0' &&
    grep -F 'PASS Segway_tb' build/rtl.log

Show the individual checks and PASS Segway_tb in build/rtl.log.

3. Review the synthesis script, synthesize, and show the reports
----------------------------------------------------------------

Open Synthesis/Segway.dc and show the 3.0 ns clock, I/O constraints, 50 fF
output load, and flattening before area reporting. The parenthesized
command runs synthesis in Synthesis/ and leaves your shell at the root.

  touch build/synthesis.started
  (cd Synthesis && synopsys-run dc_shell -f Segway.dc </dev/null) > build/dc.log 2>&1
  test build/synthesis/Segway.vg -nt build/synthesis.started &&
    ls -l build/synthesis/Segway.vg &&
    grep -m 1 'slack (' build/synthesis/timing_max.rpt &&
    grep -m 1 'slack (' build/synthesis/timing_min.rpt &&
    grep '^Total area:' build/synthesis/area.rpt &&
    cat build/synthesis/constraint_violations.rpt

Show the fresh netlist, the worst setup and hold lines (both MET), Total
area, and the report with zero constraint violations. If the netlist was
not refreshed, inspect build/dc.log before proceeding.

4. Run the post-synthesis gate test
-----------------------------------

Compile the SAED32 model, the fresh Segway.vg, and the gate testbench into
the same mapped library. TB/gate/Segway_gate_tb.sv is the top for this run.

  test -d build/segway_gate || mentor-run vlib build/segway_gate
  mentor-run vmap segway_gate build/segway_gate
  cell_dir=/srv/auto/apps/saed32_edk/2023/lib/stdcell_rvt/verilog
  mentor-run vlog -work segway_gate "+incdir+$cell_dir" "$cell_dir/saed32nm.v" &&
    mentor-run vlog -work segway_gate -sv -timescale 1ns/1ps \
      build/synthesis/Segway.vg RTL/rst_synch.sv \
      TB/ADC128S_FC.sv TB/SPI_ADC128S.sv TB/SegwayModel.sv TB/UART_tx.sv \
      TB/gate/Segway_gate_tb.sv &&
    mentor-run vsim -c -voptargs=+acc -onfinish stop -l build/gate.log \
      segway_gate.Segway_gate_tb -do 'onerror {quit -code 1}; run -all; quit -code 0' &&
    grep -F 'PASS gate smoke' build/gate.log &&
    grep -F 'PASS Segway_gate_tb' build/gate.log

Show both PASS lines. The test sends G, then applies rider lean and checks
that both motors respond. The -do arguments above contain inline Tcl
commands for Questa.

5. TA reference tests and FPGA
-------------------------------

The TA runs the course reference tests separately. After those pass, use
fast_sim=0 for the DE0-Nano build. The RTL and gate simulations above use
fast_sim=1.
