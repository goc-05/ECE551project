ECE551 Segway final project

Run the Makefile targets from the project root.

  make test          Run the self-checking RTL suite with Icarus.
  make test-questa   Run the RTL suite in the CAE Mentor environment.
  make synth         Run Design Compiler in the CAE Synopsys environment.
  make gate          Simulate the generated netlist in the CAE Mentor environment.

Set SAED32_DB to the course SAED32 RVT database if the default path is
unavailable. Set SAED32_VERILOG to the course saed32nm.v cell model for the
gate target. The netlist, setup and hold reports, constraints, and area are
generated under build/synthesis. The gate simulation writes build/gate.log.

The RTL and testbench are from Exercise/Project. Auth_blk and UART_rx
are in separate RTL files to match the structured project layout.
The synthesis script applies a 3.0 ns clock and a 50 fF output load.
Use the top-level fast_sim parameter of 0 for the separate DE0-Nano build.
