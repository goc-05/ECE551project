# Run from the project root. SEGWAY_SIM_MODE=gate selects the flat netlist.
set gate_level 0
if {[info exists env(SEGWAY_SIM_MODE)] && $env(SEGWAY_SIM_MODE) eq "gate"} {
    set gate_level 1
    foreach name {SAED32_VERILOG SEGWAY_NETLIST} {
        if {![info exists env($name)] || ![file isfile $env($name)]} {
            error "Set $name to its input file before running gate simulation"
        }
    }
}

if {![file isfile TB/Segway_tb.sv] || ![file isfile RTL/Segway.sv]} {
    error "Run do Simulation/compile.do from the project root"
}

set library [expr {$gate_level ? "segway_gate" : "segway_rtl"}]
set library_dir [file join build $library]
file mkdir build
if {![file isdirectory $library_dir]} {
    vlib $library_dir
}
if {![file exists modelsim.ini]} {
    vmap -c
}
vmap $library $library_dir

if {$gate_level} {
    set cells [file normalize $env(SAED32_VERILOG)]
    set netlist [file normalize $env(SEGWAY_NETLIST)]
    vlog -work $library "+incdir+[file dirname $cells]" $cells
    vlog -work $library -sv -timescale 1ns/1ps \
        $netlist RTL/rst_synch.sv \
        TB/ADC128S_FC.sv TB/SPI_ADC128S.sv TB/SegwayModel.sv TB/UART_tx.sv \
        TB/gate/Segway_gate_tb.sv
    set top Segway_gate_tb
} else {
    set rtl_sources [lsort [glob RTL/*.sv]]
    set test_sources [lsort [glob TB/*.sv]]
    vlog -work $library -sv -timescale 1ns/1ps {*}$rtl_sources {*}$test_sources
    set top Segway_tb
}
vsim -voptargs=+acc ${library}.$top
