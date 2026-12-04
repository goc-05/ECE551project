
onerror {quit -code 1}

# Create a separate coverage directory and library
file mkdir build/coverage_single

set library segway_cov_single
set library_dir build/segway_cov_single

if {![file isdirectory $library_dir]} {
    vlib $library_dir
}

vmap $library $library_dir

# Generate a battery-only testbench
set fp [open TB/Segway_tb.sv r]
set tb_text [read $fp]
close $fp

if {[string first {test_system();} $tb_text] < 0} {
    error "Cannot find test_system() in testbench"
}

set tb_text [string map [list \
    {test_system();} \
    {cycles(125000); test_battery();} \
    {PASS Segway_tb} \
    {PASS Segway_tb single battery test}] $tb_text]

set single_tb build/coverage_single/Segway_tb.sv

set fp [open $single_tb w]
puts -nonewline $fp $tb_text
close $fp

# Collect source files
set rtl_sources [lsort [glob RTL/*.sv]]
set test_sources [lsort [glob TB/*.sv]]

set test_sources [lsearch -all -inline -not -exact \
    $test_sources TB/Segway_tb.sv]

# Compile RTL with coverage enabled
vlog -work $library -sv -timescale 1ns/1ps \
    +cover=bcesft {*}$rtl_sources

# Compile the single-test testbench
vlog -work $library -sv -timescale 1ns/1ps \
    {*}$test_sources $single_tb

# Run single test with coverage enabled
vsim -coverage -voptargs=+acc ${library}.Segway_tb

run -all

# Save single-test DUT coverage
coverage save -codeAll -instance /Segway_tb/iDUT \
    build/coverage_single/battery.ucdb

quit -code 0
