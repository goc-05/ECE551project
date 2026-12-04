
onerror {quit -code 1}

# Create a separate coverage library
file mkdir build/coverage

set library segway_cov
set library_dir build/segway_cov

if {![file isdirectory $library_dir]} {
    vlib $library_dir
}

vmap $library $library_dir

# Collect source files
set rtl_sources [lsort [glob RTL/*.sv]]
set test_sources [lsort [glob TB/*.sv]]

# Compile RTL with code coverage enabled
vlog -work $library -sv -timescale 1ns/1ps \
    +cover=bcesft {*}$rtl_sources

# Compile testbench without code coverage
vlog -work $library -sv -timescale 1ns/1ps \
    {*}$test_sources

# Start coverage simulation
vsim -coverage -voptargs=+acc ${library}.Segway_tb

# Run the entire RTL test suite
run -all

# Save cumulative DUT coverage
coverage save -codeAll -instance /Segway_tb/iDUT \
    build/coverage/suite.ucdb

quit -code 0
