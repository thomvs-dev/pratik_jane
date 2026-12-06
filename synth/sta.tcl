# OpenSTA script, run by sta.sh. Env: LIB, SRAMLIB, PERIOD (ns), CORNER, WIRE_DERATE.
read_liberty $::env(LIB)
read_liberty $::env(SRAMLIB)
read_verilog out/netlist.v
link_design tt_um_thomvs_pe
set period $::env(PERIOD)
create_clock -name clk -period $period [get_ports clk]
set_clock_uncertainty 0.25 [get_clocks clk]
# TT-style IO constraints: 20% of the period on inputs/outputs (host SPI is synchronised anyway)
set_input_delay  [expr 0.2*$period] -clock clk [delete_from_list [all_inputs] [get_ports clk]]
set_output_delay [expr 0.2*$period] -clock clk [all_outputs]
set_load 0.02 [all_outputs]
# pre-layout: no wires, so derate cell delays to stand in for 4-metal routing
set_timing_derate -late $::env(WIRE_DERATE)
puts "==== corner $::env(CORNER), period $period ns, late derate $::env(WIRE_DERATE) ===="
report_checks -path_delay max -group_count 1 -fields {fanout} -digits 2
report_wns
report_tns
puts "---- worst reg-to-reg / macro paths by endpoint group ----"
report_checks -path_delay max -group_count 8 -endpoint_count 1 -unique_paths_to_endpoint -format end -digits 2
