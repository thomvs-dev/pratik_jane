# Quick placement-based timing estimate with OpenROAD (not the sign-off flow).
# Floorplan at the 8x4 CMOS5L size, SRAMs fixed along the bottom edge, global placement,
# resizer buffering and timing repair (as LibreLane does), then STA with placement
# parasitics at the corner given by LIB/SRAMLIB. Env: PDK_ROOT LIB SRAMLIB PERIOD CORNER.
set pdk $::env(PDK_ROOT)
read_lef $pdk/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lef/sg13cmos5l_tech.lef
read_lef $pdk/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lef/sg13cmos5l_stdcell.lef
read_lef $pdk/ihp-sg13g2/libs.ref/sg13g2_sram/lef/RM_IHPSG13_1P_512x32_c2_bm_bist.lef
read_liberty $::env(LIB)
read_liberty $::env(SRAMLIB)
read_verilog out/netlist.v
link_design tt_um_thomvs_pe

set period $::env(PERIOD)
create_clock -name clk -period $period [get_ports clk]
set_propagated_clock [all_clocks]
set_clock_uncertainty 0.25 [get_clocks clk]
set_input_delay  [expr 0.2*$period] -clock clk [delete_from_list [all_inputs] [get_ports clk]]
set_output_delay [expr 0.2*$period] -clock clk [all_outputs]
set_driving_cell -lib_cell sg13cmos5l_buf_4 -pin X [delete_from_list [all_inputs] [get_ports clk]]
set_load 0.006 [all_outputs]
set_max_fanout 10 [current_design]

# 8x4 CMOS5L tile: 1724.16 x 710.64 um
initialize_floorplan -die_area "0 0 1724.16 710.64" -core_area "2.88 3.78 1721.28 706.86" -site CoreSite
source tracks_ihp_cmos5l.tcl
place_cell -inst_name {u_imem.g_macro.u_mem} -origin {40 12} -orient R0 -status FIRM
place_cell -inst_name {u_dmem.g_macro.u_mem} -origin {500 12} -orient R0 -status FIRM

place_pins -hor_layers Metal3 -ver_layers Metal2
set_wire_rc -signal -layer Metal2
set_wire_rc -clock  -layer Metal3
global_placement -density 0.6 -skip_initial_place
estimate_parasitics -placement
repair_design
repair_timing -setup
detailed_placement
estimate_parasitics -placement

puts "==== corner $::env(CORNER), period $period ns, placement parasitics, ideal clock tree ===="
report_checks -path_delay max -fields {fanout cap slew} -digits 2
report_wns
report_tns
puts "---- worst endpoints ----"
report_checks -path_delay max -group_count 10 -endpoint_count 1 -unique_paths_to_endpoint -format end -digits 2
report_design_area
