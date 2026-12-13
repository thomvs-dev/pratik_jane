# Non-project Vivado build of the ZedBoard image (fpga/README.md).
#   vivado -mode batch -source fpga/build.tcl            (seed = current time)
#   SEED=0x1234 vivado -mode batch -source fpga/build.tcl
#   VADJ=2.5 vivado -mode batch -source fpga/build.tcl   (J18 at 2.5 V; default 1.8 V)
# Output in fpga/build/: top_zed.bit, stamp.txt, utilization and timing reports.
# Fails if routing leaves setup slack below 2 ns (10% margin at 48 MHz, plan section 4).
set here [file dirname [file normalize [info script]]]
set root [file normalize $here/..]
set out  $here/build
file mkdir $out
cd $out

if {[info exists ::env(SEED)]} { set seed $::env(SEED) } else { set seed [clock seconds] }
if {[catch {exec git -C $root rev-parse HEAD} commit]} { set commit 00000000 }
puts [exec python3 $here/tools/meminit.py $out $seed $commit]
set f [open $out/stamp.txt w]
puts $f "commit $commit\nseed $seed\ndmem[510] = seed, dmem[511] = commit[31:0]"
close $f

set part xc7z020clg484-1
foreach s {tt_um_thomvs_pe.v rst_sync.v host_spi.v pe_core.v pe_sched.v pe_port.v pe_crc.v
           pe_lcu.v pe_la.v pe_match.v sram_wrap.v} {
    read_verilog $root/src/$s
}
read_verilog $here/common/clkgen_zed.v $here/common/jtag_host.v $here/zed/top_zed.v
read_xdc $here/zed/zed.xdc

synth_design -top top_zed -part $part -include_dirs $root/src -directive PerformanceOptimized
# BTNC and SW0-2 sit on banks 34/35, powered by VADJ (jumper J18). zed.xdc assumes 1.8 V.
if {[info exists ::env(VADJ)] && $::env(VADJ) eq "2.5"} {
    set_property IOSTANDARD LVCMOS25 [get_ports {BTNC SW[*]}]
    puts "VADJ 2.5 V: BTNC and SW use LVCMOS25"
}
opt_design
# Place and route against 2 ns of extra setup uncertainty so the tools keep working past
# zero slack. It is removed again before the reports, so they show the real slack.
set tight [get_clocks {c48 jd_clk}]
set_clock_uncertainty -setup 2.0 $tight
place_design
phys_opt_design
route_design
set_clock_uncertainty -setup 0 $tight
report_utilization -file $out/utilization.rpt
report_timing_summary -max_paths 20 -file $out/timing.rpt
write_bitstream -force $out/top_zed.bit

set wns [get_property SLACK [get_timing_paths -setup -max_paths 1]]
set whs [get_property SLACK [get_timing_paths -hold -max_paths 1]]
puts "WNS $wns ns, WHS $whs ns"
if {$wns < 2.0 || $whs < 0.0} {
    puts "ERROR: timing margin not met (need WNS >= 2 ns, WHS >= 0)"
    exit 1
}
