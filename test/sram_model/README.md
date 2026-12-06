Behavioural models of the IHP SRAM macro, copied unmodified from
IHP-Open-PDK (ihp-sg13g2/libs.ref/sg13g2_sram/verilog, main at e73adb40 on 2026-12-05, which
ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram links to). Apache-2.0, (c) IHP PDK Authors.
Used for RTL and gate level simulation only.

One local change: in RM_IHPSG13_1P_512x32_c2_bm_bist.v the FUNCTIONAL branch puts a 50 ps
transport delay on the inputs and on A_DOUT. Without it, zero-delay gate-level simulation
races. The LibreLane clock tree reaches the macro a few delta cycles after or before the
flops, so the model sampled next-cycle addresses. A local repro added 6 buffers on the macro
clock: test_run_program failed without the delay and passed with it.
