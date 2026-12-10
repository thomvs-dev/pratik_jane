## ZedBoard (XC7Z020-CLG484-1) pin map for top_zed. Package pins from Digilent's
## Zedboard-Master.xdc. Pmods JA-JD are on bank 13 (3.3 V). Verify the Pmod pin order of
## JC/JD (pairs _P/_N) against the ZedBoard schematic before wiring (fpga/README.md).

## 100 MHz PL oscillator
set_property -dict {PACKAGE_PIN Y9 IOSTANDARD LVCMOS33} [get_ports GCLK]
create_clock -name gclk -period 10.000 [get_ports GCLK]

## Buttons, switches (banks 34/35 at VADJ; LVCMOS18 assumes the VADJ jumper at 1.8 V,
## use LVCMOS25 if J18 is set to 2.5 V), LEDs (bank 33, 3.3 V)
set_property -dict {PACKAGE_PIN P16 IOSTANDARD LVCMOS18} [get_ports BTNC]
set_property -dict {PACKAGE_PIN F22 IOSTANDARD LVCMOS18} [get_ports {SW[0]}]
set_property -dict {PACKAGE_PIN G22 IOSTANDARD LVCMOS18} [get_ports {SW[1]}]
set_property -dict {PACKAGE_PIN H22 IOSTANDARD LVCMOS18} [get_ports {SW[2]}]
set_property -dict {PACKAGE_PIN T22 IOSTANDARD LVCMOS33} [get_ports {LD[0]}]
set_property -dict {PACKAGE_PIN T21 IOSTANDARD LVCMOS33} [get_ports {LD[1]}]
set_property -dict {PACKAGE_PIN U22 IOSTANDARD LVCMOS33} [get_ports {LD[2]}]
set_property -dict {PACKAGE_PIN U21 IOSTANDARD LVCMOS33} [get_ports {LD[3]}]
set_property -dict {PACKAGE_PIN V22 IOSTANDARD LVCMOS33} [get_ports {LD[4]}]
set_property -dict {PACKAGE_PIN W22 IOSTANDARD LVCMOS33} [get_ports {LD[5]}]
set_property -dict {PACKAGE_PIN U19 IOSTANDARD LVCMOS33} [get_ports {LD[6]}]
set_property -dict {PACKAGE_PIN U14 IOSTANDARD LVCMOS33} [get_ports {LD[7]}]

## JA = ui_in[0:7] (JA1-4, JA7-10)
set_property -dict {PACKAGE_PIN Y11  IOSTANDARD LVCMOS33} [get_ports {JA[0]}]
set_property -dict {PACKAGE_PIN AA11 IOSTANDARD LVCMOS33} [get_ports {JA[1]}]
set_property -dict {PACKAGE_PIN Y10  IOSTANDARD LVCMOS33} [get_ports {JA[2]}]
set_property -dict {PACKAGE_PIN AA9  IOSTANDARD LVCMOS33} [get_ports {JA[3]}]
set_property -dict {PACKAGE_PIN AB11 IOSTANDARD LVCMOS33} [get_ports {JA[4]}]
set_property -dict {PACKAGE_PIN AB10 IOSTANDARD LVCMOS33} [get_ports {JA[5]}]
set_property -dict {PACKAGE_PIN AB9  IOSTANDARD LVCMOS33} [get_ports {JA[6]}]
set_property -dict {PACKAGE_PIN AA8  IOSTANDARD LVCMOS33} [get_ports {JA[7]}]
## ui6 = host CS_n idles high
set_property PULLUP true [get_ports {JA[6]}]

## JB = uo_out[0:7]
set_property -dict {PACKAGE_PIN W12 IOSTANDARD LVCMOS33} [get_ports {JB[0]}]
set_property -dict {PACKAGE_PIN W11 IOSTANDARD LVCMOS33} [get_ports {JB[1]}]
set_property -dict {PACKAGE_PIN V10 IOSTANDARD LVCMOS33} [get_ports {JB[2]}]
set_property -dict {PACKAGE_PIN W8  IOSTANDARD LVCMOS33} [get_ports {JB[3]}]
set_property -dict {PACKAGE_PIN V12 IOSTANDARD LVCMOS33} [get_ports {JB[4]}]
set_property -dict {PACKAGE_PIN W10 IOSTANDARD LVCMOS33} [get_ports {JB[5]}]
set_property -dict {PACKAGE_PIN V9  IOSTANDARD LVCMOS33} [get_ports {JB[6]}]
set_property -dict {PACKAGE_PIN V8  IOSTANDARD LVCMOS33} [get_ports {JB[7]}]

## JC = uio[0:7] (JC1 = JC1_P, JC2 = JC1_N, JC3 = JC2_P, JC4 = JC2_N, JC7 = JC3_P, ...)
set_property -dict {PACKAGE_PIN AB7 IOSTANDARD LVCMOS33} [get_ports {JC[0]}]
set_property -dict {PACKAGE_PIN AB6 IOSTANDARD LVCMOS33} [get_ports {JC[1]}]
set_property -dict {PACKAGE_PIN Y4  IOSTANDARD LVCMOS33} [get_ports {JC[2]}]
set_property -dict {PACKAGE_PIN AA4 IOSTANDARD LVCMOS33} [get_ports {JC[3]}]
set_property -dict {PACKAGE_PIN R6  IOSTANDARD LVCMOS33} [get_ports {JC[4]}]
set_property -dict {PACKAGE_PIN T6  IOSTANDARD LVCMOS33} [get_ports {JC[5]}]
set_property -dict {PACKAGE_PIN T4  IOSTANDARD LVCMOS33} [get_ports {JC[6]}]
set_property -dict {PACKAGE_PIN U4  IOSTANDARD LVCMOS33} [get_ports {JC[7]}]

## JD: external clock, reset and host (same pair order as JC)
set_property -dict {PACKAGE_PIN V7 IOSTANDARD LVCMOS33} [get_ports JD_CLK]
set_property -dict {PACKAGE_PIN W7 IOSTANDARD LVCMOS33 PULLUP true} [get_ports JD_RSTN]
set_property -dict {PACKAGE_PIN V5 IOSTANDARD LVCMOS33} [get_ports JD_SCK]
set_property -dict {PACKAGE_PIN V4 IOSTANDARD LVCMOS33 PULLUP true} [get_ports JD_CSN]
set_property -dict {PACKAGE_PIN W6 IOSTANDARD LVCMOS33} [get_ports JD_MOSI]
set_property -dict {PACKAGE_PIN W5 IOSTANDARD LVCMOS33} [get_ports JD_MISO]
set_property -dict {PACKAGE_PIN U6 IOSTANDARD LVCMOS33} [get_ports JD_ATTN]

## External clock (Pico 2 GPOUT): up to 48 MHz. JD1 may not be clock-capable.
create_clock -name jd_clk -period 20.833 [get_ports JD_CLK]
set_property CLOCK_DEDICATED_ROUTE FALSE [get_nets -of_objects [get_ports JD_CLK]]

## 48 MHz, 40 MHz and the external clock never drive the design at the same time
set_clock_groups -physically_exclusive \
    -group [get_clocks -of_objects [get_pins u_clk/u_mmcm/CLKOUT0]] \
    -group [get_clocks -of_objects [get_pins u_clk/u_mmcm/CLKOUT1]] \
    -group [get_clocks jd_clk]
set_clock_groups -asynchronous -group [get_clocks gclk] \
    -group [get_clocks -of_objects [get_pins u_clk/u_mmcm/CLKOUT0]] \
    -group [get_clocks -of_objects [get_pins u_clk/u_mmcm/CLKOUT1]] \
    -group [get_clocks jd_clk]

## Pmod I/O is asynchronous to the design clock: inputs pass tt_um's 2-flop synchronisers,
## outputs leave from flops. No I/O timing is claimed (FPGA vs silicon list).
set_false_path -from [get_ports {JA[*] JC[*] JD_RSTN JD_SCK JD_CSN JD_MOSI BTNC SW[*]}]
set_false_path -to   [get_ports {JB[*] JC[*] JD_MISO JD_ATTN LD[*]}]
