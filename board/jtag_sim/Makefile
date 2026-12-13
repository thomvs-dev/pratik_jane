# The board tests over the JTAG bridge, against the RTL of the ZedBoard image (iverilog, no cocotb)
SRC = ../../src
FPGA = ../../fpga
RTL = $(addprefix $(SRC)/,tt_um_thomvs_pe.v rst_sync.v host_spi.v pe_core.v pe_sched.v pe_port.v pe_crc.v \
      pe_lcu.v pe_la.v pe_match.v sram_wrap.v)
ONLY ?= link spi isolation
all:
	python3 $(FPGA)/tools/meminit.py . 0x5EED0001 1234abcd
	iverilog -g2012 -o tb_jtag.vvp -I$(SRC) -s tb_jtag tb_jtag.v $(FPGA)/sim/unisim_stubs.v \
	  $(FPGA)/common/clkgen_zed.v $(FPGA)/common/jtag_host.v $(FPGA)/zed/top_zed.v $(RTL)
	python3 ../selftest.py --link jtagsim:tb_jtag.vvp --only $(ONLY)
clean:
	rm -f tb_jtag.vvp *.hex
