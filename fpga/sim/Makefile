# Simulation of the ZedBoard wrapper (iverilog). Generates fixed-seed BRAM contents first.
SRC = ../../src
RTL = $(SRC)/tt_um_thomvs_pe.v $(SRC)/rst_sync.v $(SRC)/host_spi.v $(SRC)/pe_core.v $(SRC)/pe_sched.v \
      $(SRC)/pe_port.v $(SRC)/pe_crc.v $(SRC)/pe_lcu.v $(SRC)/pe_la.v $(SRC)/pe_match.v $(SRC)/sram_wrap.v
all:
	python3 ../tools/meminit.py . 0xC0FFEE 1234abcd
	iverilog -g2012 -o tb_zed.vvp -I$(SRC) -s tb_zed tb_zed.v unisim_stubs.v ../common/clkgen_zed.v ../common/jtag_host.v ../zed/top_zed.v $(RTL)
	vvp -n tb_zed.vvp | tee sim.log
	grep -q "^PASS" sim.log
clean:
	rm -f tb_zed.vvp sim.log imem_init.hex dmem_init.hex
