# Board tests against the RTL: make -C board/sim   (ONLY="uart spi" to pick tests)
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../../src
PROJECT_SOURCES = tt_um_thomvs_pe.v rst_sync.v host_spi.v pe_core.v pe_sched.v pe_port.v pe_crc.v pe_lcu.v pe_la.v pe_match.v sram_wrap.v
VERILOG_SOURCES = $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES)) $(PWD)/tb_board.v
COMPILE_ARGS += -I$(SRC_DIR) -DSIM
TOPLEVEL = tb_board
COCOTB_TEST_MODULES = test_board
COCOTB_RESULTS_FILE = results_board.xml
include $(shell cocotb-config --makefiles)/Makefile.sim
