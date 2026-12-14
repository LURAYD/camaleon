# Makefile for third-party cocotbext protocol oracle tests (UART, SPI, I2C)
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../../src
PROJECT_SOURCES = project.v iscpe_sram.v iscpe_fifo.v iscpe_crc.v iscpe_wire_cell.v iscpe_learn.v iscpe_affine.v iscpe_micro_fsm.v iscpe_host_spi.v

SRAM_MODELS = $(PWD)/../ihp_sram/RM_IHPSG13_1P_512x32_c2_bm_bist.v
VERILOG_SOURCES += $(SRAM_MODELS)
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))
VERILOG_SOURCES += $(PWD)/tb_oracle.v

SIM_BUILD = sim_build/oracle
COMPILE_ARGS += -DFUNCTIONAL -I$(SRC_DIR)
TOPLEVEL = tb_oracle
MODULE = test_oracles
COCOTB_TEST_MODULES = test_oracles

include $(shell cocotb-config --makefiles)/Makefile.sim
