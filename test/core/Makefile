# Lockstep test of pemu_core against the Python golden model.
#   make                    one run, seed 1
#   make SEED=7 CYCLES=20000
SIM ?= icarus
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../../src
VERILOG_SOURCES = $(SRC_DIR)/pemu_core.v $(SRC_DIR)/pemu_engine.v
TOPLEVEL = pemu_core
COCOTB_TEST_MODULES = test_lockstep
COMPILE_ARGS += -g2012
include $(shell cocotb-config --makefiles)/Makefile.sim
