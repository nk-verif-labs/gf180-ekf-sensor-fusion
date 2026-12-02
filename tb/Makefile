SIM ?= icarus
TOPLEVEL_LANG ?= verilog
VERILOG_SOURCES += $(PWD)/../src/ekf_6dof_top.v
TOPLEVEL = ekf_6dof_top
MODULE = test_ekf_6dof
ifeq ($(SIM),verilator)
    EXTRA_ARGS += --Wall --Wno-DECLFILENAME
endif
include $(shell cocotb-config --makefiles)/Makefile.sim
