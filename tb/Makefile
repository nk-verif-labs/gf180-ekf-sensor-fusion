SIM ?= icarus
GLS ?= 0
TOPLEVEL_LANG ?= verilog
TOPLEVEL = ekf_6dof_top
MODULE = test_ekf_6dof
ifeq ($(GLS),1)
    SIM := icarus
    VERILOG_SOURCES := $(PWD)/timescale.v $(GF180_VERILOG)/primitives.v $(GF180_VERILOG)/gf180mcu_fd_sc_mcu7t5v0.v $(NETLIST)
    COMPILE_ARGS += -DFUNCTIONAL -DUNIT_DELAY=\#0 -gno-specify
    PLUSARGS += +notimingchecks
else
    VERILOG_SOURCES += $(PWD)/../src/ekf_6dof_top.v
endif
ifeq ($(SIM),verilator)
    EXTRA_ARGS += --Wall --Wno-DECLFILENAME
endif
include $(shell cocotb-config --makefiles)/Makefile.sim
