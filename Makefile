# Copyright 2026 ETH Zurich and University of Bologna.
# Solderpad Hardware License, Version 0.51, see LICENSE for details.
# SPDX-License-Identifier: SHL-0.51
#
# Questa flow for the testbenches in test/:
#   make compile
#   make sim TB=tb_relobi_to_relaxi SEED=1 FLIP=1
#   make sim TB=tb_relaxi_to_relobi SEED=1 FLIP=1

BENDER ?= bender
VSIM   ?= vsim
BUILD  ?= build
TB     ?= tb_relobi_to_relaxi
SEED   ?= 1
# 1: flip one codeword bit per cycle
FLIP   ?= 0

LOG := $(TB)_flip$(FLIP)_seed$(SEED).log
# Prefix of the result lines of TB
DUT := $(patsubst tb_%,%,$(TB))

.PHONY: compile sim clean

## Compile the sources and the testbenches
compile:
	mkdir -p $(BUILD)
	$(BENDER) script vsim -t axi_obi_test --vlog-arg="-timescale 1ns/1ps -suppress vlog-2583" \
		> $(BUILD)/compile.tcl
	cd $(BUILD) && $(VSIM) -c -do "source compile.tcl; quit" -l compile.log > /dev/null
	@! grep -q '^# \*\* Error' $(BUILD)/compile.log || \
		(echo "Compilation FAILED, see $(BUILD)/compile.log"; exit 1)

## Run testbench TB, the log reports PASS or FAIL
sim:
	cd $(BUILD) && $(VSIM) -c -64 -sv_seed $(SEED) -voptargs=+acc -G/$(TB)/Flip=$(FLIP) \
		-suppress 3009 -suppress 8386 -suppress 13314 $(TB) -do "run -all; quit -f" -l $(LOG) \
		> /dev/null
	@grep -E '^# ($(DUT)|\*\* (Error|Fatal))' $(BUILD)/$(LOG) | head -20
	@grep -q '$(DUT) PASS' $(BUILD)/$(LOG)

clean:
	rm -rf $(BUILD)
