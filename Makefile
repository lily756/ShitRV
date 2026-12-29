ROOT_DIR   := $(CURDIR)
PYTHON     := python3
FPGA_DIR   := $(ROOT_DIR)/fpga/tangnano9k
BUILD_DIR  := $(FPGA_DIR)/build/zeprv_tangnano9k
TAG        ?= phase0
FS_FILE    := $(BUILD_DIR)/impl/pnr/zeprv_tangnano9k.fs

.PHONY: all gen-map gen-ips synth report sim-phase0 flash flash-sram clean

all: gen-map sim-phase0 synth report

gen-map:
	$(PYTHON) scripts/eda/gen_soc_map.py

gen-ips:
	$(PYTHON) scripts/eda/run_gowin.py tcl $(FPGA_DIR)/tcl/gen_ips.tcl --cwd $(FPGA_DIR)

synth: gen-map
	$(PYTHON) scripts/eda/run_gowin.py tcl $(FPGA_DIR)/tcl/build_fpga.tcl --cwd $(FPGA_DIR)

report:
	$(PYTHON) scripts/eda/parse_reports.py --impl $(BUILD_DIR)/impl --tag $(TAG) --check-gate

sim-phase0: gen-map
	$(PYTHON) scripts/eda/run_sim.py phase0

flash:
	$(PYTHON) scripts/eda/run_gowin.py flash $(FS_FILE)

flash-sram:
	$(PYTHON) scripts/eda/run_gowin.py flash $(FS_FILE) --sram

clean:
	rm -rf $(BUILD_DIR) sim/out/obj_*
