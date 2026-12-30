ROOT_DIR     := $(CURDIR)
PYTHON       := python3
FPGA_DIR     := $(ROOT_DIR)/fpga/tangnano9k
PHASE0_BUILD := $(FPGA_DIR)/build/zeprv_tangnano9k
SOC_BUILD    := $(FPGA_DIR)/build_soc/zeprv_soc_9k
TAG          ?= final_tapeout_v1
PHASE0_FS    := $(PHASE0_BUILD)/impl/pnr/zeprv_tangnano9k.fs
SOC_FS       := $(SOC_BUILD)/impl/pnr/zeprv_soc_9k.fs
PORT         ?= /dev/cu.usbserial-21101
BAUD         ?= 1125000

.PHONY: all gen-map gen-ips sim-phase0 sim-isa sim-soc sim-linux-8m sim-linux-40m \
        synth-phase0 synth-soc report-soc flash-soc flash-soc-sram load-flash clean

all: gen-map sim-isa synth-soc report-soc

# --- Codegen & Gowin Vendor IP ---
gen-map:
	$(PYTHON) scripts/eda/gen_soc_map.py

gen-ips:
	$(PYTHON) scripts/eda/run_gowin.py tcl $(FPGA_DIR)/tcl/gen_ips.tcl --cwd $(FPGA_DIR)

# --- Verilator Simulation ---
sim-phase0: gen-map
	$(PYTHON) scripts/eda/run_sim.py phase0

sim-isa:
	$(PYTHON) scripts/eda/run_sim.py isa --dual-issue 0 --enable-btb 0

sim-soc: gen-map
	$(PYTHON) scripts/eda/run_sim.py soc --dual-issue 0 --enable-btb 0 --enable-ext-ram 1 \
		--flash sim/out/soc_selftest_flash.bin --sd sim/out/sd_test.img \
		--hdmi-ppm sim/out/soc_hdmi_frame.ppm --ips-ppm sim/out/soc_ips_frame.ppm \
		--expect "ALL SOC TESTS PASS!" --max-cycles 6000000

sim-linux-8m:
	$(PYTHON) scripts/eda/run_sim.py soc --dual-issue 0 --enable-btb 0 --enable-ext-ram 1 \
		--no-ext-ram --flash sim/out/flash_xip.bin --sd sim/out/rootfs.ext2 \
		--hdmi-ppm sim/out/linux_8mb_hdmi.ppm --ips-ppm sim/out/linux_8mb_ips.ppm \
		--expect "=== ZEP-RV32 LINUX 6.6 XIP + MUSL READY ===" --max-cycles 3800000000

sim-linux-40m:
	$(PYTHON) scripts/eda/run_sim.py soc --dual-issue 0 --enable-btb 0 --enable-ext-ram 1 \
		--flash sim/out/flash_xip.bin --sd sim/out/rootfs.ext2 \
		--hdmi-ppm sim/out/linux_40mb_hdmi.ppm --ips-ppm sim/out/linux_40mb_ips.ppm \
		--expect "=== ZEP-RV32 LINUX 6.6 XIP + MUSL READY ===" --max-cycles 3800000000

# --- Headless Gowin Synthesis & Place-and-Route ---
synth-phase0: gen-map
	$(PYTHON) scripts/eda/run_gowin.py tcl $(FPGA_DIR)/tcl/build_fpga.tcl --cwd $(FPGA_DIR)

synth-soc: gen-map
	$(PYTHON) scripts/eda/run_gowin.py tcl $(FPGA_DIR)/tcl/build_full_soc.tcl --cwd $(FPGA_DIR)

report-soc:
	$(PYTHON) scripts/eda/parse_reports.py --impl $(SOC_BUILD)/impl --tag $(TAG) --max-lut-pct 99.0 --check-gate

# --- Real-Board Programming (Tang Nano 9K via BL702) ---
flash-soc:
	$(PYTHON) scripts/eda/run_gowin.py flash $(SOC_FS)

flash-soc-sram:
	$(PYTHON) scripts/eda/run_gowin.py flash $(SOC_FS) --sram

load-flash:
	$(PYTHON) scripts/host/zep_loader.py flash --port $(PORT) --baud $(BAUD) --file sim/out/flash_xip.bin

clean:
	rm -rf $(PHASE0_BUILD) $(SOC_BUILD) $(FPGA_DIR)/build_dse sim/out/obj_*
