---
name: gowin-tangnano9k-eda
description: >-
  Run headless Gowin EDA synthesis/P&R (`gw_sh`), parse PPA/timing gates,
  program Tang Nano 9K (`GW1NR-9C`) via `openFPGALoader` / `programmer_cli`,
  and flash external SPI Flash over BL702 UART0 on macOS without third-party
  serial libraries. Use when synthesizing, optimizing timing/area, or flashing
  Tang Nano 9K bitstreams or firmware.
---

# Gowin Tang Nano 9K Headless EDA & BL702 Bring-Up

## 1. Headless Gowin EDA on macOS (`gw_sh` & `programmer_cli`)
- Invoke via `scripts/eda/run_gowin.py` (sets `DYLD_FRAMEWORK_PATH`, `DYLD_LIBRARY_PATH`, and `QT_QPA_PLATFORM=offscreen` against `GOWIN_APP`, default `/Volumes/SSB/Applications/GowinIDE.app`).
- Regenerate encrypted `PSRAM_HS` IP from `.ipc` before first synthesis:
  - `make gen-ips` (runs `fpga/tangnano9k/tcl/gen_ips.tcl`)
- Synthesize, place-and-route, and verify PPA/timing gate:
  - `make synth-soc && make report-soc TAG=<tag>`
  - Check `reports/ppa_dashboard.md` for `LUT4 <= 8640`, `BSRAM <= 26`, `Setup/Hold Viol = 0/0`, `WNS >= 0`.

## 2. Area & Timing Closure Patterns on `GW1NR-9C` (8,640 LUT4)
- Keep CPU single-issue (`DUAL_ISSUE=0`, `ENABLE_BTB=0`) with shared ALU for RV32A atomics and 4 KB VIPT I$/D$ to leave ~2,500 LUT4 for AXI4/APB3 + PSRAM + Dual-Display.
- Move small staging/burst buffers (e.g., `psram_axi4` 8×32-bit buffer) into dual-bank BSRAM (`depth=16`, `syn_ramstyle="block_ram"`) instead of FF/LUT arrays to save ~500+ LUT4.
- Trim unused peripheral width (e.g., `gpio WIDTH=8` matching physical pins) when near 98% LUT4 congestion to recover routing slack.

## 3. Programming Tang Nano 9K & Zero-Dependency BL702 Serial
- **Gowin `programmer_cli` macOS `embFlash` Gotcha**: On Tang Nano 9K (BL702 FT2CH JTAG), `programmer_cli V1.9.12` `--run 5/6` (`embFlash`) fails with `Status Code: 0x00035421` (`Verify Failed at 0`) even though `--run 2` (SRAM) succeeds (`0x0003F020`). Always use **`openFPGALoader`** for persistent `embFlash` and external SPI Flash programming:
  - FPGA `embFlash` (persistent): `openFPGALoader -b tangnano9k -f <bitstream.fs>`
  - FPGA SRAM (fast debug): `openFPGALoader -b tangnano9k <bitstream.fs>` or `make flash-soc-sram`
  - Onboard 4 MB P25Q32U external SPI Flash: `openFPGALoader -b tangnano9k --external-flash sim/out/flash_xip.bin`
- **BL702 USB Serial Port Mapping on macOS**:
  - `/dev/cu.usbserial-*0` = MPSSE JTAG (returns `0xFA` to arbitrary bytes)
  - `/dev/cu.usbserial-*1` = UART0 (Pin 17 FPGA TX / Pin 18 FPGA RX)
- **Zero-Dependency High-Speed Serial on macOS**:
  - `scripts/host/zep_loader.py` falls back to POSIX `termios` + `select` and sets non-standard high baud rates (e.g., `1125000` / `2250000` bps) via `fcntl.ioctl(fd, 0x80045402, struct.pack("I", baud))` (`IOSSIOSPEED`), requiring zero `pip install`.
- **UART0 Flash Programming**:
  - Hold `S2` (Pin 3) and tap `S1` (Pin 4) to force BootROM download mode, then run:
    `python3 scripts/host/zep_loader.py flash --port /dev/cu.usbserial-21101 --baud 1125000 --file sim/out/flash_xip.bin`
