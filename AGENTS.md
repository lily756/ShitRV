---
description: ZEP-RV32 (Sipeed Tang Nano 9K / GW1NR-9C) hardware safety, silicon invariants, and verification rules.
---

# ZEP-RV32 Workspace Engineering Guardrails

## 1. Tang Nano 9K (`GW1NR-LV9QN88PC6/I5`) Hardware & Silicon Safety
- **NEVER brick JTAG**: Keep `-use_jtag_as_gpio 0` in all Gowin Tcl scripts.
- **Bank 3 Voltage Strictness**: `btn_s1_n` (Pin 4), `btn_s2_n` (Pin 3), `led_n[5:0]` (Pins 10–16), and internal SiP PSRAM signals MUST remain `LVCMOS18`.
- **HDMI TMDS**: Always constrain TMDS pairs to `LVCMOS33D` driven via `OSER10` + `ELVDS_OBUF`.
- **Internal 8 MB SiP PSRAM**: Use Gowin `PSRAM_Memory_Interface_HS_Top` (`W955D8MBYA`) with `` `define clock_reverse ``, `CK0_SINGLE`, `CK1_DIFF`, and `C1_Reverse_Clk="true"` (Die 1 `p2-8`/`p2-7` differential clock is physically swapped on `GW1NR-LV9QN88PC6/I5`); derive `sys_clk` directly from `clk_out` (`memory_clk / 2`).
- **1.14" ST7789V3 IPS Timing**: Drive SPI with **pure flip-flop logic at ≤ 18–24 MHz** (`sys_clk / 2`) rather than ODDR high-speed clocks; always preserve the verified Sipeed ST7789V3 init sequence, `CASET 40..279`, `RASET 53..187`, and `RST_N`/`SLPOUT` delays.

## 2. Locked Architecture & Feature Scope
- **Standard Interconnect**: Retain full **AMBA AXI4 + AMBA APB3**; do not downgrade to non-standard ad-hoc buses.
- **Dual-Memory Support**: Must boot cleanly on bone-stock **8 MB** internal PSRAM and auto-expand to **24 / 40 MB** when external 4× `ESP-PSRAM64H` (Dual-QPI with byte-granular RMW) is populated.
- **Boot & Debug**: Single-USB-C via onboard BL702 (JTAG + UART0 Pins 17/18 + Force-Download `S2`/Pin 25). Do not add USB IP or UEFI.
- **Dual Displays**: Maintain independent `/dev/fb0` (1.14" ST7789 IPS `fbcon`) and `/dev/fb1` (HDMI 640×480@60).

## 3. Verification & Repository Hygiene
- **No Unverified Claims**: Never declare RTL, timing, firmware, or display fixes complete without fresh Verilator regression, Gowin `gw_sh` STA (`0` setup/hold violations), or visually inspected rendered frames (`read_file`).
- **No Proprietary IP or Bloat in Git**: Never commit generated encrypted Gowin vendor `.v` IP files (e.g., `psram_code.v` with `pragma protect`), `.fs` bitstreams, raw `.ppm` frames, or multi-MB `.bin`/`.ext2` images. Track only `.ipc` configs and regenerate via `make gen-ips`.
