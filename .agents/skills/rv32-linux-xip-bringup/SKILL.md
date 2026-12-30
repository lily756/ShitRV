---
name: rv32-linux-xip-bringup
description: >-
  Build, patch, and debug mainline Linux 6.6 RV32IMAC Sv32 XIP kernels,
  OpenSBI v1.5.1, musl/BusyBox ext2 rootfs, and Verilator full-SoC Linux boots
  (including Dual-Display fb0/fb1 and mmc_spi SD card emulation). Use when
  rebuilding the Linux software stack or debugging RV32 MMU/XIP/SD boot issues.
---

# Mainline Linux 6.6 RV32 Sv32 XIP & Verilator SoC Bring-Up

## 1. Mainline Linux 6.6 RV32 4 MB-Aligned XIP Checklist (`0001-riscv32-xip-4m-fix.patch`)
1. Align `CONFIG_XIP_PHYS_ADDR` on a 4 MB (`PMD_SIZE`) boundary (`0x2000_0000`).
2. **Fix upstream `arch/riscv/kernel/head.S` bug**: save/restore `a1` (`dtb_pa`) in `s1` across `call __copy_data` (upstream only saves `a0`, clobbering `dtb_pa` to 0).
3. **32-bit XIP Virtual Map (`pgtable.h` & `mm/init.c`)**:
   - Set `KERNEL_LINK_ADDR = PAGE_OFFSET - XIP_OFFSET` and `VMALLOC_END = KERNEL_LINK_ADDR`.
   - In `setup_vm()` folded-PMD trampoline, map `kernel_map.xiprom` (not `phys_addr`).
   - In `setup_vm_final()`, call `create_kernel_page_table(swapper_pg_dir, false)` for 32-bit XIP while guarding RAM data remap to `IS_ENABLED(CONFIG_64BIT) || early`.
   - In `__copy_data()`, copy only `&_sdata..&__bss_start` and zero `&__bss_start..&__bss_stop`.
4. Set `BUILTIN_DTB` to `default n` so OpenSBI's dynamically patched DTB is used.
5. Set `SECTION_SIZE_BITS = 23` (8 MB sections) in `sparsemem.h` to save ~1 MB RAM on 8 MB boards.

## 2. OpenSBI, Console & Dual-Display Configuration
- Align OpenSBI `FW_TEXT_START` to a power-of-2 NAPOT PMP boundary (e.g., `0x8070_0000` with `FW_JUMP_ADDR=0x20000000`, `FW_JUMP_FDT_ADDR=0x80780000`) to avoid `sbi_domain_init` returning `-3 (SBI_EINVAL)`.
- Pass `earlycon=uart8250,mmio32,0x10000000` **without** `,115200n8` so `earlycon` keeps BootROM's `sys_clk`-calibrated divisor instead of reprogramming `DLL` for 1.8432 MHz.
- Linux `simple-framebuffer` assigns `/dev/fb0` and `/dev/fb1` strictly by DTS node order (currently ST7789 IPS `0x807D_0000` first as `/dev/fb0` for `fbcon`, HDMI `0x807A_0000` second as `/dev/fb1` for `fb1_demo` auto-sized via `FBIOGET_VSCREENINFO`).
- Remember BusyBox minimal configs may omit `tee`; write boot banners to `/tmp/banner.txt` and `cat` to both `/dev/tty0` and `/dev/ttyS0`.

## 3. Hardware & Verilator SoC Debugging Gotchas
- **`CSR_SATP` Pipeline Flush**: Writing `satp` MUST flush fetched instructions and redirect to `PC + inst_len` (plus TLB invalidate), or `relocate_enable_mmu` executes prefetched physical-PC instructions and loops on `stvec`.
- **External QPI PSRAM Sub-Word Writes**: QPI PSRAM (`ESP-PSRAM64H`) lacks byte-enable pins; AXI4 partial `wstrb` writes MUST execute a 1-word QPI Read-Modify-Write (`0xEB` → lane merge → `t_CPH` gap → `0x38`), or DTB/kernel byte writes corrupt adjacent bytes.
- **Verilator `SdSpiModel` for Linux `mmc_spi`**:
  - Always prepend `N_CR` (`0xFF`) before every command response (R1).
  - Always prepend `N_AC` (`0xFF`) before every `0xFE` data block start token; otherwise `mmc_spi`'s 1-byte `early_status` transfer after CRC16 in `CMD18` multi-block reads swallows Block N+1's `0xFE` and corrupts every odd sector (manifesting as `ext2_lookup: deleted inode referenced`).
  - Return `ILLEGAL_CMD (0x04)` for `CMD5/6/52`, implement 64B `ACMD13`, and reset `resp_q`/FSM state when `cs_n` deasserts.

## 4. Verification Commands
- ISA regression: `make sim-isa` (expect `102/102 PASSED`)
- Full-SoC self-test: `make sim-soc` (expect `ALL SOC TESTS PASS!`)
- Dual-Display Linux sign-off: `make sim-linux-8m` and `make sim-linux-40m`, then convert `sim/out/linux_*_{hdmi,ips}.ppm` to PNG and inspect visually with `read_file`.
