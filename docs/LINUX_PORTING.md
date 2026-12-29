# Mainline Linux 6.6.75 RV32 XIP 移植与硬件协同调试笔记

在仅 8 MB 片内 RAM + 4 MB SPI Flash 的 `GW1NR-9C` FPGA 上运行主线 **Linux 6.6.75 (Sv32 MMU + `CONFIG_XIP_KERNEL=y`)** 遇到了多处主线内核 RV32 XIP 缺陷以及若干仅在真实 Linux 启动过程中暴露的微架构/外设边界问题。本文记录全部根因与对应修复，便于复现与后续升级。

---

## 1. 主线 Linux 6.6.75 RV32 XIP 内核修复 (`0001-riscv32-xip-4m-fix.patch`)

主线 Linux 6.6 的 `CONFIG_XIP_KERNEL` 长期主要在 RV64 上测试，在 **RV32 Sv32 + 4 MB Flash** 场景存在 6 个关键问题：

1. **上游 `head.S` 破坏 `dtb_pa` (`a1`)**：
   - `arch/riscv/kernel/head.S` 在 `call __copy_data` 前后只保存/恢复了 `a0` (`hartid`)，却遗漏了 `a1` (`dtb_pa`)，导致 `setup_vm()` 收到 `dtb_pa = 0` 并报 `No DTB passed to the kernel`。
   - **修复**：使用 `mv s1, a1` / `mv a1, s1` 在 `call __copy_data` 前后保存并恢复 `a1`。
2. **`KERNEL_LINK_ADDR` 与 `VMALLOC_END` 布局冲突**：
   - 32 位下默认 `KERNEL_LINK_ADDR = PAGE_OFFSET (0xC000_0000)`，启用 XIP 后 `.text` 与 `.data` 会与线性映射冲突。
   - **修复**：将 32 位 XIP 的 `KERNEL_LINK_ADDR` 设为 `PAGE_OFFSET - XIP_OFFSET` (`0xBE00_0000`)，并将 `VMALLOC_END` 收紧至 `KERNEL_LINK_ADDR`，使 `.text/.rodata` 映射在 `0xBE00_0000` (Flash `0x2000_0000`)、`.data/.bss` 紧贴 `PAGE_OFFSET (0xC000_0000)` (RAM `0x8000_0000`)。
3. **32 位 Sv32 折叠 PMD 蹦床映射错误**：
   - `arch/riscv/mm/init.c` 在 32 位 `setup_vm()` 建立 `trampoline_pg_dir` 时把 `kernel_map.virt_addr` 映射到了 `kernel_map.phys_addr` (RAM) 而非 `kernel_map.xiprom` (Flash)，开启 MMU 瞬间即取指异常。
   - **修复**：32 位 XIP 蹦床改为映射 `kernel_map.xiprom`；并在 `setup_vm_final()` 为 32 位 XIP 显式调用 `create_kernel_page_table(swapper_pg_dir, false)` 保留 Flash XIP 映射，同时避免重复覆盖线性映射。
4. **`__copy_data()` 越界拷贝 `.bss`**：
   - 原实现拷贝 `&_sdata..&_end`，把 Flash 之后的垃圾数据拷入 `.bss` 并超出镜像末尾。
   - **修复**：仅拷贝 `&_sdata..&__bss_start`，并将 `&__bss_start..&__bss_stop` 清零。
5. **`CONFIG_BUILTIN_DTB` 无提示强制开启**：
   - `arch/riscv/Kconfig` 对 `BUILTIN_DTB` 设置了 `default y if XIP_KERNEL`，导致内核忽略 OpenSBI 传入的动态 DTB。改为 `default n`。
6. **8 MB 内存极致瘦身 (`SECTION_SIZE_BITS = 23`)**：
   - 32 位 `SPARSEMEM` 默认 `SECTION_SIZE_BITS = 27` (128 MB)，在 8 MB 板上浪费近 1 MB `mem_map` 元数据。改为 `23` (8 MB) 后，内核 `.data+.bss` 仅占 **755 KB**，8 MB 裸板开机仍有 **6,616 KB 可用（用户态跑完 BusyBox + `fb1_demo` 仍余 4,520 KB）**。

---

## 2. OpenCores Tiny-SPI + `mmc_spi` TF 卡驱动适配 (`0002-spi-oc-tiny-native-cs.patch`)

- `rtl/periph/spi_master.sv` 在 `0x14` 提供原生 `CS_CTRL` 寄存器，免去了 Linux GPIO CS 垫片。
- 补丁 `0002-spi-oc-tiny-native-cs.patch` 为 `drivers/spi/spi-oc-tiny.c` 添加 `tiny_spi_chipselect()`，并将轮询路径改为与单级移位硬件严格匹配的逐字节全双工同步收发。
- Verilator `SdSpiModel` 完整实现了 SD SPI 规范的 `N_CR` (`0xFF`) 与数据块前 `N_AC` (`0xFF`) 间隔字节（解决 `mmc_spi` 多块读 `CMD18` 时 `early_status` 吞掉下一块 `0xFE` 令牌的问题）以及 CRC16-CCITT 校验。

---

## 3. OpenSBI v1.5.1 与启动参数要点

- **NAPOT PMP 对齐**：OpenSBI `sbi_domain_init()` 对固件 PMP 区域要求 2 的幂对齐；将 `FW_TEXT_START` 定在 **`0x8070_0000`**（1 MB 对齐），配合 `FW_JUMP_ADDR=0x20000000`、`FW_JUMP_FDT_ADDR=0x80780000` 完美通过。
- **`earlycon` 波特率**：命令行使用 `earlycon=uart8250,mmio32,0x10000000`（不附带 `,115200n8`），沿用 BootROM 基于 36 MHz 配置好的分频器 `DLL=20`，避免 `earlycon` 按 1.8432 MHz 误改分频。

---

## 4. Linux 启动暴露并修复的两项真实硬件微架构 Bug

1. **`CSR_SATP` 写入后未冲刷取指流水线 (`rtl/core/zeprv_core.sv`)**：
   - Linux `relocate_enable_mmu` 写入 `satp` 后立刻执行 `auipc` 依赖 `stvec` 虚拟地址陷阱；原流水线未在 `satp` 写入时触发重取指，导致预取的物理地址指令继续执行并陷入死循环。
   - **修复**：将 `ex0_satp_wr_raw` 并入流水线重定向与 `sfence_vma_pulse`，`102/102` ISA 回归及 Linux Sv32 MMU 切换一次通过。
2. **外挂 4× `ESP-PSRAM64H` 子字写入掩码 (`rtl/soc/qspi_psram_ext.sv`)**：
   - QPI PSRAM 无字节写使能引脚，早期版本忽略 `s_axi_wstrb` 导致 40 MB 模式下 Linux 解压 DTB 字符串时字节写 `sb` 覆盖整字。
   - **修复**：在 `qspi_psram_ext.sv` 中实现单字 QPI **Read-Modify-Write**（`0xEB` 读回 → 按 `wstrb` 合并字节 → 1 周期 `t_CPH` 间隔 → `0x38` 写回），40 MB 模式下 Linux 稳定在外挂内存分配 Sv32 页表并运行用户态。
