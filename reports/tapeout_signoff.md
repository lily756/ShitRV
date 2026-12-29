# ZEP-RV32 工程 Tapeout 签核报告 (Sign-Off Report)

- **项目名称**：`ZEP-RV32` — RV32IMAC + Sv32 MMU Mainline Linux 6.6 XIP Dual-Display SoC
- **目标芯片**：Gowin `GW1NR-LV9QN88PC6/I5` (`GW1NR-9C`，Sipeed Tang Nano 9K)
- **签核标签**：`final_tapeout_v1`
- **日期**：2026-12-30

---

## 1. 签核总览

| 签核维度 | 验收标准 | 实测结果 | 结论 |
| :--- | :--- | :--- | :---: |
| **ISA 功能合规性** | 官方 `riscv-tests` (`rv32ui/um/ua/uc/mi/si`, `-p` & `-v`) | **102 / 102 PASS (100%)** | **PASS** |
| **全 SoC 外设集成** | 40 MB 双内存 + AXI4 DMA + AdvTimer + TF SPI + 双屏 | **5 / 5 Self-Test PASS** | **PASS** |
| **FPGA 面积收敛** | LUT4 ≤ 8,640, FF ≤ 6,480, BSRAM ≤ 26, rPLL ≤ 2 | **8,452 LUT4 (97.82%)**, **3,492 FF (53.9%)**, **22/26 BSRAM**, **2/2 rPLL** | **PASS** |
| **静态时序分析 (STA)** | `sys_clk` ≥ 36.0 MHz, `clk_pix` ≥ 25.2 MHz, 0 Setup/Hold 违例 | **`sys_clk` = 37.089 MHz (`WNS = +0.816 ns`)**, **`clk_pix` = 45.637 MHz**, **`WHS = +0.527 ns`**, **0/0 违例** | **PASS** |
| **Linux 6.6.75 XIP (8 MB 裸板)** | 挂 `rootfs.ext2`，进入 BusyBox Shell，双屏异显视觉核验 | Tux + `fbcon` HDMI (`/dev/fb0`) + `fb1_demo` IPS (`/dev/fb1`, `RAM:6656KB FREE:4520KB`) + `ttyS0` `ash` | **PASS** |
| **Linux 6.6.75 XIP (40 MB 双内存)** | 外挂 32 MB 4× `ESP-PSRAM64H` 自动探测 + 字节 RMW + 用户态运行 | 页表分配至 `0x8096_2000`，IPS 显示 `RAM:39096KB FREE:37036KB` | **PASS** |
| **真板硬件验证 (HIL)** | Phase 0 双屏真板点亮；Phase 6 完整 SoC 比特流烧录与串口联调 | Phase 0 HDMI + 1.14" IPS 真板双屏通过；`zeprv_soc_9k.fs` 已烧录进 `GW1NR-9C` SRAM，待板级 LED/串口联调闭环 | **IN PROGRESS** |

---

## 2. 架构设计空间探索 (DSE) 与最终选型

在 `GW1NR-9C`（8,640 LUT4）严苛面积预算下，通过自动化 Verilator IPC 评测与 Gowin 无头综合探索（详见 [dse_pareto.md](dse_pareto.md)）：

- **双发射 (`M2`)**：纯核心超 8,640 LUT4 无法容纳 SoC。
- **单发射 + 4 KB I$/D$ + 关闭 BTB (`M1+NoBTB`)**：核心面积降至 ~6,043 LUT4，保留完整 **AMBA AXI4 + APB3** 工业总线、外挂 32 MB QPI PSRAM（含 RMW）及双屏扫描引擎后总面积 **8,452 / 8,640 LUT4 (97.82%)**，并一次性达成 **37.089 MHz 零时序违例**。

---

## 3. 自动化 PPA 收敛关键里程碑

详见 [ppa_dashboard.md](ppa_dashboard.md) 与 [iterations.jsonl](iterations.jsonl)：

| 迭代 | 标签 | LUT4 (%) | BSRAM | WNS (ns) | WHS (ns) | 违例 (S/H) | 关键优化内容 |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| 3 | `phase0_ips_24mhz` | 887 (10.3%) | 1/26 | +6.382 | +0.558 | 0/0 | Phase 0 HDMI + ST7789 IPS 真板验证基线 |
| 4 | `round8` | 6,391 (74.0%) | 12/26 | -21.833 | +0.519 | 2757/0 | CPU 首次综合，识别 ALU/TLB 关键路径 |
| 10 | `round12` | 6,085 (70.4%) | 10/26 | -6.809 | +0.539 | 1121/0 | 寄存器堆/Cache/A-ext 复用 `alu0` 面积收敛 |
| 11 | `final_linux_soc` | 8,544 (98.9%) | 22/26 | -1.762 | +0.487 | 47/0 | 合入 `CSR_SATP` 冲刷与外挂 QPI PSRAM 字节 RMW |
| 13 | **`final_tapeout_v1`** | **8,452 (97.8%)** | **22/26** | **+0.816** | **+0.527** | **0/0** | 精简未用高位 GPIO (`WIDTH=16→8`) + 最终 2,392 B BootROM，**时序完全收敛 PASS** |

---

## 4. 软件交付清单

| 交付件 | 路径 | 说明 |
| :--- | :--- | :--- |
| BootROM 源码与预编译 Hex | `sw/bootrom/bootrom.c`, `sw/bootrom/bootrom.hex` | 2,392 / 4,096 B，含 ST7789 初始化、动态内存探测/DTB 修补、CRC32 高速串口烧录 |
| 设备树源码 | `sw/linux/dts/zeprv_tangnano9k.dts` | 完整描述 CPU、CLINT、PLIC、NS16550A、Tiny-SPI `mmc_spi`、`simple-framebuffer` `fb0`/`fb1` |
| Linux 6.6.75 补丁集 | `sw/linux/patches/0001-riscv32-xip-4m-fix.patch`, `0002-spi-oc-tiny-native-cs.patch` | 主线 RV32 Sv32 4 MB XIP 修复 + `spi-oc-tiny` 原生 CS 支持 |
| 内核与根文件系统配置 | `sw/linux/configs/zeprv32_xip_defconfig`, `buildroot_zeprv32_defconfig` | 最小化 XIP 内核（2.34 MB Flash / 755 KB RAM）+ `musl` RootFS |
| 双屏异显演示程序 | `sw/linux/userspace/fb1_demo.c` | 零依赖 `musl` 静态编译，操作 `/dev/fb1` 实时绘制系统信息与 RGB 渐变条 |
| 主机高速烧录工具 | `scripts/host/zep_loader.py` | 零第三方依赖（内置 POSIX/macOS `termios` + `IOSSIOSPEED`），支持最高 2.25 Mbps 与空白扇区跳过 |
