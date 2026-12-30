---
title: 从零造一颗跑 Linux 的 RISC-V SoC（二）：自研 RV32IMAC+Sv32 核与 8,640 LUT 下的 17 轮 PPA 极限收敛
date: 2026-12-30 10:15:00
tags:
  - RISC-V
  - FPGA
  - Verilog
  - PPA优化
  - 时序收敛
categories:
  - FPGA与芯片设计
description: 拆解自研 RV32IMAC + Sv32 MMU 处理器核设计、102/102 riscv-tests 回归验证，以及在 Gowin GW1NR-9C 8,640 LUT4 预算下完成 17 轮自动化 PPA/时序收敛的硬核技巧。
---

上一篇我们用 769 LUT4 在 Tang Nano 9K 真板上打通了 HDMI 与 1.14" ST7789 IPS 双屏物理通路。真正的高难度挑战随即到来：**怎么把一颗能跑主线 Linux 的 `RV32IMAC + Sv32 MMU` CPU、标准 AMBA AXI4/APB3 总线、40 MB 双内存控制器、4 MB Flash XIP、DMA、定时器和双路帧缓冲扫描引擎，全部塞进 8,640 个 LUT4 里，并且实现 `36 MHz` 零时序违例？**

这篇记录从零编写处理器核、跑通 102 项官方 ISA 测试，以及 17 轮无头 Gowin EDA 自动化 PPA 极限压榨的完整过程。

<!-- more -->

---

## 一、自研 `zeprv_core` 微架构与 102/102 ISA 验证

为了兼顾 Linux 功能完整性和极致的 LUT 效率，整颗 `zeprv_core` 由纯 SystemVerilog 从零编写，包含：

- **指令集**：完整 `RV32IMAC_Zicsr_Zifencei`（支持压缩指令 `C` 扩展、乘除法 `M` 扩展、Linux 锁/并发必需的 `A` 原子扩展 `LR.W`/`SC.W`/`AMO*`）；
- **特权级与 MMU**：M / S / U 三级特权模式 + 完整 **Sv32 两级硬件页表遍历（PTW）** + 独立指令/数据 TLB + `SFENCE.VMA` 与 `SATP` 切换冲刷；
- **缓存架构**：**4 KB VIPT I-Cache** + **4 KB Write-Through, Write-No-Allocate D-Cache**（32 字节缓存行，直接复用片上 BSRAM）；
- **外设与总线**：标准 AMBA AXI4（3×5 稀疏交叉开关）+ AMBA APB3（CLINT、16 源 PLIC、NS16550A UART0、GPIO、4 路高级 PWM 定时器、SPI-SD、SPI-XIP、AXI4 Burst DMA、双显示引擎）。

在接入 Linux 之前，先用 Verilator 搭建了全自动 ISA 回归流水线，直接拉取并编译官方 **`riscv-tests`**（覆盖 `rv32ui` / `rv32um` / `rv32ua` / `rv32uc` / `rv32mi` / `rv32si`，同时包含物理地址 `-p` 和 Sv32 虚拟地址 `-v` 测试）：

- **ISA 回归结果**：**`102 / 102 PASS (100%)`**
- **全 SoC 裸机自检**：40 MB 双内存 RMW + AXI4 DMA 突发 + 高级定时器 PWM + SPI TF 卡读扇区 + 双屏出图，**`5 / 5 PASS`**。

---

## 二、DSE 架构甜点探索：为什么放弃双发射与 BTB

一开始我们设计了参数化的 `DUAL_ISSUE` 和 `ENABLE_BTB` 开关，并在 Verilator（跑 CoreMark/ILP 基准）与 Gowin 无头综合之间做了自动 Pareto 扫描：

- **双发射 (`M2`)**：虽然 ILP 有提升，但仅纯 CPU 核心就突破 8,640 LUT4，根本装不下 AXI4 总线、PSRAM 控制器和双屏外设；
- **单发射 + BTB (`M1+BTB`)**：核心与外设加起来在 99%+ 拥塞区，布局布线极难收敛且主频被拖垮；
- **单发射 + 无 BTB + 4 KB I$/D$ (`M1+NoBTB`)**：CPU 核心压到 ~6,000 LUT4 左右，留出 ~2,400 LUT4 给完整 AMBA AXI4/APB3 + 双内存桥 + 双显引擎，并且能稳跑 **36 MHz 以上零违例**——这就是 `GW1NR-9C` 上综合性能最高的真正甜点。

---

## 三、17 轮自动化 PPA 收敛实录

为了避免手动点 GUI 的低效，我们写了一套脚本（`run_gowin.py` + `parse_reports.py`），每次改完 RTL 自动跑无头 `gw_sh` 综合/布局布线，并解析 LUT4、FF、BSRAM、WNS/WHS 和 Top-5 关键路径，写入 `reports/ppa_dashboard.md`。

下面是极具代表性的收敛轨迹：

| 迭代 | 标签 | LUT4 (占比) | FF | BSRAM | WNS (ns) | WHS (ns) | 违例 (S/H) | 门禁 |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 3 | `phase0_ips_24mhz` | 887 (10.3%) | 324 | 1/26 | +6.382 | +0.558 | 0/0 | **PASS** |
| 4 | `round8`（CPU 首次综合） | 6,391 (74.0%) | 2,245 | 12/26 | **-21.833** | +0.519 | **2757/0** | FAIL |
| 10 | `round12` | 6,085 (70.4%) | 2,012 | 10/26 | -6.809 | +0.539 | 1121/0 | FAIL |
| 11 | `final_linux_soc` | 8,544 (98.9%) | 3,524 | 22/26 | -1.762 | +0.487 | 47/0 | FAIL |
| 13 | `final_tapeout_v1` | 8,452 (97.8%) | 3,492 | 22/26 | +0.816 | +0.527 | **0/0** | **PASS** |
| 17 | **`psram_tcmd_v1`（最终真机版）** | **8,399 (97.2%)** | **3,472** | **22/26** | **+1.243** | **+0.453** | **0/0** | **PASS** |

最终三路时钟域全部绿灯签核：
- `xtal_27m`：要求 `27.0 MHz` → 实测 **`84.887 MHz`**
- `sys_clk`（源自片内 `PSRAM_HS` `clk_out`）：要求 `36.0 MHz` → 实测 **`37.686 MHz`**（`WNS = +1.243 ns`, `WHS = +0.453 ns`）
- `clk_pix`（HDMI 像素时钟）：要求 `25.2 MHz` → 实测 **`48.369 MHz`**

---

## 四、在 8,640 LUT 里“挤”出上千个 LUT 的 5 个硬核技巧

能把整颗 Linux 双屏 SoC 塞进 97.2% 的 LUT4 且拿到 `+1.243 ns` 余量，全靠下面这几个精准的微架构级优化：

### 1. 10 个冷 CSR 打包进一块 `16×32` 分布式 RAM（省 ~180 LUT4）
RISC-V 特权架构里 `mscratch`、`sscratch`、`mtval`、`stval`、`pmpcfg0`、`pmpaddr0`、`mtvec`、`stvec`、`mepc`、`sepc` 都是 32-bit 寄存器，单独用触发器 + 大多路选择器实现要吞掉几百个 LUT。我们把这 10 个“冷 CSR”打包进单个 `RAM16SDP4` 分布式 RAM；异常发生时，第 0 拍写 `mepc/sepc`，利用重定向冲刷气泡在第 1 拍顺手写 `mtval/stval`，单写口完美覆盖所有特权操作。

### 2. RV32A 原子指令完全复用主 ALU
Linux 强依赖 `AMOSWAP`/`AMOADD`/`AMOAND`/`AMOOR`/`AMOXOR`/`AMOMIN`/`AMOMAX`，但没必要为原子指令单独例化第二套 32-bit 加减/比较器。把原子读-改-写状态机的运算路由回主 `alu0`，直接省掉上百个 LUT。

### 3. AXI4 交叉开关寄存地址（切碎组合关键路径）
标准 AXI4 Crossbar 如果做纯组合地址译码，会把主设备到 5 个从设备的路径全部串成一条长链。我们在 `XB_IDLE` 寄存仲裁后的 `cur_addr_r`，既消除了组合大扇出，又大幅抬高了 `Fmax`。

### 4. `psram_axi4` 用 `SDPX9B` 36-bit BSRAM 高 4 位打包写掩码（省 ~75 LUT4）
片内 `PSRAM_HS` 用户侧是 64-bit 宽，而 AXI4 是 32-bit。最初用寄存器数组做 8×32-bit 缓冲花了 688 LUT，后来拆成奇偶两个 `16×32` BSRAM 降到了 ~180 LUT；到了真机阶段为了塞进 `Tcmd` 冷却计数器还差 41 LUT 无法布局，我们发现高云 `SDPX9B` BSRAM 原生宽度其实是 **36-bit**（之前只用了 32-bit，每块浪费了 4 位奇偶位）！把每拍的 `wstrb[3:0]` 直接拼接成 `{s_axi_wstrb, s_axi_wdata}` 塞进 36-bit BSRAM，只留 8 个 bit 记录哪些 beat 被写入——**0 新增 BSRAM，凭空省回 ~75 LUT4**，顺带把布局布线直接打通！

### 5. 精简未用到的硬件位宽与写口
- Tang Nano 9K 上只引出了 8 个 GPIO，把 `gpio` 参数从 `WIDTH=16` 裁到 `WIDTH=8`；
- 按 RISC-V/OpenSBI 规范，软件只写 `mtimecmp`/`msip` 而从不写 `mtime`，去掉 `clint` 中 40-bit `mtime` 的 APB 写多路选择器，又轻松省回 ~45 LUT4。

硬件核心与面积时序全部闭环后，下一步就是把 **Mainline Linux 6.6.75 + OpenSBI v1.5.1 + `musl`/BusyBox** 塞进 4 MB Flash XIP 与 8 MB 内存里，并在 Verilator 里先看到双屏小企鹅——详见第三篇。
