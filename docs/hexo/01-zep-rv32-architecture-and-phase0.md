---
title: 从零造一颗跑 Linux 的 RISC-V SoC（一）：15 轮架构共创与 Tang Nano 9K 双屏摸底
date: 2026-12-30 10:00:00
tags:
  - RISC-V
  - FPGA
  - SoC
  - Tang Nano 9K
  - AI辅助芯片设计
categories:
  - FPGA与芯片设计
description: 在一块仅有 8,640 LUT4 的 Sipeed Tang Nano 9K 上，通过人机协同完成 ZEP-RV32 Linux 双屏 SoC 的架构定调、规格收敛与 Phase 0 真板物理摸底。
---

手头有一块闲置的 **Sipeed Tang Nano 9K**（高云 `GW1NR-LV9QN88PC6/I5`），芯片里塞了 **8,640 个 LUT4、6,480 个 FF、26 块 BSRAM、2 个 rPLL**，片内封装了 64 Mbit（8 MB）SiP PSRAM，板载 32 Mbit（4 MB）SPI Flash、TF 卡槽、HDMI 接口，还配了一块 1.14 寸 ST7789 IPS 小屏。

某天突然冒出一个很极客的念头：**能不能在这颗连 9K LUT 都不到的小 FPGA 上，完全靠和 AI 协同，走一遍“架构设计 → RTL 编写 → Verilator 仿真 → 自动化 PPA 优化 → 主线 Linux 移植 → 真机上板”的全流程，造出一颗带 MMU、能跑主线 Linux 且支持双屏异显的 RV32 SoC？**

这是整套实战记录的第一篇：**我们如何用 15 轮对话收敛出芯片规格，并在写 CPU 之前先用 769 LUT 跑通真板双屏物理通路。**

<!-- more -->

---

## 一、15 轮 `/plan` 对话里“聊”出来的芯片架构

做芯片最怕还没想清楚边界就埋头写 Verilog——尤其是在 8,640 LUT4 这种寸土寸金的 FPGA 上，多一个非必要特性就可能把整个工程撑爆。开工前，我把想法一点一点抛给 AI，做了 5 个关键架构拍板：

### 1. 处理器核：追求 IPC 与主频的甜点，支持 Flash XIP
最初的期望很贪心：尽量配置多发射、I/D Cache、支持 MMU 和原子指令（跑主线 Linux 刚需 `RV32IMAC + Sv32`），并且支持内核从板载 4 MB SPI Flash **XIP（Execute-In-Place，原地执行）**，把宝贵的 8 MB PSRAM 留给内核数据结构与用户态进程。

我们没有一开始就硬拍微架构，而是约定把**发射宽度（单发射/双发射）和分支预测器（BTB）全部做成参数化开关**，后面跑自动化 DSE（设计空间探索），用真实的“IPC × Fmax”和 LUT 占用率说话。

### 2. 片上互联：坚持标准 AMBA AXI4 + APB3
虽然 Wishbone 或私有总线更省面积，但为了后续增减外设足够规范，我们咬牙锁定了标准 **AMBA AXI4（3×5 稀疏交叉开关）+ AMBA APB3（12 从设备）**。事实证明这是非常正确的决定——后续挂 DMA、双路显示扫描引擎和外挂内存桥时接口非常清爽。

### 3. 启动链做减法：砍掉 U-Boot UEFI，直奔 OpenSBI + XIP
讨论过程中一度想过要不要支持 UEFI，但 U-Boot + UEFI 既占 Flash 空间又拖慢启动，对 8 MB 内存的嵌入式 Linux 毫无必要。最终敲定极简启动链：

```text
4 KB 片上 BootROM (BSRAM)
   └──> 复制 OpenSBI v1.5.1 + DTB 到 PSRAM 高地址
          └──> 跳转 OpenSBI (M-Mode)
                 └──> 引导 4 MB SPI Flash 中的 Mainline Linux 6.6.75 XIP (S-Mode)
                        └──> SPI TF 卡挂载 musl + BusyBox ext2 根文件系统
```

### 4. “双内存合体”脑洞：8 MB 裸板起步，外挂 4 颗 PSRAM 自动扩到 40 MB
8 MB 跑 Linux 虽然够用，但终究捉襟见肘。我看了一下芯片剩余的 3.3V IO 引脚，突然想到市面上 **ESP-PSRAM64H**（64 Mbit = 8 MB QSPI/QPI PSRAM）只要 2.5 元一片，每颗只需 6 根线——如果共用时钟和 8-bit 数据总线，仅用 **11 根 IO** 就能挂 **4 颗（2 Rank × 8-bit Dual-QPI = 32 MB）**！

于是我们敲定了一套**统一的双内存架构**：
- **裸板开箱即用**：不焊任何外接芯片时，仅靠片内 8 MB SiP PSRAM 就能完整启动 Linux + 双屏异显；
- **即插即用扩容**：焊上 2 颗或 4 颗 `ESP-PSRAM64H` 后，BootROM 上电发送 `0x9F` 自动探测 Rank 0 / Rank 1，并动态修补设备树（DTB）里的 `/memory` 节点，Linux 无缝识别 **8 MB / 24 MB / 40 MB** 连续物理内存！

### 5. 单根 USB-C 极简调试：复用板载 BL702，砍掉 USB IP
最开始曾打算引入开源 USB-Device IP 做串口调试与固件下载，但随后想到 Tang Nano 9K 板载的 **BL702** 已经自带 USB-JTAG 和 USB-UART0（Pin 17/18）。直接去掉 USB IP，由 4 KB BootROM 实现带 CRC32 校验的高速串口烧录协议 + `S2` 强制下载按键，整块板子就能做到**零外接模块、单根 Type-C 线完成烧录、调试和启动 Linux**！

---

## 二、锁定系统架构与地址空间

经过 15 轮收敛，整颗 **ZEP-RV32** SoC 的顶层架构正式定稿：

```mermaid
flowchart LR
  subgraph Core["ZEP-RV32 CPU (36 MHz)"]
    CPU["zeprv_core<br/>RV32IMAC + Sv32 MMU<br/>4KB I$ + 4KB WT D$"]
  end

  subgraph Masters["AXI4 Masters"]
    M0["M0: HDMI Scanout<br/>640x480@60"]
    M1["M1: AXI4 DMA +<br/>ST7789 Auto-Scan"]
    M2["M2: CPU Core"]
  end

  XBAR["AMBA AXI4 Crossbar<br/>32-bit Sparse 3x5"]

  subgraph Slaves["AXI4 Memory Slaves"]
    S0["S0: 4KB BootROM<br/>0x0000_0000"]
    S1["S1: 4MB SPI Flash XIP<br/>0x2000_0000 (0x3B Dual)"]
    S2["S2: 8MB SiP PSRAM<br/>0x8000_0000 (Gowin HS)"]
    S3["S3: 32MB Ext QPI PSRAM<br/>0x8080_0000 (Optional)"]
    S4["S4: AXI4-to-APB3 Bridge"]
  end

  subgraph APB["AMBA APB3 (12 Slaves)"]
    P1["CLINT / PLIC / SysCtrl / DM"]
    P2["UART0 (BL702) / GPIO / AdvTimer"]
    P3["SPI0 XIP / SPI1 TF / SPI2 IPS / HDMI / DMA"]
  end

  CPU --> M2
  M0 --> XBAR
  M1 --> XBAR
  M2 --> XBAR
  XBAR --> S0 & S1 & S2 & S3 & S4
  S4 --> P1 & P2 & P3
```

同时定下几条贯穿全项目的**Tang Nano 9K 硬件安全红线**：
1. 绝不关闭 JTAG（`-use_jtag_as_gpio 0`），防止板子变砖；
2. Bank 3 上的按键（`btn_s1_n`/`btn_s2_n`）、6 颗 LED 与片内 SiP PSRAM 引脚严格约束为 `LVCMOS18`；
3. HDMI TMDS 差分对严格使用 `LVCMOS33D` + `OSER10` + `ELVDS_OBUF`；
4. 全部 EDA 构建通过 macOS 本地无头调用 Gowin `gw_sh` 驱动，每次提交自动输出 LUT/FF/BSRAM/WNS/WHS 门禁报告。

---

## 三、Phase 0：先用 769 LUT 在真板上点亮双屏

正式写 CPU 之前，我们采用硬件工程最稳妥的策略——**Phase 0 物理通路摸底**：只放双 rPLL（`27 MHz → 126/25.2 MHz` HDMI 像素时钟）、LED 心跳、HDMI 彩条发生器和 1.14" ST7789V3 IPS 驱动，总共只占 **769 LUT4（8.9%）**。

这段短短三轮的人机协作非常典型：
- **第 1 轮（`phase0`，769 LUT）**：烧进板子，我瞄了一眼回复：“**屏幕没亮啊**”。
- **第 2 轮（`phase0_ips_fix`，854 LUT）**：我进一步回报板上现象：“**一个慢闪的 LED、一个常亮、三个灭、一个快闪；IPS 背光亮但没输出，HDMI 采集卡有输出、彩条在动**”。这一下子把时钟、复位、PLL 和 HDMI 全部排除了，问题精准锁死在 ST7789V3 的 SPI 驱动上。
- **第 3 轮（`phase0_ips_24mhz`，887 LUT）**：我提出“**降到 30fps 看看**”。AI 立刻砍掉高频率 ODDR 时钟驱动，改为**纯触发器逻辑驱动 18–24 MHz SPI**，并严格对齐 Sipeed 实板验证过的 ST7789V3 初始化序列、`RST_N`/`SLPOUT` 延时与 `CASET 40..279`、`RASET 53..187` 偏移窗口。

重新综合烧录，**HDMI 彩条与 1.14" IPS 屏同时清晰点亮！**

物理世界最容易玄学报错的两个显示接口和时钟树已经彻底摸清。接下来，我们就要把一颗完整的 `RV32IMAC + Sv32 MMU` 处理器和全套工业总线塞进剩下的 8,000 个 LUT4 里——详见下一篇《自研 RV32IMAC+Sv32 核与 8,640 LUT 下的 17 轮 PPA 极限收敛》。
