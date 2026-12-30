---
title: 从零造一颗跑 Linux 的 RISC-V SoC（三）：主线 Linux 6.6.75 Flash XIP、musl 根文件系统与双屏异显
date: 2026-12-30 10:30:00
tags:
  - Linux
  - RISC-V
  - XIP
  - OpenSBI
  - musl
  - Verilator
categories:
  - FPGA与芯片设计
description: 详解在 8 MB 内存极限下移植主线 Linux 6.6.75 RV32 Sv32 Flash XIP 内核、OpenSBI v1.5.1、musl+BusyBox 根文件系统与双帧缓冲异显的完整踩坑笔记。
---

在只有 **8 MB 片内 PSRAM** 的 FPGA SoC 上跑**带完整 MMU 的主线 Linux 6.6**（而不是裁掉虚拟内存的 uClinux），听起来近乎极限挑战：
- OpenSBI v1.5.1 占用高地址空间（含 1 MB NAPOT 对齐）；
- 两个独立硬件帧缓冲（HDMI 320×240 RGB565 + IPS 240×135 RGB565）各留出一块无映射保留内存；
- 最后真正交给 Linux 内核管理的 `MemTotal` 只剩 **`6,656 KB`**！

如果按传统方式把内核解压到 RAM 里，光内核代码段和数据段就会吃掉大半内存，根本起不来用户态。我们的破局答案就是 **Flash XIP（`CONFIG_XIP_KERNEL=y`）**。

<!-- more -->

---

## 一、4 MB SPI Flash XIP 分区与内存精算

为了让 CPU 直接从板载 4 MB `P25Q32H` SPI Flash 执行 Linux 内核指令，我们把 [spi_xip.sv](https://github.com/lily756/ShitRV/blob/main/rtl/periph/spi_xip.sv) 做成了 **18 MHz `0x3B` Dual-Output + 32 字节预取器**（吞吐 36 Mbps，顺序取指几乎零停顿），同时设计了一套极度紧凑的 4 MB Flash 与 8 MB PSRAM 布局：

### 4 MB Flash (`0x2000_0000 .. 0x203F_FFFF`)
| 区间 | 大小 | 内容 |
| :--- | :---: | :--- |
| `0x2000_0000 .. 0x203A_FFFF` | 3,776 KB | **Mainline Linux 6.6.75 `xipImage`**（实际仅 2.34 MB，`.text`/`.rodata` 原地执行） |
| `0x203B_0000 .. 0x203F_BFFF` | 304 KB | **OpenSBI v1.5.1 `fw_jump.bin`**（上电由 BootROM 搬运到 RAM） |
| `0x203F_C000 .. 0x203F_FFFF` | 16 KB | **设备树 `zeprv_tangnano9k.dtb`**（BootROM 搬运并按实测内存动态修补为 8 / 24 / 40 MB） |

### 8 MB 片内 SiP PSRAM (`0x8000_0000 .. 0x807F_FFFF`)
| 区间 | 大小 | 用途 |
| :--- | :---: | :--- |
| `0x8000_0000 .. 0x806F_FFFF` | 7,168 KB | Linux 内核 RW `.data`/`.bss`（仅 ~755 KB）+ 页表 + `musl`/BusyBox 用户态 |
| `0x8070_0000 .. 0x8077_FFFF` | 512 KB | OpenSBI v1.5.1 M-Mode 运行区（1 MB 对齐兼容 PMP NAPOT） |
| `0x8078_0000 .. 0x8079_FFFF` | 128 KB | DTB + BootROM 临时栈区 |
| `0x807A_0000 .. 0x807C_FFFF` | 192 KB | **HDMI `/dev/fb1`** 硬件帧缓冲（320×240 RGB565，2× 硬件缩放至 640×480@60） |
| `0x807D_0000 .. 0x807F_FFFF` | 192 KB | **1.14" IPS `/dev/fb0`** 硬件帧缓冲（240×135 RGB565 横屏） |

最终效果惊人：**主线 Linux 6.6.75 跑起双屏 + `fbcon` + `fb1_demo` + BusyBox 后，8 MB 裸板依然还剩约 `4,400 KB` 空闲内存！**

---

## 二、主线 Linux 6.6.75 RV32 XIP 移植踩坑实录

本机使用 Lima Linux VM（`riscv64-linux-gnu-gcc` 交叉编译 `ARCH=riscv` RV32IMAC）编译内核与根文件系统，过程中解决的几个关键内核坑都整理成了干净的 Patch 留在仓库里：

### 1. RV32 Sv32 4 MB 对齐 XIP 补丁 (`0001-riscv32-xip-4m-fix.patch`)
主线 Linux 6.6 的 RISC-V XIP 代码默认更多针对 RV64 测试，在 RV32 Sv32（页表巨页为 **4 MB**）下踩中两个致命点：
- `XIP_OFFSET` 与早期页表映射需要严格满足 4 MB 巨页边界与 `SZ_32M` 偏移；
- `arch/riscv/kernel/head.S` 在 XIP 路径上保存 DTB 指针与重定位时存在 `s1`/`a1` 寄存器踩踏，修正后内核顺利完成 MMU 开启并切入虚拟地址空间。

### 2. `spi-oc-tiny` 原生硬件片选补丁 (`0002-spi-oc-tiny-native-cs.patch`)
板载 TF 卡接在 SPI1（Pins 36..39）上，Linux 侧直接复用主线 `opencores,tiny-spi-rtlsvn2` + `mmc_spi`。给驱动补上原生硬件 CS 控制后，无需额外占用 GPIO 即可稳定挂载 TF 卡 `ext2` 分区。

### 3. Verilator 仿真下抓出的隐藏大坑：`EXT2-fs: deleted inode referenced`
在 Verilator 全系统仿真跑通 Linux 挂载 `rootfs.ext2` 时，突然爆出离奇错误：

```text
EXT2-fs (mmcblk0): error: ext2_lookup: deleted inode referenced: 63
```

排查后发现这是一个非常经典的 SD SPI 协议细节：Linux `mmc_spi` 驱动在 `CMD18` 多块读每个数据块的 CRC16 之后，会额外多发 1 个字节的 `early_status`（对应 SD 规范的 `N_AC` 空闲字节）；我们的仿真模型漏掉了下一个数据块 `0xFE` 令牌前的 `0xFF` 填充字节，导致 `early_status` 把奇数块的数据起始令牌 `0xFE` 吞掉，整个奇数 LBA 全部错位！补齐 `0xFF` 前导字节并在 `CS` 拉高时复位状态机后，8 MB 与 40 MB 双模式 Linux 一次性跑通！

---

## 三、极简 `musl` RootFS 与真双屏异显 (`/dev/fb0` + `/dev/fb1`)

用户态采用 **静态链接 `musl 1.2.5` + `BusyBox v1.36.1`**，打成一个仅 8 MB 的 `rootfs.ext2` 镜像，直接 `dd` 到 TF 卡即可启动。

双屏异显完全通过标准 Linux `simple-framebuffer` 驱动接入，零魔改内核显示框架：
- **`/dev/fb0`（1.14" ST7789 IPS，`240×135`）**：在设备树中声明在首位，Linux `fbcon` 自动绑定到小屏，启动瞬间在掌心大小的 IPS 屏上画出彩色 **Tux 企鹅**与内核/Shell 终端；
- **`/dev/fb1`（HDMI `640×480@60`，内部 `320×240` 2× 缩放）**：开机脚本 `/etc/init.d/rcS` 自动拉起一个用 `musl` 静态编译的零依赖 C 程序 `fb1_demo`（通过 `FBIOGET_VSCREENINFO` 自动适配分辨率并 `mmap` `/dev/fb1`），实时刷新 CPU/总线信息、`/proc/meminfo` 剩余内存与彩虹渐变条。

在 Verilator 全芯片仿真里，我们把两路显示控制器输出的真实像素流直接导出为图片并肉眼核验：
- **8 MB 裸板模式**：IPS `/dev/fb0` 清晰显示 Tux + `=== ZEP-RV32 LINUX 6.6 XIP + MUSL READY ===`，HDMI `/dev/fb1` 显示 `RAM: 6656KB  FREE: 4428KB`；
- **40 MB 双内存模式**：Sv32 页表自动分配到外挂 32 MB `ESP-PSRAM64H`（`0x8096_2000`），实时仪表盘显示 `RAM: 39096KB  FREE: 37036KB`！

| 1.14" IPS `/dev/fb0` (Tux + `fbcon`) | HDMI `/dev/fb1` (8 MB 裸板) | 40 MB 双内存扩展验证 |
| :---: | :---: | :---: |
| ![IPS fb0](/images/zeprv/linux_swap_ips_fb0.png) | ![HDMI fb1](/images/zeprv/linux_swap_hdmi_fb1.png) | ![40MB RAM](/images/zeprv/linux_40mb_ips.png) |

仿真全绿、PPA 归零、文档落库——万事俱备，终于迎来了最刺激的终极考验：**把比特流和 Linux 镜像刷进真实的 Tang Nano 9K 芯片，迎战真实硅片！** 请看终篇。
