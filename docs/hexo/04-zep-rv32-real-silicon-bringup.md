---
title: 从零造一颗跑 Linux 的 RISC-V SoC（四）：Tang Nano 9K 真机点亮双屏 Linux——攻克 4 个真实硅片硬坑
date: 2026-12-30 10:45:00
tags:
  - FPGA
  - Tang Nano 9K
  - Linux
  - Bring-Up
  - PSRAM
  - RISC-V
categories:
  - FPGA与芯片设计
description: 记录 ZEP-RV32 在真实 Tang Nano 9K (GW1NR-9C) 硅片上 Bring-Up 攻克 4 个真机硬坑，最终单 USB-C 点亮双屏主线 Linux 6.6.75 的全过程与方法论复盘。
---

在芯片与 FPGA 开发里，有一句永恒的名言：**“仿真模型永远比真实硅片温柔。”**

哪怕 Verilator 已经把 8 MB / 40 MB 主线 Linux 6.6.75 和双屏画面全部跑得丝般顺滑，Gowin STA 也拿到了 `0/0` 时序违例，真把比特流灌进 Tang Nano 9K 的那一刻，真实世界还是给我们连着上了 4 堂含金量极高的硅片课。

最终结果先剧透在前面——**单根 USB-C + HDMI、零外接模块，Tang Nano 9K 真机实板完美跑起了 Mainline Linux 6.6.75 双屏异显！**

![Tang Nano 9K 真机实拍：1.14" IPS /dev/fb0 小企鹅终端 + HDMI /dev/fb1 实时仪表盘](/images/zeprv/real_board_linux_dual_display.jpg)
*(注：仓库内对应原图路径为 `docs/images/real_board_linux_dual_display.jpg`)*

<!-- more -->

---

## 一、真机 Bring-Up 攻克的 4 个硅片硬坑

### 硅片坑 #1：Gowin `programmer_cli` 写 `embFlash` 报错 `0x00035421`
第一次把全芯片比特流固化到 `GW1NR-9C` 片内 `embFlash` 时，Gowin 官方命令行 `programmer_cli --run 5` 在擦除完毕后直接抛错：

```text
Status Code is: 0x00035421
Error: Program failed (Verify Failed at 0)
```

虽然写 SRAM（`--run 2`）正常，但断电就会丢。定位为 macOS 下 `programmer_cli V1.9.12` 对 Tang Nano 9K BL702 FT2CH 桥的兼容问题。果断通过 Homebrew 安装 **`openFPGALoader`**，一句命令解决问题：

```bash
openFPGALoader -b tangnano9k -f zeprv_soc_9k.fs
```

13 秒写入完毕，`CRC check: Success`，再也没翻过车。

---

### 硅片坑 #2：上电只有 LED0 在闪，UART0 彻底沉默（`psram_init_calib = 0`）
比特流写进板子后，我盯着板子汇报：“**只有一个灯在闪，其他都是灭的**”——LED0 闪说明 36 MHz `sys_clk` 已经跑起来了，但 LED1（`psram_init_calib`）灭着，说明片内 8 MB SiP PSRAM 死活校准不过！

我把高云官方的 **`Gowin_PSRAM_Memory_Interface_HS_RefDesign`** 甩给 AI 逐行比对，立刻挖出了 `GW1NR-LV9QN88PC6/I5`（QFN88P 封装）的一个隐秘硅片物理特性：
- 这颗芯片片内封装了两颗 8-bit `W955D8MBYA` PSRAM Die；
- **Die 1 的差分时钟引脚（`p2-8`/`p2-7`）在封装内部是物理反相的！**
- 因此 `psram_define.v` 必须补上 `` `define clock_reverse ``、`` `define CK0_SINGLE ``、`` `define CK1_DIFF ``，且 `psram_param.v` 必须设 `C1_Reverse_Clk = "true"`！

补上这几行定义重新生成 IP 并综合烧录，板子一上电 **LED1 瞬间常亮**，BL702 串口立刻吐出清脆的开机心跳：

```text
ZP
[ZEP-RV32] BootROM
```

那一刻，我们自研的 `zeprv_core` CPU、4 KB BootROM、36 MHz 时钟、BL702 UART0 和片内 8 MB SiP PSRAM 首次在真实硅片上集体苏醒！

---

### 硅片坑 #3：BootROM 压栈挂死 & 下载协议包全报 CRC 错误
正准备通过串口往板载 Flash 刷 Linux 镜像，却撞上一个极其诡异的现象：串口回显的 `seq`、`len` 全都正确，但无论发什么包，BootROM 算出的 CRC 全都不匹配；稍微多加 12 字节诊断代码后，甚至直接卡死在 `[ZEP-RV32] BootROM` 之后！

反汇编 `bootrom_main` 入口，一眼看到函数开头有 **7 条连续的 `sw` 压栈指令**；而我们的 D-Cache 是 **Write-Through**，意味着 7 条 `sw` 会连续向片内 PSRAM 发出 7 次写请求！

再翻出高云 **`IPUG943` 手册** 与官方 `psram_test.v` 一核对，真相大白：
- 高云 `PSRAM_Memory_Interface_HS_Top` 在 `burst16` 模式下，要求**任意两次连续 `cmd_en` 之间的最小命令间隔 `Tcmd >= 14` 个 `clk_out` 周期**（`psram_test.v` 里直接用 `TCMD16 = 15` 强约束）！
- 而我们原先的 [psram_axi4.sv](https://github.com/lily756/ShitRV/blob/main/rtl/soc/psram_axi4.sv) 写完 4 拍后仅隔 5~6 个周期就发了下一条命令，还把 `cmd_en` 用 `cmd_rdy` 组合门控，导致连续压栈直接撞烂了 PSRAM 状态机！

解决方案一石二鸟：
1. 在 `psram_axi4.sv` 加入 4-bit `tcmd_cnt = 14` 冷却计数器，并把 `cmd_en` 改成纯寄存状态输出（完全对齐 `psram_test.v`）；
2. 利用 `SDPX9B` 36-bit BSRAM 高 4 位打包字节写掩码省回 ~75 LUT4，顺利通过 8,640 LUT 装箱和时序收敛（`8,399 LUT4`, `37.686 MHz`, `WNS = +1.243 ns`）。

重新烧录实测 8 MB SiP PSRAM 完整读写校验（先写满 4 KB 驱逐整个 D-Cache 再回读）：

```text
PING: SYS_BOOT=0x00000803 JEDEC=0x856016 RAM=8MB
16B byte-lane: match=True
  exp=11223344556677889abcdef0a55ac33c
  got=11223344556677889abcdef0a55ac33c
8 KB PSRAM D$-evict R/W: blk0_errs=0/4096 blk1_errs=0/4096
```

**8,192 字节全通道逐字节回读，0 误码！**

---

### 硅片坑 #4：JTAG 刷外部 Flash 要 2.5 小时 → 自研 BL702 串口零误差烧录
想用 `openFPGALoader --external-flash` 刷 4 MB `flash_xip.bin` 时，3 分钟才走 2.16%（按这速度得刷 2.5 小时）。

还好我们早在设计阶段就留了后手——**BootROM 自带 BL702 UART0 CRC32 下载协议**，搭配零第三方依赖的 [zep_loader.py](https://github.com/lily756/ShitRV/blob/main/scripts/host/zep_loader.py)（跳过全 `0xFF` 空白扇区，同时顺手修掉了 macOS 64 位下 `IOSSIOSPEED` 应为 8 字节 `0x80085402` 的细节）。

单扇区擦/写/18 MHz `0x3B` Dual-Output XIP 硬件 CRC32 一发通过后，直接以 115200 bps 稳态刷入全部 **664 个非空 4 KB 扇区（2,656 KB）**：

```text
  [664/664] 2656 KB programmed (8.8 KB/s)
[zep_loader] Verifying CRC32 over programmed Flash sectors ...
[zep_loader] Flash CRC32 verified 100% OK!
```

---

## 二、终章时刻：单 USB-C 点亮双屏主线 Linux 6.6.75

引导指令刚发出去，BL702 串口瞬间倾泻出熟悉的字符：

```text
[ZEP-RV32] Linux XIP Boot
OpenSBI v1.5.1
...
Boot HART Base ISA        : rv32imac
Linux version 6.6.75 ...
Machine model: ZEP-RV32 Linux Dual-Display SoC on Sipeed Tang Nano 9K (GW1NR-9C)
SBI specification v2.0 detected
earlycon: uart8250 at MMIO32 0x10000000
mmc0: host does not support reading read-only switch, assuming write-enable
EXT2-fs (mmcblk0): warning: mounting unchecked fs
```

紧接着，桌上的两块屏幕同时亮了：
- **掌心上的 1.14" ST7789 IPS (`/dev/fb0`)**：一只无比清晰的彩色 **Linux Tux 企鹅**赫然出现，下方 `fbcon` 打印出 `6.6.75`、`MemTotal: 6656 kB`、`MemFree: 4380 kB`、`/dev/fb0`、`/dev/fb1`、`/dev/mmcblk0`；
- **背后的 HDMI 采集卡 (`/dev/fb1`, 640×480@60)**：同步渲染出深蓝底色的 `ZEP-RV32 LINUX 6.6` 实时监控仪表盘与底部彩虹渐变条！

---

## 三、回头看：为什么“人 + AI”能走完从 0 到真实硅片的全流程？

整个项目已完整开源在 [github.com/lily756/ShitRV](https://github.com/lily756/ShitRV)。复盘这几天从一句想法到真实芯片点亮 Linux 的经历，有三点体会特别深刻：

1. **人类做好“总架构师 + 实验室的眼睛和手”**：不需要手敲每一行 SystemVerilog，但在关键十字路口拍板（标准 AXI4/APB3、砍 UEFI、4× QPI PSRAM、单 USB-C BL702），以及在真板阶段观察 LED/屏幕现象、提供原厂 RefDesign、配合按键复位，每一步都直击要害。
2. **AI 跑通“全栈实现 + 自动化验证闭环”**：把 RTL、Verilator 仿真、102 项 ISA 回归、无头 Gowin EDA 17 轮 PPA 收敛、Linux 6.6 XIP 补丁与串口烧录工具串成自动化流水线，所有结论都用真实仿真波形、STA 报告和硬件回读数据说话。
3. **分层验证 + `/learn` 持续沉淀**：Phase 0 摸清物理引脚 → Phase 1–5 仿真全通 → Phase 6 专注真实硅片差异，并把踩过的每一个硬件坑固化进工作区 `AGENTS.md` 与专属 Skills，保证后续继续折腾（比如焊上 4 颗 2.5 元 `ESP-PSRAM64H` 扩容到 40 MB、跑轻量 GUI）时绝不重踩旧坑。

一颗装在 8,640 LUT4 里、能跑主线 Linux 6.6 与双屏异显的自研 RISC-V SoC，就这样从零诞生了。
