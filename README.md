# ZEP-RV32 — Mainline Linux 6.6 XIP Dual-Display RISC-V SoC on Tang Nano 9K

**ZEP-RV32** 是一套面向 **Sipeed Tang Nano 9K (`GW1NR-LV9QN88PC6/I5`, Gowin `GW1NR-9C`: 8,640 LUT4 / 6,480 FF / 26 BSRAM / 2 rPLL)** 的完整自研 **RV32IMAC + Sv32 MMU Linux 双屏异显 FPGA SoC**，采用全流程自动化工程闭环（**RTL 设计 → Verilator 全系统仿真 → Gowin `gw_sh` 无头综合/布局布线 → 自动化 PPA/时序收敛 → 主线 Linux 6.6 XIP + `musl` + BusyBox 移植**）从零构建至时序签核。

---

## 核心特性与签核成果

- **自研处理器核心 (`zeprv_core`)**：`RV32IMAC_Zicsr_Zifencei` + 完整 **Sv32 MMU**（1+1 TLB + 硬件两级页表遍历）+ **VIPT 4 KB I$ / 4 KB Write-Through D$**，通过 **102/102 `riscv-tests` 官方 ISA 套件（100% PASS）**。
- **标准工业总线互联**：完整 **AMBA AXI4（3×5 稀疏交叉开关）+ AMBA APB3（12 从设备）**，含 4 通道 AXI4 Burst DMA、CLINT、PLIC、NS16550A UART0、4 路高级 PWM 定时器、GPIO、SPI TF 卡控制器与双路显示扫描引擎。
- **Flash XIP 主线 Linux 6.6.75**：从板载 4 MB `P25Q32U` SPI Flash (`0x3B` Dual-Output + 32B 预取器) 原地执行 (`CONFIG_XIP_KERNEL=y`) **OpenSBI v1.5.1 + Mainline Linux 6.6.75**，TF 卡 (`spi-oc-tiny` + `mmc_spi`) 挂载静态 `musl 1.2.5` + `BusyBox v1.36.1` `ext2` 根文件系统。
- **8 MB 裸板开箱即用 + 40 MB 双内存即插即用**：
  - 裸板利用片内 **8 MB SiP PSRAM**（官方 Gowin `PSRAM_Memory_Interface_HS_Top`，72 MHz 内存时钟 → 36 MHz `sys_clk`）即可完整启动 Linux 6.6.75 + 双屏异显（开机后仍余 **4,520 KB** 可用内存）。
  - 预留 11-pin 扩展接口，外挂 **4× `ESP-PSRAM64H`（2-Rank × 8-bit Dual-QPI，支持字节级 RMW）** 自动扩展为 **40 MB 连续内存**（BootROM 自动探测 8 / 24 / 40 MB 并动态修补 DTB `/memory`，开机余 **37,036 KB**）。
- **真双屏异显 (`/dev/fb0` + `/dev/fb1`)**：
  - **1.14" ST7789 IPS (`/dev/fb0`)**：240×135 RGB565 横屏，独立 PSRAM 帧缓冲（`0x807D_0000`）+ 18 MHz 纯 FF 硬件自主刷新，默认承载 Linux `fbcon` 控制台、彩色 Tux 与交互式 Shell。
  - **HDMI (`/dev/fb1`)**：640×480@60 Hz（`0x807A_0000`，320×240 RGB565 2× 硬件缩放），运行分辨率自适应实时仪表盘 `fb1_demo`。
- **单根 USB-C 极简调试 (BL702)**：无需外接任何模块，板载 BL702 同时负责 FPGA JTAG 烧录与 UART0（Pin 17/18，支持 115200 bps 至 2.25 Mbps）Linux 控制台 + CRC32 高速固件烧录，带 **S2 / Pin 25 强制下载引脚**。

---

## 真机实拍 — Tang Nano 9K 单 USB-C 启动主线 Linux 6.6.75 双屏异显

![Tang Nano 9K Real Silicon Linux 6.6.75 Dual Display](docs/images/real_board_linux_dual_display.jpg)

> **真实硬件实拍（零外接模块、单根 USB-C + HDMI）**：前景 1.14" ST7789 IPS (`/dev/fb0`) 正在渲染彩色 Tux 与 Linux 6.6.75 `fbcon`（`MemTotal: 6656 kB` / `MemFree: 4380 kB` / `/dev/fb0` `/dev/fb1` `/dev/mmcblk0`）；背景 HDMI 采集卡 (`/dev/fb1`, 640×480@60) 同步运行 `musl` 用户态 `fb1_demo` 实时仪表盘与彩虹渐变条。

---

## 双屏异显仿真签核实拍 (Verilator Full-SoC)

| 1.14" ST7789 IPS `/dev/fb0` (Linux 6.6.75 `fbcon` + Tux) | HDMI `/dev/fb1` (8 MB 裸板实时仪表盘) | 40 MB 双内存模式 (`RAM: 39096KB`) |
| :---: | :---: | :---: |
| ![IPS fb0](docs/images/linux_swap_ips_fb0.png) | ![HDMI fb1](docs/images/linux_swap_hdmi_fb1.png) | ![40MB RAM](docs/images/linux_40mb_ips.png) |
| 小屏 `/dev/fb0`：彩色 Tux + `fbcon` + BusyBox | 大屏 `/dev/fb1`：`RAM: 6656KB  FREE: 4428KB` | 外挂 32 MB 4× `ESP-PSRAM64H`：`FREE: 37036KB` |

---

## FPGA 资源与时序签核 (`psram_tcmd_v1` — Real Silicon Verified)

目标器件：`GW1NR-LV9QN88PC6/I5` (`GW1NR-9C`)，工具链：Gowin EDA `gw_sh` 无头综合/布局布线。

| 指标 | 实测结果 | 目标 / 上限 | 状态 |
| :--- | :---: | :---: | :---: |
| **逻辑资源 (LUT4)** | **8,399 / 8,640** (97.21%) | ≤ 8,640 (100%) | **PASS** |
| **寄存器 (FF)** | **3,472 / 6,480** (53.58%) | ≤ 6,480 | **PASS** |
| **片上 RAM (BSRAM)** | **22 / 26** (84.62%) | ≤ 26 | **PASS** |
| **DSP / rPLL / IO** | **0 / 20** · **2 / 2** · **50 / 71** | 20 · 2 · 71 | **PASS** |
| **系统主频 `sys_clk`** | **37.686 MHz** (16 级逻辑) | ≥ 36.0 MHz | **PASS** |
| **像素时钟 `clk_pix`** | **48.369 MHz** (9 级逻辑) | ≥ 25.2 MHz | **PASS** |
| **Setup / Hold 余量** | **WNS = +1.243 ns**, **WHS = +0.453 ns** | 0 违例 / 0 违例 | **PASS** |
| **ISA / SoC / 真机验证** | **102/102 `riscv-tests`** · **5/5 SoC** · **真机 Linux 6.6.75 双屏点亮** | 100% PASS | **PASS** |

完整 17 轮自动优化轨迹见 [reports/ppa_dashboard.md](reports/ppa_dashboard.md)、架构甜点探索见 [reports/dse_pareto.md](reports/dse_pareto.md)、正式签核报告见 [reports/tapeout_signoff.md](reports/tapeout_signoff.md)。

---

## 系统架构

```mermaid
flowchart LR
  subgraph Core["ZEP-RV32 CPU (36 MHz)"]
    CPU["zeprv_core<br/>RV32IMAC + Sv32 MMU<br/>4KB I$ + 4KB WT D$"]
  end

  subgraph Masters["AXI4 Masters"]
    M0["M0: HDMI Scanout<br/>640x480@60"]
    M1["M1: DMA (4-ch) +<br/>ST7789 Auto-Scan"]
    M2["M2: CPU Core"]
  end

  XBAR["AMBA AXI4 Crossbar<br/>32-bit Sparse 3x5"]

  subgraph Slaves["AXI4 Memory Slaves"]
    S0["S0: 4KB BootROM<br/>0x0000_0000"]
    S1["S1: 4MB SPI Flash XIP<br/>0x2000_0000 (0x3B Dual)"]
    S2["S2: 8MB SiP PSRAM<br/>0x8000_0000 (Gowin HS)"]
    S3["S3: 32MB Ext 4x QPI PSRAM<br/>0x8080_0000 (Optional RMW)"]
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

---

## 地址映射与 4 MB Flash XIP 分区

### 物理地址空间

| 基址 | 结束地址 | 容量 | 模块 | 说明 |
| :--- | :--- | :---: | :--- | :--- |
| `0x0000_0000` | `0x0000_0FFF` | 4 KB | `bootrom_axi4` | BSRAM BootROM（双内存探测 / 串口烧录 / 双屏初始化 / OpenSBI 加载） |
| `0x0200_0000` | `0x0200_FFFF` | 64 KB | `clint` | `mtime` (1 MHz) / `mtimecmp` / `msip` |
| `0x0C00_0000` | `0x0C3F_FFFF` | 4 MB | `plic` | 15 路外部中断，M/S-mode 上下文 |
| `0x1000_0000` | `0x1000_BFFF` | 48 KB | `apb3_intercon` | UART0 (`0x0000`), SysCtrl (`0x2000`), GPIO (`0x3000`), AdvTimer (`0x4000`), SPI1 TF (`0x5000`), SPI2 IPS (`0x6000`), HDMI (`0x7000`), ExtPSRAM (`0x8000`), DMA (`0x9000`), SPI0 Ctrl (`0xA000`) |
| `0x2000_0000` | `0x203F_FFFF` | 4 MB | `spi_xip` | P25Q32U SPI Flash XIP（`0x3B` Dual-Output + 32B 预取） |
| `0x8000_0000` | `0x807F_FFFF` | 8 MB | `psram_axi4` | 片内 64 Mbit SiP PSRAM（Linux RAM + OpenSBI + DTB + `FB0` + `FB1`） |
| `0x8080_0000` | `0x827F_FFFF` | 32 MB | `qspi_psram_ext` | 可选外挂 4× `ESP-PSRAM64H`（2-Rank × 8-bit Dual-QPI + 字节级 RMW） |

### 4 MB SPI Flash (`flash_xip.bin`) 与 8 MB PSRAM 布局

| Flash 偏移 | XIP 地址 | 大小 | 内容 | 运行时 PSRAM 区域 |
| :--- | :--- | :---: | :--- | :--- |
| `0x000000` | `0x2000_0000` | 2.34 MB (≤3.68 MB) | Linux 6.6.75 `xipImage` (4 MB Sv32 对齐) | `.data+.bss` (755 KB) @ `0x8000_0000` |
| `0x3B0000` | `0x203B_0000` | 259 KB (≤304 KB) | OpenSBI v1.5.1 `fw_jump.bin` | 拷贝至 `0x8070_0000` (1 MB NAPOT 对齐) |
| `0x3FC000` | `0x203F_C000` | 2.6 KB (≤16 KB) | `zeprv_tangnano9k.dtb` | 拷贝并动态修补至 `0x8078_0000` |
| — | — | 192 KB + 192 KB | 双屏硬件显存 (`no-map`) | `FB0` IPS @ `0x807D_0000` · `FB1` HDMI @ `0x807A_0000` |

---

## 目录结构

```text
zeprv/
├── docs/
│   ├── SPEC.md                 # 完整 SoC 架构规格书、引脚映射与量化性能目标
│   ├── DESIGN_JOURNEY.md       # 从 Prompt #1 到真机点亮双屏 Linux 的人机共创纪实
│   ├── BUILD_AND_FLASH.md      # 仿真、Gowin 综合、Linux 交叉编译与真板烧录手册
│   ├── LINUX_PORTING.md        # 主线 Linux 6.6.75 RV32 XIP / OpenSBI / mmc_spi 移植笔记
│   └── images/                 # 真机实拍与 Verilator 双屏异显验证截图
├── rtl/
│   ├── core/                   # RV32IMAC + Sv32 MMU + VIPT I$/D$ + RVC + MulDiv + CSR
│   ├── soc/                    # AMBA AXI4/APB3 互联、BootROM、SiP PSRAM & 外挂 QPI PSRAM 桥
│   ├── periph/                 # CLINT, PLIC, UART16550, DMA, AdvTimer, GPIO, SPI, SPI-XIP
│   ├── display/                # HDMI 640x480@60 扫描引擎 + ST7789V3 18 MHz 自主刷新引擎
│   └── debug/                  # RISC-V Debug Module (0.13)
├── fpga/tangnano9k/
│   ├── constraints/            # Tang Nano 9K 引脚约束 (.cst) 与时序约束 (.sdc)
│   ├── ips/                    # Gowin IP 配置文件 (.ipc，不含加密源码)
│   └── tcl/                    # 无头 gw_sh 综合/布局布线与 IP 生成 Tcl 脚本
├── sw/
│   ├── bootrom/                # 4 KB C+ASM BootROM（含已编译 bootrom.hex）
│   ├── linux/                  # DTS、Linux 6.6 XIP/SPI 补丁、defconfig、fb1_demo 源码
│   ├── bench/                  # CoreMark / ILP / XIP-vs-RAM 性能基准套件
│   └── tests/                  # 全 SoC 5/5 裸机自检程序
├── sim/
│   ├── verilator/              # 核心、Phase 0 与全系统 Verilator C++ 测试平台
│   └── out/riscv_tests/        # 102 个官方 RV32IMAC/Sv32 ISA 测试二进制
├── scripts/
│   ├── eda/                    # gen_soc_map.py, run_sim.py, run_gowin.py, parse_reports.py, dse_sweep.py
│   └── host/                   # zep_loader.py（零依赖 BL702 高速串口烧录客户端）
└── reports/
    ├── tapeout_signoff.md      # 工程 Tapeout 签核总报告
    ├── ppa_dashboard.md        # 17 轮 Gowin 自动化 PPA/时序收敛仪表盘
    ├── dse_pareto.md           # M1/M2/BTB 甜点架构 Pareto 报告
    └── iterations.jsonl        # 自动化迭代原始指标日志
```

---

## 快速开始

```bash
# 1. 运行 102/102 官方 RISC-V ISA 回归测试 (Verilator)
make sim-isa

# 2. 生成 Gowin 片内 PSRAM_HS IP 并无头综合布局布线完整 SoC (需安装 GowinIDE)
make gen-ips
make synth-soc
make report-soc

# 3. 烧录比特流到 Tang Nano 9K SRAM / 片内 Flash
make flash-soc-sram   # 或 make flash-soc 固化到 embFlash

# 4. 通过 BL702 串口高速烧录 4 MB Linux XIP 镜像 (按住 S2 上电/复位)
make load-flash PORT=/dev/cu.usbserial-21101 BAUD=1125000
```

完整的 Linux 6.6.75 / OpenSBI / `musl` / BusyBox 交叉编译、TF 卡烧写以及 4× `ESP-PSRAM64H` 硬件接线说明请参见 [docs/BUILD_AND_FLASH.md](docs/BUILD_AND_FLASH.md)。
