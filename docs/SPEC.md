# ZEP-RV32 SoC 完整项目规格书、量化性能目标与自动测试方案

> **文档角色**：本项目（`/Users/akira/zeprv`）的单一事实来源（Single Source of Truth）。所有 RTL 模块接口、寄存器定义、引脚约束、量化 KPI 门禁与自动化回归测试均以本文档为基准；批准开工后将同步落盘至 `docs/SPEC.md`。

---

## 1. 目标硬件平台与物理边界

| 项目 | 规格参数 | 工程硬约束 / 备注 |
| :--- | :--- | :--- |
| **开发板** | Sipeed Tang Nano 9K（加装板载 1.14" ST7789 IPS 屏） | — |
| **FPGA 芯片** | **`GW1NR-LV9QN88PC6/I5`**（Gowin IDE Device: **`GW1NR-9C`**） | QFN88P，C6/I5 速度等级 |
| **逻辑资源** | **8,640 LUT4**、6,480 FF、17,280 bit SSRAM | 签核红线：**LUT4 ≤ 92% (7,948)**（布线裕量 ≥ 8%） |
| **片上存储** | **26 × 18 Kbit BSRAM**（468 Kbit = 58.5 KB） | 签核红线：**≤ 26/26**（目标 22–24 块） |
| **硬核资源** | 20 × 18×18 DSP、**2 × rPLL**、片内配置 Flash | 2 个 rPLL 必须无冲突覆盖 PSRAM + USB 60MHz + CPU + HDMI |
| **片内 + 外扩双内存合体** | 片内 **8 MB** SiP PSRAM (`0x8000_0000`, 240 MB/s) + 外挂 **32 MB** (4× `ESP-PSRAM64H` 2-Rank×8-bit 并行, 133 MHz 规格, `0x8080_0000`) = **40 MB 连续 RAM** | 裸板自动识别 **8 MB**；插 2 颗识别 **24 MB**；插满 4 颗自动识别 **40 MB**（60 MHz 稳健 / 120 MHz 极速可配） |
| **板载 SPI Flash** | 32 Mbit（**4 MB**，Puya P25Q32U，MSPI 引脚 59–62） | 物理接出 `CS/SCLK/IO0/IO1`，支持 **`0x3B` Dual-Output**（2-bit/clk） |
| **板载显示** | HDMI TMDS 差分输出 + 1.14" IPS（ST7789, 135×240 RGB565） | 支持完全独立双 Framebuffer（FB0 + FB1）异显 |
| **板载调试与串口** | 板载 **BL702** 单根 Type-C 同时承载 **JTAG (`GW_JTAG` ER1/ER2 OpenOCD 调试 + 比特流烧录)** 与 **高速 UART0（Pin 17/18，实测稳跑 3 Mbps！）** | **零外接模块开箱即可启动 Linux、更新固件、串口控制台与 JTAG 调试！** |
| **板载 TF 卡槽** | TF 卡槽（4 线 SPI，Pin 36–39） | TF 卡槽无 DAT1/DAT2，原生走 Linux `mmc_spi` |
| **强制下载引脚** | **`boot_dl_n`**：板载按键 **`S2` (Pin 3)**（按住 S2 按 S1 复位即进强制下载，类似 ESP32 BOOT+EN），同时并联预留 3.3V 排针 `Pin 25` | 硬件 + BootROM 双层防变砖机制，空白 Flash 自动进入下载态 |
| **本地 EDA 与构建环境** | macOS ARM64：`Verilator`、`Icarus Verilog`、`GowinIDE.app` (`gw_sh` / `programmer_cli`) + **Lima Linux VM** | Lima VM 提供原生大小写敏感 ext4 环境编译 OpenSBI/U-Boot/Linux/Buildroot |

---

## 2. 系统架构、时钟树与总线规范

### 2.1 无束缚 2-rPLL 甜点时钟架构（去掉 USB 后主频彻底解放！）

去掉外置 USB 60 MHz 频偏锁定后，输入晶振 $f_{\text{XTAL}} = 27.000\text{ MHz}$（Pin 52）由 2 个 `rPLL` 自由压榨性能甜点：

1. **`rPLL_0`（主系统 / PSRAM / DSE 甜点扫描时钟域）**：
   - **默认基线配置**：`IDIV_SEL = 2` ($\div 3 \Rightarrow f_{\text{PFD}} = 9.000\text{ MHz}$)，`FBDIV_SEL = 15` ($\times 16$)，`ODIV_SEL = 4` ($f_{\text{VCO}} = 576.000\text{ MHz}$)。
   - 输出 1 (`CLKOUT`)：**`144.000 MHz`** → Gowin `PSRAM_HS` `memory_clk`（288 MB/s 峰值带宽！），`CLKOUTD` ($\div 2$) = **`72.000 MHz`**，`CLKOUTD3` ($\div 3$) = **`48.000 MHz`**，`CLKDIV /4` = **`36.000 MHz`**。
   - **DSE 自由甜点频率扫描**：无需迁就 60 MHz，可在 **`36 / 40.5 / 45 / 48 / 54 / 60 / 67.5 / 72 MHz`** 精细扫描（配同源 `2× sys_clk` 驱动 2× 泵浦 4R2W BSRAM 寄存器堆），自动锁定 `IPC × Fmax` 全局最高点！
2. **`rPLL_1`（HDMI 视频时钟域）**：
   - 配置：`IDIV_SEL = 2` ($\div 3 \Rightarrow f_{\text{PFD}} = 9.000\text{ MHz}$)，`FBDIV_SEL = 13` ($\times 14$)，`ODIV_SEL = 4` ($f_{\text{VCO}} = 504.000\text{ MHz}$)。
   - 输出 1 (`CLKOUT`)：**`126.000 MHz`** → Gowin `DVI_TX` 5× TMDS 串行时钟。
   - 输出 2 (`CLKDIV /5`)：**`25.200 MHz`** → 640×480@60Hz 标准像素时钟（偏差 +0.10%，兼容所有 HDMI 显示器）。

### 2.2 复位与强制下载架构

- 上电异步复位 + 板载按键 **`S1` (Pin 4)** 手动复位，经三级同步器分别释放到 `sys_clk` 与 `pix_clk` 域。
- **强制下载锁存 (`boot_dl_latched`)**：复位释放瞬间采样 `boot_dl_n = btn_s2_n & ext_boot_dl_n`（按住 `S2` 再按一下 `S1`，或外部排针拉低），锁存至只读状态寄存器供 BootROM 与硬件 `uart_boot_bridge` 共同读取。
- 复位释放顺序：`rPLL_0/1 LOCK` → `PSRAM init_calib` 就绪（或超时保护）→ 释放 `uart_boot_bridge` 与 `riscv_dm` → 若 `boot_dl_latched == 1` 且启用硬件救援模式则先保持 CPU Halt，否则释放 `zeprv_core` 执行 4 KB BootROM（支持 `uart_boot_bridge` 与 `riscv_dm` 独立发起 `ndmreset`/`haltreq`）。

### 2.3 标准双层片上互连（AMBA AXI4 稀疏 Crossbar + AMBA APB3 外设总线）

为保证外设即插即用、工业生态通用且严格控面积，采用**标准双层 AMBA 互连**（并在 Phase 4 保留 `Wishbone B4 Pipelined` 作为极端面积告急时的备选预案）：

- **高速主干 — 标准 AMBA AXI4（32-bit, Single-ID In-Order, 4×4 稀疏 Crossbar, ~400 LUT4）**：
  - **4 主设备（固定 QoS 优先级 + 防饿死超时配额）**：
    - `M0`（最高优先级）：**HDMI Scanout DMA**（仅读 `S0: PSRAM`，32B `INCR` 突发，防行缓冲下溢）
    - `M1`：**2 通道通用 DMA**（Mem↔Mem、PSRAM FB1 → ST7789、Mem↔SPI1/SPI3）
    - `M2`：**`zeprv_core`**（内部仲裁：D-Cache Refill/WB > PTW > I-Cache 32B Refill）
    - `M3`：**Debug / UART 救援下载主口**（`uart_boot_bridge` 与 `riscv_dm` SBA 复用）
  - **5 从设备（稀疏矩阵裁剪无用通路省 LUT）**：
    - `S0`：片内 8 MB SiP PSRAM（`0x8000_0000`, `PSRAM_HS` / 优化版 `psram_lite`，240 MB/s 承载双屏显存与内核热区）
    - `S1`：4 MB SPI Flash `0x3B` Dual-XIP（`0x2000_0000`, 只读突发）
    - `S2`：4 KB BootROM（`0x0000_0000`, BSRAM 只读）
    - `S3`：**`axi4_to_apb3` 桥（~80 LUT4）** → 统一挂载全部慢速/控制类外设
    - `S4`（`ENABLE_EXT_QSPI_PSRAM`）：**外挂 32 MB 2-Rank×8-bit Dual-QPI PSRAM (`0x8080_0000`, 4× `ESP-PSRAM64H`, ~300 LUT4)**，与 `S0` 无缝拼接为 **40 MB 连续物理内存**（Phase 4 亦支持 `USE_EXT_PSRAM_ONLY=1` 单用 32 MB 外挂并省出 ~800 LUT4 资助双发射 `M2`）！
- **外设子总线 — 标准 AMBA APB3（参数化 `N_SLAVES` + `soc_map.yaml` 自动生成）**：
  - 全部外设实现标准 APB3 从接口（`PADDR`/`PSEL`/`PENABLE`/`PWRITE`/`PWDATA`/`PSTRB`/`PRDATA`/`PREADY`/`PSLVERR`），每增减一个外设仅需在 **`soc_map.yaml`** 增删一项并运行 `scripts/eda/gen_soc_map.py`，自动同步生成 `rtl/soc/soc_cfg_pkg.sv`、`sw/include/soc_regs.h` 与 Linux DTS 地址/中断片段。

---

## 3. `zeprv_core` 高性能微架构详细规格（`RV32IMAC_Zicsr_Zifencei` + Sv32 MMU）

### 3.1 参数化双形态设计（同一份 RTL 支持自动 DSE 对比）

- **全量支持 RVC 16-bit 压缩指令扩展 (`C`)**：前端配备 8×16-bit 半字对齐取指队列 (`IFQ`) + 组合逻辑 RVC 解压器 (`zeprv_rvc_dec.sv`，单口约 ~150 LUT4)，使 Linux `xipImage` 与 U-Boot 体积缩小 **25%–30%**、8 KB I-Cache 等效指令容量与 Flash XIP 有效取指带宽双双提升 **~35%**！

| 参数名 | `M1`（5 级单发射高主频型） | `M2`（2-Wide 非对称双发射型） |
| :--- | :---: | :---: |
| `ISA` | `RV32IMAC_Zicsr_Zifencei` + Sv32 | `RV32IMAC_Zicsr_Zifencei` + Sv32 |
| `DUAL_ISSUE` | `0`（1× RVC 解压器） | `1`（Pipe 0 全功能 + Pipe 1 轻量 ALU/Imm，2× RVC 解压器） |
| `REGFILE_2X_PUMP` | `0`（2R1W，2 BSRAM） | `1`（4R2W @ `2× sys_clk`，仅 2 BSRAM + ~60 LUT） |
| `ICACHE_KB / WAYS` | 8 KB / 2-Way VIPT（64-bit 宽，5 BSRAM） | 8 KB / 2-Way VIPT（64-bit 宽，5 BSRAM） |
| `DCACHE_KB / WAYS` | 8 KB / 2-Way（5 BSRAM）或 4 KB / 1-Way（3 BSRAM） | 4 KB / 1-Way VIPT（3 BSRAM） |
| `ENABLE_BTB` | `1`（128-entry BTB + 2-bit BHT + 4-entry RAS，1 BSRAM） | `1`（同左） |
| `FWD_MODE` | 完整 EX/MEM/WB 前递（Load-Use 1 拍停顿） | Pipe0/Pipe1 交叉前递（可切精简前递以换取 Fmax） |
| `MUL_PIPE / DIV_RADIX` | 2× 18×18 DSP 2 周期流水乘 / Radix-2 迭代除 | 同左 |

### 3.2 非对称双发射配对规则（`DUAL_ISSUE = 1`）

译码级从 4-entry 取指队列（IFQ）同时取出相邻两条指令 `(Inst0, Inst1)`，满足以下全部条件时**同周期双发射**：
1. `Inst0` 与 `Inst1` 均有效且未跨异常边界；
2. `Inst1` 属于 **Pipe 1 可执行子集**：`ADD/SUB/AND/OR/XOR/SLT/SLTU/ADDI/SLTI/SLTIU/ANDI/ORI/XORI/SLL/SRL/SRA/SLLI/SRLI/SRAI/LUI/AUIPC`（覆盖 RISC-V Linux 典型动态指令流 ~55%–62%！）；
3. 无 **RAW 冒险**：`(Inst1.rs1 != Inst0.rd)` 且 `(Inst1.rs2 != Inst0.rd)`（`rd == x0` 豁免）；
4. 无 **WAW 冒险**：`Inst1.rd != Inst0.rd`（`rd == x0` 豁免）；
5. `Inst0` 不是预测跳转的 Branch/JAL/JALR、CSR、FENCE、SFENCE.VMA、ECALL/EBREAK、AMO/LR/SC 或会引起阻塞的 Load-Use 指令。

### 3.3 压缩物理 Tag（单 BSRAM 支持最高 64 MB 连续 RAM）与零别名 VIPT Cache 设计

为从第一天起无损兼容 **8 MB（纯片内）/ 24 MB（2 颗）/ 32 MB（纯外挂）/ 40 MB（片内 8 MB + 4 颗外挂 32 MB 合体）** 全部模式，采用 **15-bit 前缀编码压缩物理 Tag**：
- `tag[14] == 1'b1` → **连续主存区（覆盖高达 64 MB：`0x8000_0000..0x83FF_FFFF`）**，`tag[13:0] = PA[25:12]`（14 bits）
- `tag[14] == 1'b0, tag[13] == 1'b1` → **4 MB Flash XIP（`0x2000_0000..0x203F_FFFF`）**，`tag[9:0] = PA[21:12]`
- `tag[14] == 1'b0, tag[13] == 1'b0` → **4 KB BootROM（`0x0000_0000..0x0000_0FFF`）**
- 其余地址 (`0x0200..`, `0x0C00..`, `0x1000..`) 直接判为 **Uncached MMIO**，绕过 D-Cache。

单路每行 Tag 元数据：`{Valid(1), Dirty(1), Tag(15)} = 17 bits`。
两路 + 1-bit LRU = **35 bits ≤ 36 bits** → **依然严丝合缝装入 1 块 Gowin 18Kb BSRAM（还余 1 bit），零额外 BSRAM 即可覆盖 64 MB 主存！**
由于每路容量恰为 **4 KB**（12-bit 索引+偏移 = Sv32 4 KB 页内偏移），`VA[11:0] === PA[11:0]`，ITLB/DTLB 翻译与 Cache BSRAM 读在**同一周期并行完成**，彻底消除虚拟别名且无额外访存级数！

### 3.4 Sv32 MMU 规格

- 4-entry 全相联 **ITLB** + 4-entry 全相联 **DTLB**（支持 9-bit `ASID`、`Global` 位与 `4 MB Superpage` 标记）。
- 共享硬件 **Sv32 两级 PTW 状态机**，严格遵守 RISC-V Privileged Spec 1.12：
  - 支持 `satp.MODE = 0 (Bare)` / `1 (Sv32)`；
  - 严格检查 `V/R/W/X/U/A/D`、`mstatus.SUM`、`mstatus.MXR`、`mstatus.MPRV`；
  - 对未置 `A` 位或写操作未置 `D` 位的页表项触发标准 Page Fault（由 Linux 内核置位，省去硬件原子写回 PTE 逻辑）；
  - 精确支持 `SFENCE.VMA`（全刷 / 按 VA / 按 ASID）。

---

## 4. 完整地址空间、中断分配与核心外设寄存器规范

### 4.1 全局地址映射与 4 MB Flash / 8 MB PSRAM 分区

| 地址范围 | 大小 | 设备 / 分区 | 缓存属性 |
| :--- | :---: | :--- | :---: |
| `0x0000_0000 – 0x0000_0FFF` | 4 KB | `bootrom` (BSRAM 固化) | Cacheable RO |
| `0x0200_0000 – 0x0200_FFFF` | 64 KB | `clint` (`msip` `0x0000`, `mtimecmp` `0x4000`, `mtime` `0xBFF8`) | Uncached |
| `0x0C00_0000 – 0x0C3F_FFFF` | 4 MB | `plic`（16 源，M/S 双 Context，标准 SiFive 寄存器布局） | Uncached |
| `0x1000_0000 – 0x1000_0FFF` | 4 KB | **`uart0`**（板载 BL702 串口，NS16550A，Linux `ttyS0` + 高速 3 Mbps 固件下载复用） | Uncached |
| `0x1000_1000 – 0x1000_1FFF` | 4 KB | **`sys_ctrl`**（只读 `boot_dl_latched` 强制下载状态、软复位、芯片 ID、RAM/频率探测寄存器） | Uncached |
| `0x1000_2000 – 0x1000_2FFF` | 4 KB | `gpio`（32-bit，`DIR`/`OUT`/`IN`/`IEN`/`ITYPE`/`ISTS`） | Uncached |
| `0x1000_3000 – 0x1000_3FFF` | 4 KB | `adv_timer`（高级定时器：预分频/ARR/4-ch PWM/死区/捕获/比较） | Uncached |
| `0x1000_4000 – 0x1000_4FFF` | 4 KB | `spi0_xip_ctrl`（Flash 命令模式 / `0x3B` XIP 开关 / 预取器控制） | Uncached |
| `0x1000_5000 – 0x1000_5FFF` | 4 KB | `spi1_sd`（板载 TF 卡槽 SPI，Linux `mmc_spi`） | Uncached |
| `0x1000_6000 – 0x1000_6FFF` | 4 KB | `spi2_lcd`（1.14" ST7789 高速 TX SPI + DC/RST 控制） | Uncached |
| `0x1000_7000 – 0x1000_7FFF` | 4 KB | `spi3_ext`（可选 ESP32-C3 扩展 SPI） | Uncached |
| `0x1000_8000 – 0x1000_8FFF` | 4 KB | `dma`（2 通道：Ch0 Mem↔Mem/ST7789，Ch1 Mem↔SPI1/SPI3） | Uncached |
| `0x1000_9000 – 0x1000_9FFF` | 4 KB | `disp_ctrl`（HDMI FB0 基址/模式/VSync IRQ + ST7789 刷新） | Uncached |
| `0x1000_A000 – 0x1000_AFFF` | 4 KB | `uart2_ext`（可选 ESP32-C3 扩展 16550A UART） | Uncached |
| `0x2000_0000 – 0x2001_FFFF` | 128 KB | **SPI Flash Part 0**：OpenSBI (`fw_jump.bin`) | Cacheable RO (XIP) |
| `0x2002_0000 – 0x2009_FFFF` | 512 KB | **SPI Flash Part 1**：U-Boot (`u-boot.bin`) | Cacheable RO (XIP) |
| `0x200A_0000 – 0x200B_FFFF` | 128 KB | **SPI Flash Part 2**：DTB (`zeprv_tangnano9k.dtb`) + U-Boot Env | Cacheable RO (XIP) |
| `0x200C_0000 – 0x203F_FFFF` | 3,328 KB | **SPI Flash Part 3**：Linux 6.x **`xipImage`**（或 `Image.lzma` 兜底） | Cacheable RO (XIP) |
| `0x8000_0000 – 0x8079_FFFF` | 7,808 KB | **PSRAM 主存**：OpenSBI RAM (128 KB) + Linux `.data/.bss` + 页缓存/用户态 | Cacheable RW |
| `0x807A_0000 – 0x807C_FFFF` | 192 KB | **PSRAM FB0 (HDMI)**：320×240×16bpp (150 KB) 2× 放大至 640×480@60 | Uncached/WC |
| `0x807D_0000 – 0x807F_FFFF` | 192 KB | **PSRAM FB1 (1.14" IPS 双缓冲)**：`FB1_A` (`0x807D_0000`, 64.8 KB) + `FB1_B` (`0x807E_0000`, 64.8 KB) Ping-Pong 60 fps 自主扫描 | Uncached/WC |
| `0x8080_0000 – 0x817F_FFFF` | **16 MB** | **外挂 QSPI PSRAM Rank 0 (`CE0#`, Chip 0+1 `ESP-PSRAM64H`)**：8-bit 并行 Dual-QPI | Cacheable RW |
| `0x8180_0000 – 0x827F_FFFF` | **16 MB** | **外挂 QSPI PSRAM Rank 1 (`CE1#`, Chip 2+3 `ESP-PSRAM64H`)**：与片内+Rank0 无缝拼成 **40 MB 连续 RAM**（开机自动探测 8/24/40 MB 并修补 DTB） | Cacheable RW |

### 4.2 PLIC 中断源分配表（16 路）

| IRQ ID | 源设备 | 触发方式 | 用途 |
| :---: | :--- | :---: | :--- |
| 1 | `uart0` (BL702) | 电平高 | 主控制台与固件下载串口中断 |
| 2 | `uart1_ext` (可选 ESP32) | 电平高 | 可选扩展串口中断（默认保留） |
| 3 | `gpio` | 电平高 | 按键 S1/S2 与外部 GPIO 边沿中断汇总 |
| 4 | `adv_timer` (Update/Overflow) | 电平高 | 定时器周期更新中断 |
| 5 | `adv_timer` (Capture/Compare) | 电平高 | 输入捕获与输出比较中断 |
| 6 | `spi1_sd` | 电平高 | TF 卡 SPI 传输完成/FIFO 水位中断 |
| 7 | `spi2_lcd` | 电平高 | ST7789 SPI 帧发送完成中断 |
| 8 | `dma_ch0` | 电平高 | DMA 通道 0（Mem↔Mem / ST7789 刷屏）完成中断 |
| 9 | `dma_ch1` | 电平高 | DMA 通道 1（SPI1/SPI3）完成中断 |
| 10 | `disp_hdmi_vsync` | 电平高 | HDMI 场消隐 VSync 中断（防撕裂翻页） |
| 11 | `spi0_xip` | 电平高 | Flash 命令模式完成中断 |
| 12 | `spi3_ext` | 电平高 | 可选 ESP32-C3 SPI 中断 |
| 13 | `uart2_ext` | 电平高 | 可选 ESP32-C3 UART 中断 |
| 14–15 | 预留 | — | 未来性能计数器溢出 / 看门狗 |

### 4.3 单口 BL702 全栈方案：强制下载 Pin + 4 KB BootROM + 3 Mbps 串口协议 + `GW_JTAG` 联合调试

本方案无需任何外接 USB/JTAG 模块，仅凭 Tang Nano 9K 板载 **BL702 单根 Type-C** 即可完成全部开发、调试与固件更新：

#### A. 板载 BL702 JTAG 联合调试（`GW_JTAG` 安全隧道方案）
- **核实原语**：Gowin `GW1NR-9C`（已核实 `prim_syn.v:3575`）内置硬核原语 `GW_JTAG`，提供用户扩展指令寄存器 **`ER1` (`0x42`)** 与 **`ER2` (`0x43`)**（含 `tck_o`/`tdi_o`/`shift_dr_capture_dr_o`/`update_dr_o`/`enable_er1_o`/`tdo_er1_i`）。
- **零变砖优势**：**绝对不开启 `use_jtag_as_gpio`**！FPGA 自身的 JTAG 烧录链 100% 保留，`programmer_cli` 随时可刷；OpenOCD 直接驱动 BL702 模拟的 FT2232D MPSSE (`VID=0x0403, PID=0x6010`)，通过 `ER1` BSCAN 隧道直连片内 `riscv_dm.sv`（RISC-V Debug Module 0.13），实现 **GDB Halt / Resume / Single-Step / 硬件断点 / 寄存器与内存读写**！

#### B. 强制下载引脚 (`boot_dl_n`) 与 4 KB BootROM 启动状态机
- **强制下载触发方式**（两处线与，任一拉低即生效）：
  1. 按住板载按键 **`S2` (Pin 3)** 再按 **`S1` (Pin 4)** 复位（无外接线的经典 `BOOT+RST` 操作）；
  2. 将排针 **`Pin 25` (`ext_boot_dl_n`)** 接地（方便自动化测试治具控制）。
- **4 KB BSRAM BootROM 启动流程**：
  1. 初始化 `uart0` 为 `115200 8N1`，等待片内 PSRAM `init_calib` 完成，并自动探测外挂 4× `ESP-PSRAM64H`（`CE0#`/`CE1#` → 识别 8 / 24 / 40 MB）；
  2. 检查 `sys_ctrl.boot_dl_latched`：
     - **为 `1`（强制下载）**：LED 呈现双闪下载灯效，直接停留在高速串口下载协议循环；
     - **为 `0`（正常启动）**：开启 **200 ms 快速同步窗口**（若上位机 `zep_loader.py` 正在发同步包则免按键自动进入下载模式）；超时后校验 SPI Flash `0x2000_0000` 的 ZEP 头部魔数与 CRC32：
       - 校验通过 → 切换 SPI0 为 `0x3B` Dual-XIP 模式并跳转到 OpenSBI (`0x2000_0000`) → U-Boot → `xipImage` Linux；
       - Flash 为空或校验失败 → 自动回退进入串口下载模式（永不变砖！）。

#### C. BL702 高速串口下载/更新协议（115,200 握手 → 最高 3,000,000 bps 高速传输！）
已实测验证 Tang Nano 9K 板载 BL702 UART 稳跑 **3 Mbps (~300 KB/s)**。协议采用统一紧凑二进制帧，**同时支持 BootROM 软件处理与极简硬件救援桥 (`uart_boot_bridge.sv`, ~150 LUT4，CPU 死机时亦可按魔术帧硬件接管 AXI4 M3 读写内存与复位 CPU)**：

- **请求帧**：`[0x5A 0x45 (2B Magic)] [SEQ(1B)] [CMD(1B)] [ADDR(4B LE)] [LEN(2B LE, <=4096)] [PAYLOAD(LEN B)] [CRC32(4B LE)]`
- **应答帧**：`[0x4F 0x4B (OK) / 0x45 0x52 (ERR)] [SEQ(1B)] [STATUS(1B)] [LEN(2B LE)] [DATA...] [CRC32(4B LE)]`
- **完整指令集**：
  - `0x01 PING`：返回 SoC 版本、`DUAL_ISSUE`、`sys_clk`、探测到的 RAM 总量 (8/24/40 MB)、SPI Flash JEDEC ID (`P25Q32U`)
  - `0x02 SET_BAUD`：动态切换 UART0 分频器至 **`921600` / `2000000` / `3000000` bps**（先以旧波特率回 ACK，再切新波特率，2.2 MB `xipImage` 烧录仅需 ~8–12 秒！）
  - `0x03 RAM_WRITE` / `0x04 RAM_READ`：4 KB 分块写入/校验 PSRAM（秒级下载裸机 CoreMark / 内核直接运行，无需磨损 Flash！）
  - `0x05 FLASH_ERASE`：按 4 KB Sector / 64 KB Block 擦除 P25Q32U 指定区间
  - `0x06 FLASH_WRITE` / `0x07 FLASH_VERIFY`：256B 页编程写入 4 MB SPI Flash 并返回硬件/软件 CRC32 校验值
  - `0x08 JUMP_ADDR`：跳转指定入口地址执行（带 DTB 参数）
  - `0x09 CPU_CTRL`（硬件救援桥专用）：硬件复位 / Halt / Resume CPU，随后自动交还 `uart0` 给 Linux `ttyS0` 控制台！

### 4.4 1.14" ST7789 IPS 60 fps 自主硬件扫描引擎 (`st7789_ctrl.sv`)

- **带宽与时钟硬算**：$135 \times 240 \times 16 = 518,400\text{ bits/frame}$ ($64.8\text{ KB}$)。达到 **60 fps** 仅需 $31.104\text{ MHz}$ 连续 SPI 位率与 **3.89 MB/s** PSRAM 带宽（叠加 HDMI 9.22 MB/s 后双屏合计仅 13.11 MB/s，不足 PSRAM 有效突发带宽的 10%）。
- **ST7789V3/VW 写时钟规格**：官方 `tSCYCW min = 16 ns`（**62.5 MHz**）。硬件利用 `rPLL_0` 已有的 **`40.0 MHz` (`CLKOUTD3`)** 或 **`60.0 MHz` (`CLKOUTD`)** 经 Gowin `ODDR` 输出干净的 50% 占空比 `lcd_clk`，提供软件可配四档速率（**`60 / 40 / 30 / 20 MHz`**，兼顾不同批次屏幕体质）：
  - `40.0 MHz` 零字节间隙突发：单帧耗时 **12.96 ms**（理论极限 77.16 fps）→ 硬件精确节拍至 **60.0 fps**（16.67 ms）；
  - `60.0 MHz` 零字节间隙突发：单帧耗时 **8.64 ms**（理论极限 115.7 fps），轻松满足 60 fps！
- **双模式 + Ping-Pong 双缓冲**：
  1. **命令模式 (`AUTO_SCAN=0`)**：初始化 ST7789 寄存器（含 `FRCTRL2` 将面板内部刷新率调至精确 60 Hz，`CASET/RASET` 窗口）。
  2. **自主 60 Hz 扫描模式 (`AUTO_SCAN=1`)**：硬件每帧周期自动发 `RAMWR (0x2C)` 并以 32B Burst 从 `FB1_A`/`FB1_B` 连续搬运 64,800 字节至零间隙 SPI 移位器（**0% CPU 占用**），帧末触发 `IRQ 7` 并原子切换双缓冲指针。Linux 下 `/dev/fb1` 直接复用主线 `simple-framebuffer`（或极简翻页驱动），无需软件 SPI 刷屏！

### 4.5 外挂 32 MB 2-Rank×8-bit Dual-QPI PSRAM 扩展控制器 (`qspi_psram_ext.sv`, 双内存合体 40 MB)

- **目标器件**：4 颗 3.3V SOP-8 **`ESP-PSRAM64H`**（或 `LY68L6400`，单颗 8 MB，官方最高 133 MHz QPI：`0x35` Enter QPI、`0xEB` Quad Fast Read [6 dummy]、`0x38` Quad Write，`tCEM ≤ 8 µs`）。
- **11 脚 2-Rank × 8-bit 并行拓扑**：
  - **Rank 0 (`CE0# = Pin 34`, 16 MB, `0x8080_0000..0x817F_FFFF`)**：Chip 0 接 `IO[3:0]`，Chip 1 接 `IO[7:4]`；
  - **Rank 1 (`CE1# = Pin 57`, 16 MB, `0x8180_0000..0x827F_FFFF`)**：Chip 2 接 `IO[3:0]`，Chip 3 接 `IO[7:4]`；
  - **负载极轻**：每根数据线仅挂 **2 颗芯片** (~12 pF)，仅 `CLK` (Pin 35, `DRIVE=16`) 星形驱动 4 颗芯片；控制器仅占 **~300 LUT4**、**0 额外 PLL**。
- **双档频率与采样相位可调**：
  - **稳健档 `60.0 MHz` SDR**（`rPLL_0 CLKOUTD`，与 60 MHz `sys_clk` 零 CDC）：峰值 **60 MB/s**；
  - **极速档 `120.0 MHz` SDR**（`rPLL_0 CLKOUT` 经 Gowin `ODDR` 输出，仍在 133 MHz 规格内）：配合软件可配 `RX_PHASE` 采样拍微调，峰值达 **120 MB/s**！
- **4 颗 SOP-8 扩展小板硬件建议**：直接插在 Tang Nano 9K 2.54 mm 排针上（走线 < 2.5 cm），每颗芯片就近放 1 颗 `100 nF` 退耦电容 + 板边 1 颗 `10 µF` 电容，`CE0#`/`CE1#` 各加 `10 kΩ` 上拉至 3.3V，`CLK` 根部预留 `22 Ω` 串阻位。
- **开机自动探测**：BootROM / U-Boot 依次发 `0x9F` 探测 Rank 0 与 Rank 1——未插板报 **8 MB**、插 2 颗报 **24 MB**、插满 4 颗自动向 Linux 报 **40 MB 连续 RAM**！

---

## 5. Sipeed Tang Nano 9K 完整引脚与电平分配表（零冲突校验）

> [!CAUTION]
> **Bank 3 = 1.8V 硬件保护规则**：Tang Nano 9K 的 **Pin 3, 4, 10, 11, 13, 14, 15, 16** 位于 Bank 3（1.8V），在 `.cst` 中必须严格声明 `IO_TYPE=LVCMOS18`；所有外接 3.3V 模块（USB-Serial、ESP32-C3、TF 卡、Flash、IPS 屏）全部强制分配到 Bank 1/2 的 **3.3V (`LVCMOS33`)** 引脚！

| 功能组 | 信号名 | FPGA Pin | Bank / IO_TYPE | 备注 |
| :--- | :--- | :---: | :---: | :--- |
| **时钟** | `xtal_27m` | `52` | `LVCMOS33` | 板载 27 MHz 晶振 |
| **复位 / 强制下载按键** | `btn_s1_n`, `btn_s2_n` | `4`, `3` | **`LVCMOS18`** `PULL_MODE=UP` | S1 复位；**S2 复位期间按住 = 强制下载，运行时进 GPIO IRQ** |
| **板载 LED** | `led_n[5:0]` | `16,15,14,13,11,10` | **`LVCMOS18`** `DRIVE=8` | 低电平点亮，映射 GPIO[5:0]（BootROM/下载状态指示） |
| **BL702 UART0 + JTAG** | `uart0_tx`, `uart0_rx` (+ 内部 `GW_JTAG`) | `17`, `18` (+ 专用 JTAG) | `LVCMOS33` | **单根 Type-C 承载 3 Mbps 下载 + Linux `ttyS0` + OpenOCD JTAG** |
| **32Mbit SPI Flash** | `flash_sclk`, `flash_cs_n`, `flash_io0`, `flash_io1` | `59`, `60`, `61`, `62` | `LVCMOS33` | 需开 `use_mspi_as_gpio`；`io0` 双向支持 `0x3B` Dual |
| **板载 TF 卡** | `sd_sclk`, `sd_mosi`, `sd_cs_n`, `sd_miso` | `36`, `37`, `38`, `39` | `LVCMOS33` `PULL_MODE=UP` | Linux `mmc_spi` |
| **HDMI TMDS** | `tmds_clk_p/n`, `d0_p/n`, `d1_p/n`, `d2_p/n` | `69/68`, `71/70`, `73/72`, `75/74` | `LVDS25` | 接 Gowin `DVI_TX` |
| **1.14" ST7789 IPS** | `lcd_clk`, `lcd_mosi`, `lcd_cs_n`, `lcd_dc`, `lcd_rst_n` | `76`, `77`, `48`, `49`, `47` | `LVCMOS33` `DRIVE=8` | 板载 IPS 屏幕排线（40/60 MHz ODDR 60 fps） |
| **外部强制下载 + 预留 IO** | `ext_boot_dl_n`, `ext_gpio[1:0]` | **`25`**, `26`, `27` | `LVCMOS33` `PULL_MODE=UP` | Pin 25 拉低亦可强制下载；去掉 USB 后省出 3 根 3.3V IO |
| **高级 Timer PWM (4-ch)** | `pwm_out[3:0]` | `28`, `29`, `30`, `33` | `LVCMOS33` | 排针引出，支持示波器/逻辑分析仪实测 |
| **外挂 32 MB 4× `ESP-PSRAM64H`** | `qpsram_clk`, `qpsram_ce0_n`, `qpsram_ce1_n`, `qpsram_io[7:0]` | `35`, `34`, `57`, `40,41,42,51,53,54,55,56` | `LVCMOS33` (`CLK` `DRIVE=16`, `IO` `DRIVE=8`) | 2-Rank×8-bit 并行（11 脚，复用闲置 RGB 排针，与 HDMI/IPS 零冲突） |
| **可选 ESP32-C3 桥** | `esp_sclk/mosi/miso/cs_n`, `esp_tx/rx` | 与外挂 QSPI 复用或切 7 脚 Dual-CS 共存 | `LVCMOS33` | 视排针需求在 `soc_map.yaml` 一键切换 |

---

## 6. 量化性能目标与 FPGA Sign-Off 门禁（KPI）

本项目设立**硬性签核基线（Must-Pass Gate）**与**拉伸优化目标（Stretch Target）**，每轮迭代由 `scripts/eda/parse_reports.py` 与 `dse_sweep.py` 自动打分校验：

| 类别 | 量化指标 | 签核底线 (Must-Pass) | 拉伸目标 (Stretch) | 评测手段 |
| :--- | :--- | :---: | :---: | :--- |
| **面积资源** | LUT4 利用率 (8,640 上限) | **≤ 92% (≤ 7,948)** | ≤ 88% (≤ 7,603) | Gowin P&R 报告 |
| **片上存储** | BSRAM 利用率 (26 上限) | **≤ 26 / 26** | ≤ 24 / 26 | Gowin P&R 报告 |
| **硬核资源** | DSP / rPLL | DSP ≤ 20, rPLL = 2 | DSP ≤ 4, rPLL = 2 | Gowin P&R 报告 |
| **时序收敛** | 建立/保持裕量 (WNS / WHS) | **WNS ≥ 0.00 ns, WHS ≥ 0.00 ns** | WNS ≥ +0.50 ns | Gowin 静态时序报告 |
| **甜点主频** | CPU `sys_clk` 实测 Fmax | M1 ≥ **40 MHz** / M2 ≥ **30 MHz** | M1 **60 MHz** / M2 **40 MHz** | Gowin STA + 实板压测 |
| **微架构 IPC** | CoreMark 实测 IPC (PSRAM) | M1 ≥ **0.68** / M2 ≥ **0.95** | M1 ≥ **0.78** / M2 ≥ **1.12** | Verilator 周期精确计数 |
| **综合算力** | 有效吞吐 (`CoreMark/s` 或等效 MIPS) | **≥ 28 MIPS** (~60 CoreMark) | **≥ 45 MIPS** (~110+ CoreMark) | `IPC × Fmax` DSE 帕累托最优 |
| **Cache 效率** | I-Cache / D-Cache 命中率 (CoreMark & XIP) | I$ ≥ **94%** / D$ ≥ **90%** | I$ ≥ **97%** / D$ ≥ **94%** | Verilator 硬件性能计数器 |
| **XIP 加速** | `0x3B` Dual-XIP + 预取相对 PSRAM 性能保持率 | **≥ 75%**（无显著抖动） | **≥ 88%** | CoreMark Flash-XIP vs PSRAM 对比 |
| **Linux 内存** | `CONFIG_XIP_KERNEL` 启动后 `free` 可用 PSRAM | **≥ 5.0 MB**（含双显存扣除） | **≥ 5.8 MB** | Verilator & 实板 `/proc/meminfo` |
| **Linux 启动** | 上电至 BusyBox `# ` 登录提示符冷启动时间 | **≤ 15 s** | **≤ 8 s** | 实板串口时间戳测量 |
| **双屏异显** | HDMI (640×480@60) + ST7789 (135×240) | **HDMI 60 Hz 零下溢 + IPS ≥ 40 fps (零间隙 DMA)** | **HDMI 60 Hz + IPS 稳定 60 fps (40/60 MHz ODDR 自主扫描)** | Verilator 帧比对 + 实板/逻辑分析仪实测 |
| **串口下载** | BL702 UART0 (`zep_loader.py`) 写入 PSRAM / Flash 吞吐 | **≥ 150 KB/s** (2 Mbps) | **≥ 250 KB/s** (3 Mbps) | 实板 1 MB 传输 + CRC32 校验 |

---

## 7. 四层自动化测试与闭环验证方案

### L0 — 模块级单元测试（Icarus Verilog / Verilator，秒级反馈）
每个独立 RTL 模块在进入集成前必须通过独立定向 + 随机化测试（`make sim-unit`）：
- `tb_rf`：2× 泵浦 4R2W BSRAM 寄存器堆同周期读写旁路、x0 恒零校验；
- `tb_bpu`：BTB 命中/缺失、2-bit BHT 饱和状态转移、RAS 嵌套调用/返回；
- `tb_icache` & `tb_dcache`：VIPT 2-Way LRU 替换、Write-Back Dirty 回写、`FENCE.I` 刷写、MMIO 绕过；
- `tb_mmu`：Sv32 4 KB 页与 4 MB 超级页漫游、权限 Fault（R/W/X/U/SUM/MXR/A/D）、`SFENCE.VMA`；
- `tb_spi_xip`：模拟 P25Q32U `0x3B` Dual-Output 时序、32B 突发、下一行流预取命中与分支跳转取消；
- `tb_uart_loader`：强制下载引脚锁存、BootROM 状态机、硬件 `uart_boot_bridge` 魔术帧 + 动态切波特率 (115200 → 3 Mbps) + CRC32 容错 + 串口透明直通切换；
- `tb_periph`：NS16550A FIFO/IRQ、PLIC 优先级仲裁、CLINT 64-bit 比较、AdvTimer PWM/死区/输入捕获、DMA M2M/M2P、HDMI VSync/行缓冲下溢断言、ST7789 SPI 帧协议解析。

### L1 — RISC-V 架构合规与微架构压力回归（Verilator，`make sim-isa`）
- 跑通官方 **`riscv-tests`** 全部适用套件：
  - `rv32ui-p-*`（基础整数全指令）
  - `rv32uc-p-*`（**RVC 16-bit 压缩指令全覆盖，含跨 32-bit/64-bit 边界非对齐取指**）
  - `rv32um-p-*`（乘除法边界：溢出、除零、`INT_MIN/-1`）
  - `rv32ua-p-*`（`LR.W/SC.W`、`AMO*.W`）
  - `rv32mi-p-*`（机器态异常、非法指令、断点、时钟中断、特权切换）
  - **`rv32si-p-*` & `rv32ui-v-*`（Sv32 虚拟内存、S 态陷阱委派、页错误全覆盖！）**
- 专项双发射压力用例（`DUAL_ISSUE=1`）：密集 RAW/WAW 依赖链、分支误预测同周期双发射冲刷、Load-Use 后紧跟 Pipe 1 指令、异构异常精确提交（确保 Slot 0 异常时 Slot 1 绝不污染架构状态！）。

### L2 — 全系统 Verilator 仿真、DSE 基准与双屏 Golden-PPM 校验（`make sim-soc` & `make dse-sweep`）
- **性能与甜点 DSE 自动化**：`dse_sweep.py` 对每种 `(DUAL_ISSUE, Cache, BTB, Freq)` 自动执行：
  1. Verilator 运行裸机 **CoreMark**（PSRAM 版 + Flash `0x3B` XIP 版）记录精确 `IPC`、`CoreMark/MHz`、`I$/D$ Miss Rate`；
  2. 调用 `gw_sh` 跑真实综合与 P&R，解析 `LUT4`、`BSRAM`、`WNS`、`Fmax`；
  3. 自动生成帕累托报表 `reports/dse_pareto.md`，标出 `有效吞吐 = CoreMark/MHz × Fmax` 冠军。
- **全栈 XIP Linux 仿真**：加载 Lima 编译出的真实 4 MB `flash_xip.bin` 与 TF 卡 `rootfs.ext2`，自动脚本断言：
  - `uart0` (`ttyS0`) 与 HDMI `fbcon` (`tty0`) 均完整捕获 `Linux version 6.`、`Run /sbin/init`、`# ` Shell 提示符；
  - 自动在模拟控制台输入 `free`、`cat /proc/iomem`、`./dual_disp_test` 并校验输出；
  - 虚拟帧捕获器自动导出 `sim/out/hdmi_frame.ppm` 与 `sim/out/ips_frame.ppm`，脚本逐像素比对 Golden 参考图，强制验证**双屏独立内容完全正确且零撕裂/下溢**。

### L3 — Gowin 无头签核与实板 HIL 自动化验收（`make synth && make report && make hil-test`）
- **综合/P&R 门禁**：`parse_reports.py` 强制断言 `Errors == 0 && LUT4 <= 92% && BSRAM <= 26 && WNS >= 0 && WHS >= 0`。
- **实板 HIL 自动验收脚本 (`scripts/host/hil_verify.py`)**：仅凭板载 BL702 单根 Type-C，自动执行 Ping → 切 3 Mbps 下载 PSRAM 裸机自检（PSRAM 全地址读写 + CoreMark + AdvTimer + HDMI/IPS 60 fps 彩条）→ 烧写 4 MB Flash 镜像 → 软重启捕获 Linux 启动日志 → 运行板载 `coremark` / `free` / 双屏切换命令，并验证 OpenOCD 通过 BL702 `GW_JTAG` 挂载 GDB，自动生成 `reports/tapeout_signoff.md`！

---

## 8. 软件栈与 Lima Linux 构建环境规划

- **Lima VM (`zeprv-builder`)**：在 macOS 上通过 `limactl` 启动轻量 Ubuntu ARM64/x86_64 实例，挂载 `/Users/akira/zeprv`（编译目录置于 VM 内部 ext4 卷 `/work/build` 确保 Linux 内核与 Buildroot 大小写敏感构建零异常且高速）。
- **工具链与发行版**：**Buildroot + `musl` (`BR2_TOOLCHAIN_USES_MUSL=y`) + BusyBox**（`riscv32-buildroot-linux-musl-gcc`, **`RV32IMAC_Zicsr_Zifencei`**, `ILP32` 软浮点 ABI；总 rootfs 仅 ~2 MB，进程内存开销极小且标准 POSIX 兼容性极佳）+ 裸机 `riscv32-unknown-elf-gcc`（用于 BootROM、`riscv-tests` 与 CoreMark）。
- **启动链与显示验收目标**：专注极简高速 **BootROM → OpenSBI → 精简 U-Boot → `CONFIG_XIP_KERNEL=y` Linux 6.x**（不引入 UEFI，暂不做重量 GUI）；验收目标为 **HDMI (`/dev/fb0`) 直接经 Linux `fbcon` 显示内核启动日志与交互 Shell (`tty0`)**，同时 **1.14" IPS (`/dev/fb1`, 60 fps 自主扫描)** 独立刷新不同画面（第二终端或极简 C `fb1_stat` 实时状态/测试帧）。
- **Linux 6.x 关键配置 (`sw/linux/configs/linux_zeprv_xip_defconfig`)**：
  - `CONFIG_ARCH_RV32I=y`, `CONFIG_RISCV_ISA_C=y`, `CONFIG_MMU=y`, `CONFIG_XIP_KERNEL=y`, `CONFIG_XIP_PHYS_ADDR=0x200C0000`, `CONFIG_PHYS_RAM_BASE=0x80000000`
  - `CONFIG_CC_OPTIMIZE_FOR_SIZE=y`, 启用 RVC 后未压缩 `xipImage` 预计仅 **~2.0–2.4 MB**（远低于 3.25 MB 分区上限，裕量充沛！）
  - 驱动全走主线原生：`SERIAL_8250`（板载 BL702 `ttyS0`）、`SPI_ZEP`/`SPI_OC_TINY` + `MMC_SPI`（TF 卡）、**双路 `FB_SIMPLE` + `FRAMEBUFFER_CONSOLE` (`fbcon`, HDMI `/dev/fb0` 显示 Shell + ST7789 60 fps 自主扫描 `/dev/fb1` 独立显示，零 CPU 刷屏开销！)**、`SIFIVE_PLIC`、`RISCV_TIMER`
  - `bootargs`：`earlycon=sbi console=tty0 console=ttyS0,115200 fbcon=map:0 root=/dev/mmcblk0p1 rootfstype=ext2 ro rootwait`
