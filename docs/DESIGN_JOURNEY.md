# ZEP-RV32 人机协同全流程共创纪实 (From Prompt #1 to Real Silicon)

> **目标**：在一块仅有 **8,640 LUT4 / 26 BSRAM / 2 rPLL** 的 **Sipeed Tang Nano 9K (`GW1NR-LV9QN88PC6/I5`)** 上，通过“人类架构师 + AI 自动化 EDA/全栈闭环”，从零设计一颗带标准 **AMBA AXI4 + APB3** 总线、自研 **RV32IMAC + Sv32 MMU** 核、双内存架构（8 MB 片内 SiP + 可扩展 32 MB 外部 QPI PSRAM）、4 MB Flash XIP 与双屏异显的 SoC，并在真实芯片上跑起 **Mainline Linux 6.6.75 + `musl` + BusyBox**。

![Tang Nano 9K 真机实拍 — 单 USB-C 启动 Linux 6.6.75 双屏异显](images/real_board_linux_dual_display.jpg)

---

## 一、全流程协同路线图

```mermaid
flowchart LR
  P1["阶段 1: 15 轮 /plan 架构共创<br/>锁定 ISA / AXI4+APB3 / 40MB / BL702 / XIP"]
  P2["阶段 2: Phase 0 真板物理摸底<br/>人眼观察 LED/IPS/HDMI 采集卡<br/>3 轮调通双屏"]
  P3["阶段 3: AI 自主全栈构建<br/>RTL + 102/102 ISA + 17 轮 PPA 收敛<br/>Linux 6.6 XIP + Verilator 双屏出图"]
  P4["阶段 4: 工程沉淀 (/learn)<br/>文档 / GitHub / AGENTS.md / Skills"]
  P5["阶段 5: Phase 6 真机 Bring-Up<br/>攻克 4 个硅片坑<br/>实板点亮双屏 Linux 6.6.75"]

  P1 --> P2 --> P3 --> P4 --> P5
```

---

## 二、阶段 1：15 轮对话中“聊”出来的芯片架构

在动手写第一行 RTL 之前，我们通过 15 轮 `/plan` 交互式讨论，把一个开放想法收敛成了量化可执行的硬件规格书（[SPEC.md](SPEC.md)）：

| 讨论议题 | 人类决策 / 关键直觉 | 最终落地的工程架构 |
| :--- | :--- | :--- |
| **处理器微架构** | 在有限 LUT 预算内尽量压榨性能、在 IPC 与主频间找甜点，并尽量支持 Flash XIP | 自研 `RV32IMAC_Zicsr_Zifencei` + Sv32 MMU + VIPT 4 KB I$/D$；保留参数化 DSE，经实测收敛为单发射甜点核 |
| **片上互联 (NoC)** | 坚持使用标准总线，方便后续增减外设 | 完整 **AMBA AXI4（3×5 稀疏交叉开关）+ AMBA APB3（12 从设备）**，拒绝非标私有总线 |
| **启动链裁剪** | 明确放弃 U-Boot UEFI，直奔最轻最快的 XIP 启动链 | **4 KB BootROM → OpenSBI v1.5.1 → Mainline Linux 6.6.75 XIP** |
| **双内存合体扩展** | 提出外挂 QSPI PSRAM 与板载 8 MB SiP 合体，并从 1 颗一路加码到 **4 颗 `ESP-PSRAM64H`**（2.5 元/片） | 裸板 8 MB 原生启动；预留 11-pin 双 Rank 8-bit Dual-QPI（含字节 RMW），BootROM 自动探测 **8 / 24 / 40 MB** 并动态修补 DTB |
| **单 USB-C 极简调试** | 最初考虑 USB-Device IP，随后提出复用板载 **BL702**（JTAG + UART0 + 强制下载脚 `S2`），干掉全部外接模块 | 零外部模块、单根 Type-C 完成 JTAG 烧录 + 串口控制台 + CRC32 高速 Flash 烧录 |
| **系统与双屏分工** | 选择 `musl` + 极简根文件系统，先出 `fb` 与 shell，并将小屏与大屏显示角色互换 | **1.14" ST7789 IPS = `/dev/fb0`**（Tux + `fbcon` + shell），**HDMI 640×480@60 = `/dev/fb1`**（自适应 `fb1_demo` 仪表盘） |

---

## 三、阶段 2：Phase 0 真板物理摸底（人机闭环点屏）

为了避免“把整颗 SoC 和 Linux 一起塞进 FPGA 后排错无从下手”，我们先做了仅 **769 LUT4** 的最小 Phase 0 物理验证工程（[zeprv_phase0_top.sv](../rtl/soc/zeprv_phase0_top.sv)）。

- **第 1 轮**：你直接看着开发板反馈 *“屏幕没亮啊”* → 检查 LED 心跳、电源与 ST7789 初始化时序。
- **第 2 轮**：你精确描述 *“一个闪灯、一个常亮、三个灭、一个快闪；IPS 背光亮但没图，HDMI 采集卡彩条正常在动”* → 瞬间排除时钟/PLL/HDMI 问题，将范围缩小到 ST7789 SPI 驱动。
- **第 3 轮**：你建议 *“降到 30fps 看看”* → 放弃高速 ODDR SPI，改用 **18–24 MHz 纯触发器逻辑 + Sipeed 实板验证 ST7789V3 初始化序列与 `CASET 40..279` / `RASET 53..187` 窗口**。3 轮之内（`phase0` → `phase0_ips_fix` → `phase0_ips_24mhz`），真板双屏同时稳定点亮。

---

## 四、阶段 3：AI 自主全栈构建与 17 轮 PPA 闭环收敛

在你确认 *“好了，都能正常工作了，继续往下做吧”* 后，进入全自动化研发与验证闭环（Phases 1–5）：

1. **全自研 RTL 与功能验证**
   - 编写 30+ 个 SystemVerilog 模块：CPU 核心、Sv32 MMU、I$/D$ Cache、AXI4/APB3 互联、SiP PSRAM 桥、外部 Dual-QPI PSRAM（带字节级 RMW）、4 MB `0x3B` Dual-Output Flash XIP、CLINT/PLIC/UART16550/DMA/AdvTimer/SPI-SD 以及双独立硬件扫描引擎。
   - 通过 **102 / 102 官方 `riscv-tests`（100% PASS）** 与 **5 / 5 全 SoC 自检回归**。
2. **8,640 LUT4 里的 17 轮极限 PPA 收敛**（完整记录见 [ppa_dashboard.md](../reports/ppa_dashboard.md)）
   - `round8` 首次综合时 `WNS = -21.833 ns`（2,757 条违例）；
   - 通过冷 CSR 压入分布式 RAM、RV32A 复用主 ALU、裁剪未用高位 GPIO、精简 CLINT `mtime` 写口、以及将 [psram_axi4.sv](../rtl/soc/psram_axi4.sv) 的 32-bit 写字节掩码直接打包进原有 `SDPX9B` 36-bit BSRAM 的高 4 位奇偶位（0 新增 BSRAM、省 ~75 LUT4），最终收口至：
     - **LUT4：`8,399 / 8,640`（97.21%）**
     - **FF：`3,472 / 6,480`（53.58%）**
     - **BSRAM：`22 / 26`（84.62%）**
     - **主频：`sys_clk = 37.686 MHz`（`WNS = +1.243 ns`, `WHS = +0.453 ns`, `0/0` 违例），`clk_pix = 48.369 MHz`**
3. **主线 Linux 6.6.75 XIP + `musl` 移植与 Verilator 出图签核**
   - 在本机 Lima Linux VM 内编译主线 Linux 6.6.75 XIP（补丁见 [0001-riscv32-xip-4m-fix.patch](../sw/linux/patches/0001-riscv32-xip-4m-fix.patch)、[0002-spi-oc-tiny-native-cs.patch](../sw/linux/patches/0002-spi-oc-tiny-native-cs.patch)）、OpenSBI v1.5.1 与静态 `musl 1.2.5` + `BusyBox v1.36.1` `rootfs.ext2`。
   - 攻克 Verilator 下 `mmc_spi` 多块读缺失 `N_AC` (`0xFF`) 字节引发 `ext2` 损坏的问题，完成 8 MB 裸板、40 MB 双内存、以及 IPS=`/dev/fb0` & HDMI=`/dev/fb1` 双屏互换的仿真出图核验。

---

## 五、阶段 4：文档化与 `/learn` 经验沉淀

全系统仿真签核并推送 GitHub 后，通过 `/learn` 将整套硬件红线与自动化排错套路固化进仓库，保证后续迭代零退化：
- [AGENTS.md](../AGENTS.md)：锁定 JTAG 不可禁用、Bank 3 `LVCMOS18`、HDMI `LVCMOS33D`、SiP PSRAM 物理反相时钟、ST7789 纯 FF 时序与严禁提交加密 IP 的铁律。
- [gowin-tangnano9k-eda](../.agents/skills/gowin-tangnano9k-eda/SKILL.md) & [rv32-linux-xip-bringup](../.agents/skills/rv32-linux-xip-bringup/SKILL.md)：封装无头 `gw_sh`、`openFPGALoader`、macOS 零依赖 BL702 串口工具与 RV32 Linux XIP 排错 Runbook。

---

## 六、阶段 5：Phase 6 真实硅片 Bring-Up（联手攻克 4 个真机硬坑）

仿真模型永远比真实硅片温柔，真机 Bring-Up 阶段你的每次实测反馈与资料提供都精准击中了根因：

1. **坑 1：`programmer_cli` 写 `embFlash` 报 `0x00035421` (`Verify Failed at 0`)**
   - 切换为 Homebrew `openFPGALoader -b tangnano9k -f`，13 秒完成片内 `embFlash` 烧录（`CRC check: Success`）。
2. **坑 2：真机上电后 LED1 熄灭、串口无输出（`psram_init_calib = 0`）**
   - 你提供原厂 `Gowin_PSRAM_Memory_Interface_HS_RefDesign`；交叉核对发现 `GW1NR-LV9QN88PC6/I5` QFN88P 封装 Die 1 差分时钟物理反相，必须同时设置 `` `define clock_reverse ``、`` `define CK0_SINGLE ``、`` `define CK1_DIFF `` 与 `C1_Reverse_Clk="true"`。补齐后真机立刻校准通过并吐出 `ZP / [ZEP-RV32] BootROM`。
3. **坑 3：真机 `BootROM` 堆栈与下载协议 CRC 异常**
   - 对照 Gowin `IPUG943` 与官方 `psram_test.v` 定位根因：`burst16` 模式要求任意两次连续 `cmd_en` 间隔 **`Tcmd >= 14` 个 `clk_out` 周期**，而 Write-Through D$ 的连续 `sw`/`sb` 仅间隔 5–6 周期。在 [psram_axi4.sv](../rtl/soc/psram_axi4.sv) 增加 `tcmd_cnt` 冷却与纯寄存 `cmd_en`（同时用 36-bit `SDPX9B` 奇偶位省回 75 LUT4）后，实板 **8 MB SiP PSRAM 16B 全字节掩码 + 8 KB D$ 驱逐回读达成 `0 / 8192` 误码**！
4. **坑 4：板载 4 MB `P25Q32H` 烧录与 macOS `IOSSIOSPEED`**
   - 实测 JTAG 外部 Flash 烧录过慢（预计 2.5 小时），转用自研 BootROM BL702 串口协议 [zep_loader.py](../scripts/host/zep_loader.py)；同时修掉 macOS 64 位 `IOSSIOSPEED` (`0x80085402`, 8 字节 `speed_t`) 并记录“不要在打开串口时并发调用 `openFPGALoader`”。以 115200 bps 稳态刷入全部 **664 个非空 4 KB 扇区（2,656 KB）** 并通过 18 MHz `0x3B` Dual-Output XIP 硬件 CRC32 全量校验。

最终实机一键引导，**单根 USB-C + HDMI 零外接模块**在 Tang Nano 9K 上实时跑起 **OpenSBI v1.5.1 → Mainline Linux 6.6.75 XIP → 挂载真实 TF 卡 `rootfs.ext2` → 1.14" IPS `/dev/fb0` 显示彩色 Tux + `fbcon`（`MemTotal: 6656 kB`, `MemFree: 4380 kB`）与 HDMI `/dev/fb1` 实时仪表盘同时点亮**！

---

## 七、这套人机共创范式的核心体会

- **人类做“总架构师 + 物理世界的眼睛与手”**：定义边界与取舍（总线标准、裁剪 UEFI、4× QPI PSRAM、单 USB-C BL702）、观察板载 LED/屏幕/采集卡、提供原厂资料与按键配合。
- **AI 做“全栈工程师 + 自动化 EDA/仿真流水线”**：承担全部 RTL、验证平台、Linux/OpenSBI 移植、17 轮无头 PPA 收敛和串口工具开发，且每一步坚持用 Verilator、Gowin STA 与实板数据说话。
- **分层验证 + 及时沉淀**：Phase 0 先过物理通路、Phase 1–5 在仿真打通 Linux、Phase 6 只处理真实硅片差异，并通过 `/learn` 持续固化知识，最终在 8,640 LUT4 的微小 FPGA 上完成了从想法到真实芯片跑起双屏主线 Linux 的完整闭环。
