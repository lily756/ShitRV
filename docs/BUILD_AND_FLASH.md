# ZEP-RV32 构建、仿真与真板烧录手册

本文档提供 **ZEP-RV32** 从 Verilator 仿真、Gowin 无头 FPGA 综合、Linux 6.6.75 XIP 镜像交叉编译到 Tang Nano 9K 真板烧录的完整可复现步骤。

---

## 1. 环境准备

| 工具 | 用途 | 推荐版本 / 环境 |
| :--- | :--- | :--- |
| **Verilator** | RTL 周期级与全系统 Linux 仿真 | `>= 5.0`（macOS: `brew install verilator`） |
| **Python 3** | 自动化脚本、地址映射生成、`zep_loader.py`（零外部依赖） | `>= 3.10` |
| **Gowin EDA (`gw_sh` / `programmer_cli`)** | `GW1NR-9C` 综合、P&R 与 JTAG 烧录 | Gowin IDE Education / Standard（通过 `GOWIN_APP` 环境变量指定路径，默认 `/Volumes/SSB/Applications/GowinIDE.app`） |
| **Linux 交叉编译环境 (Lima / Ubuntu)** | 编译 OpenSBI v1.5.1、Linux 6.6.75、`musl 1.2.5`、BusyBox 1.36.1 | `sw/lima/zeprv-builder.yaml`（Ubuntu 24.04 + `gcc-riscv64-linux-gnu` + `gcc-riscv64-unknown-elf` + `device-tree-compiler` + `e2fsprogs`） |

---

## 2. Verilator 仿真验证

### 2.1 官方 102/102 RISC-V ISA 回归测试

```bash
make sim-isa
# 预期输出：[ISA M1 (Single-Issue) BTB=0] 102/102 PASSED — 100% PASS!
```

### 2.2 全 SoC 5/5 裸机自检（双内存 + DMA + AdvTimer + TF SPI + 双屏）

```bash
make sim-soc
# 预期输出：[5/5] Dual-Display FB0+FB1 Enabled! ALL SOC TESTS PASS!
```

### 2.3 Mainline Linux 6.6.75 XIP + `musl` + 双屏异显仿真

准备好 `sim/out/flash_xip.bin` 与 `sim/out/rootfs.ext2`（见第 4 节）后：

```bash
# 8 MB 裸板模式（禁用外挂 QPI PSRAM）
make sim-linux-8m

# 40 MB 双内存模式（片内 8 MB + 外挂 32 MB 4x ESP-PSRAM64H）
make sim-linux-40m
```

仿真完成后会在 `sim/out/` 输出双屏原始帧 `linux_*_hdmi.ppm`（640×480）与 `linux_*_ips.ppm`（240×135）。

---

## 3. Gowin FPGA 无头综合与时序签核

由于 Gowin 加密 IP 源码不纳入 Git 仓库，首次构建需先从 `.ipc` 生成片内 `PSRAM_HS` IP：

```bash
# 1. 生成地址映射寄存器头文件 & Gowin PSRAM_HS IP
make gen-map
make gen-ips

# 2. 无头综合 + 布局布线（输出 fpga/tangnano9k/build_soc/zeprv_soc_9k/impl/pnr/zeprv_soc_9k.fs）
make synth-soc

# 3. 解析资源/时序报告并执行 Gate 校验（写入 reports/ppa_dashboard.md）
make report-soc TAG=my_build
```

> **安全约束提醒**：
> - `build_full_soc.tcl` 严格保持 `-use_jtag_as_gpio 0`，永不锁死板载 JTAG。
> - Bank 3（Reset `S1` Pin 4、`S2` Pin 3、6 颗 LED Pin 10–16 与片内 PSRAM）严格约束为 `LVCMOS18`。
> - HDMI TMDS 使用 `LVCMOS33D` + Gowin `OSER10` + `ELVDS_OBUF`。

---

## 4. 软件栈构建（BootROM / OpenSBI / Linux 6.6.75 XIP / `musl` RootFS）

启动 Lima 构建机（或直接在 Ubuntu 24.04 Linux 主机执行）：

```bash
limactl start --name=zeprv-builder sw/lima/zeprv-builder.yaml
limactl shell zeprv-builder
```

### 4.1 构建 4 KB BootROM（已预编译提交 `sw/bootrom/bootrom.hex`）

```bash
cd /workspace/zeprv/sw/bootrom
riscv64-unknown-elf-gcc -march=rv32imac_zicsr_zifencei -mabi=ilp32 -Os -ffreestanding -nostdlib \
  -Wl,-T,bootrom.ld -o bootrom.elf bootrom_start.S bootrom.c
riscv64-unknown-elf-objcopy -O binary bootrom.elf bootrom.bin
python3 -c '
d = open("bootrom.bin","rb").read()
d += b"\x13\x00\x00\x00" * ((4096 - len(d)) // 4)
open("bootrom.hex","w").write("\n".join(f"{int.from_bytes(d[i:i+4],\"little\"):08x}" for i in range(0,4096,4)) + "\n")
'
```

### 4.2 编译 Device Tree (`zeprv_tangnano9k.dtb`)

```bash
dtc -I dts -O dtb -o /work/build/out/zeprv_tangnano9k.dtb /workspace/zeprv/sw/linux/dts/zeprv_tangnano9k.dts
```

### 4.3 编译 OpenSBI v1.5.1 (`fw_jump.bin`)

```bash
cd /work/build/opensbi
make CROSS_COMPILE=riscv64-linux-gnu- PLATFORM=generic PLATFORM_RISCV_XLEN=32 \
  PLATFORM_RISCV_ISA=rv32imac_zicsr_zifencei PLATFORM_RISCV_ABI=ilp32 \
  FW_TEXT_START=0x80700000 FW_JUMP_ADDR=0x20000000 FW_JUMP_FDT_ADDR=0x80780000 \
  -j$(nproc)
cp build/platform/generic/firmware/fw_jump.bin /work/build/out/
```

### 4.4 编译 Mainline Linux 6.6.75 XIP (`xipImage`)

```bash
cd /work/build/linux
patch -p1 < /workspace/zeprv/sw/linux/patches/0001-riscv32-xip-4m-fix.patch
patch -p1 < /workspace/zeprv/sw/linux/patches/0002-spi-oc-tiny-native-cs.patch
cp /workspace/zeprv/sw/linux/configs/zeprv32_xip_defconfig .config
make ARCH=riscv CROSS_COMPILE=riscv64-linux-gnu- olddefconfig
make ARCH=riscv CROSS_COMPILE=riscv64-linux-gnu- -j$(nproc) xipImage
cp arch/riscv/boot/xipImage /work/build/out/
```

### 4.5 打包 4 MB SPI Flash 镜像 (`sim/out/flash_xip.bin`)

```bash
python3 -c '
img = bytearray(b"\xff" * (4 * 1024 * 1024))
def put(off, path):
    b = open(path, "rb").read()
    img[off:off+len(b)] = b
    print(f"0x{off:06x}: {path} ({len(b)} B)")
put(0x000000, "/work/build/out/xipImage")
put(0x3B0000, "/work/build/out/fw_jump.bin")
put(0x3FC000, "/work/build/out/zeprv_tangnano9k.dtb")
open("/workspace/zeprv/sim/out/flash_xip.bin", "wb").write(img)
'
```

### 4.6 打包 `musl 1.2.5` + `BusyBox 1.36.1` + `fb1_demo` 根文件系统 (`sim/out/rootfs.ext2`)

使用 `musl 1.2.5`（RV32IMAC `ilp32` 软浮点 sysroot）静态编译 `busybox` 与 `sw/linux/userspace/fb1_demo.c`，随后打包为 8 MB `ext2` 镜像：

```bash
mke2fs -t ext2 -d /work/build/rootfs -b 1024 -L zeprv_root /workspace/zeprv/sim/out/rootfs.ext2 8M
e2fsck -fn /workspace/zeprv/sim/out/rootfs.ext2
```

---

## 5. Tang Nano 9K 真板烧录与启动

### 5.1 烧录 FPGA 比特流

```bash
# 临时写入 SRAM（断电失效，适合调试）
make flash-soc-sram

# 固化至 GW1NR-9C 内部 embFlash（上电自动加载）
make flash-soc
```

### 5.2 通过 BL702 串口写入 4 MB Linux XIP Flash (`flash_xip.bin`)

1. 按住板载 **S2（Force-Download，Pin 3）**，短按 **S1（Reset，Pin 4）** 进入 BootROM 下载模式（空白 Flash 上电会自动进入）。
2. 检查连通性并高速烧录（`zep_loader.py` 自动跳过空白扇区并做逐扇区 CRC32 校验）：

```bash
python3 scripts/host/zep_loader.py ping  --port /dev/cu.usbserial-21101
python3 scripts/host/zep_loader.py flash --port /dev/cu.usbserial-21101 --baud 1125000 --file sim/out/flash_xip.bin
```

### 5.3 烧写 TF 卡根文件系统

将 TF 卡插入读卡器，确认盘符（macOS 下可通过 `diskutil list` 查看，例如 `/dev/disk4`）：

```bash
diskutil unmountDisk /dev/diskX
sudo dd if=sim/out/rootfs.ext2 of=/dev/rdiskX bs=1m status=progress
diskutil eject /dev/diskX
```

将 TF 卡插入 Tang Nano 9K 卡槽，连接 HDMI 显示器与 USB-C（串口 115200 8N1），按 **S1** 复位即可在 HDMI 看到 Tux + Linux Shell，在 1.14" IPS 屏看到实时双屏仪表盘。

---

## 6. 可选 40 MB 双内存扩展接线（4× `ESP-PSRAM64H`）

无需修改比特流或内核，焊上 2 颗（+16 MB → 24 MB）或 4 颗（+32 MB → 40 MB）`ESP-PSRAM64H` 即可被 BootROM 自动探测启用：

| 信号 | Tang Nano 9K Pin | 说明 |
| :--- | :---: | :--- |
| `qpsram_clk` | `35` | 共享时钟（18 MHz @ `sys_clk=36 MHz`） |
| `qpsram_ce0_n` | `34` | Rank 0 片选（Chip 0 + Chip 1 = +16 MB） |
| `qpsram_ce1_n` | `57` | Rank 1 片选（Chip 2 + Chip 3 = +16 MB） |
| `qpsram_io[3:0]` | `40, 41, 42, 51` | 低半字节（Chip 0 / Chip 2 `SIO[3:0]`） |
| `qpsram_io[7:4]` | `53, 54, 55, 56` | 高半字节（Chip 1 / Chip 3 `SIO[3:0]`） |
