#!/usr/bin/env python3
"""Unified Verilator simulation & riscv-tests regression runner for ZEP-RV32."""

import argparse
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SIM_OUT = ROOT / "sim/out"

CORE_SRCS = [
    "rtl/core/zeprv_pkg.sv",
    "rtl/core/zeprv_rvc_dec.sv",
    "rtl/core/zeprv_muldiv.sv",
    "rtl/core/zeprv_rf.sv",
    "rtl/core/zeprv_bpu.sv",
    "rtl/core/zeprv_mmu.sv",
    "rtl/core/zeprv_icache.sv",
    "rtl/core/zeprv_dcache.sv",
    "rtl/core/zeprv_csr.sv",
    "rtl/core/zeprv_core.sv",
]

SOC_SRCS = CORE_SRCS + [
    "rtl/soc/soc_cfg_pkg.sv",
    "rtl/soc/core_to_axi4.sv",
    "rtl/soc/axi4_xbar.sv",
    "rtl/soc/axi4_to_apb3.sv",
    "rtl/soc/apb3_intercon.sv",
    "rtl/soc/bootrom_axi4.sv",
    "rtl/soc/psram_axi4.sv",
    "rtl/soc/qspi_psram_ext.sv",
    "rtl/periph/clint.sv",
    "rtl/periph/plic.sv",
    "rtl/periph/uart_16550.sv",
    "rtl/periph/uart_boot_bridge.sv",
    "rtl/periph/sys_ctrl.sv",
    "rtl/periph/gpio.sv",
    "rtl/periph/adv_timer.sv",
    "rtl/periph/spi_master.sv",
    "rtl/periph/spi_xip.sv",
    "rtl/periph/dma_engine.sv",
    "rtl/display/hdmi_scanout.sv",
    "rtl/display/st7789_ctrl.sv",
    "rtl/debug/riscv_dm.sv",
    "rtl/soc/zeprv_soc.sv",
]


def run_cmd(cmd: list[str], cwd: pathlib.Path = ROOT) -> int:
    print(f"[run_sim] $ {' '.join(cmd)}")
    return subprocess.run(cmd, cwd=str(cwd)).returncode


def sim_phase0() -> int:
    SIM_OUT.mkdir(parents=True, exist_ok=True)
    obj_dir = SIM_OUT / "obj_phase0"
    srcs = [
        "rtl/ip_wrappers/gowin_sim_primitives.sv",
        "rtl/display/hdmi_colorbar.sv",
        "rtl/display/st7789_init_colorbar.sv",
        "rtl/periph/uart_echo_phase0.sv",
        "rtl/soc/zeprv_phase0_top.sv",
    ]
    cmd = [
        "verilator", "--cc", "--exe", "--build", "-j", "0", "--timing",
        "-Wno-WIDTHEXPAND", "-Wno-WIDTHTRUNC", "-Wno-UNUSEDSIGNAL", "-Wno-PINCONNECTEMPTY",
        "--Mdir", str(obj_dir), "--top-module", "zeprv_phase0_top",
        "-DSIMULATION", "-o", "Vzeprv_phase0", *srcs, "sim/verilator/tb_phase0.cpp",
    ]
    rc = run_cmd(cmd)
    return rc if rc != 0 else run_cmd([str(obj_dir / "Vzeprv_phase0")])


def build_core(dual_issue: int, enable_btb: int = 0) -> pathlib.Path:
    SIM_OUT.mkdir(parents=True, exist_ok=True)
    tag = f"{'m2' if dual_issue else 'm1'}_b{enable_btb}"
    obj_dir = SIM_OUT / f"obj_core_{tag}"
    exe = obj_dir / f"Vzeprv_core_{tag}"
    cmd = [
        "verilator", "--cc", "--exe", "--build", "-j", "0",
        "-Wno-WIDTHEXPAND", "-Wno-WIDTHTRUNC", "-Wno-UNUSEDSIGNAL", "-Wno-UNUSEDPARAM",
        "-Wno-PINCONNECTEMPTY", "-Wno-BLKSEQ",
        f"-GDUAL_ISSUE={dual_issue}",
        f"-GENABLE_BTB={enable_btb}",
        "--Mdir", str(obj_dir), "--top-module", "zeprv_core",
        "-DSIMULATION", "-o", exe.name, *CORE_SRCS, "sim/verilator/tb_core.cpp",
    ]
    rc = run_cmd(cmd)
    if rc != 0:
        sys.exit(rc)
    return exe


def build_soc(dual_issue: int = 0, enable_btb: int = 1, enable_ext_ram: int = 1,
              bootrom_hex: str = "sw/bootrom/bootrom.hex") -> pathlib.Path:
    SIM_OUT.mkdir(parents=True, exist_ok=True)
    tag = f"soc_m{2 if dual_issue else 1}_b{enable_btb}_e{enable_ext_ram}"
    obj_dir = SIM_OUT / f"obj_{tag}"
    exe = obj_dir / f"Vzeprv_{tag}"
    hex_abs = str((ROOT / bootrom_hex).resolve())
    cmd = [
        "verilator", "--cc", "--exe", "--build", "-j", "0",
        "-O3", "--x-assign", "fast", "--x-initial", "fast",
        "-Wno-WIDTHEXPAND", "-Wno-WIDTHTRUNC", "-Wno-UNUSEDSIGNAL", "-Wno-UNUSEDPARAM",
        "-Wno-PINCONNECTEMPTY", "-Wno-BLKSEQ", "-Wno-DECLFILENAME",
        f"-GDUAL_ISSUE={dual_issue}",
        f"-GENABLE_BTB={enable_btb}",
        f"-GENABLE_EXT_QSPI_PSRAM={enable_ext_ram}",
        f'-GBOOTROM_HEX="{hex_abs}"',
        "--Mdir", str(obj_dir), "--top-module", "zeprv_soc",
        "-DSIMULATION", "-o", exe.name, *SOC_SRCS, "sim/verilator/tb_soc.cpp",
    ]
    rc = run_cmd(cmd)
    if rc != 0:
        sys.exit(rc)
    return exe


def run_isa_suite(dual_issue: int, enable_btb: int, tests_dir: pathlib.Path, pattern: str) -> int:
    exe = build_core(dual_issue, enable_btb)
    # Exclude optional hardware-misaligned tests (ZEP-RV32 traps misaligned accesses
    # per RISC-V spec for OpenSBI emulation; trap compliance is verified by rv32mi-p-*-misaligned!)
    SKIP_TESTS = {"rv32ui-p-ma_data", "rv32ui-v-ma_data"}
    all_files = sorted(
        p for p in tests_dir.glob(pattern)
        if p.is_file() and not p.name.endswith(".dump") and p.name not in SKIP_TESTS
    )
    if not all_files:
        print(f"[run_sim] ERROR: No test binaries matching {pattern} in {tests_dir}", file=sys.stderr)
        return 2
    passed = 0
    failed = []
    for t in all_files:
        proc = subprocess.run([str(exe), str(t), "--max-cycles", "400000", "--quiet"])
        if proc.returncode == 0:
            passed += 1
        else:
            failed.append(t.name)
    tag = f"{'M2 (Dual-Issue)' if dual_issue else 'M1 (Single-Issue)'} BTB={enable_btb}"
    print(f"[ISA {tag}] {passed}/{len(all_files)} PASSED" + (f" | FAILED: {', '.join(failed)}" if failed else " — 100% PASS!"))
    return 0 if not failed else 1


def main() -> int:
    p = argparse.ArgumentParser(description="ZEP-RV32 Simulation Runner")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("phase0")

    p_core = sub.add_parser("core")
    p_core.add_argument("elf", type=pathlib.Path)
    p_core.add_argument("--dual-issue", type=int, default=0, choices=[0, 1])
    p_core.add_argument("--enable-btb", type=int, default=0, choices=[0, 1])
    p_core.add_argument("--max-cycles", type=int, default=500000)
    p_core.add_argument("--ram-lat", type=int, default=2)
    p_core.add_argument("--flash-lat", type=int, default=10)

    p_isa = sub.add_parser("isa")
    p_isa.add_argument("--dual-issue", type=int, default=0, choices=[0, 1])
    p_isa.add_argument("--enable-btb", type=int, default=0, choices=[0, 1])
    p_isa.add_argument("--tests-dir", type=pathlib.Path, default=ROOT / "sim/out/riscv_tests")
    p_isa.add_argument("--pattern", default="rv32*")

    p_soc = sub.add_parser("soc")
    p_soc.add_argument("--dual-issue", type=int, default=0, choices=[0, 1])
    p_soc.add_argument("--enable-btb", type=int, default=1, choices=[0, 1])
    p_soc.add_argument("--enable-ext-ram", type=int, default=1, choices=[0, 1])
    p_soc.add_argument("--bootrom-hex", default="sw/bootrom/bootrom.hex")
    p_soc.add_argument("--flash", type=pathlib.Path, default=None)
    p_soc.add_argument("--sd", type=pathlib.Path, default=None)
    p_soc.add_argument("--hdmi-ppm", type=pathlib.Path, default=None)
    p_soc.add_argument("--ips-ppm", type=pathlib.Path, default=None)
    p_soc.add_argument("--expect", default="")
    p_soc.add_argument("--max-cycles", type=int, default=6000000)
    p_soc.add_argument("--boot-dl", action="store_true")
    p_soc.add_argument("--no-ext-ram", action="store_true")
    p_soc.add_argument("--build-only", action="store_true")

    ns = p.parse_args()
    if ns.cmd == "phase0":
        return sim_phase0()
    if ns.cmd == "core":
        exe = build_core(ns.dual_issue, ns.enable_btb)
        return run_cmd([
            str(exe), str(ns.elf),
            "--max-cycles", str(ns.max_cycles),
            "--ram-lat", str(ns.ram_lat),
            "--flash-lat", str(ns.flash_lat),
        ])
    if ns.cmd == "isa":
        return run_isa_suite(ns.dual_issue, ns.enable_btb, ns.tests_dir, ns.pattern)
    if ns.cmd == "soc":
        exe = build_soc(ns.dual_issue, ns.enable_btb, ns.enable_ext_ram, ns.bootrom_hex)
        if ns.build_only:
            return 0
        args = [str(exe), "--max-cycles", str(ns.max_cycles)]
        if ns.flash: args += ["--flash", str(ns.flash)]
        if ns.sd: args += ["--sd", str(ns.sd)]
        if ns.hdmi_ppm: args += ["--hdmi-ppm", str(ns.hdmi_ppm)]
        if ns.ips_ppm: args += ["--ips-ppm", str(ns.ips_ppm)]
        if ns.expect: args += ["--expect", ns.expect]
        if ns.boot_dl: args += ["--boot-dl"]
        if ns.no_ext_ram: args += ["--no-ext-ram"]
        return run_cmd(args)
    return 1


if __name__ == "__main__":
    sys.exit(main())
