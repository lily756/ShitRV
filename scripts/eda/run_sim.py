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


def build_core(dual_issue: int) -> pathlib.Path:
    SIM_OUT.mkdir(parents=True, exist_ok=True)
    tag = "m2" if dual_issue else "m1"
    obj_dir = SIM_OUT / f"obj_core_{tag}"
    exe = obj_dir / f"Vzeprv_core_{tag}"
    cmd = [
        "verilator", "--cc", "--exe", "--build", "-j", "0",
        "-Wno-WIDTHEXPAND", "-Wno-WIDTHTRUNC", "-Wno-UNUSEDSIGNAL", "-Wno-UNUSEDPARAM",
        "-Wno-PINCONNECTEMPTY", "-Wno-BLKSEQ",
        f"-GDUAL_ISSUE={dual_issue}",
        "--Mdir", str(obj_dir), "--top-module", "zeprv_core",
        "-DSIMULATION", "-o", exe.name, *CORE_SRCS, "sim/verilator/tb_core.cpp",
    ]
    rc = run_cmd(cmd)
    if rc != 0:
        sys.exit(rc)
    return exe


def run_isa_suite(dual_issue: int, tests_dir: pathlib.Path, pattern: str) -> int:
    exe = build_core(dual_issue)
    # Match ELF binaries (exclude .dump files)
    all_files = sorted(p for p in tests_dir.glob(pattern) if p.is_file() and not p.name.endswith(".dump"))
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
    tag = "M2 (Dual-Issue)" if dual_issue else "M1 (Single-Issue)"
    print(f"[ISA {tag}] {passed}/{len(all_files)} PASSED" + (f" | FAILED: {', '.join(failed)}" if failed else " — 100% PASS!"))
    return 0 if not failed else 1


def main() -> int:
    p = argparse.ArgumentParser(description="ZEP-RV32 Simulation Runner")
    sub = p.add_subparsers(dest="cmd", required=True)
    sub.add_parser("phase0")

    p_core = sub.add_parser("core")
    p_core.add_argument("elf", type=pathlib.Path)
    p_core.add_argument("--dual-issue", type=int, default=0, choices=[0, 1])
    p_core.add_argument("--max-cycles", type=int, default=500000)
    p_core.add_argument("--ram-lat", type=int, default=2)
    p_core.add_argument("--flash-lat", type=int, default=10)

    p_isa = sub.add_parser("isa")
    p_isa.add_argument("--dual-issue", type=int, default=0, choices=[0, 1])
    p_isa.add_argument("--tests-dir", type=pathlib.Path, default=ROOT / "sim/out/riscv_tests")
    p_isa.add_argument("--pattern", default="rv32*")

    ns = p.parse_args()
    if ns.cmd == "phase0":
        return sim_phase0()
    if ns.cmd == "core":
        exe = build_core(ns.dual_issue)
        return run_cmd([
            str(exe), str(ns.elf),
            "--max-cycles", str(ns.max_cycles),
            "--ram-lat", str(ns.ram_lat),
            "--flash-lat", str(ns.flash_lat),
        ])
    if ns.cmd == "isa":
        return run_isa_suite(ns.dual_issue, ns.tests_dir, ns.pattern)
    return 1


if __name__ == "__main__":
    sys.exit(main())
