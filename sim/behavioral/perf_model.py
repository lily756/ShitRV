#!/usr/bin/env python3
"""Stage 1 Behavioral Microarchitecture Pareto Explorer for ZEP-RV32 v2."""

import csv
import io
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
SIM_CPP = ROOT / "sim/behavioral/perf_sim.cpp"
SIM_BIN = ROOT / "sim/out/perf_sim"

WORKLOADS = [
    ("bench_ram",       ROOT / "sim/out/trace_bench_ram.bin"),
    ("bench_xip",       ROOT / "sim/out/trace_bench_xip.bin"),
    ("linux_sv32_init", ROOT / "sim/out/trace_linux_sv32.bin"),
    ("linux_sv32_mid",  ROOT / "sim/out/trace_linux_mid.bin"),
]

# Baseline real-silicon cold-boot reference: 190 s @ 36 MHz, ~121.9M retired instructions
LINUX_BOOT_INST_REF = 121_930_000.0


def build_sim():
    SIM_BIN.parent.mkdir(parents=True, exist_ok=True)
    cmd = ["c++", "-O3", "-std=c++17", str(SIM_CPP), "-o", str(SIM_BIN)]
    subprocess.run(cmd, check=True)


def run_trace(path: pathlib.Path):
    out = subprocess.check_output([str(SIM_BIN), str(path)], text=True)
    return list(csv.DictReader(io.StringIO(out)))


def main():
    build_sim()
    results = {}
    for label, path in WORKLOADS:
        if not path.exists() or path.stat().st_size == 0:
            print(f"[WARN] Missing trace: {path}", file=sys.stderr)
            continue
        results[label] = run_trace(path)

    for label, rows in results.items():
        print(f"\n================ {label.upper()} ({rows[0]['inst']} inst) ================")
        hdr = f"{'Config':<30} {'MHz':>4} {'IPC':>6} {'CPI':>6} {'MIPS':>6} {'I$%':>6} {'D$%':>6} {'BR%':>6} | {'XIP':>5} {'WT':>5} {'D$m':>5} {'PTW':>5} {'SHF':>5} {'BRf':>5} {'DSP':>5}"
        print(hdr)
        print("-" * len(hdr))
        for r in rows:
            print(
                f"{r['name']:<30} {float(r['sys_mhz']):>4.1f} {float(r['ipc']):>6.3f} "
                f"{float(r['cpi']):>6.2f} {float(r['mips']):>6.2f} {float(r['ic_hr']):>6.2f} "
                f"{float(r['dc_hr']):>6.2f} {float(r['br_acc']):>6.2f} | "
                f"{float(r['c_xip']):>5.2f} {float(r['c_dc_wt']):>5.2f} {float(r['c_dc_m']):>5.2f} "
                f"{float(r['c_ptw']):>5.2f} {float(r['c_sh']):>5.2f} {float(r['c_br']):>5.2f} "
                f"{float(r['c_disp']):>5.2f}"
            )

    if "linux_sv32_init" in results and "linux_sv32_mid" in results:
        print("\n================ COMBINED LINUX 6.6.75 ESTIMATE (INIT + MID AVG) ================")
        print(f"{'Config':<30} {'MHz':>4} {'BenchIPC':>8} {'LinIPC':>7} {'LinMIPS':>8} {'EstBoot':>8}")
        print("-" * 74)
        b_map = {r["name"]: r for r in results.get("bench_ram", [])}
        m_map = {r["name"]: r for r in results["linux_sv32_mid"]}
        for r1 in results["linux_sv32_init"]:
            n = r1["name"]
            r2 = m_map[n]
            rb = b_map.get(n)
            # Harmonic mean of IPC (= avg CPI) across early & mid kernel traces
            cpi_avg = 0.5 * (float(r1["cpi"]) + float(r2["cpi"]))
            ipc_avg = 1.0 / cpi_avg
            mhz = float(r1["sys_mhz"])
            mips = ipc_avg * mhz
            est_boot_s = (LINUX_BOOT_INST_REF / (mips * 1e6))
            b_ipc = float(rb["ipc"]) if rb else 0.0
            print(f"{n:<30} {mhz:>4.1f} {b_ipc:>8.3f} {ipc_avg:>7.3f} {mips:>8.2f} {est_boot_s:>7.1f}s")


if __name__ == "__main__":
    main()
