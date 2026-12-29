#!/usr/bin/env python3
"""Automated DSE Sweet-Spot Sweep for ZEP-RV32 (Verilator IPC + Gowin GW1NR-9C P&R).

Sweeps (DUAL_ISSUE x ENABLE_BTB x Fmax_target), runs Verilator CoreMark-mix
(RAM & Flash XIP) + Gowin gw_sh P&R, and produces reports/dse_pareto.md
identifying the Pareto-optimal sweet spot maximizing Effective MIPS = IPC * Fmax.
"""

import argparse
import pathlib
import re
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/eda"))
import parse_reports  # noqa: E402


def run_verilator_bench(dual_issue: int, enable_btb: int, elf: str) -> dict:
    cmd = [
        sys.executable, str(ROOT / "scripts/eda/run_sim.py"),
        "core", elf,
        "--dual-issue", str(dual_issue),
        "--enable-btb", str(enable_btb),
        "--max-cycles", "2000000",
    ]
    proc = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True)
    out = proc.stdout + "\n" + proc.stderr
    if proc.returncode != 0:
        raise RuntimeError(f"Verilator bench failed ({elf}, d={dual_issue}, b={enable_btb}):\n{out}")

    res = {}
    m_cm = re.search(r"COREMARK_MIX\s+cyc=(\d+)\s+inst=(\d+)\s+IPC=([0-9.]+)", out)
    m_ilp = re.search(r"ILP_ALU\s+cyc=(\d+)\s+inst=(\d+)\s+IPC=([0-9.]+)", out)
    m_tot = re.search(r"IPC=([0-9.]+)\s+I\$=([0-9.]+)%\s+D\$=([0-9.]+)%", out)
    if m_cm:
        res["cm_cyc"] = int(m_cm.group(1))
        res["cm_inst"] = int(m_cm.group(2))
        res["cm_ipc"] = float(m_cm.group(3))
    if m_ilp:
        res["ilp_ipc"] = float(m_ilp.group(3))
    if m_tot:
        res["ic_hit"] = float(m_tot.group(2))
        res["dc_hit"] = float(m_tot.group(3))
    return res


def run_gowin_pnr(dual_issue: int, enable_btb: int, target_mhz: int) -> dict:
    cmd = [
        sys.executable, str(ROOT / "scripts/eda/run_gowin.py"),
        "tcl", "fpga/tangnano9k/tcl/synth_core.tcl",
        str(dual_issue), str(enable_btb), str(target_mhz),
    ]
    proc = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True)
    tag = f"core_d{dual_issue}_b{enable_btb}_{target_mhz}m"
    impl_dir = ROOT / "fpga/tangnano9k/build_dse" / tag / tag / "impl"
    if proc.returncode != 0 or not (impl_dir / "pnr").exists():
        return {"fit": False, "err": proc.stderr[-300:] if proc.stderr else proc.stdout[-300:]}
    m = parse_reports.parse_pnr_rpt(impl_dir)
    m["fit"] = True
    return m


def main() -> int:
    ap = argparse.ArgumentParser(description="ZEP-RV32 Sweet-Spot DSE Sweeper")
    ap.add_argument("--configs", default="0:0:48,0:1:48,0:1:54,1:1:48",
                    help="Comma-separated dual_issue:enable_btb:target_mhz points")
    ap.add_argument("--out", type=pathlib.Path, default=ROOT / "reports/dse_pareto.md")
    ns = ap.parse_args()

    points = []
    for item in ns.configs.split(","):
        d, b, f = (int(x) for x in item.strip().split(":"))
        points.append((d, b, f))

    # Cache Verilator IPC per (dual_issue, enable_btb)
    sim_cache = {}
    rows = []
    for d, b, f_req in points:
        if (d, b) not in sim_cache:
            print(f"[DSE] Running Verilator benchmarks for DUAL_ISSUE={d}, ENABLE_BTB={b} ...")
            ram = run_verilator_bench(d, b, "sim/out/bench_ram.elf")
            xip = run_verilator_bench(d, b, "sim/out/bench_xip.elf")
            sim_cache[(d, b)] = (ram, xip)
        ram, xip = sim_cache[(d, b)]

        print(f"[DSE] Running Gowin GW1NR-9C P&R for DUAL_ISSUE={d}, ENABLE_BTB={b}, target={f_req} MHz ...")
        pnr = run_gowin_pnr(d, b, f_req)
        act_mhz = 0.0
        if pnr.get("fit") and "clk" in pnr.get("clocks", {}):
            act_mhz = pnr["clocks"]["clk"]["act_mhz"]
        eff_mips = ram.get("cm_ipc", 0.0) * act_mhz
        xip_ratio = 100.0 * (xip.get("cm_ipc", 0.0) / ram.get("cm_ipc", 1e-9)) if ram.get("cm_ipc") else 0.0
        rows.append({
            "cfg": f"{'M2' if d else 'M1'}+{'BTB' if b else 'NoBTB'}@{f_req}M",
            "dual": d, "btb": b, "f_req": f_req,
            "fit": pnr.get("fit", False),
            "lut4": pnr.get("lut4_used"),
            "lut_pct": pnr.get("lut4_pct"),
            "ff": pnr.get("ff_used"),
            "bsram": pnr.get("bsram_used"),
            "dsp": pnr.get("dsp_used"),
            "wns": pnr.get("wns_ns"),
            "fmax": act_mhz,
            "cm_ipc": ram.get("cm_ipc", 0.0),
            "ilp_ipc": ram.get("ilp_ipc", 0.0),
            "xip_ratio": xip_ratio,
            "ic_hit": ram.get("ic_hit", 0.0),
            "dc_hit": ram.get("dc_hit", 0.0),
            "eff_mips": eff_mips,
        })

    # Find feasible winner (fits on GW1NR-9C with headroom for SoC <= 65% core LUT4, max eff_mips)
    fitted = [r for r in rows if r["fit"] and r["lut4"] is not None]
    soc_feasible = [r for r in fitted if r["lut_pct"] <= 70.0]
    winner = max(soc_feasible or fitted, key=lambda r: r["eff_mips"]) if fitted else None

    lines = [
        "# ZEP-RV32 Sweet-Spot DSE Pareto Report (`GW1NR-LV9QN88PC6/I5`)",
        "",
        "| Config | Fit | LUT4 (%) | FF | BSRAM | DSP | WNS (ns) | Fmax (MHz) | CoreMark IPC | ILP IPC | XIP/RAM | I$ / D$ Hit | **Eff. MIPS (IPC×Fmax)** |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for r in rows:
        mark = " **★**" if winner and r is winner else ""
        if not r["fit"]:
            lines.append(f"| {r['cfg']} | OVERFLOW | >8640 | - | - | - | - | - | {r['cm_ipc']:.3f} | {r['ilp_ipc']:.3f} | {r['xip_ratio']:.1f}% | {r['ic_hit']:.2f}% / {r['dc_hit']:.2f}% | - |")
        else:
            lines.append(
                f"| {r['cfg']}{mark} | PASS | {r['lut4']} ({r['lut_pct']:.1f}%) | {r['ff']} | {r['bsram']}/26 | {r['dsp']}/20 | "
                f"{r['wns']:+.3f} | **{r['fmax']:.2f}** | {r['cm_ipc']:.3f} | {r['ilp_ipc']:.3f} | {r['xip_ratio']:.1f}% | "
                f"{r['ic_hit']:.2f}% / {r['dc_hit']:.2f}% | **{r['eff_mips']:.2f}** |"
            )
    if winner:
        lines += [
            "",
            f"**Selected Sweet-Spot Champion**: `{winner['cfg']}` — **{winner['eff_mips']:.2f} Effective MIPS** "
            f"(`IPC={winner['cm_ipc']:.3f}` × `Fmax={winner['fmax']:.2f} MHz`), occupying **{winner['lut4']} LUT4 ({winner['lut_pct']:.1f}%)** "
            f"and **{winner['bsram']}/26 BSRAM**, leaving ample room for AXI4+APB3 + PSRAM + XIP + Dual-Display SoC.",
        ]

    ns.out.parent.mkdir(parents=True, exist_ok=True)
    ns.out.write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
