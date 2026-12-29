#!/usr/bin/env python3
"""Parse Gowin 1.9.x PnR resource, timing_paths, and tr_content reports into JSONL + Markdown."""

import argparse
import datetime
import json
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
REPORTS_DIR = ROOT / "reports"
ITER_JSONL = REPORTS_DIR / "iterations.jsonl"
DASHBOARD_MD = REPORTS_DIR / "ppa_dashboard.md"

LUT4_CAP = 8640
FF_CAP = 6480
BSRAM_CAP = 26
DSP_CAP = 20


def strip_html(text: str) -> str:
    text = re.sub(r"<(script|style)[^>]*>.*?</\1>", " ", text, flags=re.S | re.I)
    text = re.sub(r"<[^>]+>", " ", text)
    return re.sub(r"[ \t]+", " ", text)


def parse_pnr_rpt(impl_dir: pathlib.Path) -> dict:
    metrics = {
        "lut4_used": None,
        "lut4_pct": None,
        "lut_only": None,
        "alu_used": None,
        "ff_used": None,
        "bsram_used": 0,
        "dsp_used": 0,
        "pll_used": 0,
        "io_used": None,
        "setup_viol_ep": 0,
        "hold_viol_ep": 0,
        "wns_ns": None,
        "whs_ns": None,
        "clocks": {},
        "top_crit_paths": [],
    }

    pnr_dir = impl_dir / "pnr"
    if not pnr_dir.exists():
        return metrics

    # 1. Resource summary from *.rpt.txt
    for rf in sorted(pnr_dir.glob("*.rpt.txt")):
        txt = rf.read_text(errors="ignore")
        m = re.search(r"Logic\s*\|\s*(\d+)\s*/\s*(\d+)", txt)
        if m:
            metrics["lut4_used"] = int(m.group(1))
            metrics["lut4_pct"] = round(100.0 * int(m.group(1)) / LUT4_CAP, 2)
        m_la = re.search(r"--LUT,ALU,ROM16\s*\|\s*\d+\((\d+)\s*LUT,\s*(\d+)\s*ALU", txt)
        if m_la:
            metrics["lut_only"] = int(m_la.group(1))
            metrics["alu_used"] = int(m_la.group(2))
        for key, pat in [
            ("ff_used", r"Register\s*\|\s*(\d+)\s*/\s*\d+"),
            ("bsram_used", r"\bBSRAM\s*\|\s*(\d+)\s*/\s*\d+"),
            ("dsp_used", r"\bDSP\s*\|\s*(\d+)\s*/\s*\d+"),
            ("pll_used", r"\brPLL\s*\|\s*(\d+)\s*/\s*\d+"),
            ("io_used", r"I/O Port\s*\|\s*(\d+)\s*/\s*\d+"),
        ]:
            mm = re.search(pat, txt)
            if mm:
                metrics[key] = int(mm.group(1))
        # Also catch rPLL in Section 5 Clock Resource Usage Summary
        if metrics["pll_used"] == 0:
            mm = re.search(r"rPLL\s*\|\s*(\d+)\s*/\s*\d+", txt)
            if mm:
                metrics["pll_used"] = int(mm.group(1))
        break

    # 2. Exact WNS / WHS & Top-5 critical paths from *.timing_paths
    for tp in sorted(pnr_dir.glob("*.timing_paths")):
        blocks = tp.read_text(errors="ignore").split("=====")
        setup_slacks = []
        hold_slacks = []
        for blk in blocks:
            lines = [ln.strip() for ln in blk.strip().splitlines() if ln.strip()]
            if len(lines) < 5:
                continue
            kind = lines[0].upper()
            try:
                slack = float(lines[1])
            except ValueError:
                continue
            if kind == "SETUP":
                setup_slacks.append(slack)
                if len(metrics["top_crit_paths"]) < 5:
                    start_pt = lines[4]
                    # Endpoint is the last non-numeric line
                    end_pt = next((ln for ln in reversed(lines[4:]) if not re.fullmatch(r"[-+]?\d+\.\d+", ln)), "")
                    metrics["top_crit_paths"].append({
                        "slack_ns": slack,
                        "start": start_pt,
                        "end": end_pt,
                    })
            elif kind == "HOLD":
                hold_slacks.append(slack)
        if setup_slacks:
            metrics["wns_ns"] = min(setup_slacks)
        if hold_slacks:
            metrics["whs_ns"] = min(hold_slacks)
        break

    # 3. Clock Fmax table & violation counts from *_tr_content.html
    for tf in sorted(pnr_dir.glob("*_tr_content.html")):
        txt = strip_html(tf.read_text(errors="ignore"))
        ms = re.search(r"Numbers of Setup Violated Endpoints\s+(\d+)", txt)
        mh = re.search(r"Numbers of Hold Violated Endpoints\s+(\d+)", txt)
        if ms:
            metrics["setup_viol_ep"] = int(ms.group(1))
        if mh:
            metrics["hold_viol_ep"] = int(mh.group(1))
        for cm in re.finditer(r"\b([A-Za-z0-9_/\[\].]+)\s+([\d.]+)\(MHz\)\s+([\d.]+)\(MHz\)\s+(\d+)", txt):
            metrics["clocks"][cm.group(1)] = {
                "req_mhz": float(cm.group(2)),
                "act_mhz": float(cm.group(3)),
                "logic_levels": int(cm.group(4)),
            }
        break

    return metrics


def update_dashboard(record: dict) -> None:
    REPORTS_DIR.mkdir(parents=True, exist_ok=True)
    with ITER_JSONL.open("a") as f:
        f.write(json.dumps(record) + "\n")

    rows = [json.loads(line) for line in ITER_JSONL.read_text().splitlines() if line.strip()]
    md = [
        "# ZEP-RV32 Automated PPA Optimization Dashboard",
        "",
        f"Target Device: `GW1NR-LV9QN88PC6/I5` (`GW1NR-9C`: {LUT4_CAP} LUT4, {FF_CAP} FF, {BSRAM_CAP} BSRAM, {DSP_CAP} DSP)",
        "",
        "| Iter | Timestamp | Tag | LUT4 | LUT% | FF | BSRAM | DSP | PLL | WNS (ns) | WHS (ns) | Viol | Gate |",
        "| :---: | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |",
    ]
    for idx, r in enumerate(rows, 1):
        lut = r.get("lut4_used")
        pct = r.get("lut4_pct")
        wns = r.get("wns_ns")
        whs = r.get("whs_ns")
        viol = f"{r.get('setup_viol_ep', 0)}/{r.get('hold_viol_ep', 0)}"
        gate = "PASS" if r.get("gate_pass") else "FAIL"
        md.append(
            f"| {idx} | {r['ts']} | `{r['tag']}` | {lut if lut is not None else '-'} | "
            f"{f'{pct}%' if pct is not None else '-'} | {r.get('ff_used', '-')} | "
            f"{r.get('bsram_used', 0)}/{BSRAM_CAP} | {r.get('dsp_used', 0)}/{DSP_CAP} | "
            f"{r.get('pll_used', 0)}/2 | {wns if wns is not None else '-'} | "
            f"{whs if whs is not None else '-'} | {viol} | **{gate}** |"
        )
    if record.get("clocks"):
        md.append("")
        md.append("## Latest Clock Domain Summary")
        md.append("")
        md.append("| Clock | Required (MHz) | Achieved Fmax (MHz) | Logic Levels |")
        md.append("| :--- | :---: | :---: | :---: |")
        for cname, cinfo in record["clocks"].items():
            md.append(f"| `{cname}` | {cinfo['req_mhz']} | {cinfo['act_mhz']} | {cinfo['logic_levels']} |")
    if record.get("top_crit_paths"):
        md.append("")
        md.append("## Top Critical Setup Paths")
        md.append("")
        md.append("| # | Slack (ns) | Startpoint | Endpoint |")
        md.append("| :---: | :---: | :--- | :--- |")
        for i, cp in enumerate(record["top_crit_paths"], 1):
            md.append(f"| {i} | {cp['slack_ns']} | `{cp['start']}` | `{cp['end']}` |")
    md.append("")
    DASHBOARD_MD.write_text("\n".join(md))


def main() -> int:
    p = argparse.ArgumentParser(description="Parse Gowin PnR & Timing Reports")
    p.add_argument("--impl", type=pathlib.Path, default=ROOT / "fpga/tangnano9k/build/zeprv_tangnano9k/impl")
    p.add_argument("--tag", default="phase0")
    p.add_argument("--max-lut-pct", type=float, default=92.0)
    p.add_argument("--check-gate", action="store_true")
    ns = p.parse_args()

    m = parse_pnr_rpt(ns.impl)
    lut_ok = m["lut4_pct"] is not None and m["lut4_pct"] <= ns.max_lut_pct
    bsram_ok = m["bsram_used"] <= BSRAM_CAP
    wns_ok = m["wns_ns"] is None or m["wns_ns"] >= 0.0
    whs_ok = m["whs_ns"] is None or m["whs_ns"] >= 0.0
    viol_ok = (m["setup_viol_ep"] == 0) and (m["hold_viol_ep"] == 0)
    gate_pass = bool(lut_ok and bsram_ok and wns_ok and whs_ok and viol_ok)

    record = {
        "ts": datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "tag": ns.tag,
        "gate_pass": gate_pass,
        **m,
    }
    update_dashboard(record)
    print(json.dumps(record, indent=2))
    if ns.check_gate and not gate_pass:
        print("[parse_reports] PPA GATE FAILED!", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
