#!/usr/bin/env python3
"""Headless Gowin EDA (gw_sh & programmer_cli) driver for macOS GowinIDE.app."""

import argparse
import os
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
GOWIN_APP = pathlib.Path(
    os.environ.get("GOWIN_APP", "/Volumes/SSB/Applications/GowinIDE.app")
)
IDE_BIN = GOWIN_APP / "Contents/Resources/Gowin_EDA/IDE/bin"
IDE_LIB = GOWIN_APP / "Contents/Resources/Gowin_EDA/IDE/lib"
PROG_BIN = GOWIN_APP / "Contents/Resources/Gowin_EDA/Programmer/bin"
GW_SH = IDE_BIN / "gw_sh"
PROG_CLI = PROG_BIN / "programmer_cli"


def gowin_env() -> dict:
    env = os.environ.copy()
    env["DYLD_FRAMEWORK_PATH"] = str(IDE_LIB)
    env["DYLD_LIBRARY_PATH"] = str(IDE_LIB)
    env["QT_QPA_PLATFORM"] = "offscreen"
    return env


def run_tcl(tcl_path: pathlib.Path, extra_args: list[str], cwd: pathlib.Path) -> int:
    if not GW_SH.exists():
        print(f"[run_gowin] ERROR: gw_sh not found at {GW_SH}", file=sys.stderr)
        return 2
    cmd = [str(GW_SH), str(tcl_path.resolve())] + extra_args
    print(f"[run_gowin] Running: {' '.join(cmd)}")
    proc = subprocess.run(cmd, cwd=str(cwd), env=gowin_env())
    return proc.returncode


def flash_bitstream(fs_path: pathlib.Path, external: bool = False) -> int:
    if not PROG_CLI.exists():
        print(f"[run_gowin] ERROR: programmer_cli not found at {PROG_CLI}", file=sys.stderr)
        return 2
    op_idx = 5 if not external else 4  # 5 = embFlash Erase,Program,Verify; 2 = SRAM Program
    cmd = [
        str(PROG_CLI),
        "--device", "GW1NR-9C",
        "--run", str(op_idx),
        "--fsFile", str(fs_path.resolve()),
    ]
    print(f"[run_gowin] Flashing: {' '.join(cmd)}")
    proc = subprocess.run(cmd, env=gowin_env())
    return proc.returncode


def main() -> int:
    p = argparse.ArgumentParser(description="Headless Gowin EDA CLI driver")
    sub = p.add_subparsers(dest="cmd", required=True)

    p_tcl = sub.add_parser("tcl", help="Execute a Gowin Tcl script via gw_sh")
    p_tcl.add_argument("script", type=pathlib.Path)
    p_tcl.add_argument("--cwd", type=pathlib.Path, default=ROOT)
    p_tcl.add_argument("args", nargs="*")

    p_flash = sub.add_parser("flash", help="Program .fs bitstream via programmer_cli")
    p_flash.add_argument("fs_file", type=pathlib.Path)
    p_flash.add_argument("--sram", action="store_true", help="Load to SRAM only")

    ns = p.parse_args()
    if ns.cmd == "tcl":
        return run_tcl(ns.script, ns.args, ns.cwd)
    if ns.cmd == "flash":
        if ns.sram:
            cmd = [str(PROG_CLI), "--device", "GW1NR-9C", "--run", "2", "--fsFile", str(ns.fs_file.resolve())]
            return subprocess.run(cmd, env=gowin_env()).returncode
        return flash_bitstream(ns.fs_file)
    return 1


if __name__ == "__main__":
    sys.exit(main())
