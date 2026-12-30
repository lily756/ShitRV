#!/usr/bin/env python3
"""Headless Gowin EDA (gw_sh & programmer_cli) driver for macOS GowinIDE.app."""

import argparse
import os
import pathlib
import shutil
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


def flash_bitstream(fs_path: pathlib.Path, sram: bool = False, external: bool = False) -> int:
    ofl = shutil.which("openFPGALoader")
    if ofl and not sram:
        # Gowin programmer_cli V1.9.12 on macOS fails embFlash on Tang Nano 9K BL702 (0x00035421);
        # openFPGALoader is Sipeed's recommended flasher for persistent embFlash & external SPI Flash!
        cmd = [ofl, "-b", "tangnano9k", "--external-flash" if external else "-f", str(fs_path.resolve())]
        print(f"[run_gowin] Flashing via openFPGALoader: {' '.join(cmd)}")
        return subprocess.run(cmd).returncode

    if not PROG_CLI.exists():
        print(f"[run_gowin] ERROR: programmer_cli not found at {PROG_CLI}", file=sys.stderr)
        return 2
    op_idx = 2 if sram else (8 if external else 5)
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

    p_flash = sub.add_parser("flash", help="Program .fs bitstream or external Flash binary")
    p_flash.add_argument("fs_file", type=pathlib.Path)
    p_flash.add_argument("--sram", action="store_true", help="Load to SRAM only")
    p_flash.add_argument("--external", action="store_true", help="Write binary to onboard 4 MB external SPI Flash")

    ns = p.parse_args()
    if ns.cmd == "tcl":
        return run_tcl(ns.script, ns.args, ns.cwd)
    if ns.cmd == "flash":
        return flash_bitstream(ns.fs_file, sram=ns.sram, external=ns.external)
    return 1


if __name__ == "__main__":
    sys.exit(main())
