#!/usr/bin/env python3
"""Push a small file/binary to a running ZEP-RV32 Linux shell over BL702 UART0.

Usage:
  python3 scripts/host/uart_push.py --port /dev/cu.usbserial-21101 sim/out/neofetch /usr/bin/neofetch
"""
import argparse
import base64
import gzip
import os
import select
import sys
import termios
import time


def main() -> int:
    ap = argparse.ArgumentParser(description="Upload file to live ZEP-RV32 Linux over UART0")
    ap.add_argument("--port", default="/dev/cu.usbserial-21101")
    ap.add_argument("--chmod", default="755", help="Permissions on target (default: 755)")
    ap.add_argument("--run", action="store_true", help="Execute remote file after upload")
    ap.add_argument("src", help="Local file path")
    ap.add_argument("dst", help="Remote path on ZEP-RV32 (e.g. /usr/bin/neofetch)")
    ns = ap.parse_args()

    raw = open(ns.src, "rb").read()
    gz = gzip.compress(raw, compresslevel=9)
    b64 = base64.b64encode(gz).decode("ascii")
    lines = [b64[i:i + 64] for i in range(0, len(b64), 64)]

    fd = os.open(ns.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = attrs[1] = attrs[3] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[4] = attrs[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, attrs)

    def send_paced(data: bytes):
        # Polled 10ms ttyS0 drains 16B FIFO per tick -> 12B every 18ms guarantees 0 overruns
        for i in range(0, len(data), 12):
            os.write(fd, data[i:i + 12])
            termios.tcdrain(fd)
            time.sleep(0.018)

    def drain(wait: float = 1.0) -> str:
        buf = bytearray()
        t0 = time.monotonic()
        while time.monotonic() - t0 < wait:
            r, _, _ = select.select([fd], [], [], 0.15)
            if r:
                buf.extend(os.read(fd, 2048))
                t0 = time.monotonic()
        return buf.decode("latin1", errors="replace")

    try:
        print(f"[uart_push] Uploading {ns.src} ({len(raw)} B -> {len(gz)} B gz, {len(lines)} lines) -> {ns.dst} ...")
        send_paced(b"\n")
        drain(0.3)
        send_paced(f"cat << 'ZEP_EOF' | base64 -d | gunzip > {ns.dst}\n".encode("ascii"))
        drain(0.3)
        for idx, ln in enumerate(lines):
            send_paced((ln + "\n").encode("ascii"))
            if (idx & 15) == 15 or idx + 1 == len(lines):
                drain(0.05)
                print(f"  [{idx + 1}/{len(lines)}] lines sent")
        send_paced(b"ZEP_EOF\n")
        drain(1.5)
        cmd = f"chmod {ns.chmod} {ns.dst} && sync && ls -lh {ns.dst}\n"
        if ns.run:
            cmd += f"{ns.dst}\n"
        send_paced(cmd.encode("ascii"))
        print(drain(3.0))
    finally:
        os.close(fd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
