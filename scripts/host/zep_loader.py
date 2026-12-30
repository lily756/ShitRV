#!/usr/bin/env python3
"""ZEP-RV32 High-Speed BL702 UART0 Loader (115200 -> up to 3 Mbps) & Rescue Client.

Usage:
  python3 scripts/host/zep_loader.py ping   --port /dev/cu.usbserial-*
  python3 scripts/host/zep_loader.py ram    --port /dev/cu.usbserial-* --addr 0x80000000 --file bench.bin --jump
  python3 scripts/host/zep_loader.py flash  --port /dev/cu.usbserial-* --offset 0x0 --file flash_xip.bin --baud 3000000
"""

import argparse
import fcntl
import os
import pathlib
import select
import struct
import sys
import termios
import time
import zlib

try:
    import serial
except ImportError:
    serial = None


class PosixSerial:
    """Zero-dependency POSIX/macOS serial port supporting arbitrary baud rates via IOSSIOSPEED."""
    IOSSIOSPEED_64 = 0x80085402  # macOS 64-bit _IOW('T', 2, speed_t) where sizeof(speed_t)==8
    IOSSIOSPEED_32 = 0x80045402  # macOS 32-bit fallback

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 2.0):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.timeout = timeout
        attrs = termios.tcgetattr(self.fd)
        # Raw 8N1, no flow control, no echo
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self.baudrate = baudrate
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    @property
    def baudrate(self) -> int:
        return self._baud

    @baudrate.setter
    def baudrate(self, rate: int):
        self._baud = int(rate)
        std = getattr(termios, f"B{self._baud}", None)
        if std is not None:
            attrs = termios.tcgetattr(self.fd)
            attrs[4] = std
            attrs[5] = std
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        elif sys.platform == "darwin":
            if struct.calcsize("L") == 8:
                fcntl.ioctl(self.fd, self.IOSSIOSPEED_64, struct.pack("Q", self._baud))
            else:
                fcntl.ioctl(self.fd, self.IOSSIOSPEED_32, struct.pack("I", self._baud))
        else:
            raise ValueError(f"Unsupported custom baudrate {self._baud} without pyserial")

    def read(self, n: int) -> bytes:
        buf = bytearray()
        deadline = time.monotonic() + self.timeout
        while len(buf) < n:
            rem = deadline - time.monotonic()
            if rem <= 0:
                break
            r, _, _ = select.select([self.fd], [], [], rem)
            if not r:
                break
            chunk = os.read(self.fd, n - len(buf))
            if not chunk:
                break
            buf.extend(chunk)
        return bytes(buf)

    def write(self, data: bytes) -> int:
        view = memoryview(data)
        total = 0
        while total < len(data):
            _, w, _ = select.select([], [self.fd], [], self.timeout)
            if not w:
                raise TimeoutError("Serial write timeout")
            written = os.write(self.fd, view[total:])
            total += written
        return total

    def flush(self):
        termios.tcdrain(self.fd)

    def close(self):
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


class ZepLoader:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 2.0):
        if serial is not None:
            self.ser = serial.Serial(port, baudrate=baud, timeout=timeout)
        else:
            self.ser = PosixSerial(port, baudrate=baud, timeout=timeout)
        self.seq = 0

    def xfer(self, cmd: int, addr: int, payload: bytes = b"", length_override: int | None = None) -> bytes:
        seq = self.seq & 0xFF
        self.seq += 1
        ln = len(payload) if length_override is None else length_override
        hdr = struct.pack("<BBIH", seq, cmd, addr & 0xFFFFFFFF, ln & 0xFFFF)
        pkt = b"\x5A\x45" + hdr + payload + struct.pack("<I", crc32(hdr + payload))
        self.ser.write(pkt)
        self.ser.flush()

        # Sync on OK/ER
        while True:
            b0 = self.ser.read(1)
            if not b0:
                raise TimeoutError(f"Timeout waiting for response to cmd=0x{cmd:02x}")
            if b0 in (b"O", b"E"):
                b1 = self.ser.read(1)
                if (b0 == b"O" and b1 == b"K") or (b0 == b"E" and b1 == b"R"):
                    break
        rhdr = self.ser.read(4)
        if len(rhdr) < 4:
            raise TimeoutError("Truncated response header")
        rseq, status, rlen = struct.unpack("<BBH", rhdr)
        rdata = self.ser.read(rlen) if rlen else b""
        rcrc_b = self.ser.read(4)
        if len(rdata) < rlen or len(rcrc_b) < 4:
            raise TimeoutError("Truncated response payload/CRC")
        rcrc = struct.unpack("<I", rcrc_b)[0]
        if crc32(b0 + b1 + rhdr + rdata) != rcrc:
            raise ValueError("CRC mismatch on response")
        if b0 != b"O" or status != 0 or rseq != seq:
            raise RuntimeError(f"Device error: ok={b0+b1!r} status={status} seq={rseq}/{seq}")
        return rdata

    def ping(self) -> tuple[int, int, int]:
        d = self.xfer(0x01, 0)
        return struct.unpack("<III", d)

    def set_baud(self, target_baud: int, sys_clk_hz: int = 36_000_000):
        div = max(1, round(sys_clk_hz / (16.0 * target_baud)))
        actual = sys_clk_hz / (16.0 * div)
        self.xfer(0x02, div)
        time.sleep(0.02)
        self.ser.baudrate = int(round(actual))
        time.sleep(0.02)
        return int(round(actual))

    def ram_write(self, addr: int, data: bytes, chunk: int = 4096):
        for off in range(0, len(data), chunk):
            blk = data[off:off + chunk]
            self.xfer(0x03, addr + off, blk)

    def flash_write(self, flash_off: int, data: bytes, verify: bool = True):
        # Pad to 4 KB boundary and skip completely blank (0xFF) sectors to save ~35% time!
        padded = data + b"\xff" * ((4096 - (len(data) % 4096)) % 4096)
        non_blank = [off for off in range(0, len(padded), 4096) if any(b != 0xFF for b in padded[off:off+4096])]
        print(f"[zep_loader] Programming {len(non_blank)} non-blank 4KB sectors ({len(non_blank)*4} KB) at Flash+0x{flash_off:06x} ...")
        t0 = time.time()
        for idx, off in enumerate(non_blank):
            blk = padded[off:off + 4096]
            self.xfer(0x05, flash_off + off, b"", length_override=1)
            self.xfer(0x06, flash_off + off, blk)
            if (idx & 15) == 15 or idx + 1 == len(non_blank):
                dt = max(1e-3, time.time() - t0)
                kb = (idx + 1) * 4
                print(f"  [{idx+1}/{len(non_blank)}] {kb} KB programmed ({kb/dt:.1f} KB/s)")
        if verify:
            print("[zep_loader] Verifying CRC32 over programmed Flash sectors ...")
            for off in non_blank:
                blk = padded[off:off + 4096]
                dev_crc = struct.unpack("<I", self.xfer(0x07, flash_off + off, b"", length_override=4096))[0]
                if dev_crc != crc32(blk):
                    raise RuntimeError(f"Flash verify mismatch at +0x{flash_off+off:06x}")
            print("[zep_loader] Flash CRC32 verified 100% OK!")

    def jump(self, entry: int, dtb_pa: int = 0x80780000):
        self.xfer(0x08, entry, struct.pack("<I", dtb_pa))


def main() -> int:
    ap = argparse.ArgumentParser(description="ZEP-RV32 BL702 High-Speed Loader")
    ap.add_argument("cmd", choices=["ping", "ram", "flash"])
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sys-clk", type=int, default=36_000_000)
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x80000000)
    ap.add_argument("--offset", type=lambda s: int(s, 0), default=0)
    ap.add_argument("--file", type=pathlib.Path)
    ap.add_argument("--jump", action="store_true")
    ns = ap.parse_args()

    ldr = ZepLoader(ns.port, 115200)
    boot_stat, jedec, ram_mb = ldr.ping()
    print(f"[zep_loader] Connected! SYS_BOOT=0x{boot_stat:08x} Flash_JEDEC=0x{jedec:06x} RAM={ram_mb} MB")

    if ns.baud > 115200:
        actual = ldr.set_baud(ns.baud, ns.sys_clk)
        print(f"[zep_loader] Switched BL702 UART0 to {actual} bps")

    if ns.cmd == "ram":
        data = ns.file.read_bytes()
        ldr.ram_write(ns.addr, data)
        print(f"[zep_loader] Loaded {len(data)} bytes to 0x{ns.addr:08x}")
        if ns.jump:
            ldr.jump(ns.addr)
            print(f"[zep_loader] Jumped to 0x{ns.addr:08x}")
    elif ns.cmd == "flash":
        ldr.flash_write(ns.offset, ns.file.read_bytes())
    return 0


if __name__ == "__main__":
    sys.exit(main())
