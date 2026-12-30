#!/usr/bin/env python3
"""ZEP-RV32 Zero-Button BL702 UART0 Loader (115200 -> 2.25 Mbps): Flash, RAM, & TF Card RootFS.

Hardware Auto-Download & Auto-Reboot Magic (monitored passively by FPGA uart_auto_dl):
  AUTO_DL  = 5A A5 44 4C 33 CC  (resets SoC keeping PLL+PSRAM alive -> BootROM ZEP-DL @ 115200)
  AUTO_RST = 5A A5 52 53 33 CC  (clears auto_dl_flag, resets SoC -> cold-boots Flash Linux!)

Usage:
  python3 scripts/host/zep_loader.py ping   --port /dev/cu.usbserial-21101
  python3 scripts/host/zep_loader.py flash  --port /dev/cu.usbserial-21101 --file sim/out/flash_xip.bin --baud 1125000 --reboot
  python3 scripts/host/zep_loader.py sd     --port /dev/cu.usbserial-21101 --file sim/out/rootfs.ext2   --baud 1125000 --reboot
  python3 scripts/host/zep_loader.py ram    --port /dev/cu.usbserial-21101 --addr 0x80000000 --file bench.bin --jump
  python3 scripts/host/zep_loader.py reboot --port /dev/cu.usbserial-21101 --monitor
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

ROOT = pathlib.Path(__file__).resolve().parents[2]
DEFAULT_SD_STUB = ROOT / "sw/sd_writer/sd_writer.bin"

MAGIC_AUTO_DL  = b"\x5A\xA5\x44\x4C\x33\xCC"
MAGIC_AUTO_RST = b"\x5A\xA5\x52\x53\x33\xCC"


class PosixSerial:
    """Zero-dependency POSIX/macOS serial port supporting arbitrary baud rates via IOSSIOSPEED."""
    IOSSIOSPEED_64 = 0x80085402  # macOS 64-bit _IOW('T', 2, speed_t) where sizeof(speed_t)==8
    IOSSIOSPEED_32 = 0x80045402  # macOS 32-bit fallback

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 2.0):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.timeout = timeout
        attrs = termios.tcgetattr(self.fd)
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

    def drain_rx(self):
        termios.tcflush(self.fd, termios.TCIFLUSH)
        deadline = time.monotonic() + 0.05
        while time.monotonic() < deadline:
            r, _, _ = select.select([self.fd], [], [], 0.01)
            if not r:
                break
            if not os.read(self.fd, 4096):
                break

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

    def send_break(self, duration_ms: int = 20):
        # Hold TX LOW >= 10 ms to snap FPGA uart_16550 div_r back to 115200 (baud-independent recovery!)
        termios.tcsendbreak(self.fd, 0)
        time.sleep(0.02)

    def flush(self):
        termios.tcdrain(self.fd)

    def close(self):
        if self.fd >= 0:
            os.close(self.fd)
            self.fd = -1


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


class ZepLoader:
    def __init__(self, port: str, baud: int = 115200, timeout: float = 3.0):
        if serial is not None:
            self.ser = serial.Serial(port, baudrate=baud, timeout=timeout)
        else:
            self.ser = PosixSerial(port, baudrate=baud, timeout=timeout)
        self.seq = 0

    def drain_rx(self):
        if hasattr(self.ser, "drain_rx"):
            self.ser.drain_rx()
        else:
            self.ser.reset_input_buffer()

    def xfer(self, cmd: int, addr: int, payload: bytes = b"", length_override: int | None = None) -> bytes:
        seq = self.seq & 0xFF
        self.seq += 1
        ln = len(payload) if length_override is None else length_override
        hdr = struct.pack("<BBIH", seq, cmd, addr & 0xFFFFFFFF, ln & 0xFFFF)
        pkt = b"\x5A\x45" + hdr + payload + struct.pack("<I", crc32(hdr + payload))
        self.ser.write(pkt)
        self.ser.flush()

        # Sync on OK/ER with bounded overall deadline (immune to noisy/boot-looping UART!)
        sync_deadline = time.monotonic() + max(0.5, float(self.ser.timeout))
        while True:
            if time.monotonic() > sync_deadline:
                raise TimeoutError(f"Timeout waiting for OK/ER response to cmd=0x{cmd:02x}")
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

    def auto_enter_dl(self, fallback_bauds=(115200, 230400)) -> tuple[int, int, int]:
        """Connect to ZEP-DL; if board is running Linux/other code, trigger hardware AUTO_DL magic!"""
        old_to = self.ser.timeout
        try:
            try:
                self.ser.timeout = 0.35
                self.drain_rx()
                return self.ping()
            except Exception:
                pass

            for b in fallback_bauds:
                print(f"[zep_loader] Triggering hardware AUTO_DL magic @ {b} bps ...")
                self.ser.baudrate = b
                time.sleep(0.015)
                self.ser.write(MAGIC_AUTO_DL)
                self.ser.flush()
                time.sleep(0.025)
                self.ser.baudrate = 115200
                time.sleep(0.06)
                self.drain_rx()
                self.ser.timeout = 0.5
                try:
                    return self.ping()
                except Exception:
                    continue

            raise TimeoutError(
                "Failed to enter ZEP-DL automatically (tried 115200/1125000/2250000 bps). "
                "Check USB-C connection or hold S2 + tap S1."
            )
        finally:
            self.ser.timeout = old_to

    def auto_reboot(self, try_bauds: tuple[int, ...] | None = None):
        """Trigger hardware AUTO_RST magic to clear auto_dl_flag and cold-boot Flash Linux!"""
        if try_bauds is None:
            self.ser.write(MAGIC_AUTO_RST)
            self.ser.flush()
            time.sleep(0.03)
            self.ser.baudrate = 115200
        else:
            for b in try_bauds:
                self.ser.baudrate = b
                time.sleep(0.015)
                self.ser.write(MAGIC_AUTO_RST)
                self.ser.flush()
                time.sleep(0.025)
            self.ser.baudrate = 115200

    def set_baud(self, target_baud: int, sys_clk_hz: int = 36_000_000):
        div = max(1, round(sys_clk_hz / (16.0 * target_baud)))
        actual = sys_clk_hz / (16.0 * div)
        self.xfer(0x02, div)
        time.sleep(0.02)
        # Prefer standard POSIX termios baud (e.g. B230400) when within 3% of FPGA actual baud!
        if getattr(termios, f"B{target_baud}", None) is not None and abs(target_baud - actual) / actual < 0.03:
            host_baud = target_baud
        else:
            host_baud = int(round(actual))
        self.ser.baudrate = host_baud
        time.sleep(0.02)
        return host_baud

    def ram_write(self, addr: int, data: bytes, chunk: int = 4096):
        for off in range(0, len(data), chunk):
            blk = data[off:off + chunk]
            self.xfer(0x03, addr + off, blk)

    def flash_write(self, flash_off: int, data: bytes, verify: bool = True):
        padded = data + b"\xff" * ((4096 - (len(data) % 4096)) % 4096)
        non_blank = [off for off in range(0, len(padded), 4096) if any(b != 0xFF for b in padded[off:off + 4096])]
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

    def sd_write(self, lba_off: int, data: bytes, stub_path: pathlib.Path = DEFAULT_SD_STUB, verify: bool = True):
        if not stub_path.exists():
            raise FileNotFoundError(f"SD writer RAM stub not found: {stub_path}")
        stub = stub_path.read_bytes()
        print(f"[zep_loader] Loading RAM TF-card flasher stub ({len(stub)} B) -> 0x80000000 ...")
        self.ram_write(0x80000000, stub)
        self.jump(0x80000000)
        time.sleep(0.08)
        self.drain_rx()
        self.seq = 0

        old_to = self.ser.timeout
        self.ser.timeout = 8.0
        try:
            d = self.xfer(0x10, 0)
            sd_hc, ocr = struct.unpack("<II", d)
            print(f"[zep_loader] TF card ready! mode={'SDHC/SDXC' if sd_hc else 'SDSC'} OCR=0x{ocr:08x}")

            padded = data + b"\x00" * ((4096 - (len(data) % 4096)) % 4096)
            n_blks = len(padded) // 4096
            n_secs = len(padded) // 512
            nz_blks = sum(1 for i in range(n_blks) if any(padded[i * 4096:(i + 1) * 4096]))
            print(
                f"[zep_loader] Writing {len(padded)//1024} KB ({n_secs} sectors @ LBA {lba_off}): "
                f"{nz_blks}/{n_blks} non-zero 4KB blocks ({nz_blks*4} KB payload, sparse zero-fill!) ..."
            )

            t0 = time.time()
            i = 0
            nz_done = 0
            while i < n_blks:
                blk = padded[i * 4096:(i + 1) * 4096]
                if not any(blk):
                    j = i + 1
                    while j < n_blks and (j - i) < 64 and not any(padded[j * 4096:(j + 1) * 4096]):
                        j += 1
                    self.xfer(0x12, lba_off + i * 8, b"", length_override=(j - i) * 8)
                    i = j
                else:
                    self.xfer(0x11, lba_off + i * 8, blk)
                    nz_done += 1
                    i += 1
                if (i & 63) == 0 or i == n_blks:
                    dt = max(1e-3, time.time() - t0)
                    print(f"  [{i}/{n_blks} blks] {i*4} KB written ({nz_done*4} KB xfer, {i*4/dt:.1f} KB/s eff)")

            if verify:
                print("[zep_loader] Verifying full TF-card readback CRC32 ...")
                chunk_secs = 512  # 256 KB per CRC request
                for s in range(0, n_secs, chunk_secs):
                    cnt = min(chunk_secs, n_secs - s)
                    exp = crc32(padded[s * 512:(s + cnt) * 512])
                    got = struct.unpack("<I", self.xfer(0x13, lba_off + s, b"", length_override=cnt))[0]
                    if got != exp:
                        raise RuntimeError(f"SD CRC32 mismatch at LBA {lba_off+s}: got 0x{got:08x} != exp 0x{exp:08x}")
                dt = max(1e-3, time.time() - t0)
                print(f"[zep_loader] TF-card CRC32 verified 100% OK in {dt:.1f}s!")
        finally:
            self.ser.timeout = old_to

    def jump(self, entry: int, dtb_pa: int = 0x80780000):
        self.xfer(0x08, entry, struct.pack("<I", dtb_pa))

    def monitor(self, duration_s: float = 0.0):
        print("[zep_loader] --- UART0 Monitor @ 115200 bps (Ctrl-C to exit) ---")
        self.ser.baudrate = 115200
        self.ser.timeout = 0.1
        t_end = (time.monotonic() + duration_s) if duration_s > 0 else 0.0
        try:
            while True:
                if t_end and time.monotonic() >= t_end:
                    break
                data = self.ser.read(1024)
                if data:
                    sys.stdout.write(data.decode("utf-8", errors="replace"))
                    sys.stdout.flush()
        except KeyboardInterrupt:
            print("\n[zep_loader] Monitor closed.")


def main() -> int:
    ap = argparse.ArgumentParser(description="ZEP-RV32 Zero-Button BL702 High-Speed Loader")
    ap.add_argument("cmd", choices=["ping", "ram", "flash", "sd", "reboot", "monitor"])
    ap.add_argument("--port", required=True)
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--sys-clk", type=int, default=36_000_000)
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x80000000)
    ap.add_argument("--offset", type=lambda s: int(s, 0), default=0)
    ap.add_argument("--lba", type=lambda s: int(s, 0), default=0)
    ap.add_argument("--file", type=pathlib.Path)
    ap.add_argument("--stub", type=pathlib.Path, default=DEFAULT_SD_STUB)
    ap.add_argument("--jump", action="store_true")
    ap.add_argument("--no-auto", action="store_true", help="Disable automatic hardware AUTO_DL trigger")
    ap.add_argument("--no-verify", action="store_true", help="Skip CRC32 readback verification")
    ap.add_argument("--reboot", action="store_true", help="Send hardware AUTO_RST magic after transfer")
    ap.add_argument("--monitor", action="store_true", help="Attach to 115200 UART0 console after command")
    ap.add_argument("--monitor-seconds", type=float, default=0.0, help="Auto-exit monitor after N seconds (0=forever)")
    ns = ap.parse_args()

    ldr = ZepLoader(ns.port, 115200)

    if ns.cmd == "monitor":
        ldr.monitor(ns.monitor_seconds)
        return 0

    if ns.cmd == "reboot":
        print("[zep_loader] Sending hardware AUTO_RST magic @ 115200 bps ...")
        ldr.auto_reboot()
        print("[zep_loader] Cold-boot triggered!")
        if ns.monitor:
            ldr.monitor(ns.monitor_seconds)
        return 0

    if ns.no_auto:
        boot_stat, jedec, ram_mb = ldr.ping()
    else:
        boot_stat, jedec, ram_mb = ldr.auto_enter_dl()
    print(f"[zep_loader] Connected! SYS_BOOT=0x{boot_stat:08x} Flash_JEDEC=0x{jedec:06x} RAM={ram_mb} MB")

    if ns.baud > 115200 and ns.cmd in ("ram", "flash", "sd"):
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
        ldr.flash_write(ns.offset, ns.file.read_bytes(), verify=not ns.no_verify)
    elif ns.cmd == "sd":
        ldr.sd_write(ns.lba, ns.file.read_bytes(), stub_path=ns.stub, verify=not ns.no_verify)

    if ns.reboot:
        print("[zep_loader] Sending hardware AUTO_RST magic -> booting Linux ...")
        ldr.auto_reboot()

    if ns.monitor:
        ldr.monitor(ns.monitor_seconds)
    return 0


if __name__ == "__main__":
    sys.exit(main())
