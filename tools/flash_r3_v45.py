"""CLI flasher, reset controller, and status checker for Research 3 v4.5 four-board hardware."""
import argparse
import functools
import hashlib
import json
import operator
from pathlib import Path
import re
import subprocess
import sys
import time
import serial
from serial.tools.list_ports import comports

ROOT = Path(__file__).resolve().parents[1]
STLINK_CANDIDATES = [
    Path(r"G:\WIfi\STM32 ST-Link Utility\ST-LINK Utility\ST-LINK_CLI.exe"),
    Path(r"C:\Users\给你一颗橙子\ST-LINK\ST-LINK Utility\ST-LINK_CLI.exe"),
]
STLINK_SN = "440032000B00004E4B52524E"

UART_BOARDS = {
    "P1": ("COM12", "5A9B082787"),
    "P2": ("COM10", "5A9B082298"),
    "M":  ("COM14", "5A9B011689"),
}
G_UART = "COM20"

TARGETS = {
    "bench": "Live52Bench07RetryReceiptCompactGuardSharedMG1125GPIO10R3V45",
    "live":  "Live52RT07RetryReceiptCompactGuardSharedMG1125GPIO10R3V45",
}


def find_stlink() -> Path:
    for p in STLINK_CANDIDATES:
        if p.is_file():
            return p
    raise FileNotFoundError("ST-LINK_CLI.exe not found")


def sha256_bytes(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()


def parse_ihex(path: Path) -> bytes:
    """Parse Intel HEX into a 1 KiB-padded binary starting at 0x08000000."""
    base = 0x08000000
    high = 0
    mem = {}
    for line_no, raw in enumerate(path.read_text(encoding="ascii").splitlines(), 1):
        s = raw.strip()
        if not s:
            continue
        if not s.startswith(":"):
            raise ValueError(f"{path}:{line_no}: bad ihex record")
        b = bytes.fromhex(s[1:])
        if (sum(b) & 0xFF) != 0:
            raise ValueError(f"{path}:{line_no}: bad ihex checksum")
        cnt, addr, rtype = b[0], (b[1] << 8) | b[2], b[3]
        payload = b[4:4 + cnt]
        if rtype == 0x00:
            for i, val in enumerate(payload):
                a = high + addr + i
                if not (base <= a < base + 0x10000):
                    raise ValueError(f"{path}:{line_no}: address out of 64 KB Flash: 0x{a:08x}")
                mem[a - base] = val
        elif rtype == 0x01:
            break
        elif rtype == 0x04:
            high = ((payload[0] << 8) | payload[1]) << 16
        elif rtype in (0x02, 0x03, 0x05):
            continue
        else:
            raise ValueError(f"{path}:{line_no}: unsupported record type {rtype}")
    if not mem or min(mem) != 0:
        raise ValueError(f"{path}: image does not start at 0x08000000")
    end = ((max(mem) + 1) + 1023) & ~1023
    data = bytearray(b"\xff" * end)
    for off, val in mem.items():
        data[off] = val
    sp = int.from_bytes(data[0:4], "little")
    rv = int.from_bytes(data[4:8], "little")
    if not (0x20000000 < sp <= 0x20005000 and 0x08000000 < rv < 0x08000000 + end):
        raise ValueError(f"{path}: invalid vector table SP=0x{sp:08x} RV=0x{rv:08x}")
    return bytes(data)


def check_ports():
    found = {p.device: p for p in comports()}
    for role, (com, sn) in UART_BOARDS.items():
        if com not in found:
            raise RuntimeError(f"Missing {role} serial port {com}")
        p = found[com]
        if p.vid != 0x1A86 or p.pid != 0x55D4 or p.serial_number != sn:
            raise RuntimeError(
                f"Adapter mismatch on {role}/{com}: vid={p.vid} pid={p.pid} sn={p.serial_number} (want {sn})"
            )
    if G_UART not in found or found[G_UART].vid != 0x1A86 or found[G_UART].pid != 0x7523:
        raise RuntimeError(f"Check G debug UART {G_UART}")


def swd_run(*args) -> str:
    st = find_stlink()
    proc = subprocess.run(
        [str(st), "-c", "ID=0", "SWD", "FREQ=950", *args],
        capture_output=True,
        timeout=60,
    )
    out = (proc.stdout + proc.stderr).decode("ascii", "replace")
    clean = "\n".join(ln for ln in out.splitlines() if "%" not in ln)
    print(clean, flush=True)
    if STLINK_SN not in out or "0x410" not in out or "64 Kbytes" not in out or proc.returncode != 0:
        raise RuntimeError(f"ST-LINK error (rc={proc.returncode})")
    return out


class Stm32Isp:
    def __init__(self, role: str):
        self.role = role
        self.com, self.sn = UART_BOARDS[role]
        self.s = None

    def __enter__(self):
        self.s = serial.Serial(None, 115200, timeout=0.6, write_timeout=1.0)
        self.s.dtr = False
        self.s.rts = False
        self.s.port = self.com
        self.s.open()
        return self

    def __exit__(self, *exc):
        if self.s is not None:
            self.s.close()
            self.s = None

    @staticmethod
    def xsum(data: bytes) -> bytes:
        return data + bytes([functools.reduce(operator.xor, data)])

    def read_exact(self, n: int) -> bytes:
        r = self.s.read(n)
        if len(r) != n:
            raise RuntimeError(f"{self.role} short read {len(r)}/{n} ({r[:8].hex()})")
        return r

    def ack(self, data: bytes):
        self.s.write(data)
        v = self.read_exact(1)
        if v != b"\x79":
            raise RuntimeError(f"{self.role} bad ack 0x{v.hex()} for {data[:2].hex()}")

    def cmd(self, c: int):
        self.ack(bytes([c, 255 - c]))

    def query(self, c: int) -> bytes:
        self.cmd(c)
        n = self.read_exact(1)[0] + 1
        b = self.read_exact(n)
        if self.read_exact(1) != b"\x79":
            raise RuntimeError(f"{self.role} missing end ack")
        return b

    def reset(self, boot: bool):
        self.s.dtr = False
        self.s.rts = True
        time.sleep(0.09)
        if boot:
            self.s.dtr = True
            time.sleep(0.11)
            self.s.rts = False
            time.sleep(0.05)
        else:
            self.s.rts = False
            time.sleep(0.13)
        self.s.reset_input_buffer()

    def enter_bootloader(self):
        self.s.parity = serial.PARITY_EVEN
        for attempt in range(3):
            self.reset(True)
            self.s.write(b"\x7f")
            a = self.s.read(1)
            if a == b"\x79":
                break
            if attempt == 2:
                self.reset(False)
                raise RuntimeError(f"{self.role} ({self.com}) bootloader sync failed: {a.hex()}")
        pid = self.query(0x02)
        if pid != b"\x04\x10":
            raise RuntimeError(f"{self.role} unexpected chip ID {pid.hex()}")
        cmds = self.query(0x00)
        if not all(v in cmds[1:] for v in (0x11, 0x31, 0x43)):
            raise RuntimeError(f"{self.role} missing ISP commands: {cmds.hex()}")
        print(f"{self.role} ({self.com} SN={self.sn}): STM32F103 PID={pid.hex()} bootloader synced", flush=True)

    def read_flash(self, nbytes: int) -> bytes:
        out = bytearray()
        for off in range(0, nbytes, 256):
            self.cmd(0x11)
            self.ack(self.xsum((0x08000000 + off).to_bytes(4, "big")))
            self.cmd(255)
            out += self.read_exact(256)
        return bytes(out)

    def flash_image(self, data: bytes):
        self.enter_bootloader()
        cur = self.read_flash(len(data))
        pages = [i for i in range(len(data) // 1024)
                 if cur[i * 1024:(i + 1) * 1024] != data[i * 1024:(i + 1) * 1024]]
        print(f"{self.role}: image={len(data)} B, changed pages={len(pages)}/{len(data)//1024}", flush=True)
        if pages:
            self.s.timeout = 6.0
            self.cmd(0x43)
            self.ack(self.xsum(bytes([len(pages) - 1, *pages])))
            self.s.timeout = 1.0
            for pg in pages[1:] + pages[:1]:
                for a in range(pg * 1024, (pg + 1) * 1024, 256):
                    part = data[a:a + 256]
                    if part == b"\xff" * 256:
                        continue
                    self.cmd(0x31)
                    self.ack(self.xsum((0x08000000 + a).to_bytes(4, "big")))
                    self.ack(self.xsum(b"\xff" + part))
        verify = self.read_flash(len(data))
        if verify != data:
            raise RuntimeError(f"{self.role}: readback verification FAILED!")
        print(f"{self.role}: verified {len(data)} B SHA256={sha256_bytes(verify)}", flush=True)


def hex_paths(mode: str):
    target = TARGETS[mode]
    manifest = ROOT / "Build" / target / "manifest.json"
    if not manifest.is_file():
        raise FileNotFoundError(f"Missing manifest: {manifest}")
    info = json.loads(manifest.read_text(encoding="utf-8"))
    paths = {}
    for rel, expected_sha in info["sha256"].items():
        if rel.endswith(".hex"):
            hp = ROOT / rel
            if not hp.is_file():
                raise FileNotFoundError(f"Missing HEX: {hp}")
            actual = sha256_bytes(hp.read_bytes())
            if actual != expected_sha:
                raise RuntimeError(f"SHA256 mismatch for {rel}: {actual} != {expected_sha}")
            paths[hp.stem] = hp
    if set(paths) != {"G", "P1", "P2", "M"}:
        raise RuntimeError(f"Incomplete HEX set in manifest: {sorted(paths)}")
    return target, paths


def open_uart(com: str, timeout: float = 0.05):
    s = serial.Serial(None, 115200, timeout=timeout, write_timeout=0.5)
    s.port = com
    s.rts = False
    s.dtr = False
    s.open()
    return s


def ask(s, cmd: str, marker: str, wait: float = 1.0) -> str:
    s.reset_input_buffer()
    s.write(cmd.encode("ascii"))
    end = time.monotonic() + wait
    while time.monotonic() < end:
        raw = s.readline()
        if not raw:
            continue
        ln = raw.decode("ascii", "replace").strip()
        if marker in ln:
            return ln[ln.index(marker):]
    return ""


def do_reset():
    check_ports()
    # Reset G first so SPI2 PB12 CS is firmly HIGH, then M, P1, P2 into user Flash
    swd_run("-Rst")
    print("Reset G via ST-Link", flush=True)
    time.sleep(0.3)
    for role in ("M", "P1", "P2"):
        with Stm32Isp(role) as isp:
            isp.reset(False)
        print(f"Reset {role} ({UART_BOARDS[role][0]}) into user Flash", flush=True)


def do_flash(mode: str):
    check_ports()
    target, paths = hex_paths(mode)
    print(f"=== Flashing {target} ({mode}) ===", flush=True)
    fw = {}
    for r in ("G", "P1", "P2", "M"):
        raw_hex = paths[r].read_bytes()
        fw[r] = parse_ihex(paths[r])
        print(f"  {r}.hex: {len(fw[r])} B bin, HEX SHA256={sha256_bytes(raw_hex)}", flush=True)

    # Hold/flash P2, P1, M via UART ISP, then release all 3 into user Flash
    for role in ("P2", "P1", "M"):
        with Stm32Isp(role) as isp:
            isp.flash_image(fw[role])
            isp.reset(False)
        print(f"{role} running user Flash", flush=True)

    # Flash G via ST-Link and reset
    out = swd_run("-P", str(paths["G"]), "-V", "after_programming", "-Rst")
    if "Verification...OK" not in out or "Programming Complete" not in out:
        raise RuntimeError("G programming verification failed")
    # Clean synchronized reset of all 4 boards so Stage 0 runs immediately
    time.sleep(0.2)
    do_reset()


def do_status(wait_ready: float = 5.0):
    check_ports()
    with open_uart(G_UART) as g, open_uart(UART_BOARDS["M"][0]) as m:
        deadline = time.monotonic() + wait_ready
        last_m = ""
        last_v = ""
        while True:
            last_m = ask(g, "m", "MOTOR start=", 0.4)
            last_v = ask(g, "v", "R3 phase=", 0.4)
            if "ready=1" in last_m and "key_ready=1" in last_m:
                break
            if time.monotonic() >= deadline:
                break
            time.sleep(0.15)
        print("G m:", last_m, flush=True)
        print("G v:", last_v, flush=True)
        print("G j:", ask(g, "j", "RT ", 0.5), flush=True)
        print("G r:", ask(g, "r", "RF ", 0.5), flush=True)
        print("G b:", ask(g, "b", "G BOOT", 0.5), flush=True)
        print("M V:", ask(m, "V", "MT V ", 0.5), flush=True)
        print("M J:", ask(m, "J", "MT RT ", 0.5), flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode", choices=("bench", "live"), default="bench")
    ap.add_argument("--flash", action="store_true")
    ap.add_argument("--reset", action="store_true")
    ap.add_argument("--status", action="store_true")
    args = ap.parse_args()
    if args.flash:
        do_flash(args.mode)
    elif args.reset:
        do_reset()
    if args.status or args.flash or args.reset:
        time.sleep(0.8)
        do_status()


if __name__ == "__main__":
    main()
