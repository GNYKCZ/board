"""Flash STM32F103C8 M.hex over UART ISP (AN3155, e.g. COM14 CH9102 auto-boot)
with manifest SHA-256 check, page erase, write, and full byte-for-byte readback verify."""
import argparse
import hashlib
import json
import struct
import time
from pathlib import Path
import serial

HERE = Path(__file__).resolve().parent
ACK = 0x79
NACK = 0x1F
FLASH_BASE = 0x08000000
PAGE_SIZE = 1024


def parse_ihex(path: Path) -> tuple[int, bytes]:
    upper = 0
    mem = {}
    for line in path.read_text(encoding="ascii").splitlines():
        line = line.strip()
        if not line or not line.startswith(":"):
            continue
        raw = bytes.fromhex(line[1:])
        if sum(raw) & 0xFF != 0:
            raise ValueError(f"Intel HEX checksum error: {line}")
        cnt, addr, rtype = raw[0], (raw[1] << 8) | raw[2], raw[3]
        data = raw[4:4 + cnt]
        if rtype == 0:
            base = upper + addr
            for i, b in enumerate(data):
                mem[base + i] = b
        elif rtype == 1:
            break
        elif rtype == 4:
            upper = ((data[0] << 8) | data[1]) << 16
        elif rtype == 2:
            upper = ((data[0] << 8) | data[1]) << 4
    if not mem:
        raise ValueError(f"Empty HEX file: {path}")
    lo, hi = min(mem), max(mem) + 1
    if lo != FLASH_BASE or hi > FLASH_BASE + 65536:
        raise ValueError(f"Unexpected STM32F103C8 flash range: 0x{lo:08X}..0x{hi:08X}")
    buf = bytearray([0xFF] * (hi - lo))
    for a, b in mem.items():
        buf[a - lo] = b
    # Pad to 4-byte multiple
    while len(buf) % 4:
        buf.append(0xFF)
    return lo, bytes(buf)


def wait_ack(ser: serial.Serial, what: str):
    b = ser.read(1)
    if len(b) != 1 or b[0] != ACK:
        raise RuntimeError(f"AN3155 {what}: expected ACK (0x79), got {b.hex()!r}")


def send_cmd(ser: serial.Serial, cmd: int, what: str):
    ser.write(bytes([cmd, cmd ^ 0xFF]))
    wait_ack(ser, what)


def send_addr(ser: serial.Serial, addr: int, what: str):
    ab = struct.pack(">I", addr)
    chk = ab[0] ^ ab[1] ^ ab[2] ^ ab[3]
    ser.write(ab + bytes([chk]))
    wait_ack(ser, what)


def enter_bootloader(port: str, baud: int) -> serial.Serial:
    last_err = None
    for attempt in range(4):
        if attempt > 0:
            reset_to_run(port)
            time.sleep(0.20)
        ser = serial.Serial(port, baud, bytesize=serial.EIGHTBITS,
                            parity=serial.PARITY_EVEN, stopbits=serial.STOPBITS_ONE, timeout=0.6)
        ser.dtr = True   # BOOT0 = HIGH
        ser.rts = True   # NRST = LOW
        time.sleep(0.12)
        ser.rts = False  # release NRST into ROM bootloader
        time.sleep(0.18)
        ser.reset_input_buffer()
        ser.write(b"\x7F")
        b = ser.read(1)
        if len(b) == 1 and b[0] == ACK:
            ser.timeout = 1.0
            return ser
        last_err = f"attempt {attempt+1}: got {b.hex()!r}"
        ser.close()
        time.sleep(0.25)
    raise RuntimeError(f"AN3155 sync 0x7F failed after 4 attempts ({last_err})")


def reset_to_run(port: str):
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = 115200
    ser.timeout = 0.1
    ser.dtr = False  # BOOT0 = LOW
    ser.rts = True   # NRST = LOW
    ser.open()
    time.sleep(0.08)
    ser.rts = False  # boot user flash
    time.sleep(0.15)
    ser.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode", choices=["bench", "live", "wbench", "wbench10", "wbench11", "wbench12", "wlive", "wlive11", "wlive12"], required=True)
    ap.add_argument("--port", default="COM14")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    out = HERE / "Build" / args.mode
    manifest = json.loads((out / "manifest.json").read_text(encoding="utf-8"))
    hex_path = out / "M.hex"
    expected_sha = manifest["sha256"]["M.hex"]
    actual_sha = hashlib.sha256(hex_path.read_bytes()).hexdigest()
    if actual_sha != expected_sha:
        raise RuntimeError(f"M.hex SHA-256 mismatch: {actual_sha} != {expected_sha}")

    base, image = parse_ihex(hex_path)
    npages = (len(image) + PAGE_SIZE - 1) // PAGE_SIZE
    print(f"Flashing [{args.mode}] M.hex ({len(image)} B, {npages} pages @ 0x{base:08X}) to {args.port}...", flush=True)

    ser = enter_bootloader(args.port, args.baud)
    try:
        # 1. Check chip ID
        send_cmd(ser, 0x02, "GetID")
        n = ser.read(1)[0]
        pid = ser.read(n + 1)
        wait_ack(ser, "GetID end")
        chip_id = (pid[0] << 8) | pid[1]
        print(f"  Connected STM32 ROM bootloader, PID=0x{chip_id:04X}", flush=True)
        if chip_id != 0x0410:
            raise RuntimeError(f"Unexpected STM32 PID 0x{chip_id:04X} (expected 0x0410 STM32F103C8)")

        # 2. Erase required 1 KB pages (standard 0x43 Erase for STM32F1)
        send_cmd(ser, 0x43, "Erase")
        payload = bytes([npages - 1] + list(range(npages)))
        chk = 0
        for b in payload:
            chk ^= b
        ser.write(payload + bytes([chk]))
        wait_ack(ser, f"Erase {npages} pages")
        print(f"  Erased {npages} pages (0..{npages-1})", flush=True)

        # 3. Write 256-byte chunks
        t0 = time.monotonic()
        for off in range(0, len(image), 256):
            chunk = image[off:off + 256]
            send_cmd(ser, 0x31, f"Write@0x{base+off:08X}")
            send_addr(ser, base + off, f"WriteAddr@0x{base+off:08X}")
            n_byte = len(chunk) - 1
            chk = n_byte
            for b in chunk:
                chk ^= b
            ser.write(bytes([n_byte]) + chunk + bytes([chk]))
            wait_ack(ser, f"WriteData@0x{base+off:08X}")
        print(f"  Wrote {len(image)} B in {time.monotonic()-t0:.2f}s", flush=True)

        # 4. Full readback verification
        rb = bytearray()
        for off in range(0, len(image), 256):
            want = min(256, len(image) - off)
            send_cmd(ser, 0x11, f"Read@0x{base+off:08X}")
            send_addr(ser, base + off, f"ReadAddr@0x{base+off:08X}")
            n_byte = want - 1
            ser.write(bytes([n_byte, n_byte ^ 0xFF]))
            wait_ack(ser, f"ReadLen@0x{base+off:08X}")
            got = ser.read(want)
            if len(got) != want:
                raise RuntimeError(f"Short readback at 0x{base+off:08X}: {len(got)}/{want}")
            rb.extend(got)
        if bytes(rb) != image:
            for i, (a, b) in enumerate(zip(image, rb)):
                if a != b:
                    raise RuntimeError(f"Verify mismatch at +0x{i:X}: wrote 0x{a:02X}, read 0x{b:02X}")
        print(f"  Verified 100% readback SHA-256={hashlib.sha256(rb).hexdigest()[:16]}...", flush=True)
    finally:
        ser.close()

    reset_to_run(args.port)
    print(f"Flashed & verified [{args.mode}] M to {args.port} and reset to run mode.", flush=True)


if __name__ == "__main__":
    main()
