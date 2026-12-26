"""Flash app partition (0x10000) of G/P1/P2 ESP32-S3 while preserving NVS pairing.
Never erases flash or modifies the partition table."""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ESPTOOL_GLOB = list(Path("E:/Arduino").glob("**/esptool.exe"))


def find_esptool():
    if ESPTOOL_GLOB:
        return str(ESPTOOL_GLOB[0])
    return "esptool"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode", choices=["bench", "live", "selfreplay", "wbench", "wbench10", "wbench11", "wbench12", "wlive", "wlive11", "wlive12"], required=True)
    ap.add_argument("--role", choices=["G", "P1", "P2"], required=True)
    ap.add_argument("--port", required=True, help="e.g. COM17")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    out = HERE / "Build" / args.mode
    manifest = json.loads((out / "manifest.json").read_text(encoding="utf-8"))
    app = out / f"{args.role}.bin"
    expected = manifest["sha256"][app.name]
    actual = hashlib.sha256(app.read_bytes()).hexdigest()
    if actual != expected:
        raise RuntimeError(f"SHA-256 mismatch for {app}: {actual} != {expected}")

    cmd = [
        find_esptool(), "--chip", "esp32s3", "--port", args.port, "--baud", str(args.baud),
        "--before", "default_reset", "--after", "hard_reset",
        "write_flash", "--flash_mode", "dio", "--flash_freq", "80m", "--flash_size", "16MB",
        "0x10000", str(app),
    ]
    print("Command:", " ".join(cmd))
    if args.dry_run:
        return
    subprocess.check_call(cmd)
    print(f"Flashed [{args.mode}] {args.role} to {args.port} (NVS pairing preserved).")


if __name__ == "__main__":
    main()
