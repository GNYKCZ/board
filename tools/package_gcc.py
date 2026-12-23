"""Generate Build/receipt/*.inc and package GCC ELF/HEX/MAP into Build/<target>/."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))


def elf_sizes(elf_path):
    out = subprocess.check_output(["arm-none-eabi-size", "-A", str(elf_path)], text=True)
    sections = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0].startswith("."):
            try:
                sections[parts[0]] = int(parts[1])
            except ValueError:
                pass
    flash = sum(sections.get(s, 0) for s in (".isr_vector", ".text", ".rodata", ".ARM.extab", ".ARM", ".data"))
    ram_data = sections.get(".data", 0)
    ram_bss = sections.get(".bss", 0)
    ram_stack = sections.get(".stack", 0)
    ram_total = ram_data + ram_bss + ram_stack
    return {
        "flash": flash,
        "ram_data": ram_data,
        "ram_bss": ram_bss,
        "ram_stack": ram_stack,
        "ram_total": ram_total,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prepare-receipt", action="store_true", help="only generate Build/receipt/*.inc")
    parser.add_argument("--target", help="target name under Build/")
    parser.add_argument("--bench", action="store_true")
    parser.add_argument("--r3v45", action="store_true")
    args = parser.parse_args()

    from live52_receipt import generate
    controller = generate()
    if args.prepare_receipt:
        return

    if not args.target:
        parser.error("--target required unless --prepare-receipt")

    target = args.target
    out_dir = ROOT / "Build" / target
    out_dir.mkdir(parents=True, exist_ok=True)

    board_dirs = {
        "G": ROOT / "Gateway" / "Build" / target,
        "P1": ROOT / "P1" / "Build" / target,
        "P2": ROOT / "P2" / "Build" / target,
    }

    hashes = {}
    sizes = {}
    for board, bdir in board_dirs.items():
        elf = bdir / f"{board}.elf"
        axf = bdir / f"{board}.axf"
        hex_path = bdir / f"{board}.hex"
        if not elf.exists() or not hex_path.exists():
            raise FileNotFoundError(f"Missing GCC outputs for {board} in {bdir}")
        shutil.copy2(elf, axf)
        for p in (axf, hex_path):
            hashes[p.relative_to(ROOT).as_posix()] = hashlib.sha256(p.read_bytes()).hexdigest()
        sizes[board] = elf_sizes(elf)

    manifest_data = {
        "links": 7,
        "bench": bool(args.bench),
        "retry": True,
        "toolchain": "arm-none-eabi-gcc",
        "sha256": hashes,
        "controller": controller,
        "receipt": True,
        "compact": True,
        "guard": True,
        "shared": True,
        "mg1125": True,
        "motor_spi_hz": 1125000,
        "motor_gpio_mhz": {"sck": 10, "mosi": 10, "miso": 10, "ready": 10, "cs": 2},
        "wire_profile": "0x52584236" if args.bench else "0x52584D36",
        "cplus": True,
        "r3_v45": bool(args.r3v45),
        "arithmetic": "p25519-cortex-m3-fused",
        "arithmetic_boards": ["G", "P1", "P2"],
        "dot_lengths": [5, 8, 2],
        "sizes": sizes,
    }
    manifest = out_dir / "manifest.json"
    manifest.write_text(json.dumps(manifest_data, indent=2) + "\n")

    archive = out_dir / f"{target}.zip"
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as z:
        checks = []
        for name, digest in hashes.items():
            if name.endswith(".hex"):
                data = (ROOT / name).read_bytes()
                entry = target + "-" + Path(name).name
                z.writestr(entry, data)
                checks.append(f"{digest}  {entry}")
        z.writestr("SHA256SUMS.txt", "\n".join(checks) + "\n")
        z.writestr("manifest.json", manifest.read_bytes())

    print(f"=== Memory Ledger: {target} (arm-none-eabi-gcc) ===")
    print(f"{'Board':<6} {'Flash (B)':>10} {'RAM data':>9} {'RAM bss':>9} {'Stack':>7} {'Total RAM (B)':>14}")
    for board in ("G", "P1", "P2"):
        s = sizes[board]
        print(f"{board:<6} {s['flash']:>10d} {s['ram_data']:>9d} {s['ram_bss']:>9d} {s['ram_stack']:>7d} {s['ram_total']:>14d}")


if __name__ == "__main__":
    main()
