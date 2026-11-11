# Last modified: 2026-11-07 12:57:19 UTC+8.
"""Emit the frozen public KAT that the board record checker compares against."""
from hashlib import sha256
import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def render(long_run=False, *, ip570=False, shadow=False, drive=False):
    name = "ip570_p25519_drive_kat.json" if drive else "ip570_p25519_shadow_kat.json" if shadow else "ip570_p25519_long_kat.json" if ip570 else "cart_pole_p25519_long_kat.json" if long_run else "cart_pole_p25519_kat.json"
    source = ROOT / "tests" / name
    raw = source.read_bytes()
    kat = json.loads(raw)
    def array(name, data):
        return "static const uint8_t " + name + "[] = {" + ",".join(f"0x{x:02x}" for x in data) + "};\n"
    text = "/* Generated from the public IP570 20 ms fixture. */\n" if ip570 else "/* Generated from the public 25 ms fixture. */\n"
    text += f'#define TEST_KAT_FIRST_STEP UINT64_C({kat["first_step"]})\n'
    if long_run or ip570:
        text += f'#define TEST_KAT_WINDOW_FIRST UINT64_C({kat["rounds"][-24]["step"]})\n'
    text += array("test_kat_controller_digest", bytes.fromhex(kat["controller_sha256"]))
    text += array("test_kat_file_digest", sha256(raw).digest())
    text += "static const uint8_t test_kat_expected[24][160] = {\n"
    for row in kat["rounds"][-24:]:
        data = bytes.fromhex("".join(row["state_be_hex"]) + row["output_be_hex"])
        text += "    {" + ",".join(f"0x{x:02x}" for x in data) + "},\n"
    return text + "};\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--long-run", action="store_true")
    parser.add_argument("--ip570", action="store_true")
    parser.add_argument("--shadow", action="store_true")
    parser.add_argument("--drive", action="store_true")
    args = parser.parse_args()
    suffix = "_ip570_drive" if args.drive else "_ip570_shadow" if args.shadow else "_ip570" if args.ip570 else "_long" if args.long_run else ""
    target = ROOT / f"Common/test_records{suffix}_kat.inc"
    target.write_text(render(args.long_run,ip570=args.ip570 or args.shadow or args.drive,shadow=args.shadow,drive=args.drive), encoding="ascii")
