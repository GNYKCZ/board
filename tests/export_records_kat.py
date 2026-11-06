"""Emit the frozen public KAT that the board record checker compares against."""
from hashlib import sha256
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def render():
    source = ROOT / "tests/cart_pole_p25519_kat.json"
    raw = source.read_bytes()
    kat = json.loads(raw)
    def array(name, data):
        return "static const uint8_t " + name + "[] = {" + ",".join(f"0x{x:02x}" for x in data) + "};\n"
    text = "/* Generated from the public 25 ms fixture. */\n"
    text += f'#define TEST_KAT_FIRST_STEP UINT64_C({kat["first_step"]})\n'
    text += array("test_kat_controller_digest", bytes.fromhex(kat["controller_sha256"]))
    text += array("test_kat_file_digest", sha256(raw).digest())
    text += "static const uint8_t test_kat_expected[24][160] = {\n"
    for row in kat["rounds"]:
        data = bytes.fromhex("".join(row["state_be_hex"]) + row["output_be_hex"])
        text += "    {" + ",".join(f"0x{x:02x}" for x in data) + "},\n"
    return text + "};\n"


if __name__ == "__main__":
    (ROOT / "Common/test_records_kat.inc").write_text(render(), encoding="ascii")
