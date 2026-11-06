"""Independent integer/HMAC oracle for the public MCU dealer fixture."""
import hashlib
import hmac
import json
from pathlib import Path
import struct
import sys

from p2_preload_reference import MODULUS

IDENTITY = ("dealer-public", "dealer-25ms", "0")
KEYS = (bytes(range(32)), bytes(range(32, 64)))
DOMAIN = b"secure-control.seeded-material.v1\0"
STEPS = (0, 1, 2, 3, 1 << 32, (1 << 32) + 1, 1 << 63, (1 << 64) - 2)


def digest(role):
    value = ["control-dynamic-matrix-preauthorized-v2", *IDENTITY, role, str(MODULUS),
             [4, 2, 1], [16, 16, 16, 16, 16, 16, 32, 16, 32, 32], 64]
    return hashlib.sha256(DOMAIN + json.dumps(value, separators=(",", ":")).encode()).digest()


def masks(case):
    # Uniform source is injected separately in deployment. These are public boundary inputs.
    return tuple(bytes(((case * 73 + i * 29 + j * 17) & 255 for j in range(length)))
                 if case > 1 else bytes([255 * case] * length)
                 for i, length in enumerate([14, 2] * 4))


def oracle(case, step):
    digests = [digest(role) for role in range(2)]
    def expand(role, label, index):
        prefix = DOMAIN + digests[role] + struct.pack("!QB", step, len(label)) + label + struct.pack("!I", index)
        for retry in range(256):
            value = int.from_bytes(hmac.digest(KEYS[role], prefix + struct.pack("!H", retry), "sha256")[:16], "big")
            if value < MODULUS:
                return value
        raise ValueError("public vector exhausted")
    v = [expand(0, b"V", i) + expand(1, b"V", i) for i in range(6)]
    out = [sum((expand(0, b"U", i) + expand(1, b"U", i)) * v[i % 6]
               for i in range(6 * row, 6 * row + 6)) - expand(0, b"W", row) for row in range(5)]
    for i, raw in enumerate(masks(case)):
        bits = 16 if i % 2 else 110
        centered = (int.from_bytes(raw, "big") & ((1 << bits) - 1)) - (1 << (bits - 1))
        out.append(centered - expand(0, b"r-prime" if i % 2 else b"r", i // 2))
    return b"".join((value % MODULUS).to_bytes(16, "big") for value in out)


def write_fixture(directory):
    def row(data):
        return "{" + ",".join(f"0x{x:02x}" for x in data) + "}"
    text = ["/* Generated public test data. */",
            "static const uint8_t keys[2][32]={" + ",".join(map(row, KEYS)) + "};",
            "static const uint8_t expected_digests[2][32]={" + ",".join(row(digest(i)) for i in range(2)) + "};",
            "static const DealerCase cases[] = {"]
    for i, step in enumerate(STEPS):
        text.append(f"{{UINT64_C({step}), {row(b''.join(masks(i)))}, {row(oracle(i, step))}}},")
    text.append("};\n")
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "dealer_kat.inc").write_text("\n".join(text), encoding="ascii")


if __name__ == "__main__":
    write_fixture(Path(sys.argv[1]))
