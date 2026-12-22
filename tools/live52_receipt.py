"""Offline generator for the public RT07 two-state applied-voltage experiment."""
from fractions import Fraction
from hashlib import sha256
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "Build/receipt"
SOURCE = ROOT / "Gateway/TEST/three_session_ip570_drive3_m_netdrive_qx26480.inc"
GAIN = ROOT / "motor/REMOTE/prearm_observer_ip570_m_netdrive.h"
Q = 2**255 - 19


def coefficients():
    source = SOURCE.read_text(encoding="ascii")
    values = re.search(r"three_matrix\[4\]\[5\] = (.*);", source)[1]
    flat = [int(x) for x in re.findall(r"-?\d+", values)]
    rows = [flat[i:i+5] for i in range(0, len(flat), 5)]
    gains = re.search(r"IP570_DRIVE_CORRECTION_Q30 \{([^}]+)", GAIN.read_text(encoding="ascii"))[1]
    gain = [Fraction(int(x), 2**30) for x in gains.split(",")[:3]]
    if len(flat) != 20 or rows[2] != rows[3] or gain[2] != 1:
        raise ValueError("RT07 voltage-memory row cannot be eliminated")
    return rows, gain


def reduced_matrix(rows, gain):
    # Keep exact rationals through both substitutions. Round only the final Q16 matrix.
    output = rows[3]
    reduced = []
    for i in range(2):
        reduced.append([x - gain[i] * u for x, u in zip(rows[i], output)])
    reduced.append(output.copy())
    for row in reduced:
        row[2] = sum(a * b for a, b in zip(row[:3], gain))
    return reduced


def digest(data):
    return sha256(data).digest()


def encode(value):
    return json.dumps(value, separators=(",", ":")).encode("ascii")


def array(name, data):
    values = ",".join(f"0x{x:02x}" for x in data)
    return f"static const uint8_t {name}[{len(data)}] = {{{values}}};"


def pair(name, items):
    rows = ["{" + ",".join(f"0x{x:02x}" for x in item) + "}" for item in items]
    return f"static const uint8_t {name}[2][32] = {{" + ",".join(rows) + "};"


def generate():
    rows, gain = coefficients()
    matrix = [list(map(round, row)) for row in reduced_matrix(rows, gain)]
    controller = digest(encode(["rt07-receipt-q16-v1", matrix]))
    run, identity, epoch = "g-three-p25519-v1", "live52-receipt-" + controller.hex()[:24], "0"

    # Mirror wire_context_digest_role and session_load. The controller identity
    # binds the layout within the existing wire protocol.
    contexts = []
    for role in range(2):
        params = ["sc-p25519-chacha20-k125-l128-r237-v2", run, identity, epoch, role, str(Q),
                  [4, 2, 1], [16, 16, 16, 16, 16, 16, 32, 16, 32, 32], 128, [125, 237, 16, 128]]
        contexts.append(digest(b"secure-control.seeded-material.v1\0" + encode(params)))
    minimal = digest(b"minimal-wire-v1\0" + contexts[0] + b"4")
    binding = digest(b"p2-spi2-compact123-v1\0" + minimal)
    manifest = digest(binding + controller + b"4096")
    # Deterministic public fixtures for regression only.
    keys = [digest(manifest + name) for name in (b"P1", b"P2")]
    measurement = digest(manifest + b"measurement")
    words = [x for row in matrix for x in row] + [0, 0, 0]
    shares = [bytearray(), bytearray()]
    for index, word in enumerate(words):
        mask = int.from_bytes(digest(b"public-rt07-fixture" + controller + bytes([index])), "big") % Q
        shares[0].extend(mask.to_bytes(32, "big"))
        shares[1].extend(((word - mask) % Q).to_bytes(32, "big"))
    boot = [digest(manifest + keys[i] + shares[i]) for i in range(2)]
    gateway = [array("three_manifest", manifest), array("three_binding", binding),
               array("three_measurement_key", measurement), array("three_controller", controller),
               array("three_mask_key", digest(manifest + b"truncation")),
               f'static const char three_run[] = "{run}";',
               f'static const char three_identity[] = "{identity}";',
               f'static const char three_epoch[] = "{epoch}";',
               "static const uint64_t three_first = 4294967296ULL;",
               pair("three_keys", keys), pair("three_boot", boot)]
    peer = [array("peer_manifest", manifest), array("peer_binding", binding),
            array("peer_measurement_key", measurement), "static const uint64_t peer_first = 4294967296ULL;"]
    for role in range(2):
        peer.extend(["#if BOARD_ROLE_P1" if role == 0 else "#else",
                     array("peer_initial_bytes", shares[role]), array("peer_seed_key", keys[role]),
                     array("peer_seed_digest", contexts[role]), array("peer_boot_fingerprint", boot[role])])
    peer.append("#endif")
    y = next(line for line in SOURCE.read_text(encoding="ascii").splitlines() if " three_y[" in line)
    oracle = [y, "static const int32_t three_matrix[3][5] = " +
              encode(matrix).decode().replace("[", "{").replace("]", "}") + ";"]
    OUT.mkdir(parents=True, exist_ok=True)
    for name, lines in (("gateway", gateway), ("peer", peer), ("oracle", oracle)):
        (OUT / (name + ".inc")).write_text("\n".join(lines) + "\n", encoding="ascii")
    return controller.hex()


if __name__ == "__main__":
    print(generate())
