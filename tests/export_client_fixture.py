"""Generate the client-only public replay from the Python wire oracle."""
import hashlib
import json
from pathlib import Path
import re
import struct

import p2_compact_reference as compact
from p2_seeded_reference import measurement_shares

BOARD = Path(__file__).resolve().parents[1]
FIRST = 1 << 32
IDENTITY = ("client-public", "client-public-25ms", "0")
KEY = bytes(range(32))
LIMIT_Q32 = 10 << 32


def fixture():
    kat = json.loads((BOARD / "tests/cart_pole_25ms_kat.json").read_text(encoding="utf-8"))
    q = compact.MODULUS
    if (int(kat["modulus"]), kat["ell"], kat["security_parameter"],
        kat["dimensions"], kat["period_us"], len(kat["rounds"])) != (
        q, 16, 64, [4, 2, 1], 25000, 24):
        raise ValueError("Unexpected public replay configuration")
    context_json = json.dumps(
        ["control-dynamic-matrix-preauthorized-v2", *IDENTITY, 0, str(q),
         [4, 2, 1], [16, 16, 16, 16, 16, 16, 32, 16, 32, 32], 64],
        separators=(",", ":"), ensure_ascii=False,
    ).encode("utf-8")
    context = hashlib.sha256(b"secure-control.seeded-material.v1\0" + context_json).digest()
    minimal = hashlib.sha256(b"minimal-wire-v1\0" + context + b"4").digest()
    binding = compact.compact_binding(minimal)
    rows = []
    for row, (y, expected) in enumerate(zip(kat["measurements_q16"], kat["rounds"], strict=True)):
        step = FIRST + row
        p1_input = struct.pack("!BQ", 1, step) + b"".join(
            ((value - mask) % q).to_bytes(16, "big")
            for value, mask in zip(y, measurement_shares(KEY, binding, step), strict=True)
        )
        residue = int(expected["output_be_hex"], 16)
        centered = residue if residue <= q // 2 else residue - q
        if not 0 <= residue < q or abs(centered) > LIMIT_Q32:
            raise ValueError(f"Output outside public replay limits at row {row}")
        # Public simulated replies split the oracle's expected output. They do
        # not substitute for a remote secure-compute or transport test.
        p1_share = int.from_bytes(hashlib.sha256(b"public-client-output" + struct.pack("!Q", step)).digest(),
                                  "big") % q
        rows.append((y, centered, p1_input, compact.frame(binding, compact.PERMIT, step),
                     struct.pack("!BQ", 6, step) + p1_share.to_bytes(16, "big"),
                     compact.result_frame(binding, step, None),
                     compact.result_frame(binding, step, (residue - p1_share) % q)))
    return binding, rows


def write_fixture(directory):
    def c_bytes(value):
        return "{" + ", ".join(f"0x{byte:02x}" for byte in value) + "}"

    binding, rows = fixture()
    lines = ["/* Generated public client replay. See export_client_fixture.py. */"]
    for label, value in zip(("run", "session", "epoch"), IDENTITY, strict=True):
        lines.append(f"static const char replay_{label}[] = {json.dumps(value)};")
    lines += [
        f"static const uint64_t replay_first = {FIRST}ULL;",
        f"static const int64_t replay_limit_q32 = {LIMIT_Q32}LL;",
        f"static const uint8_t replay_key[32] = {c_bytes(KEY)};",
        f"static const uint8_t replay_binding[32] = {c_bytes(binding)};",
        "static const ReplayRow replay_rows[] = {",
    ]
    for y, output, *frames in rows:
        lines.append(f"    {{{{{y[0]}, {y[1]}}}, {output}LL,")
        lines.append(",\n".join("     " + c_bytes(frame) for frame in frames) + "},")
    lines += ["};",
              "typedef char ReplayRowCount[sizeof(replay_rows) / sizeof(replay_rows[0]) ==",
              "                            CLIENT_REPLAY_STEPS ? 1 : -1];", ""]
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "client_fixture.inc").write_text("\n".join(lines), encoding="ascii")
    # Reuse the mathematically correlated W2/(r2,r2') of the existing peer fixture.
    raw = (BOARD / "Platform/two_board_fixture.inc").read_text(encoding="ascii")
    p2 = raw.split("#elif BOARD_ROLE_P1 == 0", 1)[1]
    data = bytes(int(value, 16) for value in re.findall(r"0x([a-fA-F0-9]{2})", p2))
    if len(data) != (34 + 51 * len(rows)) * 16:
        raise ValueError("Unexpected public P2 fixture size")
    lines = ["/* Public test-only P2 correction words, from two_board_fixture.inc. */",
             "static const uint8_t three_correction[][208] = {"]
    for row in range(len(rows)):
        start = (34 + 51 * row + 36) * 16
        body = data[start:start + 208]
        if any(int.from_bytes(body[i:i+16], "big") >= compact.MODULUS for i in range(0, 208, 16)):
            raise ValueError("Noncanonical public correction")
        lines.append("    " + c_bytes(body) + ",")
    lines += ["};", ""]
    (directory / "three_client_fixture.inc").write_text("\n".join(lines), encoding="ascii")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    write_fixture(parser.parse_args().directory)
