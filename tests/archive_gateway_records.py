"""Validate and archive the G UART dump and its matching public session."""
import argparse
from binascii import crc_hqx
import csv
from hashlib import sha256
import json
from pathlib import Path
import shutil
import struct

BOARD = Path(__file__).resolve().parents[1]
HEADER, ROW, COUNT = 256, 80, 24
PAYLOAD_BYTES = HEADER + ROW * COUNT
PACKET_BYTES = 13 + PAYLOAD_BYTES + 2


def parse_packet(raw, session):
    if len(raw) != PACKET_BYTES or raw[:8] != b"GDUMP001" or raw[8] != 3:
        raise ValueError("G export magic/role/packet length mismatch")
    if int.from_bytes(raw[9:13], "big") != PAYLOAD_BYTES:
        raise ValueError("G payload length mismatch")
    payload = raw[13:-2]
    if crc_hqx(payload, 0xffff) != int.from_bytes(raw[-2:], "big"):
        raise ValueError("G export CRC mismatch")
    header = payload[:HEADER]
    if header[:8] != b"GREC0001" or header[8:11] != b"\0\1\3":
        raise ValueError("G record schema/role mismatch")
    if crc_hqx(header[:-2], 0xffff) != int.from_bytes(header[-2:], "big"):
        raise ValueError("G header CRC mismatch")
    count = int.from_bytes(header[12:14], "big")
    if count > COUNT or int.from_bytes(header[14:16], "big") != COUNT:
        raise ValueError("G row capacity mismatch")
    if header[48:80].hex() != session["binding"] or header[80:112].hex() != session["manifest_sha256"]:
        raise ValueError("G session/manifest mismatch")
    if header[112:144].hex() != session["controller_sha256"]:
        raise ValueError("G controller mismatch")
    if int.from_bytes(header[32:40], "big") != session["first_step"]:
        raise ValueError("G first step mismatch")
    profile = {key: value for key, value in session.items() if key not in ("manifest_sha256", "boot_fingerprints")}
    if sha256(json.dumps(profile, sort_keys=True, separators=(",", ":")).encode()).hexdigest() != session["manifest_sha256"]:
        raise ValueError("Reference manifest hash mismatch")
    u32 = lambda offset: int.from_bytes(header[offset:offset+4], "big")
    if u32(40) != COUNT or u32(44) != session["period_us"] or u32(216) != 1 or any(header[240:254]):
        raise ValueError("G reserved fields or transport version mismatch")
    rows = []
    q = int(session["modulus"])
    for index in range(count):
        data = payload[HEADER + index * ROW:HEADER + (index + 1) * ROW]
        if crc_hqx(data[:-2], 0xffff) != int.from_bytes(data[-2:], "big"):
            raise ValueError(f"G row {index} CRC mismatch")
        step, y0, y1, output = struct.unpack_from(">Qiiq", data)
        words = struct.unpack_from(">11I", data, 24)
        sample, p1, p2, ready, applied, prepared, flags, stock, generated, credit, budget = words
        error = int.from_bytes(data[68:72], "big")
        if step != session["first_step"] + index or [y0, y1] != session["measurements_q16"][index]:
            raise ValueError(f"G row {index} measurement/step mismatch")
        if flags & ~31 or any(data[72:78]):
            raise ValueError(f"G row {index} flags/reserved bytes mismatch")
        expected = int(session["expected_rounds"][index]["output_be_hex"], 16)
        expected = expected if expected <= q // 2 else expected - q
        elapsed = lambda end: (end - sample) & 0xffffffff
        match = bool(flags & 4) and output == expected
        timing = (flags & 15) == 15 and 0 < budget < 0x80000000 and all(
            elapsed(end) < budget for end in (p1, p2, ready, applied)) and elapsed(applied) >= elapsed(ready)
        timing = timing and elapsed(ready) >= max(elapsed(p1), elapsed(p2))
        rows.append(dict(step=step, y0_q16=y0, y1_q16=y1, output_q32=output, expected_q32=expected,
                         match=match, sample_ms=sample, p1_ms=p1, p2_ms=p2, output_ms=ready,
                         applied_ms=applied, prepared_ms=prepared, flags=flags, stock=stock,
                         generated=generated, credit_queries=credit, budget_ms=budget, error=error,
                         sample_to_output_ms=elapsed(ready), within_functional_budget=timing))
    summary = dict(status=header[11], count=count, first_error=u32(16), business_error=u32(20),
                   phase=u32(24), applied=u32(28), generated=u32(144), fragments=u32(148),
                   credit_queries=u32(152), minimum_stock=u32(156), fault_ms=u32(160),
                   fault_phase=u32(164), pending_mask=u32(168), event_port=u32(172),
                   event_kind=u32(176), event_token=u32(180), io_fault_port=u32(184),
                   io_fault_error=u32(188), io_fault_transferred=u32(192), io_fault_ms=u32(196),
                   exception_vector=u32(200), assert_line=u32(204), missed_periods=u32(208),
                   random_consumed=u32(212), overflow=u32(220), manifest=session["manifest_sha256"])
    summary.update(io_status=u32(224), io_dma_flags=u32(228), io_rx_remaining=u32(232), io_tx_remaining=u32(236))
    summary["passed"] = (header[11] == 3 and count == COUNT and
        summary["first_error"] == summary["business_error"] == summary["overflow"] == 0 and
        summary["applied"] == summary["generated"] == COUNT and summary["fragments"] == 96 and
        summary["random_consumed"] == 64 * COUNT and
        all(row["match"] and row["within_functional_budget"] and row["error"] == 0 for row in rows))
    summary["compared_outputs"] = sum(row["match"] for row in rows)
    summary["max_sample_to_output_ms"] = max((row["sample_to_output_ms"] for row in rows), default=0)
    summary["period_25ms_accepted"] = False
    summary["note"] = "G functional replay. Independently archive P1/P2 state records; verify images match the boards."
    return payload, rows, summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--packet", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--session", type=Path, default=BOARD / "Gateway/TEST/three_session.json")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(args.packet, args.out / "g-original.packet")
    shutil.copyfile(args.session, args.out / "three_session.json")
    for folder, suffix in (("Build", "hex"), ("Build", "axf"), ("Listings", "map")):
        path = BOARD / "Gateway" / folder / f"G.{suffix}"
        if path.is_file():
            shutil.copyfile(path, args.out / path.name)
    summary = dict(passed=False)
    try:
        payload, rows, summary = parse_packet(args.packet.read_bytes(), json.loads(args.session.read_text()))
        (args.out / "g-records.bin").write_bytes(payload)
        if rows:
            with (args.out / "comparison.csv").open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
    except ValueError as error:
        summary["error"] = str(error)
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    manifest = {path.name: sha256(path.read_bytes()).hexdigest() for path in args.out.iterdir() if path.is_file()}
    (args.out / "manifest.json").write_text(json.dumps(dict(files_sha256=manifest,
        firmware_note="Candidate Keil build artifacts. Operator verifies equality to flashed images."), indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    if not summary["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
