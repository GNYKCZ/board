# Last modified: 2026-11-07 12:57:19 UTC+8.
"""Validate frozen SWD dumps, reconstruct both shares and archive the original evidence."""
import argparse
from binascii import crc_hqx
import csv
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil

ROOT = Path(__file__).resolve().parents[1]
HEADER, RECORD, STEPS = 128, 96, 24


def select_kat(packet):
    """Select by embedded file digest, keeping old physical captures readable."""
    raw = decode_dump(packet)
    if len(raw) < HEADER:
        raise ValueError("Board record header is incomplete")
    for name in ("ip570_p25519_drive_kat.json", "ip570_p25519_shadow_kat.json", "ip570_p25519_long_kat.json", "ip570_m127_drive_kat.json", "ip570_m127_shadow_kat.json", "ip570_m127_long_kat.json", "cart_pole_m127_long_kat.json", "cart_pole_p25519_long_kat.json", "cart_pole_p25519_kat.json", "cart_pole_m127_kat.json", "cart_pole_25ms_kat.json"):
        path = ROOT / "tests" / name
        if path.exists() and sha256(path.read_bytes()).digest() == raw[72:104]:
            return path
    raise ValueError("No matching frozen KAT for this board capture")


def decode_dump(raw):
    if raw.startswith(b"P2DUMP01"):
        if len(raw) < 15 or int.from_bytes(raw[9:13], "big") not in (HEADER + STEPS*96, HEADER + STEPS*176, HEADER + 64 + STEPS*176, HEADER + 64 + STEPS*96):
            raise ValueError("USB export payload length mismatch")
        if len(raw) != 15 + int.from_bytes(raw[9:13],"big"):
            raise ValueError("USB export was truncated or oversized")
        payload = raw[13:-2]
        if raw[8] != payload[10] or crc_hqx(payload, 0xFFFF) != int.from_bytes(raw[-2:], "big"):
            raise ValueError("USB export role or checksum mismatch")
        return payload
    if not raw.startswith(b":"):
        return raw
    memory, base, eof = {}, 0, False
    for line in raw.decode("ascii").splitlines():
        if not line or not line.startswith(":") or eof:
            raise ValueError("invalid HEX record or data after EOF")
        record = bytes.fromhex(line[1:])
        if len(record) < 5 or len(record) != record[0] + 5 or sum(record) & 255:
            raise ValueError("HEX length or checksum mismatch")
        count, address, kind = record[0], int.from_bytes(record[1:3], "big"), record[3]
        body = record[4:4+count]
        if kind == 0:
            for offset, byte in enumerate(body):
                target = base + address + offset
                if target in memory:
                    raise ValueError("overlapping HEX data")
                memory[target] = byte
        elif kind in (2, 4) and count == 2:
            base = int.from_bytes(body, "big") << (4 if kind == 2 else 16)
        elif kind == 1 and count == 0:
            eof = True
        elif kind not in (3, 5) or count != 4:
            raise ValueError("unsupported HEX record")
    if not eof or len(memory) not in (HEADER + STEPS*96, HEADER + STEPS*176, HEADER + 64 + STEPS*176, HEADER + 64 + STEPS*96):
        raise ValueError("HEX missing EOF or wrong record region size")
    start, end = min(memory), max(memory)
    if start < 0x20000000 or end >= 0x20005000 or end - start + 1 != len(memory):
        raise ValueError("HEX data is outside contiguous C8 SRAM")
    return bytes(memory[address] for address in range(start, end + 1))


def checksum(data):
    if crc_hqx(data[:-2], 0xFFFF) != int.from_bytes(data[-2:], "big"):
        raise ValueError("record checksum mismatch")


def parse(data, role, kat, kat_raw):
    formats = {b"P2REC001": (1, 128, 16, False, False),
               b"P2REC002": (2, 128, 32, False, False),
               b"P2REC003": (3, 128, 32, True, False),
               b"P2REC004": (4, 192, 32, True, True),
               b"P2REC005": (5, 192, 16, True, True)}
    magic = bytes(data[:8])
    if magic not in formats:
        raise ValueError("Unknown board record schema")
    schema, header_size, width, ring, has_metrics = formats[magic]
    if width != (32 if int(kat["modulus"]).bit_length()>128 else 16):
        raise ValueError("Record schema and field width disagree")
    record_size=16+5*width
    if len(data) != header_size + STEPS * record_size:
        raise ValueError("dump length mismatch")
    header = data[:header_size]
    checksum(header)
    if header[:8] != f"P2REC00{schema}".encode() or int.from_bytes(header[8:10], "big") != schema or header[10] != role:
        raise ValueError("schema or role mismatch")
    status, count = header[11], int.from_bytes(header[14:16], "big")
    if int.from_bytes(header[12:14], "big") != STEPS or not 0 <= count <= STEPS:
        raise ValueError("record capacity or count mismatch")
    if header[40:72].hex() != kat["controller_sha256"] or header[72:104] != sha256(kat_raw).digest():
        raise ValueError("controller or fixture digest mismatch")
    total = int.from_bytes(header[108:112], "big") if ring else count
    head = int.from_bytes(header[112:116], "big") if ring else 0
    run_steps = int.from_bytes(header[116:120], "big") if ring else STEPS
    if ring and (run_steps != len(kat["rounds"]) or total > run_steps or count != min(total, STEPS) or head != total % STEPS):
        raise ValueError("Ring progress or configured run length mismatch")
    if int.from_bytes(header[16:24], "big") != kat["first_step"] or any(header[120:126] if ring else header[108:126]):
        raise ValueError("starting step or reserved header bytes")
    rows = []
    modulus = int(kat["modulus"])
    for index in range(count):
        slot = (head + index) % STEPS if ring and count == STEPS else index
        row = data[header_size + slot * record_size:header_size + (slot + 1) * record_size]
        checksum(row)
        step = int.from_bytes(row[:8], "big")
        flags_offset=8+5*width
        values = [int.from_bytes(row[i:i+width], "big") for i in range(8, flags_offset, width)]
        flags = int.from_bytes(row[flags_offset:flags_offset+4], "big")
        if step != kat["first_step"] + total - count + index or any(x >= modulus for x in values) or row[flags_offset+4:flags_offset+6] != b"\0\0":
            raise ValueError("step, canonical residue or reserved record bytes")
        rows.append(dict(step=step, values=values, flags=flags))
    metric_names = ("irq_to_poll_max_cycles", "prefix_compute_max_cycles", "measurement_prepare_max_cycles",
                    "record_append_max_cycles", "command_handle_max_cycles", "seed_slice_max_cycles",
                    "prefix_preparation_max_cycles", "prefix_transfer_max_cycles")
    metrics = {name:int.from_bytes(header[126+4*index:130+4*index],"big")
               for index,name in enumerate(metric_names)} if has_metrics else {}
    peak_rounds = {name:int.from_bytes(header[158+4*index:162+4*index],"big")
                   for index,name in enumerate(metric_names)} if has_metrics else {}
    return dict(role=role, status=status, count=count, total_count=total, run_steps=run_steps, run_id=header[24:40].hex(),
                first_error=int.from_bytes(header[104:108], "big"), rows=rows, record_schema=schema,
                preparation_metrics=metrics, preparation_peak_control_rounds=peak_rounds,
                preparation_metrics_us={name.replace("_cycles","_us"):value/72
                    for name,value in metrics.items()})


def compare(first, second, kat):
    if first["run_id"] != second["run_id"]:
        raise ValueError("P1 and P2 run identifiers differ")
    rows = []
    q = int(kat["modulus"])
    second_by_step = {row["step"]: row for row in second["rows"]}
    for a in first["rows"]:
        if a["step"] not in second_by_step:
            continue
        b = second_by_step[a["step"]]
        i = a["step"] - kat["first_step"]
        expected = kat["rounds"][i]["state_be_hex"] + [kat["rounds"][i]["output_be_hex"]]
        for j, (x, y, target) in enumerate(zip(a["values"], b["values"], expected)):
            actual = (x + y) % q
            rows.append(dict(step=a["step"], field=f"state{j}" if j < 4 else "output",
                             expected=target, actual=f"{actual:0{len(target)}x}", match=actual == int(target, 16)))
    passed = (all(p["status"] == 3 and p["count"] == STEPS and p.get("total_count",STEPS) == len(kat["rounds"]) and p["first_error"] == 0 and
                  all(row["flags"] in (3,5) for row in p["rows"]) for p in (first, second))
              and len(rows) == STEPS * 5 and all(row["match"] for row in rows))
    return rows, passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--p1", type=Path, help="frozen P1 g_test_records binary dump")
    parser.add_argument("--p2", type=Path, help="frozen P2 g_test_records binary dump")
    parser.add_argument("--out", type=Path, help="new evidence directory, must not already exist")
    parser.add_argument("--dump-commands", action="store_true", help="print Keil SAVE commands from current maps")
    parser.add_argument("--long-run", action="store_true", help="use explicit M127 4096-step Keil target maps")
    parser.add_argument("--ip570", action="store_true", help="use the IP570 4096-step Keil target maps")
    build = parser.add_mutually_exclusive_group()
    build.add_argument("--test-build", action="store_true", help="archive BuildTest firmware and use its maps")
    build.add_argument("--keil-build", action="store_true", help="use Keil Build images and Listings maps")
    args = parser.parse_args()
    build_dir = "BuildTest" if args.test_build else "Build"
    map_dir = "Listings" if args.keil_build else build_dir
    if args.dump_commands:
        for role in ("P1", "P2"):
            image_name=role
            if args.keil_build:
                image_name += "_IP570" if args.ip570 else "4096" if args.long_run else ""
            text = (ROOT / role / map_dir / f"{image_name}.map").read_text()
            match = re.search(r"^\s+g_test_records\s+0x([0-9a-fA-F]+)\s+Data\s+(\d+)", text, re.M)
            if not match:
                raise ValueError(f"{role} record symbol missing in map")
            address = int(match[1], 16)
            image_size = int(match[2])
            if image_size not in (2432,2496,4352,4416):
                raise ValueError(f"{role} unexpected record image size {image_size}")
            print(f'{role} Keil debug command: SAVE "{role.lower()}-records.hex" 0x{address:08x}, 0x{address+image_size-1:08x}')
        return
    if not all((args.p1, args.p2, args.out)):
        parser.error("--p1, --p2 and --out are required for archive")
    args.out.mkdir(parents=True, exist_ok=False)
    inputs = {}
    for name, path in (("p1-original.dump", args.p1), ("p2-original.dump", args.p2)):
        shutil.copyfile(path, args.out / name)
        inputs[name] = sha256((args.out / name).read_bytes()).hexdigest()
    manifest = dict(schema=1, files_sha256=inputs,
                    firmware_note="Build files are archived candidates. Operator must verify they match the flashed images.")
    summary = dict(passed=False)
    try:
        originals = [(args.out / f"p{role}-original.dump").read_bytes() for role in (1, 2)]
        kat_path = select_kat(originals[0])
        if select_kat(originals[1]) != kat_path:
            raise ValueError("P1/P2 use different arithmetic profiles")
        kat_raw = kat_path.read_bytes()
        (args.out / "cart_pole_25ms_kat.json").write_bytes(kat_raw)
        inputs["cart_pole_25ms_kat.json"] = sha256(kat_raw).hexdigest()
        suffixes = ("axf", "hex", "map") if args.keil_build else ("axf", "hex", "map", "bin")
        for role, original in zip(("P1", "P2"), originals):
            image_name = role
            if args.keil_build and decode_dump(original)[:8] in (b"P2REC004", b"P2REC005"):
                image_name += "_IP570" if kat_path.name.startswith("ip570_") else "4096"
            for suffix in suffixes:
                name = f"{image_name}.{suffix}"
                source = ROOT / role / (map_dir if suffix == "map" else build_dir) / name
                if source.exists():
                    shutil.copyfile(source, args.out / name)
                    inputs[name] = sha256((args.out / name).read_bytes()).hexdigest()
        for role, original in enumerate(originals, 1):
            raw = decode_dump(original)
            name = f"p{role}-records.bin"
            (args.out / name).write_bytes(raw)
            inputs[name] = sha256(raw).hexdigest()
        kat = json.loads(kat_raw)
        first, second = [parse((args.out / f"p{role}-records.bin").read_bytes(), role, kat, kat_raw)
                         for role in (1, 2)]
        rows, passed = compare(first, second, kat)
        manifest["run_id"] = first["run_id"]
        with (args.out / "comparison.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=["step", "field", "expected", "actual", "match"])
            writer.writeheader()
            writer.writerows(rows)
        summary.update(passed=passed, compared_fields=len(rows),
                       boards=[{k: v for k, v in p.items() if k != "rows"} for p in (first, second)])
    except ValueError as error:
        summary["error"] = str(error)
    (args.out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    (args.out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    if not summary["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
