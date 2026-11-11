# Last modified: 2026-11-07 22:01:13 UTC+8.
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


def drive_pwm(request_q32, supply_mv, *, limit_q32=23 << 31):
    duty = min(6900, min(abs(request_q32), limit_q32) * 7200000 // (supply_mv << 32))
    return -duty if request_q32 < 0 else duty


def drive_applied_q32(pwm, supply_mv):
    magnitude = (abs(pwm) * supply_mv << 32) // 7200000
    return -magnitude if pwm < 0 else magnitude


def round_signed(value, shift):
    magnitude = (abs(value) + (1 << (shift - 1))) >> shift
    return -magnitude if value < 0 else magnitude


def drive_correction(request_q32, pwm, supply_mv, *, gain_q30=None, pending_r=None):
    applied_q32 = drive_applied_q32(pwm, supply_mv)
    delta_q16 = round_signed(applied_q32 - request_q32, 16)
    if gain_q30 is None:
        gain_q30 = (753377, 61813325, -2117755, -174000070)
    correction = [round_signed(b * delta_q16, 30) for b in gain_q30]
    if pending_r is not None and gain_q30[2] != 0:
        correction[2] = round_signed(applied_q32, 16) - pending_r
    return correction


def parse_packet(raw, session, *, transport_period_us=None):
    if len(raw) < 15 or raw[:8] != b"GDUMP001" or raw[8] != 3:
        raise ValueError("G export magic/role/packet length mismatch")
    payload_length = int.from_bytes(raw[9:13], "big")
    if payload_length not in (PAYLOAD_BYTES, PAYLOAD_BYTES + 64, 320 + 88 * COUNT) or len(raw) != payload_length + 15:
        raise ValueError("G payload length mismatch")
    payload = raw[13:-2]
    if crc_hqx(payload, 0xffff) != int.from_bytes(raw[-2:], "big"):
        raise ValueError("G export CRC mismatch")
    schemas = {b"GREC0001":(1,256), b"GREC0002":(2,256), b"GREC0003":(3,320),
               b"GREC0004":(4,320), b"GREC0005":(5,320), b"GREC0006":(6,320),
               b"GREC0007":(7,320)}
    magic = bytes(payload[:8])
    if magic not in schemas:
        raise ValueError("G record schema mismatch")
    schema, header_size = schemas[magic]
    row_size = 88 if schema >= 4 else ROW
    header = payload[:header_size]
    ring = schema >= 2
    if payload_length != header_size + row_size * COUNT or header[8:11] != bytes((0,schema,3)):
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
    run_steps = session["steps"]
    live = session.get("input_source") == "live"
    period_us = session["period_us"] if transport_period_us is None else transport_period_us
    if u32(40) != (run_steps if ring else COUNT) or u32(44) != period_us or u32(216) != 1 or any(header[252:254] if ring else header[240:254]):
        raise ValueError("G reserved fields or transport version mismatch")
    total = count + u32(220) if ring else count
    if ring and (total > run_steps or count != min(total,COUNT)):
        raise ValueError("G ring progress mismatch")
    rows = []
    q = int(session["modulus"])
    for index in range(count):
        slot = (total % COUNT + index) % COUNT if ring and count == COUNT else index
        data = payload[header_size + slot * row_size:header_size + (slot + 1) * row_size]
        if crc_hqx(data[:-2], 0xffff) != int.from_bytes(data[-2:], "big"):
            raise ValueError(f"G row {index} CRC mismatch")
        step, y0, y1, output = struct.unpack_from(">Qiiq", data)
        words = struct.unpack_from(">11I", data, 24)
        sample, p1, p2, ready, applied, prepared, flags, stock, generated, credit, budget = words
        error = int.from_bytes(data[68:72], "big")
        reference_index = total - count + index
        if step != session["first_step"] + reference_index or (not live and [y0, y1] != session["measurements_q16"][reference_index]):
            raise ValueError(f"G row {index} measurement/step mismatch")
        actuator = {}
        command = output
        if schema >= 5:
            trim_q14 = struct.unpack_from(">h", data, 76)[0]
            if abs(trim_q14) > (22118 if schema == 6 else 24576) or (trim_q14 and not flags & 4):
                raise ValueError(f"G row {index} drive trim mismatch")
            command += trim_q14 << 18
            if schema == 6:
                if trim_q14 and (output*trim_q14 <= 0 or abs(command) > (26214 << 18)):
                    raise ValueError(f"G row {index} low-speed compensation exceeds its bounds")
                actuator.update(sent_q32=output, pwm_command_q32=command, low_speed_trim_q14=trim_q14)
            elif schema == 7:
                # Dead-zone supplement: same sign as the request, bounded by 1.5 V.
                if trim_q14 and (output*trim_q14 < 0 or abs(command) > (128 << 32)):
                    raise ValueError(f"G row {index} dead-zone trim exceeds its bounds")
                actuator.update(sent_q32=command, pwm_command_q32=command,
                                dead_zone_trim_q14=trim_q14)
            else:
                actuator.update(sent_q32=command, integral_trim_q14=trim_q14)
        actuator_present = schema >= 5 or (data[76] == 1 and data[77] == 0)
        if actuator_present and "drive_warmup_steps" in session and flags & 8:
            pwm, supply = struct.unpack_from(">hH", data, 72)
            if not 7000 <= supply <= 14000 or abs(command) > (128 << 32):
                raise ValueError(f"G row {index} actuator data mismatch")
            limit = session.get("drive_voltage_limit_q32", 23 << 31)
            ff = (session.get("actuator_ff_limit_mv", 0) << 32) // 1000
            lower = drive_pwm(command - ff, supply, limit_q32=limit)
            upper = drive_pwm(command + ff, supply, limit_q32=limit)
            if not lower <= pwm <= upper:
                raise ValueError(f"G row {index} actuator data mismatch")
            actuator.update(applied_pwm=pwm, supply_mv=supply, applied_q32=drive_applied_q32(pwm, supply))
        elif any(data[72:76 if schema >= 5 else 78]):
            raise ValueError(f"G row {index} actuator marker/reserved bytes mismatch")
        if flags & ~31:
            raise ValueError(f"G row {index} flags/reserved bytes mismatch")
        expected = None if live else int(session["expected_rounds"][reference_index]["output_be_hex"], 16)
        if expected is not None and expected > q // 2:
            expected -= q
        elapsed = lambda end: (end - sample) & 0xffffffff
        match = None if live else bool(flags & 4) and output == expected
        timing = (flags & 15) == 15 and 0 < budget < 0x80000000 and all(
            elapsed(end) < budget for end in (p1, p2, ready, applied)) and elapsed(applied) >= elapsed(ready)
        timing = timing and elapsed(ready) >= max(elapsed(p1), elapsed(p2))
        if schema >= 4:
            m_sample, m_result, m_boundary, result_ready = struct.unpack_from(">4H", data, 78)
            if flags & 4:
                actuator["result_ready_ms"] = (sample + result_ready) & 0xffffffff
                timing &= elapsed(ready) <= result_ready <= elapsed(applied)
            if flags & 8:
                command_us = (m_result - m_sample) & 65535
                pwm_us = (m_boundary - m_sample) & 65535
                actuator.update(m_sample_tick=m_sample, m_result_tick=m_result, m_pwm_tick=m_boundary,
                                m_sample_to_command_us=command_us, m_sample_to_pwm_us=pwm_us)
                timing &= command_us < 9000 and 10000 <= pwm_us <= 10150
            if flags & 16:
                timing &= elapsed(applied) <= elapsed(prepared) < 20
                actuator["g_ready_margin_ms"] = 20 - elapsed(prepared)
            elif reference_index + 1 < run_steps:
                timing = False
        rows.append(dict(step=step, y0_q16=y0, y1_q16=y1, output_q32=output, expected_q32=expected,
                         match=match, sample_ms=sample, p1_ms=p1, p2_ms=p2, output_ms=ready,
                         applied_ms=applied, prepared_ms=prepared, flags=flags, stock=stock,
                         generated=generated, credit_queries=credit, budget_ms=budget, error=error,
                         sample_to_output_ms=elapsed(ready), within_functional_budget=timing, **actuator))
    summary = dict(status=header[11], count=count, first_error=u32(16), business_error=u32(20),
                   phase=u32(24), applied=u32(28), generated=u32(144), fragments=u32(148),
                   credit_queries=u32(152), minimum_stock=u32(156), fault_ms=u32(160),
                   fault_phase=u32(164), pending_mask=u32(168), event_port=u32(172),
                   event_kind=u32(176), event_token=u32(180), io_fault_port=u32(184),
                   io_fault_error=u32(188), io_fault_transferred=u32(192), io_fault_ms=u32(196),
                   exception_vector=u32(200), assert_line=u32(204), missed_periods=u32(208),
                   random_consumed=u32(212), overflow=u32(220), manifest=session["manifest_sha256"])
    summary.update(io_status=u32(224), io_dma_flags=u32(228), io_rx_remaining=u32(232), io_tx_remaining=u32(236))
    summary.update(total_records=total, run_steps=run_steps, overwritten_rows=u32(220) if ring else 0,
                   all_run_max_sample_to_output_ms=u32(240) if ring else None,
                   all_run_max_sample_to_prepared_ms=u32(244) if ring else None,
                   all_run_max_latency_step=session["first_step"]+u32(248) if ring else None)
    metric_names = ("irq_to_poll_max_cycles", "dealer_group_cpu_max_cycles", "refill_start_max_cycles",
                    "spi2_transaction_max_cycles", "p1_during_refill_count", "p1_to_publish_max_cycles",
                    "credit_round_trip_max_cycles", "compute_slice_max_cycles")
    metrics = {name:u32(254+4*index) for index,name in enumerate(metric_names)} if schema >= 3 else {}
    peak_rounds = {name:u32(286+4*index) for index,name in enumerate(metric_names)
                   if name.endswith("_cycles")} if schema >= 3 else {}
    summary.update(record_schema=schema, preparation_metrics=metrics, preparation_peak_control_rounds=peak_rounds,
                   preparation_metrics_us={name.replace("_cycles","_us"):value/72
                       for name,value in metrics.items() if name.endswith("_cycles")})
    summary["passed"] = (header[11] == 3 and count == COUNT and
        summary["first_error"] == summary["business_error"] == 0 and (ring or summary["overflow"] == 0) and
        total == run_steps and summary["applied"] == summary["generated"] == run_steps and summary["fragments"] == 4 * run_steps and
        summary["random_consumed"] == 64 * run_steps and
        all((live or row["match"]) and
            row["within_functional_budget"] and row["error"] == 0 for row in rows))
    if schema >= 4:
        summary["passed"] &= summary["all_run_max_sample_to_prepared_ms"] < 20
    summary["compared_outputs"] = sum(row["match"] is True for row in rows)
    if live:
        summary['retained_outputs_above_nominal_limit'] = sum(
            abs(row['output_q32']) > session['output_limit_q32'] for row in rows if row['flags'] & 4)
        summary['limit_scope'] = 'Runtime limit is not encoded in this schema; supports earlier unlimited shadow captures.'
    summary["max_sample_to_output_ms"] = max((row["sample_to_output_ms"] for row in rows), default=0)
    summary["period_25ms_accepted"] = False
    summary["fixed_phase_25ms_observed"] = bool(period_us == 25000 and ring and summary["passed"] and summary["missed_periods"] == 0 and
        summary["all_run_max_sample_to_output_ms"] < 25 and summary["all_run_max_sample_to_prepared_ms"] <= 25)
    summary["verification_scope"] = "Tail window archived; full-run counters retained" if ring else "Complete 24-step archive"
    summary["note"] = ("Live input and virtual application; PASS includes onboard actual-input recurrence checks."
                       if live else "G functional replay. Independently archive P1/P2 state records; verify images match the boards.")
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
    profile = json.loads(args.session.read_text())
    firmware_name = "GM_IP570" if profile.get("output_unit") == "V" else "G4096" if profile["steps"] == 4096 else "G"
    for folder, suffix in (("Build", "hex"), ("Build", "axf"), ("Listings", "map")):
        path = BOARD / "Gateway" / folder / f"{firmware_name}.{suffix}"
        if path.is_file():
            shutil.copyfile(path, args.out / path.name)
    summary = dict(passed=False)
    try:
        payload, rows, summary = parse_packet(args.packet.read_bytes(), json.loads(args.session.read_text()))
        (args.out / "g-records.bin").write_bytes(payload)
        if rows:
            with (args.out / "comparison.csv").open("w", newline="", encoding="utf-8") as stream:
                writer = csv.DictWriter(stream, fieldnames=dict.fromkeys(key for row in rows for key in row))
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
