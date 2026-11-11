"""Run firmware owners at configured wire rates with a swept foreground poll interval.

The C owners see DMA/IRQ completions at modeled wire boundaries. Their CPU
execution, interrupt arbitration and peripheral registers are not emulated here.
"""
import argparse
import ctypes as c
import json
import os
from pathlib import Path
import shutil
import struct
import tempfile
import zlib


def check(h, poll_us, start_poll_us, uart_baud, rounds, path, peer_spi_hz=2_250_000, refill_stall=None):
    def fresh(name):
        image = Path(path) / f"{name}.dll"
        shutil.copyfile(h.OUT / image.name, image)
        return c.CDLL(str(image))

    g, p1, p2 = (fresh(name) for name in ("gateway", "p1", "p2"))
    h.three.configure_abi(g, (p1, p2))
    g.host_m_cs_begin.argtypes = [c.c_void_p]
    g.host_m_cs_end.argtypes = [c.c_char_p]
    g.Gateway_Init()
    p1.host_init()
    p2.host_init()
    gw = (c.c_uint32 * 10).in_dll(g, "g_gateway_records")
    motor = (c.c_uint32 * 5).in_dll(g, "g_motor_test")
    peer_diag = [(c.c_uint32 * 13).in_dll(p, "g_peer_service") for p in (p1, p2)]
    events = {}
    now = next_poll = next_sample = next_hello = m_gap = 0
    peer_gap = offered = pre_seq = sample = row = 0
    key = armed = started = False
    initial_sent = initial_accepted = command_at = pwm_at = 0
    phase = "preview"
    max_command = max_ack = max_ack_to_ready = 0
    applied_ack_at = None
    min_ready = 20_000
    awaiting_ready = False
    left_ready = False
    error = None
    first_prefix_cache_hits = None
    stalled_first_fragment = corrected_after_stall = False
    refill_sample = refill_release = 0
    uart_started_during_refill = permit_after_refill = False

    def wire_time(size, bits=8, rate=2_250_000):
        return (size * bits * 1_000_000 + rate - 1) // rate

    def spi_m(kind, session, seq, payload):
        frame = bytearray(64)
        struct.pack_into("<2sBBIQQII", frame, 0, b"MG", 2, kind, 64, session, seq, h.PROFILE, 2)
        frame[32:32 + len(payload)] = payload
        struct.pack_into("<I", frame, 60, zlib.crc32(frame[:60]))
        reply = c.create_string_buffer(64)
        g.host_m_cs_begin(reply)
        events["m"] = (now + wire_time(64), (bytes(frame), reply.raw, kind))

    while now < rounds * 20_000 + 10_000_000:
        for lane, (due, data) in list(events.items()):
            if due != now:
                continue
            del events[lane]
            if lane == "peer":
                a, b = data
                p1.host_peer_deliver(b, len(b))
                p2.host_peer_deliver(a, len(a))
                peer_gap = now + 4
            elif lane == "spi2":
                tx, rx, reading = data
                g.host_spi_complete(rx, len(tx))
                if reading:
                    p2.host_spi_tx_done(len(tx))
                else:
                    p2.host_spi_deliver(tx, len(tx))
            elif lane == "m":
                tx, rx, kind = data
                g.host_m_cs_end(tx)
                m_gap = now + 100
                if phase == "preview":
                    if rx[3] in (7, 9) and int.from_bytes(rx[32:40], "little") == 1:
                        offered = int.from_bytes(rx[8:16], "little")
                        armed = rx[3] == 9
                    elif rx[3] == 2:
                        received = int.from_bytes(rx[40:44], "little")
                        if received != pre_seq or now >= next_sample:
                            error = f"START stale: G sequence {received}, M sequence {pre_seq}"
                            break
                        started = True
                        initial_accepted = now
                        first_prefix_cache_hits = [p[12] for p in peer_diag]
                        assert first_prefix_cache_hits == [1, 1], first_prefix_cache_hits
                        phase = "sample"
                elif kind == 4:
                    if rx[3] != 5 or zlib.crc32(rx[:60]) != int.from_bytes(rx[60:], "little"):
                        error = "invalid MR_RESULT"
                        break
                    u = int.from_bytes(rx[32:40], "little", signed=True)
                    assert u == h.sent_expected[row], (row, u, h.sent_expected[row])
                    command_at = now
                    max_command = max(max_command, now - sample)
                    pwm_at = sample + 10_050
                    phase = "pwm"
                elif kind == 8:
                    if now - sample >= 12_000:
                        error = "12 ms applied-ack deadline"
                        break
                    max_ack = max(max_ack, now - sample)
                    applied_ack_at = now
                    row += 1
                    phase = "finished" if row == rounds else "sample"
            else:
                sender, recipient, tx = data
                assert recipient.host_uart_rx_length() == len(tx), (now, lane, len(tx))
                recipient.host_uart_deliver(tx, len(tx))
                sender.host_uart_tx_done()
        if error:
            break
        if now == next_poll:
            for device in (g, p1, p2):
                device.host_poll(now // 1000)
            next_poll += poll_us if started else start_poll_us
        if gw[0] == 4 or any(p[2] for p in peer_diag):
            error = f"board fault: G={gw[1]}, P1={peer_diag[0][2]}, P2={peer_diag[1][2]}"
            break
        if awaiting_ready:
            if g.Gateway_State() != 3:
                left_ready = True
            elif left_ready:
                assert applied_ack_at is not None
                max_ack_to_ready = max(max_ack_to_ready, now - applied_ack_at)
                min_ready = min(min_ready, next_sample - now)
                awaiting_ready = False
        if row == rounds and (motor[4] if rounds == h.STEPS else motor[3] == rounds):
            break
        if "peer" not in events and now >= peer_gap and (n := p1.host_peer_length()) and p2.host_peer_length():
            assert p2.host_peer_length() == n
            data = tuple(c.string_at(p.host_peer_data(), n) for p in (p1, p2))
            events["peer"] = (now + wire_time(n, rate=peer_spi_hz), data)
        if "spi2" not in events and (n := g.host_spi_length()) and p2.host_spi_ready():
            tx = c.string_at(g.host_spi_tx_data(), n)
            reading = bool(p2.host_spi_transmitting())
            if tx[0] == 0xba:
                assert not reading and n == 115
                corrected_after_stall |= stalled_first_fragment
            rx_len = n if reading else min(n, h.three.BOOT_BYTES)
            rx = c.string_at(p2.host_spi_tx_data(), rx_len) + bytes(n - rx_len)
            due = now + 2 + wire_time(n)
            if refill_stall and started and not stalled_first_fragment and tx[0] == 0x30:
                # Keep a first fragment active over the PWM ACK. The correction
                # must win the next SPI2 slot before another refill is started.
                due = max(due, sample + 11_200)
                stalled_first_fragment = True
            elif corrected_after_stall and not refill_release:
                if ((refill_stall == "fragment" and tx[0] == 0x31) or
                        (refill_stall in ("credit", "bad-credit") and reading and rx[0] == 0x35)):
                    refill_sample, refill_release = next_sample, next_sample + 850
                    due = max(due, refill_release)
                    if refill_stall == "bad-credit":
                        rx = rx[:-1] + bytes([rx[-1] ^ 1])
            if refill_release and sample == refill_sample and tx[0] == 0x36:
                assert now >= refill_release
                permit_after_refill = True
            events["spi2"] = (due, (tx, rx, reading))
        for lane, sender, recipient in (("p1->g", p1, g), ("g->p1", g, p1)):
            if lane not in events and (n := sender.host_uart_tx_length()):
                assert recipient.host_uart_rx_length() == n, (now, lane, n)
                tx = c.string_at(sender.host_uart_tx_data(), n)
                assert tx[0] not in (0xb8, 0xba), "correction request on the state3 UART"
                if refill_release and sample == refill_sample and tx[0] == 1:
                    uart_started_during_refill |= now < refill_release
                if tx[0] == 0xb9:
                    assert lane == "p1->g" and n == 19, (lane, tx[0], n)
                events[lane] = (now + wire_time(n, 10, uart_baud), (sender, recipient, tx))
        if phase == "preview" and now >= next_sample:
            pre_seq += 1
            next_sample += 20_000
            if offered and "m" not in events and now >= m_gap:
                key = key or (armed and g.MotorTest_KeyReady() and pre_seq >= 2)
                if key and not initial_sent:
                    initial_sent = now
                    next_hello = now
                spi_m(10, offered, pre_seq, struct.pack("<4iIII", 14, -28, 0, 0, 0, int(key), 0))
        if "m" not in events and now >= m_gap:
            if phase == "preview" and now >= next_hello:
                spi_m(1, 0, 0, struct.pack("<QIIQI", 1, 0, 0, offered, 2 if armed else 0))
                next_hello = now + (1000 if key else 100_000)
            elif phase == "sample" and now >= next_sample:
                if g.Gateway_State() != 3:
                    error = "next G READY missed"
                    break
                sample = next_sample
                next_sample += 20_000
                awaiting_ready, left_ready = True, False
                phase = "adc"
            elif phase == "adc" and now >= sample + 30:
                spi_m(3, offered, row, struct.pack("<iiI", *h.measurement(row), sample & 0xffff))
                phase = "result"
            elif phase == "result":
                if now - sample + wire_time(64) >= 9000:
                    error = "9 ms command deadline"
                    break
                if g.host_m_ready():
                    spi_m(4, offered, row, b"")
            elif phase == "pwm" and now >= pwm_at:
                supply = h.drive_supply(row)
                pwm = h.pwm_expected[row]
                spi_m(8, offered, row, struct.pack("<qIiII", u, pwm_at & 0xffff,
                                                   pwm, supply, command_at & 0xffff))
        wake = [next_poll, *(due for due, _ in events.values())]
        if phase in ("preview", "sample") and next_sample > now:
            wake.append(next_sample)
        now = min(wake)
    terminal_ok = bool(motor[4]) if rounds == h.STEPS else None
    if error is None and rounds == h.STEPS and terminal_ok:
        packets = [bytes(p.host_export_byte(ord("D") if i == 0 else 0) for i in range(4431))
                   for p in (p1, p2)]
        assert g.Records_ExportStart() == 0
        byte = c.c_uint8()
        gateway_packet = bytearray()
        while g.Records_ExportNext(c.byref(byte)):
            gateway_packet.append(byte.value)
        summary, _, _ = h.verify_run.verify_packets(gateway_packet, *packets, h.session_profile,
                                                    (h.BOARD / "tests" / h.KAT_NAME).read_bytes())
        assert summary["passed"], summary
    finished = row == rounds and (rounds < h.STEPS or terminal_ok)
    if refill_stall:
        assert refill_release and uart_started_during_refill, (refill_stall, error, row, now)
        if refill_stall == "bad-credit":
            assert gw[0] == 4 and gw[1] == 105 and not permit_after_refill, (error, row, now)
        else:
            assert finished and error is None and permit_after_refill, (refill_stall, error, row, now)
    return dict(poll_us=poll_us, start_poll_us=start_poll_us, uart_baud=uart_baud,
        peer_spi_hz=peer_spi_hz,
        completed=row, target=rounds, error=error or (
        None if finished else f"simulation timed out in {phase}"), startup_us=(
        initial_accepted - initial_sent if started else None), max_command_us=max_command,
        max_ack_us=max_ack, max_ack_to_ready_us=max_ack_to_ready, min_ready_margin_us=min_ready if row > 1 else None,
        failed_phase=phase if error else None, time_us=now,
        g_applied=motor[3], terminal_pass=terminal_ok,
        first_prefix_cache_hits=first_prefix_cache_hits,
        fault_us_from_preview=now - initial_sent if error and not started and initial_sent else None)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--rounds", type=int, default=256)
    cli.add_argument("--poll-us", type=int, nargs="+", default=[20, 50, 100, 150, 200, 300])
    cli.add_argument("--start-poll-us", type=int, help="override the poll interval before START")
    cli.add_argument("--uart-baud", type=int, choices=(250_000, 500_000), default=500_000)
    cli.add_argument("--peer-spi-hz", type=int, choices=(2_250_000, 4_500_000), default=2_250_000)
    cli.add_argument("--refill-boundary-test", action="store_true")
    args = cli.parse_args()
    if not 1 <= args.rounds <= 4096 or any(interval <= 0 for interval in args.poll_us) or (
        args.start_poll_us is not None and args.start_poll_us <= 0
    ):
        cli.error("rounds must be 1–4096 and poll intervals must be positive")
    os.environ.update(BOARD_MOTOR_IP570_DRIVE="1", BOARD_MOTOR_IP570_STATE3="1")
    import check_motor_three as h

    results = []
    for interval in args.poll_us:
        with tempfile.TemporaryDirectory(dir=h.OUT, ignore_cleanup_errors=True) as folder:
            result = check(h, interval, args.start_poll_us or interval, args.uart_baud,
                           args.rounds, folder, args.peer_spi_hz)
        results.append(result)
        print(json.dumps(result), flush=True)
    if args.refill_boundary_test:
        for scenario in ("fragment", "credit", "bad-credit"):
            with tempfile.TemporaryDirectory(dir=h.OUT, ignore_cleanup_errors=True) as folder:
                result = check(h, 175, 175, 500_000, 32, folder, refill_stall=scenario)
            print(f"PASS: refill {scenario} across sample boundary: {json.dumps(result)}", flush=True)
    peer_suffix = "" if args.peer_spi_hz == 2_250_000 else f"-peer-{args.peer_spi_hz}"
    name = f"timed-transport-{args.uart_baud}{peer_suffix}.json"
    (h.OUT / name).write_text(json.dumps(results, indent=2) + "\n")
