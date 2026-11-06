"""Exercise the host transport candidate and account for I²C clock bytes."""
from dataclasses import dataclass
import unittest
from unittest.mock import patch

from p2_preload_reference import (
    CAPACITY, EMPTY, MEASUREMENT, MODULUS, P2MaterialReceiver, ProtocolError, QUERY, SPENT, VALID,
    decode_status, fragments, frame, profile_binding,
)
from p2_seeded_reference import (
    PERMIT, RESULT, RESULT_BYTES, SeededReceiver, decode_result, measurement_shares, poll_result,
    seeded_binding,
)

KEY = bytes(range(32))  # public host test key
MINIMAL = bytes(reversed(range(32)))
FIRST = 1 << 32


def correction(step):
    return b"".join((step + i).to_bytes(16, "big") for i in range(13))


def complete_result(rx, step, value=0):
    rx.publish_result(step, value)
    raw = rx.begin_result_read()
    assert rx.finish_result_read(len(raw), stop=True)
    assert decode_result(rx.binding, step, raw) == value
    return raw


@dataclass
class Cost:
    data: int = 0
    transactions: int = 0

    def count(self, raw):
        self.data += len(raw)
        self.transactions += 1

    @property
    def clock_ms(self):
        return (self.data + self.transactions) * 9 / 300


def simulate(low, seeded, steps=120, drop_last_fragment_of=None):
    binding = seeded_binding(MINIMAL) if seeded else profile_binding(MINIMAL)
    rx = SeededReceiver(binding, FIRST, KEY) if seeded else P2MaterialReceiver(binding, FIRST)
    query_id = 0

    def snapshot(cost, base, ready):
        nonlocal query_id
        query = frame(binding, QUERY, query_id)
        cost.count(query)
        status = rx.receive(query)
        cost.count(status)
        observed, credit, states, _ = decode_status(binding, status, query_id)
        query_id += 1
        if observed != base or states != [VALID]*ready + [EMPTY]*(CAPACITY-ready):
            raise ProtocolError("watermark snapshot disagrees with client window")
        return credit

    def send_material(cost, step):
        parts = fragments(binding, step, correction(step))
        for i, part in enumerate(parts):
            cost.count(part)
            if step != drop_last_fragment_of or i != len(parts) - 1:
                rx.receive(part)

    startup = Cost()
    for step in range(FIRST, FIRST + CAPACITY):
        send_material(startup, step)
    snapshot(startup, FIRST, CAPACITY)
    water, reserved = CAPACITY, 0
    warmup = CAPACITY - low
    costs, queries, lowest = [], 0, CAPACITY
    for step in range(FIRST, FIRST + warmup + steps):
        cost = Cost()
        queried = not reserved and water <= low
        try:
            if queried:
                reserved = snapshot(cost, step, water)
            lowest = min(lowest, water)
            local = measurement_shares(KEY, binding, step) if seeded else (step, MODULUS - 1)
            measurement = (0, MODULUS - 2)
            p1 = tuple((y - share) % MODULUS for y, share in zip(measurement, local))
            payload = b"" if seeded else b"".join(x.to_bytes(16, "big") for x in local)
            permit = frame(binding, PERMIT if seeded else MEASUREMENT, step, payload)
            cost.count(permit)
            p2, material = rx.receive(permit)
            assert tuple((a + b) % MODULUS for a, b in zip(p1, p2)) == measurement
            assert material == tuple(step + i for i in range(13))
            if seeded:
                complete_result(rx, step)
            else:
                rx.advance(step)
            water -= 1
            if reserved:
                send_material(cost, step + 1 + water)
                reserved -= 1
                water += 1  # predicted, confirmed by permit or a later snapshot
        except ProtocolError:
            rx.abort()
            raise
        if step >= FIRST + warmup:
            costs.append(cost)
            queries += queried
    return startup, costs, queries, lowest


class SeededTests(unittest.TestCase):
    def test_domain_separation_and_rejection(self):
        binding = seeded_binding(MINIMAL)
        pair = measurement_shares(KEY, binding, FIRST)
        self.assertEqual(binding.hex(), "3b0ebd61410dc2c0029c9212174d358618aff7ac4474d29bd79e82288bc9fec6")
        self.assertEqual(pair, (0x5EED72E24F9A3C6A0086890DA721B087, 0x13BB5810739CA717735B7087207096DA))
        self.assertEqual(frame(binding, PERMIT, FIRST).hex(),
                         "253b0ebd61410dc2c0029c9212174d358600000001000000002844")
        self.assertNotEqual(*pair)
        self.assertNotEqual(pair, measurement_shares(KEY, binding, FIRST + 1))
        self.assertNotEqual(pair, measurement_shares(KEY, seeded_binding(bytes(32)), FIRST))
        self.assertNotEqual(pair, measurement_shares(bytes(32), binding, FIRST))
        invalid = MODULUS.to_bytes(16, "big") + bytes(16)
        with patch("p2_seeded_reference.hmac.digest", side_effect=[invalid, bytes(32), invalid, bytes(32)]) as digest:
            self.assertEqual(measurement_shares(KEY, binding, FIRST), (0, 0))
            self.assertEqual([call.args[1][-2:] for call in digest.call_args_list], [b"\0\0", b"\0\1"] * 2)

    def test_seeded_permit_binding_window_and_one_shot(self):
        binding = seeded_binding(MINIMAL)
        rx = SeededReceiver(binding, FIRST, KEY)
        permit = frame(binding, PERMIT, FIRST)
        self.assertEqual(len(permit), 27)
        with self.assertRaisesRegex(ProtocolError, "unavailable"):
            rx.receive(permit)
        for step in (FIRST, FIRST + 1):
            for part in fragments(binding, step, correction(step)):
                rx.receive(part)
        for raw in (frame(binding, PERMIT, FIRST + 1), frame(binding, PERMIT, FIRST, b"x"),
                    frame(binding, MEASUREMENT, FIRST, bytes(32)),
                    frame(seeded_binding(bytes(32)), PERMIT, FIRST),
                    permit[:-1] + bytes([permit[-1] ^ 1])):
            with self.assertRaises(ProtocolError):
                rx.receive(raw)
        rx.receive(permit)
        with self.assertRaises(ProtocolError):
            rx.receive(permit)
        complete_result(rx, FIRST)
        with self.assertRaises(ProtocolError):
            rx.receive(permit)

    def test_rejection_exhaustion_closes_session(self):
        binding = seeded_binding(MINIMAL)
        rx = SeededReceiver(binding, FIRST, KEY)
        for part in fragments(binding, FIRST, correction(FIRST)):
            rx.receive(part)
        with patch("p2_seeded_reference.hmac.digest", return_value=b"\xff" * 32):
            with self.assertRaisesRegex(ProtocolError, "exhausted"):
                rx.receive(frame(binding, PERMIT, FIRST))
        self.assertFalse(rx.active)

    def test_credit_watermark_and_bus_budget(self):
        for seeded, low, count, mean, peak in (
            (False, 3, 120, 15.36, 15.36), (True, 3, 120, 14.40, 14.40),
            (True, 2, 60, 13.35, 14.40), (True, 1, 40, 13.00, 14.40),
        ):
            with self.subTest(seeded=seeded, low=low):
                startup, costs, queries, minimum = simulate(low, seeded)
                self.assertAlmostEqual(startup.clock_ms, 47.94)
                self.assertEqual((queries, minimum), (count, low))
                self.assertAlmostEqual(sum(cost.clock_ms for cost in costs) / len(costs), mean)
                self.assertAlmostEqual(max(cost.clock_ms for cost in costs), peak)

    def test_lost_fragment_detected_by_permit_or_credit(self):
        with self.assertRaisesRegex(ProtocolError, "unavailable"):
            simulate(1, True, drop_last_fragment_of=FIRST + 4)
        with self.assertRaisesRegex(ProtocolError, "snapshot disagrees"):
            simulate(2, True, drop_last_fragment_of=FIRST + 4)

    def test_query_and_refill_can_overlap_uart(self):
        binding = seeded_binding(MINIMAL)
        rx = SeededReceiver(binding, FIRST, KEY)
        for step in (FIRST, FIRST + 1):
            for part in fragments(binding, step, correction(step)):
                rx.receive(part)
        rx.receive(frame(binding, PERMIT, FIRST))
        status = rx.receive(frame(binding, QUERY, 0))
        self.assertEqual(decode_status(binding, status, 0)[:3],
                         (FIRST, 2, [SPENT, VALID, EMPTY, EMPTY]))

        complete_result(rx, FIRST)  # P1 UART may still be transmitting.
        for part in fragments(binding, FIRST + 2, correction(FIRST + 2)):
            rx.receive(part)
        rx.receive(frame(binding, PERMIT, FIRST + 1))
        parts = fragments(binding, FIRST + 3, correction(FIRST + 3))
        rx.receive(parts[0])  # existing credit during the next P1 UART input
        complete_result(rx, FIRST + 1)
        for part in parts[1:]:
            rx.receive(part)
        for step in (FIRST + 2, FIRST + 3):
            self.assertEqual(rx.receive(frame(binding, PERMIT, step))[1], tuple(step + i for i in range(13)))
            complete_result(rx, step)

    def claimed_receiver(self):
        binding = seeded_binding(MINIMAL)
        rx = SeededReceiver(binding, FIRST, KEY)
        for part in fragments(binding, FIRST, correction(FIRST)):
            rx.receive(part)
        rx.receive(frame(binding, PERMIT, FIRST))
        return rx

    def test_result_read_snapshot_and_single_advance(self):
        rx = self.claimed_receiver()
        with self.assertRaises(ProtocolError):
            rx.advance(FIRST)
        busy = rx.begin_result_read()
        self.assertEqual(len(busy), RESULT_BYTES)
        rx.publish_result(FIRST, 0)
        self.assertIsNone(decode_result(rx.binding, FIRST, busy))
        self.assertFalse(rx.finish_result_read(len(busy), stop=True))
        self.assertEqual(rx.base, FIRST)
        with self.assertRaisesRegex(ProtocolError, "transmit slot"):
            rx.receive(frame(rx.binding, QUERY, 0))
        with self.assertRaises(ProtocolError):
            rx.publish_result(FIRST, 5)
        ready = rx.begin_result_read()
        self.assertEqual(decode_result(rx.binding, FIRST, ready), 0)
        self.assertTrue(rx.finish_result_read(len(ready), stop=True))
        self.assertEqual(rx.base, FIRST + 1)
        with self.assertRaises(ProtocolError):
            rx.begin_result_read()

    def test_result_faults_and_deadline(self):
        for length, stop in ((RESULT_BYTES - 1, True), (RESULT_BYTES + 1, True), (RESULT_BYTES, False)):
            rx = self.claimed_receiver()
            rx.publish_result(FIRST, MODULUS - 1)
            rx.begin_result_read()
            with self.assertRaisesRegex(ProtocolError, "incomplete"):
                rx.finish_result_read(length, stop=stop)
            self.assertEqual(rx.base, FIRST)
            self.assertFalse(rx.active)
        rx = self.claimed_receiver()
        busy = rx.begin_result_read()
        rx.finish_result_read(len(busy), stop=True)
        good = complete_result(rx, FIRST, MODULUS - 1)
        self.assertEqual(busy.hex(), "263b0ebd61410dc2c0029c9212174d35860000000100000000"
                         "0000000000000000000000000000000000ecbc")
        self.assertEqual(good.hex(), "263b0ebd61410dc2c0029c9212174d35860000000100000000"
                         "018000000227ff71c68000000ec0045036ae49")
        bad = (good[:-1], good + b"x", good[:-1] + bytes([good[-1] ^ 1]),
               frame(rx.binding, RESULT, FIRST + 1, b"\1" + bytes(16)),
               frame(seeded_binding(bytes(32)), RESULT, FIRST, b"\1" + bytes(16)),
               frame(rx.binding, RESULT, FIRST, b"\1" + MODULUS.to_bytes(16, "big")),
               frame(rx.binding, RESULT, FIRST, b"\0" + bytes(15) + b"\1"))
        for raw in bad:
            with self.assertRaises(ProtocolError):
                decode_result(rx.binding, FIRST, raw)

        def poll(times, responses):
            clock = iter(times)
            results = iter(responses)
            return poll_result(rx.binding, FIRST, 5000, 1500, lambda: next(clock),
                               lambda size: next(results), lambda: None)

        self.assertEqual(poll([0, 1400, 2000, 3400], [busy, good]), MODULUS - 1)
        with self.assertRaisesRegex(ProtocolError, "poll limit"):
            poll([0, 1400, 2000, 3400], [busy, busy])
        with self.assertRaisesRegex(ProtocolError, "deadline before"):
            poll([0, 1400, 3600], [busy])
        with self.assertRaisesRegex(ProtocolError, "late result"):
            poll([0, 5001], [good])
        with self.assertRaisesRegex(ProtocolError, "transaction timeout"):
            poll([0, 1501], [good])


if __name__ == "__main__":
    unittest.main()
