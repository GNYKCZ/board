"""Frozen compact byte vectors and client-side budget checks."""
import unittest

import p2_compact_reference as wire
from p2_preload_reference import MAX_STEP, MODULUS, ProtocolError
from p2_seeded_reference import seeded_binding


class CompactWireTests(unittest.TestCase):
    def setUp(self):
        self.binding = wire.compact_binding(bytes(range(32)))
        self.step = 0x100000002

    def test_frozen_vectors_and_clock_budget(self):
        b, step = self.binding, self.step
        self.assertEqual(b.hex(), "8080a881273122add34138c486584120fb1f0aeb1cb89d2a96ebecb2d3241b8c")
        self.assertNotEqual(b, seeded_binding(bytes(range(32))))
        permit = wire.frame(b, wire.PERMIT, step)
        query = wire.frame(b, wire.QUERY, 7)
        slots = [(3, 0), (2, 15), (1, 8), (0, 0)]
        status = wire.status_frame(b, 7, step, slots)
        busy, ready = (wire.result_frame(b, step, value) for value in (None, 0))
        correction = b"".join(i.to_bytes(16, "big") for i in range(13))
        parts = wire.fragments(b, step, correction)
        self.assertEqual(permit.hex(), "368080a881273122ad000000010000000260d5")
        self.assertEqual(status.hex(), "358080a881273122ad00000000000000070000000100000002c08f48007c81")
        self.assertEqual(busy.hex(), "378080a881273122ad000000010000000200000000000000000000000000000000423f")
        self.assertEqual(ready.hex(), "388080a881273122ad000000010000000200000000000000000000000000000000fd2c")
        self.assertEqual(parts[3].hex(), "338080a881273122ad0000000100000002000000090000000000000000"
                         "000000000000000a0000000000000000000000000000000b0000000000000000000000000000000c7fb0")
        self.assertEqual(b"".join(wire.decode(b, part, (wire.FRAGMENT + i,))[2] for i, part in enumerate(parts)),
                         correction)
        self.assertEqual([len(part) for part in parts], [71] * 4)
        self.assertEqual(wire.decode_status(b, status, 7), (step, 1, slots))
        self.assertIsNone(wire.decode_result(b, step, busy))
        self.assertEqual(wire.decode_result(b, step, ready), 0)
        self.assertEqual(sum(len(raw) + 1 for raw in [*parts, permit, query, status, ready]), 396)

    def test_invalid_status_result_and_envelope(self):
        b, step = self.binding, self.step
        valid = wire.status_frame(b, 7, MAX_STEP - 1, [(0, 0)] + [(3, 0)] * 3)
        self.assertEqual(wire.decode_status(b, valid, 7)[1], 1)
        for raw in (wire.status_frame(b, 7, step, [(0, 0x10)] + [(0, 0)] * 3),
                    wire.status_frame(b, 7, step, [(2, 0)] + [(0, 0)] * 3),
                    wire.status_frame(b, 7, step, [(0, 0), (3, 0), (0, 0), (0, 0)])):
            with self.assertRaises(ProtocolError):
                wire.decode_status(b, raw, 7)
        with self.assertRaises(ProtocolError):
            wire.decode_status(b, valid, 8)
        ready = wire.result_frame(b, step, 1)
        for raw in (ready + b"\0", ready[:-1], ready[:-1] + bytes([ready[-1] ^ 1]),
                    wire.result_frame(bytes(32), step, 1), wire.result_frame(b, step + 1, 1),
                    wire.frame(b, wire.BUSY, step, b"\1" + bytes(15)),
                    wire.frame(b, wire.COMMITTED, step, MODULUS.to_bytes(16, "big"))):
            with self.assertRaises(ProtocolError):
                wire.decode_result(b, step, raw)

    def test_bounded_result_reads_use_35_bytes(self):
        b, step = self.binding, self.step
        times = iter([0, 1100, 1500, 2600])
        results = iter([wire.result_frame(b, step, None), wire.result_frame(b, step, 0)])
        reads = []

        def read(size):
            reads.append(size)
            return next(results)

        self.assertEqual(wire.poll_result(b, step, 3000, 1200, lambda: next(times), read, lambda: None), 0)
        self.assertEqual(reads, [35, 35])


if __name__ == "__main__":
    unittest.main()
