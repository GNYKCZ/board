"""Contract tests for P2 material preload and credits."""
from binascii import crc_hqx
import json
from pathlib import Path
import unittest

from export_wire_kat import generate
from p2_preload_reference import (
    CAPACITY, EMPTY, FILLING, FRAGMENT, FULL, MAX_STEP, MEASUREMENT,
    MODULUS, P2MaterialReceiver, ProtocolError, QUERY, SPENT, STATUS,
    STATUS_BODY, VALID, decode_status, fragments, frame, profile_binding,
)


def kat():
    old = next(row for row in generate() if row["tag"] == 1 and row["recipient"] == 2)
    raw = bytes.fromhex(old["raw"])
    binding = profile_binding(bytes.fromhex(old["binding"]))
    step, query = old["step"], 0x0102030405060708
    receiver = P2MaterialReceiver(binding, step)
    query_frame = frame(binding, QUERY, query)
    empty = receiver.receive(query_frame)
    material = fragments(binding, step, raw[41:])
    receiver.receive(material[-1])
    partial = receiver.receive(query_frame)
    for chunk in material[:-1]:
        receiver.receive(chunk)
    ready = receiver.receive(query_frame)
    measurement = frame(binding, MEASUREMENT, step, raw[9:41])
    claimed = receiver.receive(measurement)
    spent = receiver.receive(query_frame)
    receiver.advance(step)
    return dict(profile_binding=binding.hex(), step=step, query_id=query, old_frame=raw.hex(),
                fragments=[x.hex() for x in material], query=query_frame.hex(),
                measurement=measurement.hex(), empty=empty.hex(), partial=partial.hex(),
                ready=ready.hex(), spent=spent.hex(), next=receiver.receive(query_frame).hex(),
                measurement_residues=list(claimed[0]), correction_residues=list(claimed[1]))


class PreloadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.expected = json.loads(Path(__file__).with_name("p2_preload_kat.json").read_text())
        cls.binding = bytes.fromhex(cls.expected["profile_binding"])
        cls.step = cls.expected["step"]
        cls.raw = bytes.fromhex(cls.expected["old_frame"])

    def setUp(self):
        self.rx = P2MaterialReceiver(self.binding, self.step)
        self.parts = fragments(self.binding, self.step, self.raw[41:])
        self.measure = frame(self.binding, MEASUREMENT, self.step, self.raw[9:41])

    def status(self):
        return decode_status(self.binding, self.rx.receive(frame(self.binding, QUERY, 7)), 7)

    def test_public_byte_vectors_and_legacy_equivalence(self):
        self.assertEqual(kat(), self.expected)
        self.assertEqual(crc_hqx(b"123456789", 0xFFFF), 0x29B1)
        self.assertEqual([len(x) for x in self.parts], [64]*5 + [56])
        for part in self.parts:
            self.rx.receive(part)
        values, material = self.rx.receive(self.measure)
        self.assertEqual(values + material, tuple(
            int.from_bytes(self.raw[i:i+16], "big") for i in range(9, len(self.raw), 16)))
        with self.assertRaises(ProtocolError):
            self.rx.receive(self.raw)

    def test_out_of_order_partial_and_single_claim(self):
        self.rx.receive(self.parts[5])
        self.assertEqual(self.status()[1:], (3, [FILLING, EMPTY, EMPTY, EMPTY], [32, 0, 0, 0]))
        with self.assertRaises(ProtocolError):
            self.rx.receive(self.measure)
        with self.assertRaises(ProtocolError):
            self.rx.receive(self.parts[5])
        with self.assertRaises(ProtocolError):
            self.rx.advance(self.step)
        for i in [2, 0, 4, 1, 3]:
            self.rx.receive(self.parts[i])
        self.assertEqual(self.status()[1:], (3, [VALID, EMPTY, EMPTY, EMPTY], [FULL, 0, 0, 0]))
        self.rx.receive(self.measure)
        self.assertEqual(self.status()[1:], (3, [SPENT, EMPTY, EMPTY, EMPTY], [0, 0, 0, 0]))
        with self.assertRaises(ProtocolError):
            self.rx.receive(self.measure)
        self.rx.advance(self.step)
        self.assertEqual(self.status()[:2], (self.step + 1, CAPACITY))
        with self.assertRaises(ProtocolError):
            self.rx.receive(self.parts[0])

    def test_crc_length_direction_and_binding(self):
        for i in range(len(self.parts[0])):
            damaged = bytearray(self.parts[0])
            damaged[i] ^= 1
            with self.assertRaises(ProtocolError):
                self.rx.receive(damaged)
        for raw in [self.parts[0][:-1], self.parts[0]+b"x",
                    frame(self.binding, FRAGMENT, self.step, b"\x06"),
                    frame(self.binding, FRAGMENT, self.step, b"\x00"),
                    frame(profile_binding(bytes(32)), QUERY, 7),
                    frame(self.binding, STATUS, 7),
                    frame(self.binding, QUERY, 7, b"\x00"),
                    frame(self.binding, MEASUREMENT, self.step, self.raw[9:40])]:
            with self.assertRaises(ProtocolError):
                self.rx.receive(raw)
        self.assertEqual(self.status()[1], 4)

    def test_window_wrap_refill_and_future_measurement(self):
        for step in range(self.step, self.step + 4):
            for part in fragments(self.binding, step, self.raw[41:]):
                self.rx.receive(part)
        self.assertEqual(self.status()[1], 0)
        future = fragments(self.binding, self.step + 4, self.raw[41:])[0]
        with self.assertRaises(ProtocolError):
            self.rx.receive(future)
        with self.assertRaises(ProtocolError):
            self.rx.receive(frame(self.binding, MEASUREMENT, self.step+1, self.raw[9:41]))
        self.rx.receive(self.measure)
        self.rx.advance(self.step)
        self.rx.receive(future)
        self.assertEqual(self.status()[1:], (0, [VALID]*3 + [FILLING], [FULL]*3 + [1]))

    def test_invalid_complete_residue_closes_session(self):
        data = MODULUS.to_bytes(16, "big") + self.raw[57:]
        bad_first = frame(self.binding, FRAGMENT, self.step, b"\0" + data[:36])
        self.rx.receive(bad_first)
        for part in self.parts[1:-1]:
            self.rx.receive(part)
        with self.assertRaisesRegex(ProtocolError, "noncanonical"):
            self.rx.receive(self.parts[-1])
        self.assertFalse(self.rx.active)
        self.assertTrue(all(not any(slot.data) for slot in self.rx.slots))
        with self.assertRaises(ProtocolError):
            self.rx.receive(self.parts[0])

    def test_status_correlation_and_step_boundary(self):
        query = frame(self.binding, QUERY, 2)
        status = self.rx.receive(query)
        with self.assertRaises(ProtocolError):
            decode_status(self.binding, status, 3)
        for invalid in [(4, 0, [1, 0, 0, 0]), (3, 1, [FULL, 0, 0, 0]), (3, 0, [0]*4)]:
            credit, packed, maps = invalid
            bad = frame(self.binding, STATUS, 2, STATUS_BODY.pack(self.step, credit, packed, *maps))
            with self.assertRaises(ProtocolError):
                decode_status(self.binding, bad, 2)
        end = P2MaterialReceiver(self.binding, MAX_STEP-1)
        self.assertEqual(decode_status(self.binding, end.receive(query), 2)[1:3], (1, [EMPTY]+[SPENT]*3))
        for part in fragments(self.binding, MAX_STEP-1, self.raw[41:]):
            end.receive(part)
        end.receive(frame(self.binding, MEASUREMENT, MAX_STEP-1, self.raw[9:41]))
        end.advance(MAX_STEP-1)
        self.assertEqual(decode_status(self.binding, end.receive(query), 2)[1:3], (0, [SPENT]*4))


if __name__ == "__main__":
    unittest.main()
