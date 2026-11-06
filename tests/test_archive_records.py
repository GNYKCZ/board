"""Verify the evidence path using the actual C runtime's public host-test dumps."""
from binascii import crc_hqx
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from archive_board_records import ROOT, compare, decode_dump, parse


class ArchiveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = ROOT / "tests/Build/records"
        cls.raw = [(cls.folder / f"p{role}-records.bin").read_bytes() for role in (1, 2)]
        cls.kat_raw = (ROOT / "tests/cart_pole_25ms_kat.json").read_bytes()
        cls.kat = json.loads(cls.kat_raw)

    def test_keil_hex_conversion(self):
        def line(address, kind, data):
            body = bytes([len(data)]) + address.to_bytes(2, "big") + bytes([kind]) + data
            return ":" + (body + bytes([-sum(body) & 255])).hex() + "\n"

        text = line(0, 4, b"\x20\x00")
        for offset in range(0, len(self.raw[0]), 16):
            text += line(0x1000 + offset, 0, self.raw[0][offset:offset + 16])
        text += line(0, 1, b"")
        self.assertEqual(decode_dump(text.encode()), self.raw[0])
        with self.assertRaises(ValueError):
            decode_dump(text[:-1].replace(":10", ":11", 1).encode())

    def test_false_pass_and_wrong_run_rejected(self):
        first = parse(self.raw[0], 1, self.kat, self.kat_raw)
        second = parse(self.raw[1], 2, self.kat, self.kat_raw)
        self.assertTrue(compare(first, second, self.kat)[1])
        raw = bytearray(self.raw[1])
        raw[128 + 23] ^= 1  # change a residue while preserving status PASS
        row = raw[128:224]
        raw[222:224] = crc_hqx(row[:-2], 0xFFFF).to_bytes(2, "big")
        second = parse(bytes(raw), 2, self.kat, self.kat_raw)
        self.assertFalse(compare(first, second, self.kat)[1])
        second["run_id"] = "another-run"
        with self.assertRaises(ValueError):
            compare(first, second, self.kat)

    def test_archive_retains_raw_and_reports_failure(self):
        script = ROOT / "tests/archive_board_records.py"
        with tempfile.TemporaryDirectory(dir=self.folder) as temp:
            path = Path(temp)
            args = [sys.executable, str(script), "--p1", str(self.folder / "p1-records.bin"),
                    "--p2", str(self.folder / "p2-records.bin"), "--out", str(path / "valid")]
            subprocess.run(args, check=True, capture_output=True)
            summary = json.loads((path / "valid/summary.json").read_text())
            self.assertEqual((summary["passed"], summary["compared_fields"]), (True, 120))
            self.assertEqual((path / "valid/p1-original.dump").read_bytes(), self.raw[0])
            bad = path / "bad.bin"
            bad.write_bytes(self.raw[1][:-1])
            args[args.index("--p2") + 1] = str(bad)
            args[-1] = str(path / "invalid")
            result = subprocess.run(args, capture_output=True)
            self.assertEqual(result.returncode, 1)
            self.assertFalse(json.loads((path / "invalid/summary.json").read_text())["passed"])
            self.assertEqual((path / "invalid/p2-original.dump").read_bytes(), bad.read_bytes())


if __name__ == "__main__":
    unittest.main()
