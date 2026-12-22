"""Synthetic timing parser checks. No board measurements."""
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from live52_budget import check, estimate, record


class TimingTests(unittest.TestCase):
    def test_records(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'fixture.txt'
            path.write_text('RT links=3 hi=123 lo=5 done=1 n=4096 cmd_max_us=6500 cmd_row=3 '
                            'prep_max_us=5500 prep_row=15 gaps=4095 gap_min_us=4090 gap_row=15 missing=0\n'
                            'MT RT links=3 hi=123 lo=5 n=4096 checked_us=6700 row=3 ack_us=10600 '
                            'boundary_us=10099 fault=0\n')
            g, m = record(path, 'RT '), record(path, 'MT RT ')
            check(g, m)
            for bad in [dict(m, lo=6), dict(m, checked_us=9000), dict(m, ack_us=12000),
                        dict(m, fault=1), dict(m, n=4095), dict(m, links=7)]:
                with self.assertRaises(ValueError):
                    check(g, bad)
            with self.assertRaises(ValueError):
                check(dict(g, missing=1), m)
            retry_g = dict(g, retries=32, last_retry=4096, bad_row=4096, bad_type=3, bad_fields=16)
            retry_m = dict(m, resent=32, last_resent=4096)
            check(retry_g, retry_m)
            for kind in (3, 4, 5, 12):
                check(dict(retry_g, bad_type=kind), retry_m, shared=True)
            for kind in (8, 11, 13, 14):
                with self.assertRaises(ValueError):
                    check(dict(retry_g, bad_type=kind), retry_m, shared=True)
            with self.assertRaises(ValueError):
                check(dict(retry_g, bad_type=4), retry_m)
            check(dict(g, retries=0, last_retry=0), dict(m, resent=0, last_resent=0))
            for bad in (g, dict(retry_g, retries=31), dict(retry_g, bad_fields=17)):
                with self.assertRaises(ValueError):
                    check(bad, retry_m)
            path.write_text(path.read_text()*2)
            with self.assertRaises(ValueError):
                record(path, 'MT RT ')

    def test_compact(self):
        before = estimate(7, 0, receipt=True)
        after = estimate(7, 0, compact=True)
        guarded = estimate(7, 0, guard=True)
        self.assertAlmostEqual(guarded[0]-after[0], 24*8/2.25)
        self.assertEqual(guarded[1:], after[1:])
        slow = estimate(7, 0, mg1125=True)
        self.assertAlmostEqual(slow[0]-guarded[0], 47*8/1.125 - 76*8/2.25)
        self.assertAlmostEqual(slow[1]-guarded[1], 27*8/1.125 - 40*8/2.25)
        self.assertEqual(slow[2:], guarded[2:])
        self.assertAlmostEqual(after[0], 1508.0)
        self.assertAlmostEqual(before[0]-after[0], 76*8/2.25 + 120 + 24*8/4.5)
        self.assertAlmostEqual(before[1]-after[1], 24*8/2.25 + 60 + 12*8/4.5)
        self.assertAlmostEqual(before[2]-after[2], 36*8/4.5)

    def test_wire(self):
        base = estimate(0, 75)
        fast = estimate(15, 75)
        for slow, quick in zip(base, fast):
            self.assertAlmostEqual(slow, 2*quick)
        self.assertAlmostEqual(fast[3], 75*8/4.5)
        self.assertAlmostEqual(estimate(1, 0)[0], base[0]-1180)


if __name__ == '__main__':
    unittest.main()
