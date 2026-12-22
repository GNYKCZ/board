"""Exercise the actual G CS IRQ in Unicorn using controlled register snapshots."""
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bench_live52 import Image, ROOT

CPLUS = '--cplus' in sys.argv
GPIO10 = CPLUS or '--gpio10' in sys.argv
if CPLUS:
    sys.argv.remove('--cplus')
if '--gpio10' in sys.argv:
    sys.argv.remove('--gpio10')
MG1125 = GPIO10 or '--mg1125' in sys.argv
if '--mg1125' in sys.argv:
    sys.argv.remove('--mg1125')
if MG1125:
    sys.argv.append('--shared')
SHARED = '--shared' in sys.argv
if SHARED:
    sys.argv.remove('--shared')
    sys.argv.append('--guard')
GUARD = '--guard' in sys.argv
if GUARD:
    sys.argv.remove('--guard')
    sys.argv.append('--compact')
COMPACT = '--compact' in sys.argv
if COMPACT:
    sys.argv.remove('--compact')
TARGET = 'Live52RT07RetryReceiptCompact' if COMPACT else 'Live52RT15'
if GUARD:
    TARGET += 'Guard'
if SHARED:
    TARGET += 'Shared'
if MG1125:
    TARGET += 'MG1125'
if GPIO10:
    TARGET += 'GPIO10'
if CPLUS:
    TARGET += 'CPlus'

EXTI_PR = 0x40010414
GPIOA_IDR = 0x40010808
SPI_CR1, SPI_SR = 0x40013000, 0x40013008
DMA_ISR, RX_CCR, RX_LEFT, TX_CCR, TX_LEFT = 0x40020000, 0x4002001c, 0x40020020, 0x40020030, 0x40020034


class CsTests(unittest.TestCase):
    def setUp(self):
        self.im = Image(ROOT / 'Gateway/Build' / TARGET / 'G.axf')
        self.im.cpu.mem_map(0x40010000, 0x11000)
        self.diag = self.im.symbols['g_gm']
        self.im.call('arm')
        self.write(TX_LEFT, 64)
        self.write(GPIOA_IDR, 16)

    def read(self, addr):
        return struct.unpack('<I', self.im.cpu.mem_read(addr, 4))[0]

    def write(self, addr, value):
        self.im.cpu.mem_write(addr, struct.pack('<I', value))

    def interrupt(self):
        self.write(EXTI_PR, 16)
        self.im.call('GmCSIRQ')
        return self.read(self.diag)

    def test_idle_then_full_frame(self):
        self.assertEqual(self.interrupt(), 0)
        self.assertEqual(self.read(self.diag + 24), 1)
        self.assertEqual(self.read(self.diag + 4), 0)
        self.write(GPIOA_IDR, 0)
        self.assertEqual(self.interrupt(), 0)
        self.write(GPIOA_IDR, 16)
        self.write(RX_LEFT, 1)
        self.assertEqual(self.interrupt(), 0)
        self.assertEqual(self.read(self.diag + 4), 1)

    @unittest.skipUnless(COMPACT, "variable-length SPI")
    def test_short_slots(self):
        sizes = [(3, 17), (4, 15), (8, 27), (14, 15)] if MG1125 else [(3, 28), (4, 24), (8, 40)]
        for kind, size in [(1, 64), (10, 64)] + sizes:
            for n in [3, size-1, size, size+1, 65]:
                with self.subTest(kind=kind, n=n):
                    self.setUp()
                    self.write(GPIOA_IDR, 0)
                    self.assertEqual(self.interrupt(), 0)
                    # Read actual DMA destination, independent of local symbol names.
                    slot = self.read(RX_LEFT + 8)
                    if MG1125 and size == 64:
                        self.im.cpu.mem_write(slot, b"MG\x02"+bytes([kind]))
                    else:
                        self.im.cpu.mem_write(slot+(2 if MG1125 else 3), bytes([kind]))
                    self.write(GPIOA_IDR, 16)
                    self.write(RX_LEFT, 65-n)
                    self.assertEqual(self.interrupt(), 0 if n == size else 5)

    def test_non_idle(self):
        for addr, val in [(SPI_CR1, 0), (RX_CCR, 0), (TX_CCR, 0), (TX_LEFT, 62),
                          (RX_LEFT, 64), (RX_LEFT, 1), (DMA_ISR, 128),
                          (SPI_SR, 128), (SPI_SR, 1), (SPI_SR, 64)]:
            with self.subTest(addr=addr, value=val):
                self.setUp()
                self.write(addr, val)
                self.assertEqual(self.interrupt(), 2)
                self.assertEqual(self.read(self.diag + 24), 0)

    @unittest.skipUnless(GUARD, "latched CS fault")
    def test_pending_and_repeated_low(self):
        # The same pin level without an EXTI event must not be processed twice.
        for left, sr in ((65, 0), (65, 128), (64, 128), (50, 2)):
            with self.subTest(rx_left=left, status=sr):
                self.setUp()
                self.write(GPIOA_IDR, 0)
                self.assertEqual(self.interrupt(), 0)
                self.write(EXTI_PR, 0)  # emulate write-one-to-clear
                self.write(RX_LEFT, left)
                self.write(TX_LEFT, 63)
                self.write(SPI_SR, sr)
                self.im.call('GmCSIRQ')
                self.assertEqual(self.read(self.diag), 0)
                self.assertEqual(self.read(self.im.symbols['active']), 1)
                # A fresh pending bit while active is a different event.
                self.assertEqual(self.interrupt(), 2)
                self.assertEqual(self.read(self.diag + 28), 2)
                self.assertEqual(self.read(self.diag + 32), left)
                self.assertEqual(self.read(self.diag + 4), 0)
                self.assertEqual(self.read(self.im.symbols['produced']), 0)
                self.assertEqual(self.read(self.im.symbols['armed']), 0)
                self.assertEqual(self.read(SPI_CR1) & 64, 0)
                self.assertEqual(self.read(RX_CCR) | self.read(TX_CCR), 0)
                self.write(GPIOA_IDR, 16)
                self.assertEqual(self.interrupt(), 2)
                self.assertEqual(self.read(self.im.symbols['armed']), 0)

    @unittest.skipUnless(GUARD, "latched CS fault")
    def test_idle_cs_does_not_consume_grant(self):
        self.write(self.im.symbols['confirm_slot'], 1)
        self.write(TX_LEFT, 63)
        self.assertEqual(self.interrupt(), 0)
        self.assertEqual(self.read(self.im.symbols['confirm_slot']), 1)
        self.assertEqual(self.read(self.im.symbols['produced']), 0)
        self.assertEqual(self.read(TX_LEFT), 63)
        self.assertEqual(self.read(RX_LEFT), 65)
        self.assertEqual(self.read(self.diag + 24), 1)

    def test_truncated(self):
        self.write(GPIOA_IDR, 0)
        self.assertEqual(self.interrupt(), 0)
        self.write(GPIOA_IDR, 16)
        self.write(RX_LEFT, 2)
        self.assertEqual(self.interrupt(), 5)


if __name__ == '__main__':
    unittest.main()
