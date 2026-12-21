"""Exercise the actual G CS IRQ in Unicorn using controlled register snapshots."""
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bench_live52 import Image, ROOT

EXTI_PR = 0x40010414
GPIOA_IDR = 0x40010808
SPI_CR1, SPI_SR = 0x40013000, 0x40013008
DMA_ISR, RX_CCR, RX_LEFT, TX_CCR, TX_LEFT = 0x40020000, 0x4002001c, 0x40020020, 0x40020030, 0x40020034


class CsTests(unittest.TestCase):
    def setUp(self):
        self.im = Image(ROOT / 'Gateway/Build/Live52RT15/G.axf')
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

    def test_non_idle(self):
        for addr, val in [(SPI_CR1, 0), (RX_CCR, 0), (TX_CCR, 0), (TX_LEFT, 62),
                          (RX_LEFT, 64), (RX_LEFT, 1), (DMA_ISR, 128),
                          (SPI_SR, 128), (SPI_SR, 1), (SPI_SR, 64)]:
            with self.subTest(addr=addr, value=val):
                self.setUp()
                self.write(addr, val)
                self.assertEqual(self.interrupt(), 2)
                self.assertEqual(self.read(self.diag + 24), 0)

    def test_truncated(self):
        self.write(GPIOA_IDR, 0)
        self.assertEqual(self.interrupt(), 0)
        self.write(GPIOA_IDR, 16)
        self.write(RX_LEFT, 2)
        self.assertEqual(self.interrupt(), 5)


if __name__ == '__main__':
    unittest.main()
