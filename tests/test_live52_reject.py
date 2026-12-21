"""Check post-rejection metadata against the built G firmware (Unicorn)."""
from pathlib import Path
import struct
import sys
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bench_live52 import Image, ROOT, RAM


def check(target):
    for offset, expected in [(0, 1), (8, 2), (16, 4), (24, 8), (28, 8), (43, 16), (60, 16)]:
        im = Image(ROOT / 'Gateway/Build' / target / 'G.axf')
        im.cpu.mem_map(0x40000000, 0x21000)
        frame = bytearray(64)
        struct.pack_into('<2sBBIQQII', frame, 0, b'MG', 2, 3, 64, 123, 2239, 0x49504452, 2)
        if offset < 32:
            frame[offset] ^= 1
        struct.pack_into('<I', frame, 60, zlib.crc32(frame[:60]))
        if offset >= 32:
            frame[offset] ^= 1
        for field, value in [('row', 2239), ('hello_seen', 1), ('committed', 1)]:
            im.cpu.mem_write(im.symbols[field], struct.pack('<I', value))
        diag = im.symbols['g_motor_test']
        im.cpu.mem_write(diag+8, struct.pack('<I', 0x49504452))
        im.cpu.mem_write(diag+32, struct.pack('<Q', 123))
        im.cpu.mem_write(RAM+0x4000, bytes(frame))
        assert im.call('receive', RAM+0x4000, 1) == 0xffffffff
        assert struct.unpack('<I', im.cpu.mem_read(diag+4, 4))[0] == 404
        result = struct.unpack('<III', im.cpu.mem_read(im.symbols['g_motor_budget']+36, 12))
        assert result == (2240, expected, 3), result
    print('PASS', target, '7 invalid frames rejected and classified')


if __name__ == '__main__':
    for target in sys.argv[1:] or ['Live52RT15']:
        check(target)
