"""Check post-rejection metadata against the built G firmware (Unicorn)."""
from pathlib import Path
import struct
import sys
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bench_live52 import Image, ROOT, RAM


def check(target):
    slow = target.removesuffix('CPlus').removesuffix('GPIO10').endswith('ReceiptCompactGuardSharedMG1125')
    shared = slow or target.endswith('ReceiptCompactGuardShared')
    guard = shared or target.endswith('ReceiptCompactGuard')
    short = guard or target.endswith('ReceiptCompact')
    bench = target.startswith('Live52Bench')
    profile = (0x52584233 if bench else 0x52584D33) if short else 0x49504452
    mode = 0xc2 if bench else 0xc1
    if guard:
        mode += 0x10
        profile += 1
    if shared:
        mode += 0x10
        profile += 1
    cases = ([(2, 1), (4, 2), (11, 2), (0, 4), (1, 4), (23, 16), (24, 16)] if short else
             [(0, 1), (8, 2), (16, 4), (24, 8), (28, 8), (43, 16), (60, 16)])
    if slow:
        mode += 0x10
        profile += 1
        cases = [(0, 4), (1, 4), (3, 16), (10, 16), (12, 16), (13, 16), (16, 16)]
    for offset, expected in cases:
        im = Image(ROOT / 'Gateway/Build' / target / 'G.axf')
        im.cpu.mem_map(0x40000000, 0x21000)
        frame = bytearray(64)
        if slow:
            struct.pack_into('<HB', frame, 0, 2239, 3)
        elif short:
            struct.pack_into('<HBBQ', frame, 0, 2239, mode, 3, 123)
        else:
            struct.pack_into('<2sBBIQQII', frame, 0, b'MG', 2, 3, 64, 123, 2239, profile, 2)
        header, crc = (3, 13) if slow else (12, 24) if short else (32, 60)
        if offset < header:
            frame[offset] ^= 1
        prefix = struct.pack('<QB', 123, mode) if slow else b''
        struct.pack_into('<I', frame, crc, zlib.crc32(prefix+frame[:crc]))
        if offset >= header:
            frame[offset] ^= 1
        for field, value in [('row', 2239), ('hello_seen', 1), ('committed', 1)]:
            im.cpu.mem_write(im.symbols[field], struct.pack('<I', value))
        diag = im.symbols['g_motor_test']
        im.cpu.mem_write(diag+8, struct.pack('<I', profile))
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
