"""Exercise built Live52RT07Retry G and M state transitions with Unicorn."""
from pathlib import Path
import struct
import sys
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bench_live52 import Image, ROOT, RAM

CPLUS = '--cplus' in sys.argv
GPIO10 = CPLUS or '--gpio10' in sys.argv
MG1125 = GPIO10 or '--mg1125' in sys.argv
SHARED = MG1125 or '--shared' in sys.argv
GUARD = SHARED or '--guard' in sys.argv
COMPACT = GUARD or '--compact' in sys.argv
MODE = 0xf1 if MG1125 else 0xe1 if SHARED else 0xd1 if GUARD else 0xc1
RECEIPT = COMPACT or '--receipt' in sys.argv
PROFILE = 0x52584D36 if MG1125 else 0x52584D35 if SHARED else 0x52584D34 if GUARD else 0x52584D33 if COMPACT else 0x52584D32 if RECEIPT else 0x52544D31
STEP = 2525
SESSION = (30 << 32) + 1


def frame(kind, step=STEP, corrupt=False, session=SESSION, mode=MODE):
    if MG1125:
        b = bytearray({3:17, 4:15, 5:15, 8:27, 11:15}[kind])
        struct.pack_into('<HB', b, 0, step, kind)
        struct.pack_into('<I', b, len(b)-4, zlib.crc32(struct.pack('<QB', session, mode)+b[:-4]))
        if corrupt:
            b[3] ^= 1
        return bytes(b)
    if COMPACT:
        n = {3: 28, 4: 24, 5: 24, 8: 40, 11: 24}[kind]
        b = bytearray(n)
        struct.pack_into('<HBBQ', b, 0, step, mode, kind, session)
        struct.pack_into('<I', b, n-4, zlib.crc32(b[:-4]))
        if corrupt:
            b[12] ^= 1
        return bytes(b)
    b = bytearray(64)
    struct.pack_into('<2sBBIQQII', b, 0, b'MG', 2, kind, 64, session, step, PROFILE, 2)
    struct.pack_into('<I', b, 60, zlib.crc32(b[:60]))
    if corrupt:
        b[32] ^= 1
    return bytes(b)


def image(board):
    folder = 'Gateway' if board == 'G' else 'motor/USER'
    target = 'Live52RT07RetryReceipt' if RECEIPT else 'Live52RT07Retry'
    if COMPACT:
        target += "Compact"
    if GUARD:
        target += 'Guard'
    if SHARED:
        target += 'Shared'
    if MG1125:
        target += 'MG1125'
    if GPIO10:
        target += 'GPIO10'
    if CPLUS:
        target += 'CPlus'
    im = Image(ROOT / folder / 'Build' / target / (board+'.axf'))
    im.cpu.mem_map(0x40000000, 0x21000)
    return im


def write(im, addr, fmt, *args):
    im.cpu.mem_write(addr, struct.pack('<'+fmt, *args))


def word(im, addr):
    return struct.unpack('<I', im.cpu.mem_read(addr, 4))[0]


def gateway():
    g = image('G')
    diag = g.symbols['g_motor_test']
    for k, val in [('row', STEP), ('committed', 1), ('hello_seen', 1)]:
        write(g, g.symbols[k], 'I', val)
    write(g, diag, 'III', 5, 0, PROFILE)  # WAIT_NEXT
    write(g, diag+32, 'Q', SESSION)
    write(g, 0x40010808, 'I', 16)  # NSS high
    return g


def send(g, packet):
    g.cpu.mem_write(RAM+0x4000, packet)
    return g.call('receive', RAM+0x4000, 500)


def check_gateway():
    bad = [frame(3, STEP-1, True), frame(4, corrupt=True), frame(8, corrupt=True),
           frame(3, session=SESSION ^ (1 << 63)), frame(3, session=SESSION+1, corrupt=True)]
    if COMPACT:
        bad += [frame(3, 4096), frame(3, mode=0xc2), frame(3, mode=0xc2, corrupt=True)]
    if MG1125:
        # A wrong implicit context looks like CRC damage. It may request
        # a fresh measurement, but the invalid sample must never be submitted.
        for invalid in bad[3:5]+bad[6:]:
            g = gateway()
            assert send(g, invalid) == 0 and word(g, g.symbols['g_motor_test']) == 10
            assert send(g, frame(4)) == 0
            assert send(g, invalid) == 0xffffffff and word(g, g.symbols['row']) == STEP
        bad = bad[:3]+[bad[5]]
    for invalid in bad:
        g = gateway()
        assert send(g, invalid) == 0xffffffff
        assert word(g, g.symbols['g_motor_test']+4) == 404
    g = gateway()
    diag = g.symbols['g_motor_test']
    assert send(g, frame(3, corrupt=True)) == 0
    assert word(g, diag) == 10  # WAIT_RETRY_READ
    assert bytes(g.cpu.mem_read(g.symbols['response'], len(frame(11)))) == frame(11)
    assert send(g, frame(4)) == 0
    assert word(g, diag) == 11  # WAIT_RETRY_MEAS
    assert send(g, frame(3, corrupt=True)) == 0xffffffff
    assert word(g, diag+4) == 404 and word(g, g.symbols['row']) == STEP
    assert word(g, g.symbols['g_motor_budget']+48) == 1


def check_motor():
    for packet, age, repeated, accept in [
        (frame(11), 900, False, True), (frame(11), 2000, False, False),
        (frame(11), 900, True, False), (frame(11, STEP-1), 900, False, False),
        (frame(11, session=SESSION+1), 900, False, False),
        (frame(11, corrupt=True), 900, False, False)]:
        m = image('M')
        diag = m.symbols['g_mr']
        write(m, diag, 'I', 5)  # MR_READ_RESULT
        write(m, diag+24, 'Q', SESSION)
        write(m, m.symbols['step'], 'I', STEP)
        write(m, m.symbols['spi_done'], 'B', 1)
        write(m, m.symbols['resent_row'], 'I', STEP+1 if repeated else 0)
        m.cpu.mem_write(m.symbols['rx'], packet)
        write(m, 0x40000024, 'I', age)
        write(m, 0x40000034, 'I', 9000)  # TIM2 CCR1
        m.call('MrPoll')
        assert word(m, diag) == (3 if accept else 9)  # MR_SEND_Y or MR_FAULT
        assert word(m, diag+4) == (0 if accept else 5)
        assert word(m, 0x40000034) == 9000 and word(m, m.symbols['step']) == STEP


def check_compact_motor():
    # Inspect both DMA counts and the exact images sent by the ARM firmware.
    for state, kind, payload in [(3, 3, struct.pack('<iiI', -23, 42, 11)),
                                 (7, 8, struct.pack('<qIiII', -2**32, 10011, -600, 12000, 4200))]:
        m = image('M')
        diag = m.symbols['g_mr']
        rec = diag + 32 + (STEP % 24)*48
        write(m, diag, 'I', state)
        write(m, diag+24, 'Q', SESSION)
        write(m, m.symbols['step'], 'I', STEP)
        write(m, rec+4, 'H', 11)
        write(m, rec+12, 'HH', 4200, 10011)
        write(m, rec+20, 'iiiqII', -23, 42, -600, -2**32, 0, 12000)
        write(m, 0x40000024, 'I', 110 if state == 3 else 10012)
        m.call('MrPoll')
        body = struct.pack('<HBBQ', STEP, MODE, kind, SESSION) + payload
        if MG1125:
            payload = (struct.pack('<iiH', -23, 42, 11) if kind == 3 else
                       struct.pack('<qHiIH', -2**32, 10011, -600, 12000, 4200))
            body = struct.pack('<HB', STEP, kind) + payload
        prefix = struct.pack('<QB', SESSION, MODE) if MG1125 else b''
        packet = body + struct.pack('<I', zlib.crc32(prefix+body))
        assert word(m, 0x40020020) == word(m, 0x40020034) == len(packet)
        assert m.cpu.mem_read(word(m, 0x4002003c), len(packet)) == packet
    if GUARD:
        return  # The two-stage command deadline is covered in test_live52_guard.py.
    for age, expected in [(8999, 10), (9000, 9)]:
        m = image('M')
        diag = m.symbols['g_mr']
        rec = diag + 32 + (STEP % 24)*48
        write(m, diag, 'I', 5)
        write(m, diag+24, 'Q', SESSION)
        write(m, m.symbols['step'], 'I', STEP)
        write(m, m.symbols['spi_done'], 'B', 1)
        write(m, rec+44, 'I', 12000)
        body = struct.pack('<HBBQq', STEP, MODE, 5, SESSION, -2**32)
        m.cpu.mem_write(m.symbols['rx'], body + struct.pack('<I', zlib.crc32(body)))
        write(m, 0x40000024, 'I', age)
        write(m, 0x40000034, 'I', 9000)
        m.call('MrPoll')
        assert word(m, diag) == expected
        assert word(m, diag+4) == (0 if expected == 10 else 12)
        if expected == 10:
            assert m.cpu.mem_read(rec+32, 8) == struct.pack('<q', -2**32)
            assert word(m, 0x40000034) == 10000
    print('PASS M DMA payloads and 8999/9000 us command boundary')


if __name__ == '__main__':
    check_gateway()
    check_motor()
    if COMPACT:
        check_compact_motor()
    print('PASS one retry, invalid frames, duplicate and late requests, unchanged deadline')
