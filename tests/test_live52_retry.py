"""Exercise built Live52RT07Retry G and M state transitions with Unicorn."""
from pathlib import Path
import struct
import sys
import zlib

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bench_live52 import Image, ROOT, RAM

PROFILE = 0x52544D31
STEP = 2525
SESSION = (30 << 32) + 1


def frame(kind, step=STEP, corrupt=False):
    b = bytearray(64)
    struct.pack_into('<2sBBIQQII', b, 0, b'MG', 2, kind, 64, SESSION, step, PROFILE, 2)
    struct.pack_into('<I', b, 60, zlib.crc32(b[:60]))
    if corrupt:
        b[32] ^= 1
    return bytes(b)


def image(board):
    folder = 'Gateway' if board == 'G' else 'motor/USER'
    im = Image(ROOT / folder / 'Build/Live52RT07Retry' / (board+'.axf'))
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
    for invalid in [frame(3, STEP-1, True), frame(4, corrupt=True), frame(8, corrupt=True)]:
        g = gateway()
        assert send(g, invalid) == 0xffffffff
        assert word(g, g.symbols['g_motor_test']+4) == 404
    g = gateway()
    diag = g.symbols['g_motor_test']
    assert send(g, frame(3, corrupt=True)) == 0
    assert word(g, diag) == 10  # WAIT_RETRY_READ
    assert bytes(g.cpu.mem_read(g.symbols['response'], 64)) == frame(11)
    assert send(g, frame(4)) == 0
    assert word(g, diag) == 11  # WAIT_RETRY_MEAS
    assert send(g, frame(3, corrupt=True)) == 0xffffffff
    assert word(g, diag+4) == 404 and word(g, g.symbols['row']) == STEP
    assert word(g, g.symbols['g_motor_budget']+48) == 1


def check_motor():
    for packet, age, repeated, accept in [
        (frame(11), 900, False, True), (frame(11), 2000, False, False),
        (frame(11), 900, True, False), (frame(11, STEP-1), 900, False, False),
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


if __name__ == '__main__':
    check_gateway()
    check_motor()
    print('PASS one retry, invalid frames, duplicate and late requests, unchanged deadline')
