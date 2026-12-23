"""Check the linked G/P1/P2 Thumb arithmetic, including a two-party receipt replay."""
import argparse
import hashlib
import json
from pathlib import Path
import random
import re
import struct
import sys
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from bench_live52 import A, B, C, D, Q, Image, ROOT
from receipt_reference import read_trace

# Scratch addresses in the emulated SRAM of each separate image.
STREAM = B + 256
PREFIX, SUFFIX, RAW = D, D+608, D+704
TRUNC, MASK, STATE = D+832, D+992, D+1088


def encode(values):
    return b''.join((v % Q).to_bytes(32, 'little') for v in values)


def fields(im, address, count):
    data = im.cpu.mem_read(address, 32*count)
    values = [int.from_bytes(data[i:i+32], 'little') for i in range(0, len(data), 32)]
    assert all(x < Q for x in values)
    return values


def load(bench):
    target = ('Live52Bench' if bench else 'Live52RT') + '07RetryReceiptCompactGuardSharedMG1125GPIO10CPlus'
    folder = ROOT / 'Build' / target
    manifest = json.loads((folder/'manifest.json').read_bytes())
    assert manifest['bench'] == bench and manifest['cplus'] and manifest['receipt']
    assert manifest['arithmetic_boards'] == ['G', 'P1', 'P2']
    assert manifest['dot_lengths'] == [5, 8, 2]
    images = {}
    with ZipFile(folder/(target+'.zip')) as archive:
        assert json.loads(archive.read('manifest.json')) == manifest
        for name, digest in manifest['sha256'].items():
            path = ROOT / name
            assert hashlib.sha256(path.read_bytes()).hexdigest() == digest
            if path.suffix == '.hex':
                assert archive.read(target+'-'+path.name) == path.read_bytes()
            elif path.stem != 'M':
                mapping = path.with_suffix('.map').read_text(errors='replace')
                is_gcc = manifest.get('toolchain') == 'arm-none-eabi-gcc'
                if is_gcc:
                    assert re.search(r'\.text\.m3\b.*p25519_m3_gcc\.o', mapping, re.S), 'p25519_m3_gcc.o'
                for symbol in ('p255_acc_add', 'p255_acc_finish', 'p255_add', 'p255_sub'):
                    if is_gcc:
                        assert re.search(rf'\b{symbol}\b', mapping), symbol
                    else:
                        assert re.search(rf'^\s*{symbol}\s+.*Thumb Code.*p25519_m3\.o', mapping, re.M), symbol
                images[path.stem] = Image(path)
    return images['G'], [images['P1'], images['P2']]


def boundaries(im):
    assert im.call('field_self_test') == im.call('wire_self_test') == 0
    rng = random.Random(25519)
    edges = [0, 1, 18, 19, Q-1, Q-2, Q-19, 1 << 254, *[(1 << i)-1 for i in range(32, 255, 32)]]
    for x in edges:
        for y in edges:
            for op, result in [('p255_add', x+y), ('p255_sub', x-y)]:
                for out in (A, B, C):
                    im.cpu.mem_write(A, encode([x]))
                    im.cpu.mem_write(B, encode([y]))
                    im.call(op, out, A, B)
                    assert fields(im, out, 1) == [result % Q]
    # Retain the full ten-product API guarantee, beyond the longest 8-term prefix.
    for case in range(64):
        total = Q-1 if not case else rng.randrange(Q)
        im.cpu.mem_write(C, total.to_bytes(68, 'little'))
        for _ in range(10):
            x, y = (Q-1, Q-1) if not case else (rng.randrange(Q), rng.randrange(Q))
            im.cpu.mem_write(A, encode([x, y]))
            im.call('p255_acc_add', C, A, A+32)
            total += x*y
            assert int.from_bytes(im.cpu.mem_read(C, 68), 'little') == total
            im.call('p255_acc_finish', D, C)
            assert fields(im, D, 1) == [total % Q]


def dealer(g, index, keys):
    # The random callback has the same ARM ABI as wire_seed_read(stream, out, n).
    g.cpu.mem_write(A, bytes(1536))
    g.cpu.mem_write(B, struct.pack('<4I', B+32, 0, B+64, 0))
    g.cpu.mem_write(B+32, keys)
    assert g.call('wire_seed_stream_init_id', STREAM, B+96, index, 1, 4) == 0
    assert g.call('client_dealer_begin', A, B, index, 1, g.symbols['wire_seed_read'] | 1, STREAM) == 0
    for _ in range(200):
        result = g.call('client_dealer_poll', A)
        if result == 1:
            break
        assert result == 0
    corr = g.call('client_dealer_peek', A)
    assert corr
    return fields(g, corr, 7)


def replay(g, peers, samples):
    oracle = (ROOT/'Build/receipt/oracle.inc').read_text()
    matrix = json.loads(oracle.split('three_matrix[3][5] = ')[1].split(';')[0].replace('{','[').replace('}',']'))
    gateway = (ROOT/'Build/receipt/gateway.inc').read_text()

    def key(name):
        line = next(line for line in gateway.splitlines() if ' '+name+'[' in line)
        return bytes(int(x, 16) for x in re.findall(r'0x([a-f0-9]{2})', line))

    keys = key('three_keys') + key('three_mask_key')
    assert len(keys) == 96
    rng = random.Random(52)

    def split(values):
        left = [rng.randrange(Q) for _ in values]
        return [left, [(x-y) % Q for x, y in zip(values, left, strict=True)]]

    coeffs = split(sum(matrix, []))
    state, previous = [0, 0], 0
    shares = split(state)
    for index, (pos, angle, applied) in enumerate(samples):
        v = [*state, previous, pos, angle]
        expected = [sum(x*y for x, y in zip(row, v, strict=True)) for row in matrix]
        drive, measurement = split([previous]), split([pos, angle])
        corrections = [None, dealer(g, index, keys)]
        for party, im in enumerate(peers):
            im.cpu.mem_write(A, bytes(1024))
            im.cpu.mem_write(B, keys[32*party:32*(party+1)])
            assert im.call('wire_seed_stream_init_id', STREAM, B, index, 1, party+1) == 0
            for j in range(20 if party else 27):
                status = 0
                while status == 0:
                    status = im.call('wire_seed_field', STREAM, C+32*j)
                assert status == 1
            if not party:
                corrections[0] = fields(im, C+640, 7)
            im.cpu.mem_write(B+512, encode(coeffs[party]+shares[party]+drive[party]))
            cache = 0
            if index:
                cache = B+1152
                im.cpu.mem_write(cache, encode([a-b for a, b in zip(coeffs[party], fields(im, C, 15))]))
            assert im.call('sc_prefix_cached', A, party, B+512, B+992, C, C+480, B+64, cache) == 0
        for party, im in enumerate(peers):
            other = peers[1-party]
            # Prefix messages must be snapshotted before either party opens them in place.
            ptr = int.from_bytes(other.cpu.mem_read(B+64, 4), 'little')
            im.cpu.mem_write(PREFIX, bytes(other.cpu.mem_read(ptr, 576)))
        for party, im in enumerate(peers):
            assert im.call('sc_open_prefix', A, PREFIX) == 0
            im.cpu.mem_write(B, encode(corrections[party][:3]))
            assert im.call('sc_bind', A, B) == 0
            im.cpu.mem_write(B, encode(measurement[party]))
            assert im.call('sc_suffix', A, B, SUFFIX) == 0
        for party, im in enumerate(peers):
            im.cpu.mem_write(B, bytes(peers[1-party].cpu.mem_read(SUFFIX, 64)))
            assert im.call('sc_finish', A, B, RAW) == 0
            r = corrections[party][3:]
            im.cpu.mem_write(B, encode(r[::2]+r[1::2]))
            im.cpu.mem_write(TRUNC, bytes(144))
            assert im.call('sc_trunc_prepare', TRUNC, party, RAW, B, B+64) == 0
        raw = [sum(pair) % Q for pair in zip(*(fields(im, RAW, 3) for im in peers))]
        assert raw == [x % Q for x in expected], index
        assert peers[1].call('sc_trunc_p2_message', TRUNC, MASK) == 0
        peers[0].cpu.mem_write(MASK, bytes(peers[1].cpu.mem_read(MASK, 64)))
        for party, im in enumerate(peers):
            assert im.call('sc_trunc_finish', TRUNC, 0 if party else MASK, STATE) == 0
            shares[party] = fields(im, STATE, 2)
        for row in range(2):
            offset = (sum(c[4+2*row] for c in corrections)+32768) % Q
            assert 0 <= offset < 65536
            state[row] = (expected[row]+offset)//65536
            assert sum(s[row] for s in shares) % Q == state[row] % Q, (index, row)
        previous = applied


if __name__ == '__main__':
    if not __debug__:
        raise SystemExit('Run without -O to enable firmware assertions')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bench', action='store_true')
    parser.add_argument('--trace', type=Path, help='4096-row GPIO10 trace.log')
    args = parser.parse_args()
    g, peers = load(args.bench)
    for im in (g, *peers):
        boundaries(im)
    print('PASS linked G/P1/P2 field tests, aliasing, full 10-product accumulators', flush=True)
    rng = random.Random(1125)
    samples = read_trace(args.trace) if args.trace else [
        (rng.randrange(-800, 801), rng.randrange(-400, 401), rng.randrange(-100000, 100001)) for _ in range(32)]
    replay(g, peers, samples)
    print(f'PASS {len(samples)} linked ARM dealer, prefix, suffix, Q32 request and two Q16 states')
