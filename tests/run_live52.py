"""Build and run public loopback and numeric regressions on the host."""
import argparse
import ctypes as ct
import sys
from itertools import product
from pathlib import Path
import random
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
os.chdir(ROOT)
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--compact", action="store_true")
parser.add_argument("--receipt", action="store_true")
parser.add_argument("--trace", type=Path, action="append", default=[], help="RT07 trace.log for paired replay")
parser.add_argument("--guard", action="store_true")
parser.add_argument("--shared", action="store_true")
parser.add_argument("--mg1125", action="store_true")
args = parser.parse_args()
args.shared |= args.mg1125
args.guard |= args.shared
args.compact |= args.guard
receipt = args.receipt or args.compact
if args.trace and not receipt:
    parser.error("--trace requires --receipt")
if receipt:
    sys.path.insert(0, str(ROOT / "tools"))
    from live52_receipt import generate
    generate()
gcc = shutil.which('gcc') or 'D:/mingw64/bin/gcc.exe'
os.environ['PATH'] = str(Path(gcc).parent) + os.pathsep + os.environ['PATH']
target = ET.parse('Gateway/G.uvprojx').find('.//Cads/VariousControls')
flags = ['-std=c99', '-O2', '-ICommon']
flags += ['-D'+x for x in target.findtext('Define').split(',')]
flags += ['-IGateway/'+x.replace('\\','/') for x in target.findtext('IncludePath').split(';')]
files = ['tests/live52_replay.c', 'Gateway/APP/gateway.c', 'Gateway/APP/session.c',
         'Gateway/APP/control_round.c', 'Gateway/MATERIAL/dealer.c', 'Gateway/MATERIAL/refill.c',
         'Gateway/PROTOCOL/p1_link.c', 'Gateway/DIAGNOSTICS/records.c', 'motor/REMOTE/motor_wire.c']
files += ['Common/'+x+'.c' for x in ('field','wire','wire_identity','wire_self_test',
                                    'secure_compute','round_runtime','material_pool','p2_client')]
if receipt:
    flags.append('-DLIVE52_RECEIPT=1')
if args.mg1125:
    flags.append('-DLIVE52_MG1125=1')
if args.shared:
    flags.append('-DLIVE52_SHARED_RETRY=1')
if args.guard:
    flags.append('-DLIVE52_GUARD=1')
if args.compact:
    files.append('Gateway/PROTOCOL/session_wire.c')
    flags.append('-DLIVE52_COMPACT=1')
Path('Build').mkdir(exist_ok=True)
ready = 'Build/live52_ready.exe'
subprocess.run([gcc, '-std=c99', '-Wall', '-Werror', 'tests/live52_ready.c', '-o', ready], check=True)
subprocess.run([ready], check=True)
print('PASS READY gate, early edge, short pulses and timer wrap')
variant = '_mg1125' if args.mg1125 else '_shared' if args.shared else '_guard' if args.guard else '_compact' if args.compact else '_receipt' if receipt else ''
exe = f'Build/live52_replay{variant}.exe'
subprocess.run([gcc, *flags, *files, '-o', exe], check=True)
scenarios = ['replay', 'crc', 'epoch', 'deadline', 'invalid-word']
if receipt:
    scenarios.append('missing')
for case in scenarios:
    subprocess.run([exe, case], check=True)
    print('PASS', case)


if receipt:
    from receipt_reference import check_algebra, compare
    check_algebra()
    reference = None
    if args.compact and args.trace:
        reference = 'Build/live52_replay_receipt.exe'
        base_flags = [x for x in flags if x not in ('-DLIVE52_COMPACT=1', '-DLIVE52_GUARD=1', '-DLIVE52_SHARED_RETRY=1', '-DLIVE52_MG1125=1')]
        subprocess.run([gcc, *base_flags, *files, '-o', reference], check=True)
    for trace in args.trace:
        compare(exe, trace, reference)

# Check boundary encodings, aliases and full carry propagation independently.
dll = Path('Build/live52_numeric.dll').resolve()
subprocess.run([gcc, *flags, '-shared', '-fPIC', 'Common/field.c', 'Common/secure_compute.c', '-o', str(dll)], check=True)
lib = ct.CDLL(str(dll))
word = ct.c_uint32 * 8
accumulator = ct.c_uint32 * 17
q = 2**255 - 19
rng = random.Random(52)


def limbs(x):
    return word.from_buffer_copy(x.to_bytes(32, 'little'))


def value(x):
    return int.from_bytes(bytes(x), 'little')


for x in [0, 1, q-1, q, q+1, 2**255, 2**256-1, *(q-2**k for k in range(32, 225, 32))]:
    result = limbs(1234)
    assert lib.field_is_canonical(limbs(x)) == (x < q)
    assert lib.p255_decode(result, x.to_bytes(32, 'big')) == (0 if x < q else -1)
    assert value(result) == (x if x < q else 1234)

for case in range(1024):
    acc = accumulator()
    total = 0
    for term in range(10):
        a, b = (q-1, q-1) if case == 0 else (rng.randrange(q), rng.randrange(q))
        x, y = limbs(a), limbs(b)
        lib.p255_acc_add(acc, x, y)
        total += a*b
        assert value(acc) == total
        out = word()
        lib.p255_acc_finish(out, acc)
        assert value(out) == total % q
        lib.p255_sub(x, x, y)
        assert value(x) == (a-b) % q
        lib.p255_add(y, x, y)
        assert value(y) == a
        encoded = ct.create_string_buffer(32)
        lib.p255_encode(encoded, y)
        assert encoded.raw == a.to_bytes(32, 'big')
print('PASS field boundaries and 10240 multiply-accumulate checks')


# Exercise all truncated lanes for the selected controller.
if '-DTHREE_BOARD_IP570_STATE3=1' not in flags:
    raise RuntimeError('expected three-state Live52 build')
states = 2 if receipt else 3
vector = word * states


class TruncationRound(ct.Structure):
    _fields_ = [('base', vector), ('masked', vector), ('party', ct.c_uint8), ('phase', ct.c_uint8)]


job = ct.POINTER(TruncationRound)
ptr = ct.POINTER(word)
lib.sc_trunc_prepare.argtypes = [job, ct.c_uint8, ptr, ptr, ptr]
lib.sc_trunc_p2_message.argtypes = [job, ptr]
lib.sc_trunc_finish.argtypes = [job, ptr, ptr]
rng = random.Random(125131)
limits = (1 << 124, 1 << 236, 1 << 15)
cases = list(product(*[(-lim, 0, lim-1) for lim in limits]))
cases.extend(tuple(rng.randrange(-lim, lim) for lim in limits) for _ in range(1000))
for k, case in enumerate(cases):
    # Distinct lane values also catch accidental reuse of the first row.
    lanes = [cases[(k+i) % len(cases)] for i in range(states)]
    shares = [[], []]
    for column in zip(*lanes):
        first = [rng.randrange(q) for _ in column]
        shares[0].append(vector(*(limbs(x) for x in first)))
        shares[1].append(vector(*(limbs((x-y) % q) for x, y in zip(column, first))))
    jobs = [TruncationRound(), TruncationRound()]
    for role in (0, 1):
        assert lib.sc_trunc_prepare(jobs[role], role, *shares[role]) == 0
    msg = vector()
    assert lib.sc_trunc_p2_message(jobs[1], msg) == 0
    assert lib.sc_trunc_p2_message(jobs[1], vector()) != 0
    for i, (raw, mask, offset) in enumerate(lanes):
        opened = (value(jobs[0].masked[i]) + value(msg[i])) % q
        assert opened == (raw + (mask << 16) + offset + 32768) % q
    outputs = [vector(), vector()]
    for role, peer in enumerate((msg, None)):
        assert lib.sc_trunc_finish(jobs[role], peer, outputs[role]) == 0
        assert lib.sc_trunc_finish(jobs[role], peer, vector()) != 0
    for i, (raw, _, offset) in enumerate(lanes):
        expected = (raw + offset + 32768) // 65536
        assert (value(outputs[0][i]) + value(outputs[1][i])) % q == expected % q
print('PASS', len(cases), f'{states}-state truncation cases and duplicate-call rejection')
