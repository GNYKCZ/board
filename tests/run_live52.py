"""Build and run public loopback and numeric regressions on the host."""
import ctypes as ct
from pathlib import Path
import random
import os
import shutil
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
os.chdir(ROOT)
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
Path('Build').mkdir(exist_ok=True)
ready = 'Build/live52_ready.exe'
subprocess.run([gcc, '-std=c99', '-Wall', '-Werror', 'tests/live52_ready.c', '-o', ready], check=True)
subprocess.run([ready], check=True)
print('PASS READY gate, early edge, short pulses and timer wrap')
exe = 'Build/live52_replay.exe'
subprocess.run([gcc, *flags, *files, '-o', exe], check=True)
for case in ['replay', 'crc', 'epoch', 'deadline', 'invalid-word']:
    subprocess.run([exe, case], check=True)
    print('PASS', case)


# Check boundary encodings, aliases and full carry propagation independently.
dll = Path('Build/live52_numeric.dll').resolve()
subprocess.run([gcc, *flags, '-shared', '-fPIC', 'Common/field.c', '-o', str(dll)], check=True)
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
