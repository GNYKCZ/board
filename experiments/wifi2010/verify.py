"""Offline preflight, no serial imports or serial device access."""
from pathlib import Path
import struct,json,hashlib
from paths import base, project, fw
def check(d):
    manifest=json.loads((d/'manifest.json').read_text())
    for name,digest in manifest['sha256'].items():
        assert hashlib.sha256((d/name).read_bytes()).hexdigest()==digest,name
    return manifest
def decode_hex(f):
    data=bytearray()
    page=0
    for s in f.read_text().splitlines():
        assert s.startswith(':')
        b=bytes.fromhex(s[1:])
        assert len(b)==b[0]+5 and sum(b)%256==0
        if b[3]==4: page=int.from_bytes(b[4:-1],'big')<<16
        elif b[3]==0:
            off=page+int.from_bytes(b[1:3],'big')-0x8000000
            assert 0<=off<65536
            if off>len(data):data.extend(b'\xff'*(off-len(data)))
            data[off:off+b[0]]=b[4:-1]
    return bytes(data)
prior=project/'Esp32FourBoard/Build/wbench'
orig=check(prior)
assert orig['wire_profile']=='0x52585736'
for sub,hold in [('A_17500',17500),('B_21000',21000)]:
    dest=base/sub
    m=check(dest)
    assert not m['motor_enabled'] and m['g_p1_output_hold_us']==hold
    profile=struct.pack('<I',0x52585730)
    assert profile in decode_hex(dest/'M.hex')
    for role in ['G','P1','P2']:
        buf=(dest/(role+'.bin')).read_bytes()
        assert ('FC4B-'+role).encode() in buf
        assert profile in buf
        if role=='G':assert b'bench2010 ackB=' in buf
    print('PASS',sub, 'hashes, M Intel HEX, four 20/10 profile markers and ESP bench role markers')
a=check(base/'A_17500')['sha256']
b=check(base/'B_21000')['sha256']
assert set(a)==set(b) and {k for k in a if a[k]!=b[k]}=={'G.bin'}
print('PASS only G.bin changed between groups. Original 20/13 manifest hashes pass.')

for name,role in [('C','P1.bin'),('D','G.bin')]:
    if (base/name/'manifest.json').exists():
        hashes=check(fw(name))['sha256']
        assert {k for k in b if b[k]!=hashes[k]}=={role}
        print('PASS',name,'differs from B only for',role)
