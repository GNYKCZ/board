"""Actual C kernels against frozen vectors and exact integer arithmetic, O0/O2."""
import ctypes as c
from binascii import crc_hqx
import json
import os
from pathlib import Path
import random
import subprocess
from hashlib import sha256
from m127_reference import P, chacha_block
from check_field import Element, element, integer

B=Path(__file__).resolve().parents[1]
OUT=B/'tests/Build/m127-native'
CC=Path(os.environ.get('BOARD_HOST_CC','D:/mingw64/bin/gcc.exe'))
ENV=dict(os.environ,PATH=str(CC.parent)+os.pathsep+os.environ.get('PATH',''))
class Acc(c.Structure):
    _fields_=[('limb',c.c_uint32*9),('terms',c.c_uint)]
def run(mode):
    libpath=OUT/f'm127-{mode}.dll'
    sources=[B/'Common/field.c',B/'Common/wire.c',B/'Common/wire_identity.c',B/'Gateway/MATERIAL/dealer.c',B/'tests/m127_native_host.c']
    subprocess.run([str(CC),'-std=c99','-Wall','-Wextra','-Werror','-'+mode,'-shared',
                    '-I',str(B/'Common'),'-I',str(B/'Gateway/MATERIAL'),*map(str,sources),'-o',str(libpath)],check=True,env=ENV)
    lib=c.CDLL(str(libpath));ptr=c.POINTER(Element)
    lib.wire_chacha_block.argtypes=[c.c_void_p,c.c_char_p,c.c_char_p,c.c_uint32]
    lib.wire_m127_key.argtypes=[c.c_void_p,c.c_char_p,c.c_char_p,c.c_char_p,c.c_uint]
    lib.host_stream.argtypes=[c.c_char_p,c.c_uint64,c.c_uint,c.c_void_p,c.c_void_p]
    lib.host_dealer.argtypes=[c.c_char_p,c.c_char_p,c.c_char_p,c.c_uint64,c.c_void_p]
    lib.field_rotate127.argtypes=[ptr,ptr,c.c_uint]
    lib.field_acc_init.argtypes=[c.POINTER(Acc),ptr]
    lib.field_acc_product.argtypes=[c.POINTER(Acc),ptr,ptr]
    lib.field_acc_finish.argtypes=[ptr,c.POINTER(Acc)]
    vector=json.loads((B/'tests/m127_chacha_vectors.json').read_text())
    keys={int(k):bytes.fromhex(v) for k,v in vector['stream_keys'].items()}
    roots={k:bytes.fromhex(v) for k,v in vector['roots'].items()}
    for stream,root in [(1,'GP1'),(2,'GP2'),(3,'GP2'),(4,'G'),(5,'GP1')]:
        out=c.create_string_buffer(32)
        assert lib.wire_m127_key(out,roots[root],bytes.fromhex(vector['session_id']),bytes.fromhex(vector['controller_sha256']),stream)==0
        assert out.raw==keys[stream]
        out=c.create_string_buffer(64)
        assert lib.wire_chacha_block(out,keys[stream],b'SC01'+(0 if stream==5 else 1<<32).to_bytes(8,'little'),1)==0
        assert out.raw.hex()==vector['first_blocks'][str(stream)]
    def stream_check(id,step,words):
        out=c.create_string_buffer(len(words)*16); stats=(c.c_uint*2)()
        assert lib.host_stream(keys[id],step,id,out,stats)==0
        assert out.raw.hex()==''.join(words)
        assert list(stats)==[(len(words)+3)//4,len(words)*16]
    stream_check(5,0,vector['static_p1'])
    for row in vector['rounds']:
        for id,key in [(1,'p1_words'),(2,'p2_words'),(3,'measurement_p2')]:
            stream_check(id,row['step'],row[key])
        raw=chacha_block(keys[4],b'SC01'+row['step'].to_bytes(8,'little'),1)
        out=c.create_string_buffer(208)
        assert lib.host_dealer(keys[1],keys[2],raw,row['step'],out)==86
        assert out.raw.hex()==''.join(row['correction'])
    rng=random.Random(127)
    lib.wire_crc16_ccitt_false.argtypes=[c.c_char_p,c.c_size_t]
    lib.wire_crc16_ccitt_false.restype=c.c_uint16
    for length in [0,1,9,11,43,75,91,128,555,576,2432,*range(257)]:
        raw=rng.randbytes(length)
        assert lib.wire_crc16_ccitt_false(raw,length)==crc_hqx(raw,0xffff)
    assert lib.wire_crc16_ccitt_false(b'123456789',9)==0x29b1
    for shift in range(1,127):
        for x in [0,1,P-1,P//2,*[rng.randrange(P) for _ in range(12)]]:
            value=element(x)
            assert lib.field_rotate127(c.byref(value),c.byref(value),shift)==0
            assert integer(value)==(x*(1<<shift))%P
    for count in [0,1,2,6,10]:
        for trial in range(400):
            a=[P-1 if trial==0 else rng.randrange(P) for _ in range(count)]
            b=[P-1 if trial==0 else rng.randrange(P) for _ in range(count)]
            base=element(P-1 if trial==0 else rng.randrange(P)); expected=integer(base)+sum(x*y for x,y in zip(a,b))
            acc=Acc();lib.field_acc_init(c.byref(acc),c.byref(base))
            for x,y in zip(a,b):
                assert lib.field_acc_product(c.byref(acc),c.byref(element(x)),c.byref(element(y)))==0
            assert lib.field_acc_finish(c.byref(base),c.byref(acc))==0
            assert integer(base)==expected%P
            if count==10:
                snapshot=bytes(acc)
                assert lib.field_acc_product(c.byref(acc),c.byref(base),c.byref(base))==-1 and bytes(acc)==snapshot
    assert lib.host_failure_tests()==0
    return dict(passed=True,public_rounds=24,derived_keys=5,rotations=2016,fused_cases=2000,
                finite_rejection_and_late_failure=True,dll_sha256=sha256(libpath.read_bytes()).hexdigest())
if __name__=='__main__':
    OUT.mkdir(parents=True,exist_ok=True)
    report={mode:run(mode) for mode in ['O0','O2']}
    report['scope']='Native C only; MCU cycles not measured'
    (OUT/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
