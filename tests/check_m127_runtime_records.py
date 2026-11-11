"""Nonzero diagnostic ABI, wrap, overwrite and terminal-freeze regression."""
import ctypes as c
from binascii import crc_hqx
import json
import os
from pathlib import Path
import subprocess

from archive_board_records import parse, select_kat, decode_dump
from archive_gateway_records import parse_packet
from check_field import Element, element

B = Path(__file__).resolve().parents[1]
OUT = B/'tests/Build/m127-runtime-records'


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    wrapper=OUT/'records_host.c'
    wrapper.write_text('#include "'+(B/'Gateway/DIAGNOSTICS/records.c').as_posix()+'"\n'
        'const uint8_t *host_image(void) { return image; }\n'
        'uint8_t *host_current(void) { return current(); }\n'
        'void host_sample(uint32_t now) { g_gateway_business_records.sample_ms=now; }\n')
    cc=Path(os.environ.get('BOARD_HOST_CC','D:/mingw64/bin/gcc.exe'))
    env=dict(os.environ,PATH=str(cc.parent)+os.pathsep+os.environ.get('PATH',''))
    dll=OUT/'records.dll'
    subprocess.run([str(cc),'-std=c99','-O2','-Wall','-Wextra','-Werror','-shared',
        '-DTHREE_BOARD_LONG_RUN=1',*[a for p in (B/'Common',B/'Gateway/CONFIG') for a in ('-I',str(p))],
        str(wrapper),*[str(B/'Common'/n) for n in ('field.c','wire.c','test_records.c')],'-o',str(dll)],
        check=True,env=env)
    lib=c.CDLL(str(dll))
    lib.host_image.restype=lib.host_current.restype=c.c_void_p
    lib.Records_TraceBegin.argtypes=[c.c_uint64,c.POINTER(c.c_int32),c.c_uint32,c.c_uint32]
    lib.Records_TraceOutput.argtypes=[c.c_int64,c.c_uint32]
    lib.host_sample.argtypes=[c.c_uint32]
    lib.test_records_begin.argtypes=[c.c_void_p,c.c_uint,c.c_char_p]
    lib.test_records_append_local.argtypes=[c.c_void_p,c.c_uint64,c.POINTER(Element),c.c_int]
    lib.test_records_metric_max.argtypes=[c.c_void_p,c.c_uint,c.c_uint32,c.c_uint32]
    for name in ('test_records_finish','test_records_seal'):
        getattr(lib,name).argtypes=[c.c_void_p]
    lib.test_records_fail.argtypes=[c.c_void_p,c.c_uint32]

    profile=json.loads((B/'Gateway/TEST/three_session_long.json').read_text())
    kat_raw=(B/'tests/cart_pole_m127_long_kat.json').read_bytes()
    kat=json.loads(kat_raw)
    buf=c.create_string_buffer(2496)
    assert lib.test_records_begin(buf,1,bytes.fromhex(profile['manifest_sha256'])[:16])==0
    for i in range(4096):
        row=kat['rounds'][i]
        values=[int(v,16) for v in row['state_be_hex']+[row['output_be_hex']]]
        own=(Element*5)(*[element(v) for v in values])
        assert lib.test_records_append_local(buf,row['step'],own,1)==0
    for metric in range(8):
        lib.test_records_metric_max(buf,metric,(metric+1)*720,4073+metric)
        lib.test_records_metric_max(buf,metric,1,1)
    assert lib.test_records_finish(buf)==0
    lib.test_records_seal(buf)
    frozen=buf.raw[:2496]
    parsed=parse(frozen,1,kat,kat_raw)
    assert parsed['record_schema']==5 and parsed['total_count']==4096
    assert [r['step'] for r in parsed['rows']]==[r['step'] for r in kat['rounds'][-24:]]
    assert list(parsed['preparation_metrics'].values())==[720*(i+1) for i in range(8)]
    assert list(parsed['preparation_peak_control_rounds'].values())==list(range(4073,4081))
    lib.test_records_metric_max(buf,0,999999,4096)
    lib.test_records_fail(buf,99)
    assert lib.test_records_append_local(buf,kat['rounds'][-1]['step']+1,own,1)==-1
    lib.test_records_seal(buf)
    assert frozen==buf.raw[:2496]
    (OUT/'nonzero-peer.bin').write_bytes(frozen)
    assert crc_hqx(frozen[:190],0xffff)==int.from_bytes(frozen[190:192],'big')
    assert lib.test_records_begin(buf,1,bytes(16))==0
    lib.test_records_fail(buf,123)
    failed=buf.raw
    lib.test_records_fail(buf,456)
    lib.test_records_metric_max(buf,0,123,1)
    assert buf.raw==failed

    lib.Records_Init()
    y=(c.c_int32*2)(1,2)
    # Reuse a physical row after 24 writes: no timestamps or flags may survive.
    for i in range(25):
        lib.host_sample(0xfffffff0)
        lib.Records_TraceBegin((1<<32)-12+i,y,0xfffffff0,25)
        before=c.string_at(lib.host_current(),80)
        assert before[28:64]==bytes(36)
        lib.Records_TracePeer(0,0xfffffff1)
        lib.Records_TraceOutput(123,0x00000002)
    for metric in range(8):
        lib.Records_MetricMax(metric,(metric+1)*720)
        lib.Records_MetricMax(metric,1)
    g=(c.c_uint32*10).in_dll(lib,'g_gateway_records')
    g[0]=3
    lib.Records_Freeze()
    image=c.string_at(lib.host_image(),2240)
    assert int.from_bytes(image[240:244],'big')==18  # unsigned ms wrap
    assert int.from_bytes(image[220:224],'big')==1
    assert int.from_bytes(image[254:258],'big')==720
    assert int.from_bytes(image[286:290],'big')==25
    assert crc_hqx(image[:318],0xffff)==int.from_bytes(image[318:320],'big')
    lib.Records_MetricMax(0,999999)
    lib.Records_TraceBegin(999,y,0,25)
    assert c.string_at(lib.host_image(),2240)==image
    (OUT/'nonzero-g.bin').write_bytes(image)

    # Check the ABI readers with real previously frozen packets across schemas.
    legacy=0
    for root in (B/'results',B.parent/'board-p25519/results'):
        if not root.exists():
            continue
        for path in root.rglob('*'):
            if path.suffix not in ('.packet','.bin') or not path.is_file():
                continue
            raw=path.read_bytes()
            data=decode_dump(raw)
            if data[:8] not in (b'P2REC001',b'P2REC002',b'P2REC003',b'P2REC004'):
                continue
            # The source tree owns the wide-domain frozen KAT files.
            owner=B.parent/'board-p25519' if data[:8]!=b'P2REC001' else B
            match=next((p for p in (owner/'tests').glob('cart_pole*kat.json')
                        if __import__('hashlib').sha256(p.read_bytes()).digest()==data[72:104]),None)
            if match:
                raw_kat=match.read_bytes()
                parse(data,data[10],json.loads(raw_kat),raw_kat)
                legacy+=1
    summary=dict(passed=True,nonzero_metrics=16,peer_schema=5,peer_bytes=2496,
        g_bytes=2240,ring_rows=24,total_rows=4096,legacy_captures=legacy,
        terminal_immutable=True,millisecond_wrap=True,
        scope='Synthetic diagnostic values exercise actual C encoders; no MCU performance claim')
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
