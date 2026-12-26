"""Offline paths and validation for motor-disabled builds."""
from pathlib import Path
import json, hashlib, struct

project=Path(__file__).resolve().parents[2]
base=project.parent/'tmp'/'wifi2010'
base.mkdir(parents=True,exist_ok=True)
if not __debug__:
    raise RuntimeError('Use Python without -O so all validation checks run.')

def fw(v):
    d=base/({'A':'A_17500','B':'B_21000'}.get(v,v))
    assert d.parent==base
    m=json.loads((d/'manifest.json').read_text())
    assert m['motor_enabled'] is False and m['wire_profile']=='0x52585730'
    for n in ['G.bin','P1.bin','P2.bin','M.hex']:
        buf=(d/n).read_bytes()
        assert hashlib.sha256(buf).hexdigest()==m['sha256'][n]
        if n.endswith('bin'): assert b'FC4B-'+n[:-4].encode() in buf and struct.pack('<I',0x52585730) in buf
    assert (d/'M.hex').read_bytes()==(base/'A_17500/M.hex').read_bytes()
    return d
