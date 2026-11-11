"""Verify unchanged material bytes and bounded failure paths after the copy optimizations."""
import ctypes as c
import json
import os
from pathlib import Path
import random
import struct
import subprocess

from m127_reference import chacha_block, field_words, PROFILE, P

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "tests/Build/m127/material-update"


def check(optimization):
    compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
    env = dict(os.environ, PATH=str(compiler.parent)+os.pathsep+os.environ.get("PATH", ""))
    target = OUT / (optimization+".dll")
    sources = [ROOT/"Common"/name for name in ("field.c", "wire.c", "wire_identity.c")]
    sources += [ROOT/"Gateway/MATERIAL"/name for name in ("dealer.c", "refill.c")]
    subprocess.run([str(compiler), "-std=c99", "-"+optimization, "-Wall", "-Wextra", "-Werror", "-shared",
                    "-I", str(ROOT/"Common"), "-I", str(ROOT/"Gateway/MATERIAL"),
                    *map(str,sources), str(ROOT/"tests/m127_material_host.c"), "-o", str(target)], check=True, env=env)
    lib = c.CDLL(str(target))
    lib.host_read_parts.argtypes = [c.c_char_p, c.c_uint64, c.POINTER(c.c_uint), c.c_uint, c.c_void_p]
    lib.host_fields.argtypes = [c.c_char_p, c.c_uint64, c.c_uint, c.c_void_p]
    lib.host_dealer_store.argtypes = [c.c_char_p, c.c_char_p, c.c_uint64, c.c_void_p]
    profile = json.loads((ROOT/"Gateway/TEST/three_session.json").read_text())
    key = bytes.fromhex(profile["dealer_keys"][0])
    step = profile["first_step"]
    expected = b"".join(chacha_block(key,b"SC01"+struct.pack("<Q",step),i) for i in range(1,9))
    rng = random.Random(4096)
    for case in range(100):
        remaining = 512
        parts = [0]
        while remaining:
            amount = min(remaining, rng.choice((1,2,31,32,33,63,64,65,127)))
            parts.append(amount)
            remaining -= amount
        out = c.create_string_buffer(512)
        assert lib.host_read_parts(key,step,(c.c_uint*len(parts))(*parts),len(parts),out)==512
        assert out.raw==expected
    for party in profile["parties"]:
        count = 49 if party["role"]==1 else 36
        for row in party["rounds"]:
            out = c.create_string_buffer(count*16)
            assert lib.host_fields(bytes.fromhex(party["key"]),row["step"],party["role"],out)==count
            assert out.raw.hex()==row["words"]
    keys = b"".join(bytes.fromhex(value) for value in profile["dealer_keys"])
    for index, correction in enumerate(profile["correction"]):
        out = c.create_string_buffer(208)
        assert lib.host_dealer_store(keys,bytes.fromhex(profile["random_input"][index]),step+index,out)==0
        assert out.raw.hex()==correction
    # Fresh material on both sides of the low-32-bit step rollover.
    boundary_steps=range((1<<32)-4,(1<<32)+4)
    for absolute_step in boundary_steps:
        streams=[field_words(bytes.fromhex(key),absolute_step,PROFILE["streams"][i])[0]
                 for i,key in enumerate(profile["dealer_keys"])]
        combined_u=[(a+b)%P for a,b in zip(streams[0][:30],streams[1][:30])]
        combined_v=[(a+b)%P for a,b in zip(streams[0][30:36],streams[1][30:36])]
        raw=chacha_block(bytes.fromhex(profile["mask_key"]),b"SC01"+struct.pack("<Q",absolute_step),1)
        correction=[(sum(combined_u[6*r+j]*combined_v[j] for j in range(6))-streams[0][36+r])%P
                    for r in range(5)]
        masks=[]
        for r in range(4):
            masks += [(int.from_bytes(raw[16*r:16*r+14],"little")&((1<<109)-1))-(1<<108),
                      int.from_bytes(raw[16*r+14:16*r+16],"little")-(1<<15)]
        correction += [(value-streams[0][41+i])%P for i,value in enumerate(masks)]
        expected=b"".join(value.to_bytes(16,"big") for value in correction)
        out=c.create_string_buffer(208)
        assert lib.host_dealer_store(keys,raw,absolute_step,out)==0
        assert out.raw==expected
    assert lib.host_failure_bounds()==0
    return dict(optimization=optimization, split_reads=100, frozen_party_rounds=48,
                complete_material_groups=24, boundary_material_groups=8,
                finite_rejection_and_atomic_store=True)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    results = [check(optimization) for optimization in ("O0", "O2")]
    (OUT/"summary.json").write_text(json.dumps(dict(passed=True,results=results),indent=2)+"\n")
    print(json.dumps(results,indent=2))


if __name__ == "__main__":
    main()
