"""Build the isolated kernel and compare it with Python exact integers."""
import ctypes as c
import json
import os
from pathlib import Path
import random
import subprocess
from reference import P, S, candidates, centered, split_dot, truncate_pair

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1]/"tests/Build/p25519"
OUT.mkdir(parents=True, exist_ok=True)
CC = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))

class Field(c.Structure):
    _fields_ = [("word", c.c_uint32*8)]
class Acc(c.Structure):
    _fields_ = [("word", c.c_uint32*17)]
def field(x):
    return Field((c.c_uint32*8)(*((x >> (32*i)) & 0xffffffff for i in range(8))))
def integer(x):
    return sum(v << (32*i) for i,v in enumerate(x.word))

def check(opt):
    target = OUT/f"kernel-{opt}.dll"
    env = dict(os.environ, PATH=str(CC.parent)+os.pathsep+os.environ["PATH"])
    subprocess.run([str(CC), "-std=c99", "-Wall", "-Wextra", "-Werror", "-shared", "-"+opt,
                    str(HERE/"p25519.c"),str(HERE/"p2_layout.c"),"-o",str(target)],check=True,env=env)
    lib = c.CDLL(str(target))
    rng = random.Random(25519)
    edges = [0,1,18,19,65535,65536,P//2,P//2+1,P-2,P-1]
    out = field(0)
    def unary(name,x):
        a=field(x)
        getattr(lib,name)(c.byref(a),c.byref(a))
        return integer(a)
    for x in edges+[rng.randrange(P) for _ in range(10000)]:
        assert unary("p255_scale",x)==x*S%P
        assert unary("p255_unscale",x)==x*pow(S,-1,P)%P
        assert lib.p255_centered_low16(c.byref(field(x)))==(centered(x)+S//2)%S-S//2
        y=rng.randrange(P)
        for op,expected in [("add",(x+y)%P),("sub",(x-y)%P)]:
            a=field(x)
            getattr(lib,"p255_"+op)(c.byref(a),c.byref(a),c.byref(field(y)))
            assert integer(a)==expected
        assert lib.p255_decode(c.byref(out),x.to_bytes(32,"big"))==0
        raw=c.create_string_buffer(32)
        lib.p255_encode(raw,c.byref(out))
        assert raw.raw==x.to_bytes(32,"big")
    for x in range(P,1<<255):
        assert lib.p255_candidate(c.byref(out),x.to_bytes(32,"little"))==-1
    assert lib.p255_candidate(c.byref(out),((1<<255)+P-1).to_bytes(32,"little"))==0
    assert integer(out)==P-1
    for x in [P,P+1,1<<255,(1<<256)-1]:
        out=field(123)
        assert lib.p255_decode(c.byref(out),x.to_bytes(32,"big"))==-1 and integer(out)==123
    for n in (0,1,2,6,10):
        for case in range(1000):
            base=P-1 if case==0 else rng.randrange(P)
            pairs=[(P-1,P-1) if case==0 else (rng.randrange(P),rng.randrange(P)) for _ in range(n)]
            acc=Acc()
            for i,v in enumerate(field(base).word):
                acc.word[i]=v
            for a,b in pairs:
                lib.p255_acc_add(c.byref(acc),c.byref(field(a)),c.byref(field(b)))
            lib.p255_acc_finish(c.byref(out),c.byref(acc))
            assert integer(out)==(base+sum(a*b for a,b in pairs))%P
    for _ in range(2000):
        m=rng.randrange(-(1<<60),1<<60)
        r=rng.randrange(-(1<<108),1<<108)
        rp=rng.randrange(-S//2,S//2)
        m1,r1,rp1=(rng.randrange(P) for _ in range(3))
        m2,r2,rp2=(m-m1)%P,(r-r1)%P,(rp-rp1)%P
        opened=(m1+m2+unary("p255_scale",r1)+unary("p255_scale",r2)+rp1+rp2+S//2)%P
        correction=lib.p255_centered_low16(c.byref(field((opened-S//2)%P)))
        actual=(unary("p255_unscale",(m1+rp1-correction)%P),unary("p255_unscale",(m2+rp2)%P))
        assert actual==truncate_pair((m1,m2),((r1,rp1),(r2,rp2)))
        assert centered(sum(actual))==(m+rp+S//2)//S
    return {"scalar_cases":10010,"dot_cases":5000,"truncation_cases":2000,
            "p2_layout_bytes":lib.p255_p2_layout_bytes()}

def check_replay():
    fixture = json.loads((HERE.parents[1]/"tests/cart_pole_25ms_kat.json").read_text())
    old_modulus = int(fixture["modulus"])
    matrix_bytes = bytes.fromhex(fixture["matrix_be_hex"])
    matrix = []
    for i in range(0,len(matrix_bytes),16):
        x = int.from_bytes(matrix_bytes[i:i+16],"big")
        matrix.append(x if x<=old_modulus//2 else x-old_modulus)
    rng = random.Random(25519)
    def split(values):
        first = [rng.randrange(P) for _ in values]
        return first, [(value-share)%P for value,share in zip(values,first)]
    matrix_shares = [split(matrix[i:i+6]) for i in range(0,30,6)]
    state = fixture["initial_state_q16"]
    state_shares = split(state)
    for measurement in fixture["measurements_q16"]:
        x = state + measurement
        measurement_shares = split(measurement)
        shares = [state_shares[i]+measurement_shares[i] for i in range(2)]
        state = []
        next_shares = [[],[]]
        for row, a in enumerate(matrix_shares):
            u = split([rng.randrange(P) for _ in range(6)])
            v = split([rng.randrange(P) for _ in range(6)])
            w = split([sum((a+b)*(c+d) for a,b,c,d in zip(*u,*v)) % P])
            pair = split_dot(a, shares, u, v, [w[0][0],w[1][0]])
            raw = sum(a*b for a,b in zip(matrix[6*row:6*row+6],x))
            assert centered(sum(pair))==raw
            if row<4:
                assert -(1<<60)<=raw<1<<60
                r = rng.randrange(-(1<<108),1<<108)
                rp = rng.randrange(-S//2,S//2)
                masks = split([r,rp])
                updated = truncate_pair(pair,masks)
                expected = (raw+rp+S//2)//S
                assert centered(sum(updated))==expected
                state.append(expected)
                for i in range(2):
                    next_shares[i].append(updated[i])
        state_shares = next_shares
    return len(fixture["measurements_q16"])

if __name__=="__main__":
    rejected=P.to_bytes(32,"little")
    assert candidates([rejected*2,rejected+bytes(32)],1)==[0]
    try:
        candidates([rejected*2]*2,1)
    except ValueError as error:
        assert str(error)=="four rejected candidates"
    else:
        raise AssertionError("rejection budget")
    report={opt:check(opt) for opt in ("O0","O2")}
    report["python_replay_rounds"]=check_replay()
    (OUT/"host-summary.json").write_text(json.dumps(report,indent=2)+"\n")
    print(json.dumps(report,indent=2))
