"""Compare each C share and opened mask with Python MatrixPrefix."""
import ctypes as c
from dataclasses import replace
import os
from pathlib import Path
import random
import subprocess
import sys

import numpy as np
import yaml

from check_field import Element, Q, element, integer

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parent / "secure_pid_hvac/src"))
from secure_control.crypto.matrix_beaver import MatrixBeaverMultiplier, MatrixPrefix
from secure_control.crypto.beaver import _TripleLifecycle
from secure_control.crypto.secret_sharing import AdditiveShare, TwoPartySharing
from secure_control.crypto.truncation import SecureTruncation
from secure_control.crypto.primes import PrimeModulusEvidence
from secure_control.experiments.paper_pid_sources import parse_prime_certificate


class Round(c.Structure):
    _fields_ = [("u", c.POINTER(Element)), ("v", c.POINTER(Element)),
                ("prefix", Element * 34), ("base", Element * 5), ("suffix", Element * 10),
                ("input_mask", Element * 2), ("party", c.c_uint8), ("phase", c.c_uint8)]


class Truncation(c.Structure):
    _fields_ = [("base", Element * 4), ("masked", Element * 4),
                ("party", c.c_uint8), ("phase", c.c_uint8)]


def pack(values):
    flat = [element(int(value)) for value in np.asarray(values, dtype=object).flat]
    return (Element * len(flat))(*flat)


def check(lib):
    rng = random.Random(103)
    sharing = TwoPartySharing(Q)
    beaver = MatrixBeaverMultiplier(sharing)
    for _ in range(80):
        sample = lambda rows, cols: np.array([[rng.randrange(Q) for _ in range(cols)]
                                              for _ in range(rows)], dtype=object)
        matrix, state, y = sample(5, 6), sample(4, 1), sample(2, 1)
        matrices, states, inputs = [sharing.share(x, rng=rng) for x in (matrix, state, y)]
        triples = beaver.create_triple(5, 6, rng=rng)
        py = [MatrixPrefix(beaver, replace(triples[i], _lifecycle=_TripleLifecycle(beaver)),
                           matrices[i], states[i]) for i in range(2)]
        rounds = [Round(), Round()]
        masks = [(Element * 34)(), (Element * 34)()]
        u = [pack(t.u.value) for t in triples]
        v = [pack(t.v.value) for t in triples]
        for i in range(2):
            prefix = c.POINTER(Element)()
            assert lib.sc_prefix(c.byref(rounds[i]), i, pack(matrices[i].value),
                                 pack(states[i].value), u[i], v[i], c.byref(prefix)) == 0
            assert c.addressof(prefix.contents) == c.addressof(rounds[i].prefix)
            # 模拟已编码并交付的线缆数据。借用的视图会在打开时失效。
            c.memmove(masks[i], prefix, c.sizeof(masks[i]))
            assert list(map(integer, masks[i])) == [*py[i].e_share.flat, *py[i].fx_share.flat]
        suffixes = [(Element * 2)(), (Element * 2)()]
        py_suffixes = []
        for i in range(2):
            py[i].open_prefix(AdditiveShare(py[1-i].e_share), AdditiveShare(py[1-i].fx_share))
            assert lib.sc_open_prefix(c.byref(rounds[i]), masks[1-i]) == 0
            assert list(map(integer, rounds[i].prefix)) == [
                (a + b) % Q for a, b in zip(map(integer, masks[0]), map(integer, masks[1]))
            ]
            assert lib.sc_open_prefix(c.byref(rounds[i]), masks[1-i]) == -1
            assert not rounds[i].u and not rounds[i].v
            c.memset(u[i], 0xFF, c.sizeof(u[i]))
            c.memset(v[i], 0xFF, c.sizeof(v[i]))
            py[i].bind(triples[i].w)
            assert lib.sc_bind(c.byref(rounds[i]), pack(triples[i].w.value)) == 0
            py_suffixes.append(py[i].mask_suffix(inputs[i]))
            assert lib.sc_suffix(c.byref(rounds[i]), pack(inputs[i].value), suffixes[i]) == 0
            assert list(map(integer, suffixes[i])) == list(py_suffixes[i].value.flat)
        outputs = []
        for i in range(2):
            output = (Element * 5)()
            expected = py[i].finish(py_suffixes[1-i])
            assert lib.sc_finish(c.byref(rounds[i]), suffixes[1-i], output) == 0
            assert list(map(integer, output)) == list(expected.value.flat)
            assert lib.sc_finish(c.byref(rounds[i]), suffixes[1-i], output) == -1
            outputs.append(list(map(integer, output)))
        assert [(a+b) % Q for a,b in zip(*outputs)] == list((matrix @ np.vstack((state,y)) % Q).flat)
    bad = (Element * 34)()
    bad[0] = element(Q)
    round_ = Round()
    prefix = c.POINTER(Element)()
    assert lib.sc_prefix(c.byref(round_), 0, (Element * 30)(), (Element * 4)(),
                         (Element * 30)(), (Element * 6)(), c.byref(prefix)) == 0
    assert lib.sc_open_prefix(c.byref(round_), bad) == -1
    assert lib.sc_open_prefix(c.byref(round_), (Element * 34)()) == -1


def check_truncation(lib):
    rng = random.Random(104)
    config = yaml.safe_load((ROOT.parent / "secure_pid_hvac/configs/mcu_prime_128_pocklington.yaml").read_text())
    evidence = config["evidence"]
    evidence["certificate"] = parse_prime_certificate(evidence["certificate"])
    oracle = SecureTruncation(TwoPartySharing(Q), 16, 64, PrimeModulusEvidence(**evidence))
    edge_cases = [oracle.minimum_message, oracle.maximum_message, -65536, -32769,
                  -32768, -32767, -1, 0, 1, 32767, 32768, 32769]
    for batch in range(83):
        messages = (edge_cases[batch*4:batch*4+4] if batch < 3 else
                    [rng.randint(oracle.minimum_message, oracle.maximum_message) for _ in range(4)])
        shares = [oracle.share_message(message, rng=rng) for message in messages]
        aux = [oracle.create_auxiliary(rng=rng) for _ in messages]
        masked = [[oracle.mask_input(s[i], a[i]) for s, a in zip(shares, aux)] for i in range(2)]
        peer = [oracle.p2_send_masked(value) for value in masked[1]]
        expected_p1 = [oracle.finish_p1(s[0], a[0], oracle.p1_reconstruct_masked(mask, msg))
                       for s, a, mask, msg in zip(shares, aux, masked[0], peer)]
        expected_p2 = [oracle.finish_p2(s[1], a[1]) for s, a in zip(shares, aux)]
        rounds = [Truncation(), Truncation()]
        tx = (Element * 4)()
        outputs = [(Element * 4)(), (Element * 4)()]
        for i in range(2):
            assert lib.sc_trunc_prepare(c.byref(rounds[i]), i, pack([s[i].value for s in shares]),
                                        pack([a[i].r.value for a in aux]),
                                        pack([a[i].r_prime.value for a in aux])) == 0
            assert list(map(integer, rounds[i].masked)) == [m.value.value for m in masked[i]]
        assert lib.sc_trunc_p2_message(c.byref(rounds[0]), tx) == -1
        assert lib.sc_trunc_finish(c.byref(rounds[1]), None, outputs[1]) == -1
        assert lib.sc_trunc_p2_message(c.byref(rounds[1]), tx) == 0
        assert lib.sc_trunc_p2_message(c.byref(rounds[1]), tx) == -1
        assert list(map(integer, tx)) == [m.value.value for m in peer]
        for i, (incoming, expected) in enumerate([(tx, expected_p1), (None, expected_p2)]):
            assert lib.sc_trunc_finish(c.byref(rounds[i]), incoming, outputs[i]) == 0
            assert list(map(integer, outputs[i])) == [s.value for s in expected]
            assert lib.sc_trunc_finish(c.byref(rounds[i]), incoming, outputs[i]) == -1
    # 在 q 中心化边界两侧构造掩码，验证先中心化再减半单位。
    zero = (Element * 4)()
    p1 = Truncation()
    output = (Element * 4)()
    opened = [Q//2-1, Q//2, Q//2+1, Q-1]
    assert lib.sc_trunc_prepare(c.byref(p1), 0, zero, (Element * 4)(), (Element * 4)()) == 0
    assert lib.sc_trunc_finish(c.byref(p1), pack([(x-32768) % Q for x in opened]), output) == 0
    centered = [x if x <= Q//2 else x-Q for x in opened]
    low = [x % 65536-32768 for x in centered]
    assert list(map(integer, output)) == [(-x*pow(65536, -1, Q)) % Q for x in low]
    p1 = Truncation()
    assert lib.sc_trunc_prepare(c.byref(p1), 0, zero, (Element * 4)(), (Element * 4)()) == 0
    before = bytes(output)
    assert lib.sc_trunc_finish(c.byref(p1), pack([0, 1, Q, 0]), output) == -1
    assert bytes(output) == before
    assert lib.sc_trunc_finish(c.byref(p1), zero, output) == -1


if __name__ == "__main__":
    compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
    folder = ROOT / "tests/Build/compute"
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / "compute.dll"
    subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Wconversion",
                    "-Werror", "-shared", str(ROOT / "Common/field.c"),
                    str(ROOT / "Common/secure_compute.c"), "-o", str(target)], env=env, check=True)
    lib = c.CDLL(str(target))
    lib.sc_prefix.argtypes = [c.POINTER(Round), c.c_uint8, *([c.POINTER(Element)] * 4),
                             c.POINTER(c.POINTER(Element))]
    lib.sc_trunc_prepare.argtypes = [c.POINTER(Truncation), c.c_uint8, *([c.POINTER(Element)] * 3)]
    check(lib)
    check_truncation(lib)
    print("80 two-party rounds: Python MatrixPrefix masks, exact shares, reconstruction and failure checks passed")
    print("332 truncation rows: Python Protocol 2 masks and both output shares match; boundary and failure checks passed")
