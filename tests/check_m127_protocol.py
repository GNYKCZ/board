"""论文Protocol 1/2/3、M127与冻结ChaCha流的可复现数学验收。

只写tests/Build；--write-vectors显式生成候选公开KAT，不改原固件profile。
"""
import argparse
from dataclasses import replace
from fractions import Fraction as F
from hashlib import sha256
from itertools import product
import json
from math import ceil, floor, isqrt
from pathlib import Path
import random
import struct
import sys

import numpy as np
from scipy.linalg import solve_discrete_lyapunov
from cryptography.hazmat.primitives.ciphers import Cipher, algorithms

from m127_reference import (
    P, SCALE, PROFILE, PROFILE_DIGEST, ContractError, MaterialLedger, Stream,
    bounded_masks, canonical_json, centered, chacha_block, controller_digest,
    derive_key, field_words, fused_dot, hkdf, truncate_pair,
)

BOARD = Path(__file__).resolve().parents[1]
OUT = BOARD/"tests/Build/m127-protocol"
VECTORS = BOARD/"tests/m127_chacha_vectors.json"
sys.path.insert(0, str(BOARD.parent/"secure_pid_hvac/src"))
from secure_control.scenarios.cart_pole.observer import (
    build_cart_pole_observer_design, load_cart_pole_observer_design,
)


def check_error(code, fn):
    try:
        fn()
    except ContractError as error:
        assert str(error) == code, (code, str(error))
    else:
        raise AssertionError(f"expected {code}")


def cryptographic_vectors():
    # RFC8439 2.3.2 与 RFC5869 A.1 的固定外部答案。
    expected = bytes.fromhex(
        "10f1e7e4d13b5915500fdd1fa32071c4c7d1f4c733c068030422aa9ac3d46c4e"
        "d2826446079faa0914c2d705d98b02a2b5129cd1de164eb9cbd083e8a2503c4e")
    assert chacha_block(bytes(range(32)), bytes.fromhex("000000090000004a00000000"), 1) == expected
    okm = hkdf(bytes.fromhex("0b"*22), bytes(range(13)), bytes(range(0xf0,0xfa)), 42)
    assert okm.hex() == ("3cb25f25faacd57a90434f64d0362f2a2d2d0a90cf1a5a4c5db02d56ecc4c5bf"
                         "34007208d5b887185865")
    rng = random.Random(8439)
    for _ in range(128):
        key, nonce = rng.randbytes(32), rng.randbytes(12)
        counter = rng.randrange(1, 1 << 32)
        # cryptography原始ChaCha的16B初始计数/nonce构造与RFC状态字相同。
        # 一次仅比对一个块，不依赖两API跨32位计数器进位语义一致。
        oracle = Cipher(algorithms.ChaCha20(key, struct.pack("<I",counter)+nonce), mode=None).encryptor()
        assert chacha_block(key, nonce, counter) == oracle.update(bytes(64))
    return {"rfc8439_block": True, "rfc5869_hkdf": True, "independent_backend_blocks": 128}


def parameters():
    assert P == (1 << 127)-1 and PROFILE["kappa"] == P.bit_length()-PROFILE["lambda"]-2 == 61
    assert PROFILE["r_bits"] == 61-16+64 == 109
    assert pow(SCALE, -1, P) == 1 << 111
    assert all(127 % d for d in range(2, isqrt(127)+1))
    residue = 4
    for _ in range(125):
        residue = (residue*residue-2) % P
    assert residue == 0
    mlo, mhi = -(1 << 60), (1 << 60)-1
    rlo, rhi = -(1 << 108), (1 << 108)-1
    rplo, rphi = -(1 << 15), (1 << 15)-1
    masklo, maskhi = SCALE*rlo+rplo+SCALE//2, SCALE*rhi+rphi+SCALE//2
    assert (masklo, maskhi) == (-(1 << 124), (1 << 124)-1)
    maskedlo, maskedhi = mlo+masklo, mhi+maskhi
    assert -(P//2) <= maskedlo and maskedhi <= P//2
    tv = F(max(abs(mlo),abs(mhi)), 1 << 125)
    pair_tv = F(mhi-mlo, 1 << 125)
    assert tv == F(1,1 << 65) and pair_tv < F(1,1 << 64)
    return dict(prime_method="Lucas-Lehmer, exponent 127 prime",iterations=125,residue=residue,
        kappa=61,r_bits=109,r_prime_bits=16,message_interval=[str(mlo),str(mhi)],
        r_interval=[str(rlo),str(rhi)],r_prime_interval=[rplo,rphi],
        masked_interval=[str(maskedlo),str(maskedhi)],no_masked_modular_wrap=True,
        single_message_to_zero_tv_bound=str(tv),arbitrary_message_pair_tv_bound=str(pair_tv),
        generic_session_pair_tv_bound=str(4*PROFILE["max_session_steps"]*pair_tv),
        one_field_abort_ideal_probability="2^-508",
        one_session_field_abort_union_bound=f"{87*PROFILE['max_session_steps']+34}/2^508")


def exact_matrix(value):
    return np.vectorize(lambda x: F(float(x)), otypes=[object])(value)


def ldl(matrix):
    n = len(matrix)
    lower = np.eye(n, dtype=object)
    diagonal = []
    for i in range(n):
        pivot = matrix[i,i]-sum(lower[i,k]**2*diagonal[k] for k in range(i))
        assert pivot > 0, ("nonpositive exact LDL pivot",i)
        diagonal.append(pivot)
        for j in range(i+1,n):
            lower[j,i] = (matrix[j,i]-sum(lower[j,k]*lower[i,k]*diagonal[k] for k in range(i)))/pivot
    return lower,diagonal


def project(row, factors):
    lower, diagonal = factors
    y = []
    for i,value in enumerate(row):
        y.append(value-sum(lower[i,k]*y[k] for k in range(i)))
    return sum(v*v/d for v,d in zip(y,diagonal))


def sqrt_upper(value):
    precision = 10**9
    scaled = value*precision**2
    root = isqrt(ceil(scaled))
    return F(root+(root*root < scaled),precision)


def floor_log2(value):
    power = value.numerator.bit_length()-value.denominator.bit_length()
    def pow2(k):
        return F(1 << k) if k >= 0 else F(1,1 << -k)
    if value < pow2(power):
        power -= 1
    assert pow2(power) <= value < pow2(power+1)
    return power


def controller_certificate():
    kat = json.loads((BOARD/"tests/cart_pole_25ms_kat.json").read_text())
    oldq = int(kat["modulus"])
    raw = bytes.fromhex(kat["matrix_be_hex"])
    matrix = [centered(int.from_bytes(raw[i:i+16],"big"),oldq) for i in range(0,len(raw),16)]
    initial = kat["initial_state_q16"]
    current = load_cart_pole_observer_design(BOARD.parent/"secure_pid_hvac/configs/cart_pole_observer.yaml")
    design = build_cart_pole_observer_design(replace(current.plant,sample_period_s=0.025),current.balance,current.config)
    candidate = np.block([[design.A,design.L],[-design.K,np.zeros((1,2))]])
    encoded = [floor(F(float(x))*SCALE+F(1,2)) for x in candidate.flat]
    assert encoded == matrix, "25ms controller differs from current fixture"
    assert all(-(1 << 23) <= x < 1 << 23 for x in [*matrix,*initial])
    # 明确28位带符号运行时包络，仅用于逐步范围；闭环归纳在下面单独证明。
    box_bound = [sum(abs(v) for v in matrix[6*i:6*i+6])*(1 << 27) for i in range(5)]
    assert max(box_bound[:4]) < 1 << 60 and box_bound[4] < P//2
    aq = np.array([F(v,SCALE) for v in matrix],dtype=object).reshape(5,6)
    a,b,c,d = aq[:4,:4],aq[:4,4:],aq[4:,:4],aq[4:,4:]
    ap,bp,cp = map(exact_matrix,(design.Ap,design.Bp,design.Cp))
    phi = np.block([[ap+bp@d@cp,bp@c],[b@cp,a]])
    gamma = F(986,1000)
    searched = solve_discrete_lyapunov((np.asarray(phi,dtype=float)/float(gamma)).T,np.eye(8))
    # 浮点只搜索P；所有正定、范围和不变性结论随后由精确有理运算验证。
    lyap = exact_matrix(np.rint((searched+searched.T)*2**23)/2**24)
    factors = ldl(lyap)
    ldl(gamma**2*lyap-phi.T@lyap@phi)
    trace_inverse = sum(project(row,factors) for row in np.eye(8,dtype=int))
    c_bound = sqrt_upper(sum(lyap[i,i] for i in range(8))*trace_inverse)
    def norm_inf(mat):
        return max(sum(abs(x) for x in row) for row in mat)
    alpha = norm_inf(cp)+F(3,2)
    gamma_input = np.vstack((bp@d,b))
    # 声明初始域：物理/控制8维联合P范数<=R，包含固定fixture的两者同初态。
    z0 = np.array([F(x,SCALE) for x in initial]*2,dtype=object)
    disturbance = np.block([[bp@d/(2*SCALE),np.zeros((4,4),dtype=int)],
                            [b/(2*SCALE),np.eye(4,dtype=int)*F(3,2*SCALE)]])
    noise = sqrt_upper(max(v@lyap@v for v in
                          (disturbance@np.array(signs,dtype=object) for signs in product((-1,1),repeat=6))))
    needed_radius = max(sqrt_upper(z0@lyap@z0),noise/(1-gamma))
    radius = F(ceil(needed_radius*1000)+1,1000)
    assert gamma*radius+noise <= radius and z0@lyap@z0 <= radius**2
    coordinate_bounds = [radius*sqrt_upper(project(row,factors)) for row in np.eye(8,dtype=int)]
    initial_inf_bound = max(coordinate_bounds)
    beta = SCALE*initial_inf_bound+norm_inf(gamma_input)/2+F(3,2)
    lemma_term = 4*alpha*beta*c_bound/(1-gamma)
    lemma_rhs = 24+64+2+floor_log2(lemma_term)
    assert P > 1 << lemma_rhs, ("paper equation14",lemma_rhs)
    raw_state_bounds = [ceil(radius*sqrt_upper(project(row,factors))*SCALE**2+
                             sum(abs(x) for x in b[i])*SCALE/2)
                        for i,row in enumerate(phi[4:])]
    output_row = np.concatenate(((d@cp)[0],c[0]))
    raw_output_bound = ceil(radius*sqrt_upper(project(output_row,factors))*SCALE**2+
                            sum(abs(x) for x in d[0])*SCALE/2)
    state_bounds = [ceil(coordinate_bounds[i]*SCALE) for i in range(4,8)]
    input_bounds = [ceil(radius*sqrt_upper(project(np.r_[row,np.zeros(4,dtype=int)],factors))*SCALE+F(1,2))
                    for row in cp]
    assert max(raw_state_bounds) < 1 << 60 and raw_output_bound < P//2
    assert max([*state_bounds,*input_bounds]) < 1 << 27
    certificate = dict(period_us=25000,controller_matrix_q16=matrix,initial_state_q16=initial,
        controller_sha256=controller_digest(matrix,initial).hex(),parameter_bits=24,
        gamma=str(gamma),c_upper=str(c_bound),radius=str(radius),disturbance_pnorm_upper=str(noise),
        lyapunov_matrix=[[str(v) for v in row] for row in lyap],
        phi_matrix=[[str(v) for v in row] for row in phi],exact_ldl_passed=True,
        invariant_domain="z^T P z <= R^2; ideal zero-delay linear 25ms plant; rounded measured position and angle",
        paper_equation14_rhs_integer=lemma_rhs,paper_equation14_passed=True,
        runtime_box_bits=28,box_raw_bounds=box_bound,
        invariant_raw_state_bounds=raw_state_bounds,invariant_raw_output_bound=raw_output_bound,
        invariant_state_q16_bounds=state_bounds,invariant_measurement_q16_bounds=input_bounds,
        fixture_initial_in_domain=True,
        model_scope="Quantized 25ms controller; exact rational certificate for stored binary64 plant matrices. No nonlinear, delay, saturation or real-plant claim.")
    (OUT/"controller-certificate.json").write_text(json.dumps(certificate,indent=2)+"\n")
    return matrix,initial,kat["measurements_q16"],certificate


def make_context(matrix, initial, session_id=bytes(range(96,128))):
    roots = {"GP1":bytes(range(32)),"GP2":bytes(range(32,64)),"G":bytes(range(64,96))}
    digest = controller_digest(matrix,initial)
    keys = {s["id"]:derive_key(roots[s["root"]],session_id,digest,s["id"]) for s in PROFILE["streams"]}
    assert len(set(keys.values())) == 5
    return keys,roots,session_id,digest


def protocol_round(matrix_shares, state_shares, measurement, keys, step):
    specs = PROFILE["streams"]
    p1,stat1 = field_words(keys[1],step,specs[0])
    p2,stat2 = field_words(keys[2],step,specs[1])
    # 模拟G与两板分别重现；字节流不借用另一角色数据。
    g1,_ = field_words(keys[1],step,specs[0])
    g2,_ = field_words(keys[2],step,specs[1])
    assert (g1,g2) == (p1,p2)
    y2,stat_y = field_words(keys[3],step,specs[2])
    assert y2 == field_words(keys[3],step,specs[2])[0]
    y1 = [(v-y) % P for v,y in zip(measurement,y2)]
    totals = bounded_masks(keys[4],step)
    u = [[*p1[:30]],[*p2[:30]]]
    v = [p1[30:36],p2[30:36]]
    w1 = p1[36:41]
    totalu = [(a+b)%P for a,b in zip(*u)]
    totalv = [(a+b)%P for a,b in zip(*v)]
    w2 = [(fused_dot(totalu[6*r:6*r+6],totalv)-w1[r])%P for r in range(5)]
    assert all((w1[r]+w2[r])%P == sum(totalu[6*r+j]*totalv[j] for j in range(6))%P for r in range(5))
    vector_shares = [state_shares[0]+y1,state_shares[1]+y2]
    e = [(matrix_shares[0][i]+matrix_shares[1][i]-u[0][i]-u[1][i])%P for i in range(30)]
    opened_v = [(vector_shares[0][j]+vector_shares[1][j]-v[0][j]-v[1][j])%P for j in range(6)]
    raw = [[],[]]
    for party in range(2):
        for row in range(5):
            er = e[6*row:6*row+6]
            left = [(u[party][6*row+j]+(er[j] if party==0 else 0))%P for j in range(6)]
            prefix = fused_dot(er+left[:4],v[party]+opened_v[:4])
            base = (prefix+(w1 if party==0 else w2)[row])%P
            result = fused_dot(left[4:],opened_v[4:],base)
            # 独立未拆前后缀的矩阵Beaver公式。
            direct = (sum(er[j]*v[party][j]+opened_v[j]*u[party][6*row+j]
                          +(er[j]*opened_v[j] if party==0 else 0) for j in range(6))
                      +(w1 if party==0 else w2)[row])%P
            assert result == direct
            raw[party].append(result)
    plain_matrix = [centered(a+b) for a,b in zip(*matrix_shares)]
    plain_state = [centered(a+b) for a,b in zip(*state_shares)]
    z = plain_state+measurement
    expected_raw = [sum(plain_matrix[6*r+j]*z[j] for j in range(6)) for r in range(5)]
    assert [centered(a+b) for a,b in zip(*raw)] == expected_raw
    next_shares = [[],[]]
    for i,(r,rp) in enumerate(totals):
        assert -(1 << 60) <= expected_raw[i] < 1 << 60
        first_masks = tuple(p1[41+2*i:43+2*i])
        second_masks = ((r-first_masks[0])%P,(rp-first_masks[1])%P)
        result,opened = truncate_pair([raw[0][i],raw[1][i]],[first_masks,second_masks])
        assert opened == expected_raw[i]+SCALE*r+rp+SCALE//2
        expected = (expected_raw[i]+rp+SCALE//2)//SCALE
        assert centered(sum(result)) == expected
        assert abs(expected-(expected_raw[i]+SCALE//2)//SCALE) <= 1
        for party in range(2):
            next_shares[party].append(result[party])
    return next_shares,dict(step=step,p1_words=[f"{x:032x}" for x in p1],
        p2_words=[f"{x:032x}" for x in p2],correction=[f"{x:032x}" for x in
        w2+[(total-p1[41+2*i+j])%P for i,pair in enumerate(totals) for j,total in enumerate(pair)]],
        bounded_masks=[[str(x) for x in pair] for pair in totals],
        measurement_p2=[f"{x:032x}" for x in y2],
        reconstructed_state=[centered(a+b) for a,b in zip(*next_shares)],
        output_q32=expected_raw[4],raw_state_q32=expected_raw[:4],
        stream_statistics={"p1":stat1,"p2":stat2,"measurement":stat_y,"bounded_masks_blocks":1})


def truncation_edges():
    rng = random.Random(12716)
    messages = [-(1 << 60),(1 << 60)-1,-65537,-65536,-32769,-32768,-1,0,1,32767,32768,65535,65536]
    rs = [-(1 << 108),(1 << 108)-1,0]
    rps = [-32768,-32767,-1,0,1,32766,32767]
    cases = list(product(messages,rs,rps))
    cases += [(rng.randrange(-(1 << 60),1 << 60),rng.randrange(-(1 << 108),1 << 108),rng.randrange(-32768,32768))
              for _ in range(5000)]
    for m,r,rp in cases:
        m1,r1,rp1 = [rng.randrange(P) for _ in range(3)]
        result,opened = truncate_pair([m1,(m-m1)%P],[(r1,rp1),((r-r1)%P,(rp-rp1)%P)])
        assert opened == m+SCALE*r+rp+SCALE//2
        assert centered(sum(result)) == (m+rp+SCALE//2)//SCALE
        assert abs(centered(sum(result))-(m+SCALE//2)//SCALE) <= 1
    return len(cases)


def failure_paths():
    spec = PROFILE["streams"][0]
    reject = lambda key,nonce,counter: bytes([255])*64
    stream = Stream(bytes(32),0,spec,block_function=reject)
    check_error("FIELD_REJECTION_EXHAUSTED",stream.field)
    assert stream.attempts == 4 and stream.blocks == 1 and stream.position == 64
    check_error("STREAM_POISONED",stream.field)
    # 每个元素前三个拒绝，第四个成功：命中有限最坏块数49。
    last_success = lambda key,nonce,counter: bytes([255])*48+(counter-1).to_bytes(16,"little")
    values,stats = field_words(bytes(32),0,spec,block_function=last_success)
    assert values == list(range(49)) and stats == dict(blocks=49,candidates=196,bytes=3136)
    for rejected in range(4):
        data = bytes([255])*16*rejected+bytes(64-16*rejected)
        s = Stream(bytes(32),0,spec,block_function=lambda *args: data)
        assert s.field() == 0 and s.attempts == rejected+1
    # 跨块拒绝：先接收3个，然后最后候选拒绝，下一块接收。
    s = Stream(bytes(32),0,spec,block_function=lambda k,n,c: bytes(48)+bytes([255])*16 if c==1 else bytes(64))
    assert [s.field() for _ in range(4)] == [0]*4 and s.blocks==2 and s.attempts==5
    for bad in (-1,1 << 64,True):
        check_error("STEP_RANGE",lambda bad=bad: Stream(bytes(32),bad,spec))
    check_error("STATIC_STEP",lambda: Stream(bytes(32),1,PROFILE["streams"][4]))
    check_error("STEP_WRAP",lambda: MaterialLedger((1 << 64)-1,2))
    check_error("SESSION_LENGTH",lambda: MaterialLedger(0,PROFILE["max_session_steps"]+1))
    ledger = MaterialLedger(100,5)
    for step in range(100,104):
        ledger.reserve(step)
        ledger.publish(step)
    check_error("WINDOW_FULL",lambda: ledger.reserve(104))
    check_error("CONSUME_STATE",lambda: ledger.consume(101))
    ledger.consume(100)
    check_error("CONSUME_STATE",lambda: ledger.consume(100))
    ledger.reserve(104)
    check_error("CONSUME_STATE",lambda: ledger.consume(104))
    check_error("MATERIAL_SEQUENCE",lambda: ledger.reserve(104))
    check_error("PUBLISH_STATE",lambda: ledger.publish(101))
    poisoned = MaterialLedger(0,2)
    # 已接受三个元素后连续拒绝四次，仍不得发布部分材料。
    partial_reject = lambda k,n,c: bytes(48)+bytes([255])*16 if c==1 else bytes([255])*64
    check_error("FIELD_REJECTION_EXHAUSTED",lambda: poisoned.generate(0,
        lambda: field_words(bytes(32),0,spec,block_function=partial_reject)))
    assert poisoned.failed and not poisoned.slots
    check_error("MATERIAL_SEQUENCE",lambda: poisoned.reserve(1))
    check_error("PUBLISH_STATE",lambda: poisoned.publish(0))
    raw_stream = Stream(bytes(32),0,PROFILE["streams"][3])
    assert len(raw_stream.read(64)) == 64
    check_error("STREAM_BYTES_EXHAUSTED",lambda: raw_stream.read(1))
    check_error("STREAM_POISONED",lambda: raw_stream.read(1))
    exhausted = Stream(bytes(32),0,spec)
    exhausted.counter = 1 << 32
    check_error("STREAM_BLOCK_EXHAUSTED",lambda: exhausted.read(16))
    return dict(rejection_first_second_third_fourth_success=True,four_rejections_fail_closed=True,
        partial_material_not_published=True,cross_block_cursor=True,step_wrap_rejected=True,
        session_cap_enforced=True,replay_and_double_consume_rejected=True,
        g_max_blocks_per_round=88,p1_max_blocks_per_round=49,p2_max_blocks_per_round=38)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write-vectors",action="store_true")
    args = parser.parse_args()
    OUT.mkdir(parents=True,exist_ok=True)
    summary = dict(passed=False,scope="candidate mathematical and stream contract only")
    try:
        summary["cryptographic_vectors"] = cryptographic_vectors()
        summary["parameters"] = parameters()
        matrix,initial,measurements,certificate = controller_certificate()
        keys,roots,session_id,digest = make_context(matrix,initial)
        other_keys,*_ = make_context(matrix,initial,bytes([0xa5])*32)
        assert all(keys[i] != other_keys[i] for i in keys)
        changed_hash = bytes([digest[0]^1])+digest[1:]
        assert keys[1] != derive_key(roots["GP1"],session_id,changed_hash,1)
        for spec in PROFILE["streams"][:3]:
            outputs = [field_words(keys[spec["id"]],step,spec)[0] for step in (0,1,(1 << 32),(1 << 64)-1)]
            assert len({tuple(v) for v in outputs}) == 4
        static,_ = field_words(keys[5],0,PROFILE["streams"][4])
        matrix_shares = [static[:30],[(v-s)%P for v,s in zip(matrix,static[:30])]]
        states = [static[30:],[(v-s)%P for v,s in zip(initial,static[30:])]]
        rounds = []
        for i,measurement in enumerate(measurements):
            states,row = protocol_round(matrix_shares,states,measurement,keys,(1 << 32)+i)
            rounds.append(row)
        vectors = dict(profile_sha256=PROFILE_DIGEST.hex(),controller_sha256=digest.hex(),
            public_test_only=True,roots={k:v.hex() for k,v in roots.items()},session_id=session_id.hex(),
            stream_keys={str(k):v.hex() for k,v in keys.items()},
            first_blocks={str(k):chacha_block(v,b"SC01"+struct.pack("<Q",0 if k==5 else 1 << 32),1).hex()
                          for k,v in keys.items()},
            static_p1=[f"{x:032x}" for x in static],rounds=rounds)
        if args.write_vectors:
            if VECTORS.exists():
                raise ContractError("VECTOR_FILE_EXISTS")
            VECTORS.write_text(json.dumps(vectors,indent=2)+"\n",encoding="utf-8")
        else:
            assert vectors == json.loads(VECTORS.read_text()), "frozen vector mismatch"
        summary["truncation_boundary_random_cases"] = truncation_edges()
        summary["failure_paths"] = failure_paths()
        # 小范围明文矩阵和带符号载荷、满域随机份额，检验融合公式而非仅24步夹具。
        rng = random.Random(2050)
        for i in range(128):
            m = [rng.randrange(-100000,100000) for _ in range(30)]
            x = [rng.randrange(-100000,100000) for _ in range(4)]
            ms = [rng.randrange(P) for _ in range(30)]
            xs = [rng.randrange(P) for _ in range(4)]
            protocol_round([ms,[(v-s)%P for v,s in zip(m,ms)]],
                           [xs,[(v-s)%P for v,s in zip(x,xs)]],
                           [rng.randrange(-100000,100000) for _ in range(2)],keys,1000+i)
        summary.update(passed=True,frozen_profile_sha256=PROFILE_DIGEST.hex(),
            frozen_vectors_sha256=sha256(VECTORS.read_bytes()).hexdigest(),
            controller_sha256=digest.hex(),public_replay_steps=24,public_replay_fields=120,
            random_matrix_protocol_cases=128,independent_plain_recurrence=True,
            paper_equation14_rhs=certificate["paper_equation14_rhs_integer"],
            invariant_raw_state_bounds=certificate["invariant_raw_state_bounds"],
            invariant_raw_output_bound=certificate["invariant_raw_output_bound"],
            production_firmware_changed=False,mcu_performance_verified=False)
    except Exception as error:
        summary["error"] = repr(error)
        raise
    finally:
        (OUT/"summary.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf-8")
        files=[Path(__file__),BOARD/"tests/m127_reference.py",BOARD/"tests/m127_profile.json",
               VECTORS,BOARD/"tests/cart_pole_25ms_kat.json",
               BOARD/"docs/M127_CHACHA20_PROTOCOL_V1.md",OUT/"controller-certificate.json",
               BOARD.parent/"secure_pid_hvac/configs/cart_pole_observer.yaml",
               BOARD.parent/"Client-Aided_Secure_Two-Party_Computation_of_Dynamic_Controllers.pdf"]
        files += sorted((BOARD.parent/"secure_pid_hvac/src/secure_control/scenarios/cart_pole").glob("*.py"))
        manifest={str(p.relative_to(BOARD.parent)):sha256(p.read_bytes()).hexdigest() for p in files if p.exists()}
        manifest["python"] = sys.version
        (OUT/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n",encoding="utf-8")
    print(json.dumps(summary,indent=2))


if __name__ == "__main__":
    main()
