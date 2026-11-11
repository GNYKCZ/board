# Last modified: 2026-11-08 12:21:33 UTC+8.
"""Generate the public G/P1/P2 SPI session, with correlated fresh U/V/W shares."""
from hashlib import sha256
import json
from pathlib import Path
import struct

BOARD = Path(__file__).resolve().parents[1]
DEST = BOARD / "Gateway/TEST"
Q = (1 << 255) - 19
IDENTITY = ("g-three-p25519-v1", "g-three-public-p25519-25ms-v1", "0")
DOMAIN = b"secure-control.seeded-material.v1\0"


import argparse

def generate(steps=24, *, ip570=False, shadow=False, drive=False):
    if drive and not shadow:
        raise ValueError('Drive requires live input')
    if shadow and not ip570:
        raise ValueError("Shadow validation requires IP570")
    if ip570 and steps != 4096:
        raise ValueError("The IP570 public fixture has 4096 steps")
    if steps not in (24, 4096):
        raise ValueError("Supported public experiments are 24 and 4096 steps")
    long_run = steps > 24
    suffix = "_long" if long_run else ""
    identity = (IDENTITY[0], IDENTITY[1] + "-4096", IDENTITY[2]) if long_run else IDENTITY
    from p25519_reference import (PROFILE, PROFILE_DIGEST, centered, block,
        controller_digest, derive_key, field_words, truncate_pair)
    profile_digest=PROFILE_DIGEST
    def split_dot(a, inputs, u, v, w):
        e=[(a[0][j]+a[1][j]-u[0][j]-u[1][j])%Q for j in range(6)]
        f=[(inputs[0][j]+inputs[1][j]-v[0][j]-v[1][j])%Q for j in range(6)]
        return [(w[p]+sum(e[j]*v[p][j]+f[j]*u[p][j]+(e[j]*f[j] if p==0 else 0)
                  for j in range(6)))%Q for p in range(2)]
    original = json.loads((BOARD / "tests/cart_pole_25ms_kat.json").read_text())
    oldq = int(original["modulus"])
    raw = bytes.fromhex(original["matrix_be_hex"])
    residues = [int.from_bytes(raw[i:i+16],"big") for i in range(0,len(raw),16)]
    matrix = [x if x<=oldq//2 else x-oldq for x in residues]
    assert all(sum(abs(value) for value in matrix[index:index+6]) * (1 << 31) < (1 << 60)
               for index in range(0,30,6)), "Public signed reference accumulator bound"
    initial=original["initial_state_q16"]
    period_us, output_limit = 25000, 10 << 32
    extra = {}
    kat_name = f"cart_pole_p25519{suffix}_kat.json"
    execution_profile = "p25519-long-ring-v1"
    if ip570:
        if shadow:
            model_raw = (BOARD/"tests/ip570_voltage_model.json").read_bytes()
            model = json.loads(model_raw)
            public = json.loads((DEST/"three_session_ip570.json").read_text())
            if sha256(model_raw).hexdigest() != public["plant_model_sha256"]:
                raise ValueError("IP570 model and public fixture differ")
            initial, samples = [0]*4, public["measurements_q16"][:24]
        else:
            from ip570_voltage_model import build, public_input
            model = build()
            model_raw = (json.dumps(model,indent=2)+"\n").encode()
            (BOARD/"tests/ip570_voltage_model.json").write_bytes(model_raw)
            initial, samples = public_input(model)
        matrix = [v for row in model['matrix_q16'] for v in row]
        original = dict(initial_state_q16=initial, measurements_q16=samples, dimensions=[4,2,1],
                        ell=16, security_parameter=64, period_us=20000, output_unit="V")
        suffix, kat_name = "_ip570", "ip570_p25519_long_kat.json"
        identity = (IDENTITY[0], "g-three-public-p25519-ip570-r20-v1", IDENTITY[2])
        period_us, output_limit = 20000, 6 << 32
        execution_profile = "p25519-ip570-voltage-long-v1"
        extra = dict(output_unit="V", plant_model_sha256=sha256(model_raw).hexdigest())
        if shadow:
            # Live modes provide their own startup estimation. These
            # alternate inputs are a host fixture, not the runtime source.
            initial = [0]*4
            original.update(initial_state_q16=initial,
                            measurements_q16=[[-y[0], -y[1]] for y in samples])
            identity = (IDENTITY[0], "g-three-ip570-shadow-r20-v1", IDENTITY[2])
            suffix, kat_name = "_ip570_shadow", "ip570_p25519_shadow_kat.json"
            execution_profile = "p25519-ip570-shadow-long-v1"
            extra.update(input_source="live", matrix_q16=model["matrix_q16"])
            if drive:
                from archive_gateway_records import drive_correction, drive_pwm
                from ip570_fixed_delay import build_quiet_trial
                design = build_quiet_trial(model)
                matrix = [v for line in design["matrix_q16"] for v in line]
                identity = (IDENTITY[0], 'g-three-ip570-drive-r20-d10-quiet-v6', IDENTITY[2])
                suffix, kat_name = '_ip570_drive', 'ip570_p25519_drive_kat.json'
                execution_profile = 'p25519-ip570-drive-long-v6'
                extra.update(design, drive_warmup_steps=0,
                             initial_state_source='m-first-sample-reduced-observer')
                output_limit = 128 << 32
    controller=controller_digest(matrix,initial,period_us=period_us)
    session_id=sha256(bytes(range(96,128))+(b"/ip570-drive-r20-d10-quiet-v6/4096" if drive else b"/ip570-shadow-r20/4096" if shadow else b"/ip570-r20/4096" if ip570 else b"/4096")).digest()
    assert all(sum(abs(value) for value in matrix[index:index+6]) * (1 << 31) < (1 << 60)
               for index in range(0,30,6)), "Public signed reference accumulator bound"
    roots={"GP1":bytes(range(32)),"GP2":bytes(range(32,64)),"G":bytes(range(64,96))}
    keys_all={s["id"]:derive_key(roots[s["root"]],session_id,controller,s["id"])
              for s in PROFILE["streams"]}
    keys=[keys_all[1],keys_all[2]]
    measurement_key=keys_all[3]
    mask_key=keys_all[4]
    def expand(key,step,count):
        return field_words(key,step,count)
    def words_hex(words):
        return b"".join((x%Q).to_bytes(32,"big") for x in words).hex()
    digests = [sha256(DOMAIN + json.dumps(
        ["sc-p25519-chacha20-v1", *identity, role, str(Q), [4,2,1],
         [16,16,16,16,16,16,32,16,32,32],64],separators=(",", ":")).encode()).digest() for role in (0,1)]
    minimal = sha256(b"minimal-wire-v1\0"+digests[0]+b"4").digest()
    binding = sha256(b"p2-spi2-compact123-v1\0"+minimal).digest()
    first = 1 << 32
    static1 = expand(keys_all[5],0,34)
    static2 = [(x-y)%Q for x,y in zip(matrix+original["initial_state_q16"],static1)]
    peers=[dict(role=i+1,key=keys[i].hex(),context_digest=digests[i].hex(),
                controller_share=words_hex(values[:30]),initial_state_share=words_hex(values[30:]),rounds=[])
           for i,values in enumerate((static1,static2))]
    rounds=[]; material=[]; randomness=[]
    states=[static1[30:],static2[30:]]
    plain_state=list(initial)
    largest_raw=0
    measurements = [original["measurements_q16"][index % 24] for index in range(steps)]
    for index,measurement in enumerate(measurements):
        step=first+index
        words=[expand(keys[0],step,49),expand(keys[1],step,36)]
        v=[row[30:36] for row in words]
        y2=expand(measurement_key,step,2)
        inputs=[states[0]+[(y-z)%Q for y,z in zip(measurement,y2)],states[1]+y2]
        raw_masks=block(mask_key,step,1)
        if not long_run:
            randomness.append(raw_masks.hex())
        mask_pairs=[]
        for row in range(4):
            r=(int.from_bytes(raw_masks[16*row:16*row+14],"little")&((1<<109)-1))-(1<<108)
            rp=int.from_bytes(raw_masks[16*row+14:16*row+16],"little")-(1<<15)
            mask_pairs.append((r,rp))
        correction=[]
        next_states=[[],[]]
        plain_next=[]
        for row in range(5):
            round_matrix = matrix
            u=[word[6*row:6*row+6] for word in words]
            a=[part[6*row:6*row+6] for part in (static1,static2)]
            w1=words[0][36+row]
            w2=(sum((u[0][j]+u[1][j])*(v[0][j]+v[1][j]) for j in range(6))-w1)%Q
            correction.append(w2)
            shares=split_dot(a,inputs,u,v,[w1,w2])
            raw=sum(x*y for x,y in zip(round_matrix[6*row:6*row+6],plain_state+measurement))
            largest_raw=max(largest_raw,abs(raw))
            assert centered(sum(shares))==raw
            if row<4:
                assert -(1<<60)<=raw<1<<60
                first_mask=words[0][41+2*row:43+2*row]
                other_mask=[(x-y)%Q for x,y in zip(mask_pairs[row],first_mask)]
                out=truncate_pair(shares,[first_mask,other_mask])
                expected=(raw+mask_pairs[row][1]+32768)//65536
                assert centered(sum(out))==expected
                plain_next.append(expected)
                for role in (0,1):
                    next_states[role].append(out[role])
            else:
                assert abs(raw)<=output_limit, (index,raw)
                rounds.append(dict(step=step,state_be_hex=[words_hex([x]) for x in plain_next],
                                   output_be_hex=words_hex([raw])))
                if drive:
                    supply_mv = (12000, 7000, 14000)[index % 3]
                    pwm = drive_pwm(raw, supply_mv)
                    delta = drive_correction(raw, pwm, supply_mv,
                        gain_q30=design['drive_correction_q30'], pending_r=plain_next[2])
                    rounds[-1].update(applied_pwm=pwm, supply_mv=supply_mv)
                    plain_next = [x + d for x, d in zip(plain_next, delta)]
                    next_states[0] = [(x + d) % Q for x, d in zip(next_states[0], delta)]
        for row,(r,rp) in enumerate(mask_pairs):
            correction.extend([(r-words[0][41+2*row])%Q,(rp-words[0][42+2*row])%Q])
        if not long_run:
            material.append(words_hex(correction))
            for role in (0,1):
                peers[role]["rounds"].append(dict(step=step,words=words_hex(words[role])))
        states,plain_state=next_states,plain_next
    kat=dict(original,modulus=str(Q),matrix_be_hex=words_hex(matrix),controller_sha256=controller.hex(),
             first_step=first,rounds=rounds,measurements_q16=measurements,material_profile=profile_digest.hex())
    if ip570:
        kat.update(extra, max_public_fixture_raw_q32=largest_raw)
    (BOARD/"tests"/kat_name).write_text(json.dumps(kat,indent=2)+"\n")
    profile = dict(schema=4,execution_profile=execution_profile,topology="g-usart2-p1-spi2-p2-v1",identity=identity,first_step=first,
                   steps=steps,period_us=period_us,modulus=str(Q),controller_sha256=kat["controller_sha256"],
                   material_profile=profile_digest.hex(),public_test_only=True,
                   binding=binding.hex(),dealer_keys=[key.hex() for key in keys],
                   measurement_key=measurement_key.hex(),mask_key=mask_key.hex(),random_input=randomness,
                   measurements_q16=kat["measurements_q16"],expected_rounds=rounds,
                   output_limit_q32=output_limit,parties=peers,correction=material,**extra)
    digest = sha256(json.dumps(profile, sort_keys=True, separators=(",", ":")).encode()).digest()
    boot = [sha256(b"g-three-boot-v1\0" + digest + bytes([role])).digest() for role in (1,2)]
    profile["manifest_sha256"] = digest.hex()
    profile["boot_fingerprints"] = [value.hex() for value in boot]
    DEST.mkdir(parents=True, exist_ok=True)
    (DEST / f"three_session{suffix}.json").write_text(json.dumps(profile, indent=2) + "\n")

    def c_bytes(raw):
        return "{" + ",".join(f"0x{x:02x}" for x in raw) + "}"
    lines = ["/* Public test-only correlated session. Generated by export_gateway_session.py. */"]
    for label, value in zip(("run", "identity", "epoch"), identity):
        lines.append(f"static const char three_{label}[] = {json.dumps(value)};")
    lines += [
        f"static const uint64_t three_first = {first}ULL;",
        "static const uint8_t three_keys[2][32] = {" + ",".join(c_bytes(k) for k in keys) + "};",
        "static const uint8_t three_measurement_key[32] = " + c_bytes(measurement_key) + ";",
        "static const uint8_t three_binding[32] = " + c_bytes(binding) + ";",
        "static const uint8_t three_manifest[32] = " + c_bytes(digest) + ";",
        "static const uint8_t three_controller[32] = " + c_bytes(bytes.fromhex(kat["controller_sha256"])) + ";",
        "static const uint8_t three_boot[2][32] = {" + ",".join(c_bytes(k) for k in boot) + "};",
        "static const uint8_t three_mask_key[32] = " + c_bytes(mask_key) + ";",
        "static const int32_t three_y[24][2] = {" + ",".join("{" + ",".join(map(str,y)) + "}" for y in original["measurements_q16"]) + "};",
        "static const int64_t three_expected[24] = {" + ",".join(str(
            (lambda value: value if value <= Q//2 else value-Q)(int(row["output_be_hex"],16))) + "LL" for row in kat["rounds"][-24:]) + "};",
    ]
    if long_run:
        assert all(-(1 << 31) <= value < (1 << 31) for value in matrix)
        lines += ["static const int32_t three_matrix[5][6] = {" + ",".join(
            "{" + ",".join(map(str,matrix[index:index+6])) + "}" for index in range(0,30,6)) + "};",
            "static const int32_t three_initial[4] = {" + ",".join(map(str,initial)) + "};"]
    (DEST / f"three_session{suffix}.inc").write_text("\n".join(lines) + "\n", encoding="ascii")
    lines = ["/* Public three-board profile, generated from the same manifest as G. */"]
    lines += ["static const uint8_t peer_manifest[32] = " + c_bytes(digest) + ";",
              "static const uint8_t peer_binding[32] = " + c_bytes(binding) + ";",
              "static const uint8_t peer_measurement_key[32] = " + c_bytes(measurement_key) + ";",
              f"static const uint64_t peer_first = {first}ULL;"]
    for role in (0, 1):
        lines.append("#if BOARD_ROLE_P1" if role == 0 else "#else")
        lines += [
            "static const uint8_t peer_initial_bytes[] = " + c_bytes(
                bytes.fromhex(peers[role]["controller_share"] + peers[role]["initial_state_share"])) + ";",
            "static const uint8_t peer_seed_key[32] = " + c_bytes(keys[role]) + ";",
            "static const uint8_t peer_seed_digest[32] = " + c_bytes(digests[role]) + ";",
            "static const uint8_t peer_boot_fingerprint[32] = " + c_bytes(boot[role]) + ";",
        ]
    lines.append("#endif")
    (BOARD / f"Platform/peer_profile{suffix}.inc").write_text("\n".join(lines) + "\n", encoding="ascii")
    if drive:
        def initializer(values):
            if isinstance(values, list):
                return '{' + ', '.join(map(initializer, values)) + '}'
            return str(values)
        header = ['/* Generated by export_gateway_session.py from the IP570 fixed-delay design. */',
                  '#define IP570_APPLY_DELAY_US ' + str(design['apply_delay_us']) + 'U',
                  '#define IP570_ANGLE_INTERVAL_US ' + str(design['angle_sample_interval_us']) + 'U',
                  '#define IP570_ANGLE_COUNT ' + str(design['angle_average_count']) + 'U',
                  '#define IP570_SUPPLY_INTERVAL_US ' + str(design['supply_sample_interval_us']) + 'U',
                  '#define IP570_SUPPLY_COUNT ' + str(design['supply_average_count']) + 'U',
                  '#define IP570_PREARM_AP_Q16 ' + initializer(design['prearm_predict_q16']),
                  '#if THREE_BOARD_IP570_VENDOR_MATCH == 4',
                  '#include "prearm_observer_ip570_obs24.h"',
                  '#elif THREE_BOARD_IP570_VENDOR_MATCH',
                  '#include "prearm_observer_ip570_vendor_match.h"',
                  '#else',
                  '#define IP570_OBSERVER_J_Q16 ' + initializer(design['observer_j_q16']),
                  '#define IP570_DRIVE_CORRECTION_Q30 ' + initializer(design['drive_correction_q30']),
                  '#endif']
        assert (BOARD/'motor/REMOTE/prearm_observer_ip570.h').read_text() == '\n'.join(header)+'\n'
        from export_records_kat import render
        (BOARD/'Common/test_records_ip570_drive_kat.inc').write_text(
            render(ip570=True, drive=True), encoding='ascii')
    if ip570 and not shadow:
        m_lines = ["/* Public IP570 fixture generated with the M127 session. */",
                   "static const int32_t mr_public_y[24][2] = {" + ",".join(
                       "{" + ",".join(map(str,y)) + "}" for y in original["measurements_q16"]) + "};"]
        (BOARD/"motor/REMOTE/public_vectors_ip570.h").write_text("\n".join(m_lines)+"\n",encoding="ascii")
    print(f"Generated one G/P1/P2 manifest, {steps} verified correlated groups and public expected outputs")
    return profile


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--steps", type=int, choices=(24,4096), default=24)
    parser.add_argument("--ip570", action="store_true")
    parser.add_argument("--shadow", action="store_true")
    parser.add_argument("--drive", action="store_true")
    args=parser.parse_args()
    generate(args.steps,ip570=args.ip570,shadow=args.shadow,drive=args.drive)
