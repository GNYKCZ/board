"""Generate the public G/P1/P2 SPI session, with correlated fresh U/V/W shares."""
from hashlib import sha256
import sys
import json
from pathlib import Path
import struct

BOARD = Path(__file__).resolve().parents[1]
DEST = BOARD / "Gateway/TEST"
Q = (1 << 255) - 19
IDENTITY = ("g-three-p25519-v1", "g-three-public-p25519-25ms-v1", "0")
DOMAIN = b"secure-control.seeded-material.v1\0"


def generate():
    from m127_reference import chacha_block, hkdf
    sys.path.insert(0,str(BOARD/"experiments/p25519"))
    from reference import centered, candidates, split_dot, truncate_pair
    profile_digest=sha256(b"sc-p25519-chacha20-v1").digest()
    original = json.loads((BOARD / "tests/cart_pole_25ms_kat.json").read_text())
    oldq = int(original["modulus"])
    raw = bytes.fromhex(original["matrix_be_hex"])
    residues = [int.from_bytes(raw[i:i+16],"big") for i in range(0,len(raw),16)]
    matrix = [x if x<=oldq//2 else x-oldq for x in residues]
    initial=original["initial_state_q16"]
    controller=sha256(b"SC-P25519-v1/controller\0"+struct.pack("<IBBB",25000,4,2,1)+
                      b"".join(x.to_bytes(32,"big",signed=True) for x in matrix+initial)).digest()
    session_id=sha256(b"P25519 public three-board replay").digest()
    salt=sha256(b"SC-P25519-v1/salt\0"+session_id).digest()
    keys_all={i:hkdf(bytes([i])*32,salt,b"SC-P25519-v1/key\0"+profile_digest+controller+bytes([i]))
              for i in range(1,6)}
    keys=[keys_all[1],keys_all[2]]
    measurement_key=keys_all[3]
    mask_key=keys_all[4]
    def block(key,step,counter):
        return chacha_block(key,b"SC25"+struct.pack("<Q",step),counter)
    def expand(key,step,count):
        return candidates((block(key,step,i) for i in range(1,2*count+1)),count)
    def words_hex(words):
        return b"".join((x%Q).to_bytes(32,"big") for x in words).hex()
    digests = [sha256(DOMAIN + json.dumps(
        ["sc-p25519-chacha20-v1", *IDENTITY, role, str(Q), [4,2,1],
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
    for index,measurement in enumerate(original["measurements_q16"]):
        step=first+index
        words=[expand(keys[0],step,49),expand(keys[1],step,36)]
        v=[row[30:36] for row in words]
        y2=expand(measurement_key,step,2)
        inputs=[states[0]+[(y-z)%Q for y,z in zip(measurement,y2)],states[1]+y2]
        raw_masks=block(mask_key,step,1)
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
            u=[word[6*row:6*row+6] for word in words]
            a=[part[6*row:6*row+6] for part in (static1,static2)]
            w1=words[0][36+row]
            w2=(sum((u[0][j]+u[1][j])*(v[0][j]+v[1][j]) for j in range(6))-w1)%Q
            correction.append(w2)
            shares=split_dot(a,inputs,u,v,[w1,w2])
            raw=sum(x*y for x,y in zip(matrix[6*row:6*row+6],plain_state+measurement))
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
                rounds.append(dict(step=step,state_be_hex=[words_hex([x]) for x in plain_next],
                                   output_be_hex=words_hex([raw])))
        for row,(r,rp) in enumerate(mask_pairs):
            correction.extend([(r-words[0][41+2*row])%Q,(rp-words[0][42+2*row])%Q])
        material.append(words_hex(correction))
        for role in (0,1):
            peers[role]["rounds"].append(dict(step=step,words=words_hex(words[role])))
        states,plain_state=next_states,plain_next
    kat=dict(original,modulus=str(Q),matrix_be_hex=words_hex(matrix),controller_sha256=controller.hex(),
             first_step=first,rounds=rounds,material_profile=profile_digest.hex())
    (BOARD/"tests/cart_pole_p25519_kat.json").write_text(json.dumps(kat,indent=2)+"\n")
    profile = dict(schema=4,execution_profile="p25519-duplex-local-record-v1",topology="g-usart2-p1-spi2-p2-v1",identity=IDENTITY,first_step=first,
                   steps=24,period_us=25000,modulus=str(Q),controller_sha256=kat["controller_sha256"],
                   material_profile=profile_digest.hex(),public_test_only=True,
                   binding=binding.hex(),dealer_keys=[key.hex() for key in keys],
                   measurement_key=measurement_key.hex(),mask_key=mask_key.hex(),random_input=randomness,
                   measurements_q16=kat["measurements_q16"],expected_rounds=rounds,
                   output_limit_q32=10<<32,parties=peers,correction=material)
    digest = sha256(json.dumps(profile, sort_keys=True, separators=(",", ":")).encode()).digest()
    boot = [sha256(b"g-three-boot-v1\0" + digest + bytes([role])).digest() for role in (1,2)]
    profile["manifest_sha256"] = digest.hex()
    profile["boot_fingerprints"] = [value.hex() for value in boot]
    DEST.mkdir(parents=True, exist_ok=True)
    (DEST / "three_session.json").write_text(json.dumps(profile, indent=2) + "\n")

    def c_bytes(raw):
        return "{" + ",".join(f"0x{x:02x}" for x in raw) + "}"
    lines = ["/* Public test-only correlated session. Generated by export_gateway_session.py. */"]
    for label, value in zip(("run", "identity", "epoch"), IDENTITY):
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
        "static const int32_t three_y[24][2] = {" + ",".join("{" + ",".join(map(str,y)) + "}" for y in kat["measurements_q16"]) + "};",
        "static const int64_t three_expected[24] = {" + ",".join(str(
            (lambda value: value if value <= Q//2 else value-Q)(int(row["output_be_hex"],16))) + "LL" for row in kat["rounds"]) + "};",
    ]
    (DEST / "three_session.inc").write_text("\n".join(lines) + "\n", encoding="ascii")
    lines = ["/* Public three-board profile, generated from the same manifest as G. */"]
    lines += ["static const uint8_t peer_manifest[32] = " + c_bytes(digest) + ";",
              "static const uint8_t peer_binding[32] = " + c_bytes(binding) + ";",
              "static const uint8_t peer_measurement_key[32] = " + c_bytes(measurement_key) + ";",
              f"static const uint64_t peer_first = {first}ULL;"]
    for role in (0, 1):
        lines.append("#if BOARD_ROLE_P1" if role == 0 else "#else")
        lines += [
            "static const uint8_t peer_initial_bytes[1088] = " + c_bytes(
                bytes.fromhex(peers[role]["controller_share"] + peers[role]["initial_state_share"])) + ";",
            "static const uint8_t peer_seed_key[32] = " + c_bytes(keys[role]) + ";",
            "static const uint8_t peer_seed_digest[32] = " + c_bytes(digests[role]) + ";",
            "static const uint8_t peer_boot_fingerprint[32] = " + c_bytes(boot[role]) + ";",
        ]
    lines.append("#endif")
    (BOARD / "Platform/peer_profile.inc").write_text("\n".join(lines) + "\n", encoding="ascii")
    print("Generated one G/P1/P2 manifest, 24 correlated groups and public expected outputs")
    return profile


if __name__ == "__main__":
    generate()
