"""Generate the sealed and experimental three-state IP570 fixtures."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

from p25519_reference import field_words

BOARD = Path(__file__).resolve().parents[1]
SOURCE = BOARD / "Gateway/TEST/three_session_ip570_drive.json"
DOMAIN = b"ip570-drive-state3-v1"
KEEP = (0, 1, 2, 4)
# Vendor Q/R ratios at R=3, with the delayed-input state in the fifth slot.
VENDOR_AUG_Q = (18000, 0, 6000, 0, 0)
# Fit the steady and first-sample voltage slopes with the existing 10 ms delay.
VENDOR_MATCH_Q = (23700, 0, 20, 0, 0)
VENDOR_MATCH_QX22000_Q = (22000, *VENDOR_MATCH_Q[1:])
VENDOR_MATCH_DECAY = (19.8, 19.8)
VENDOR_MATCH_PROFILE = 0x4950443D
REQUEST_ONLY_PROFILE = 0x4950443E
OBSERVER_24_PROFILE = 0x4950443F
M_NETDRIVE_PROFILE = 0x49504440
OBSERVER_24_DECAY = (24.0, 24.0)
VENDOR_MATCH_OBSERVER_KEYS = ("observer_j_q16", "drive_correction_q30")


def digest(data):
    return sha256(data).digest()


def cbytes(data):
    return "{" + ",".join(f"0x{byte:02x}" for byte in data) + "}"


def retune_name(qx38000, s0, vendor_aug, bdf2=False, qx24000_r32=False, qx20000=False,
                s4=False, qomega400_s4=False, vendor_match=False, vendor_match_qx22000=False):
    if sum((qx38000, s0, vendor_aug, bdf2, qx24000_r32, qx20000, s4, qomega400_s4,
            vendor_match, vendor_match_qx22000)) > 1:
        raise ValueError("Choose a single three-state retune")
    if vendor_match_qx22000:
        return "vendor_match_qx22000"
    if vendor_match:
        return "vendor_match"
    if qomega400_s4:
        return "qomega400_s4"
    if s4:
        return "s4"
    if qx20000:
        return "qx20000"
    if qx24000_r32:
        return "qx24000_r32"
    return "bdf2" if bdf2 else "vendor_aug" if vendor_aug else "s0" if s0 else "qx38000" if qx38000 else ""


def retune_parameters(profile, name):
    if name in ("vendor_match", "vendor_match_qx22000"):
        q = VENDOR_MATCH_QX22000_Q if name == "vendor_match_qx22000" else VENDOR_MATCH_Q
        profile.update(lqr_q_diagonal=list(q), lqr_r=3.0,
                       voltage_change_weight=0.5, observer_decay_per_second=list(VENDOR_MATCH_DECAY))
    elif name == "vendor_aug":
        profile["lqr_q_diagonal"] = list(VENDOR_AUG_Q)
    elif name == "qx38000":
        profile["lqr_q_diagonal"][0] = 38000
    elif name == "qx24000_r32":
        profile["lqr_q_diagonal"][0] = 24000
        profile["lqr_r"] = 3.2
    elif name == "qx20000":
        profile["lqr_q_diagonal"][0] = 20000
    if name in ("s0", "vendor_aug"):
        profile["voltage_change_weight"] = 0.0
    elif name in ("s4", "qomega400_s4"):
        profile["voltage_change_weight"] = 4.0
    if name == "qomega400_s4":
        profile["lqr_q_diagonal"][3] = 400


def retune(name, *, observer_24=False, r4=False):
    from ip570_fixed_delay import build_fixed_delay, with_effective_motor

    baseline = json.loads(SOURCE.read_text())
    plant = json.loads((BOARD / "tests/ip570_voltage_model.json").read_text())
    plant = with_effective_motor(plant, baseline["effective_velocity_damping_per_s"],
                                 baseline["effective_drive_accel_per_v"])
    retune_parameters(baseline, name)
    if observer_24:
        baseline["observer_decay_per_second"] = OBSERVER_24_DECAY
    if r4:
        baseline["lqr_r"] = 4.0
    design = build_fixed_delay(plant, lqr_q=baseline["lqr_q_diagonal"], lqr_r=baseline["lqr_r"],
                               voltage_change_weight=baseline["voltage_change_weight"],
                               observer_decay=baseline["observer_decay_per_second"])
    for key in ("prearm_predict_q16", "apply_delay_us"):
        assert design[key] == baseline[key], key
    if observer_24:
        name += "_obs24"
    elif name == "vendor_match_qx22000":
        previous = json.loads((BOARD / "tests/ip570_state3_vendor_match.json").read_text())
        assert all(design[key] == previous[key] for key in VENDOR_MATCH_OBSERVER_KEYS)
        if r4:
            name += "_r4"
    elif name != "vendor_match":
        assert all(design[key] == baseline[key] for key in VENDOR_MATCH_OBSERVER_KEYS)
    matrix_path = BOARD / f"tests/ip570_state3_{name}.json"
    data = design["matrix_q16"]
    if name == "vendor_match" or observer_24:
        data = {key: design[key] for key in ("matrix_q16", *VENDOR_MATCH_OBSERVER_KEYS)}
    matrix_path.write_text(json.dumps(data, indent=2) + "\n", encoding="ascii")


def drive_expected_rounds(profile, rows):
    from archive_gateway_records import drive_correction, drive_pwm
    from p25519_reference import bounded_masks

    q = int(profile["modulus"])
    key = bytes.fromhex(profile["mask_key"])
    state = [0] * 3
    for index, measurement in enumerate(profile["measurements_q16"]):
        step = profile["first_step"] + index
        dots = [sum(a*b for a, b in zip(row, state + measurement)) for row in rows]
        masks = bounded_masks(key, step)
        state = [(value + masks[i][1] + 32768) // 65536 for i, value in enumerate(dots[:3])]
        request = dots[3]
        supply = (12000, 7000, 14000)[index % 3]
        pwm = drive_pwm(request, supply, limit_q32=profile.get("drive_voltage_limit_q32", 23 << 31))
        yield dict(step=step, state_be_hex=[f"{value % q:064x}" for value in state],
                   output_be_hex=f"{request % q:064x}", applied_pwm=pwm, supply_mv=supply)
        correction = drive_correction(request, pwm, supply,
                                      gain_q30=profile["drive_correction_q30"][:3], pending_r=state[2])
        state = [value + delta for value, delta in zip(state, correction)]


def project(*, qx38000=False, s0=False, vendor_aug=False, bdf2=False, qx24000_r32=False,
            qx20000=False, s4=False, qomega400_s4=False, vendor_match=False, vendor_match_qx22000=False,
            request_only=False, observer_24=False, r4=False, m_netdrive=False):
    name = retune_name(qx38000, s0, vendor_aug, bdf2, qx24000_r32, qx20000, s4, qomega400_s4,
                       vendor_match, vendor_match_qx22000)
    profile = json.loads(SOURCE.read_text())
    assert profile["public_test_only"] is True
    domain = f"ip570-drive-state3-{name.replace('_', '-')}-v1".encode("ascii") if name else DOMAIN
    if bdf2:
        domain = b"ip570-drive-state3-bdf2-v2"
    if request_only:
        if not vendor_match_qx22000:
            raise ValueError("Request-only mode requires --vendor-match-qx22000")
        domain = b"ip570-drive-state3-vendor-match-qx22000-request-only-v1"
    if observer_24:
        if not request_only:
            raise ValueError("Observer 24 requires request-only mode")
        domain = domain.removesuffix(b"-v1") + b"-obs24-v1"
        name += "_obs24"
    if r4:
        if not request_only or observer_24:
            raise ValueError("R=4 requires request-only mode with the baseline observer")
        domain = domain.removesuffix(b"-v1") + b"-r4-v1"
        name += "_r4"
    if m_netdrive:
        if not request_only or observer_24 or r4:
            raise ValueError("M net drive requires the request-only base variant")
        if m_netdrive in (22500, 26480):
            domain = f"ip570-drive-state3-m-netdrive-qx{m_netdrive}-v1".encode("ascii")
            name = f"m_netdrive_qx{m_netdrive}"
        else:
            domain = b"ip570-drive-state3-m-netdrive-qx19500-v1"
            name = "m_netdrive"
    matrix_path = BOARD / f"tests/ip570_state3_{name}.json" if name else None
    matrix = json.loads(matrix_path.read_text()) if matrix_path else profile["matrix_q16"]
    if vendor_match or vendor_match_qx22000:
        observer = (json.loads((BOARD / "tests/ip570_state3_vendor_match.json").read_text())
                    if vendor_match_qx22000 and not observer_24 else matrix)
        profile.update({key: observer[key] for key in VENDOR_MATCH_OBSERVER_KEYS},
                       transport_profile=VENDOR_MATCH_PROFILE)
    if m_netdrive:
        profile.update({key: matrix[key] for key in (
            "lqr_q_diagonal", "lqr_r", "voltage_change_weight", "observer_decay_per_second",
            "observer_j_q16", "prearm_predict_q16", "actuator_ff_limit_mv")})
    if vendor_match or observer_24 or m_netdrive:
        matrix = matrix["matrix_q16"]
    if request_only:
        profile.update(transport_profile=OBSERVER_24_PROFILE if observer_24 else REQUEST_ONLY_PROFILE,
                       drive_voltage_limit_q32=12 << 32,
                       drive_correction_q30=[0, 0, 0, 0])
    if m_netdrive:
        profile["transport_profile"] = M_NETDRIVE_PROFILE
        if m_netdrive in (22500, 26480):
            # This weight-only trial must remain compatible with the flashed M.
            m_baseline = json.loads((BOARD / "tests/ip570_state3_m_netdrive.json").read_text())
            assert all(profile[key] == m_baseline[key] for key in (
                "observer_j_q16", "prearm_predict_q16", "actuator_ff_limit_mv"))
    assert len(matrix) == 5 and all(len(row) == 6 and row[3] == 0 for row in matrix)
    assert not any(matrix[3]) and profile["drive_correction_q30"][3] == 0
    rows = [[matrix[r][c] for c in (0, 1, 2, 4, 5)] for r in KEEP]
    if bdf2:
        profile.update(transport_profile=0x4950443C, drive_correction_q30=[0, 0, 1 << 30, 0])
        for key in ('observer_j_q16', 'observer_decay_per_second', 'lqr_q_diagonal', 'lqr_r', 'voltage_change_weight'):
            profile.pop(key, None)
    if matrix_path:
        retune_parameters(profile, name.removesuffix("_obs24").removesuffix("_r4"))
        if observer_24:
            profile["observer_decay_per_second"] = list(OBSERVER_24_DECAY)
        if r4:
            profile["lqr_r"] = 4.0
        assert rows[2] == rows[3]
        bound = 1 << (63 if bdf2 else 60)
        assert all(sum(map(abs, row)) * (1 << 31) < bound for row in rows)
        profile["expected_rounds"] = list(drive_expected_rounds(profile, rows))
        # This metric belongs to the sealed controller. Derive it separately for the retune.
        profile.pop("quantized_closed_loop_radius", None)
    flat = [value for row in rows for value in row]
    initial = [0] * 3
    # Version the identity and hash exactly the 4x5 coefficients plus three initial states.
    def words(values):
        return b"".join((v % q).to_bytes(32, "big") for v in values)

    q = int(profile["modulus"])
    controller = digest(domain + profile["period_us"].to_bytes(4, "big") + words(flat + initial))
    identity = [profile["identity"][0], domain.decode(), profile["identity"][2]]
    dealer_keys = [digest(domain + bytes.fromhex(key)) for key in profile["dealer_keys"]]
    measurement = digest(domain + bytes.fromhex(profile["measurement_key"]))
    # Match the existing wire binding envelope. The distinct identity and
    # boot manifest make the three-state profile incompatible with legacy peers.
    contexts = [digest(b"secure-control.seeded-material.v1\0" + json.dumps(
        ["sc-p25519-chacha20-v1", *identity, role, str(q), [4, 2, 1],
         [16, 16, 16, 16, 16, 16, 32, 16, 32, 32], 64], separators=(",", ":")).encode())
        for role in (0, 1)]
    minimal = digest(b"minimal-wire-v1\0" + contexts[0] + b"4")
    binding = digest(b"p2-spi2-compact123-v1\0" + minimal)
    seed = digest(domain + b"/static")
    share1 = field_words(seed, 0, len(flat + initial))
    share2 = [(a - b) % q for a, b in zip(flat + initial, share1)]
    peers = []
    for role, share, key in zip((1, 2), (share1, share2), dealer_keys):
        peers.append(dict(role=role, key=key.hex(), context_digest=contexts[role-1].hex(),
                          controller_share=words(share[:len(flat)]).hex(),
                          initial_state_share=words(share[len(flat):]).hex(), rounds=[]))
    profile.pop("manifest_sha256")
    profile.pop("boot_fingerprints")
    profile.update(identity=identity, execution_profile=domain.decode(), state_dim=3,
                   matrix_q16=rows, drive_correction_q30=profile["drive_correction_q30"][:3],
                   controller_sha256=controller.hex(), material_profile=digest(domain + b"/material").hex(),
                   binding=binding.hex(), parties=peers, dealer_keys=[key.hex() for key in dealer_keys],
                   measurement_key=measurement.hex())
    # Keep the same public truncation stream so the first three rows retain
    # bit-identical rounding. The retained-record schema keeps its zero slot.
    manifest = digest(json.dumps(profile, sort_keys=True, separators=(",", ":")).encode())
    boot = [digest(b"g-three-boot-v1\0" + manifest + bytes([role])) for role in (1, 2)]
    profile.update(manifest_sha256=manifest.hex(), boot_fingerprints=[b.hex() for b in boot])
    return profile


def generate(*, qx38000=False, s0=False, vendor_aug=False, bdf2=False, qx24000_r32=False,
             qx20000=False, s4=False, qomega400_s4=False, vendor_match=False, vendor_match_qx22000=False,
             request_only=False, observer_24=False, r4=False, m_netdrive=False):
    profile = project(qx38000=qx38000, s0=s0, vendor_aug=vendor_aug, bdf2=bdf2,
                      qx24000_r32=qx24000_r32, qx20000=qx20000, s4=s4,
                      qomega400_s4=qomega400_s4, vendor_match=vendor_match,
                      vendor_match_qx22000=vendor_match_qx22000, request_only=request_only,
                      observer_24=observer_24, r4=r4, m_netdrive=m_netdrive)
    name = retune_name(qx38000, s0, vendor_aug, bdf2, qx24000_r32, qx20000, s4, qomega400_s4,
                       vendor_match, vendor_match_qx22000)
    suffix = f"_{name}" if name else ""
    if request_only:
        suffix += "_request_only"
    if observer_24:
        suffix += "_obs24"
    if r4:
        suffix += "_r4"
    if m_netdrive:
        suffix = f"_m_netdrive_qx{m_netdrive}" if m_netdrive in (22500, 26480) else "_m_netdrive"
    first = profile["first_step"]
    shared = dict(manifest=profile["manifest_sha256"], binding=profile["binding"],
                  measurement_key=profile["measurement_key"])

    def fields(prefix, values):
        return [f"static const uint8_t {prefix}_{name}[32] = {cbytes(bytes.fromhex(value))};"
                for name, value in values.items()]

    keys = lambda values: "{" + ",".join(cbytes(bytes.fromhex(v)) for v in values) + "}"
    array = lambda values: "{" + ",".join(map(str, values)) + "}"
    header = ["/* Public fixture generated by tests/export_ip570_state3.py. */"]
    g = header + fields("three", dict(shared, controller=profile["controller_sha256"], mask_key=profile["mask_key"]))
    for label, value in zip(("run", "identity", "epoch"), profile["identity"]):
        g.append(f"static const char three_{label}[] = {json.dumps(value)};")
    g += [f"static const uint64_t three_first = {first}ULL;",
          f'static const uint8_t three_keys[2][32] = {keys(profile["dealer_keys"])};',
          f'static const uint8_t three_boot[2][32] = {keys(profile["boot_fingerprints"])};',
          f'static const int32_t three_y[24][2] = {array(map(array, profile["measurements_q16"][:24]))};',
          f'static const int32_t three_matrix[4][5] = {array(map(array, profile["matrix_q16"]))};',
          'static const int32_t three_initial[3] = {0,0,0};']
    q = int(profile["modulus"])
    tail = [int(row["output_be_hex"], 16) for row in profile["expected_rounds"][-24:]]
    g.append(f'static const int64_t three_expected[24] = {array(f"{x if x <= q//2 else x-q}LL" for x in tail)};')
    SOURCE.with_name(f"three_session_ip570_drive3{suffix}.inc").write_text("\n".join(g) + "\n", encoding="ascii")
    peer = header + fields("peer", shared) + [f"static const uint64_t peer_first = {first}ULL;"]
    for index, party in enumerate(profile["parties"]):
        peer.append("#if BOARD_ROLE_P1" if index == 0 else "#else")
        data = bytes.fromhex(party["controller_share"] + party["initial_state_share"])
        peer.append(f"static const uint8_t peer_initial_bytes[{len(data)}] = {cbytes(data)};")
        peer += fields("peer", dict(seed_key=party["key"], seed_digest=party["context_digest"],
                                    boot_fingerprint=profile["boot_fingerprints"][index]))
    peer.append("#endif")
    (BOARD / f"Platform/peer_profile_ip570_drive3{suffix}.inc").write_text("\n".join(peer) + "\n", encoding="ascii")
    if vendor_match or observer_24:
        j = array(map(array, profile["observer_j_q16"]))
        correction = array([*profile["drive_correction_q30"], 0])
        header_name = "prearm_observer_ip570_obs24.h" if observer_24 else "prearm_observer_ip570_vendor_match.h"
        flags = "--vendor-match-qx22000 --request-only --observer-24" if observer_24 else "--vendor-match"
        (BOARD / "motor/REMOTE" / header_name).write_text(
            f"/* Generated by tests/export_ip570_state3.py {flags}. */\n"
            f"#define IP570_OBSERVER_J_Q16 {j}\n"
            f"#define IP570_DRIVE_CORRECTION_Q30 {correction}\n", encoding="ascii")
    if m_netdrive is True:
        j = array(map(array, profile["observer_j_q16"]))
        ap = array(map(array, profile["prearm_predict_q16"]))
        (BOARD / "motor/REMOTE/prearm_observer_ip570_m_netdrive.h").write_text(
            "/* Generated by tests/export_ip570_state3.py --m-netdrive. */\n"
            f"#define IP570_OBSERVER_J_Q16 {j}\n"
            f"#define IP570_PREARM_AP_Q16 {ap}\n"
            "#define IP570_DRIVE_CORRECTION_Q30 {0,0,0,0}\n", encoding="ascii")
    if bdf2:
        wx, wa = profile['matrix_q16'][0][3:]
        (BOARD / 'motor/REMOTE/bdf2_ip570.h').write_text(
            f'/* Generated by tests/export_ip570_state3.py --bdf2. */\n'
            f'#define IP570_BDF2_WEIGHT_X_Q16 ({wx})\n'
            f'#define IP570_BDF2_WEIGHT_ANGLE_Q16 ({wa})\n', encoding='ascii')


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    variant = parser.add_mutually_exclusive_group()
    variant.add_argument("--qx38000", action="store_true")
    variant.add_argument("--qx24000-r32", action="store_true")
    variant.add_argument("--qx20000", action="store_true")
    variant.add_argument("--s0", action="store_true")
    variant.add_argument("--s4", action="store_true")
    variant.add_argument("--qomega400-s4", action="store_true")
    variant.add_argument("--vendor-match", action="store_true")
    variant.add_argument("--vendor-match-qx22000", action="store_true")
    variant.add_argument("--vendor-aug", action="store_true")
    variant.add_argument("--bdf2", action="store_true")
    parser.add_argument("--request-only", action="store_true")
    request_trial = parser.add_mutually_exclusive_group()
    request_trial.add_argument("--observer-24", action="store_true")
    request_trial.add_argument("--r4", action="store_true")
    request_trial.add_argument("--m-netdrive", action="store_true")
    request_trial.add_argument("--m-netdrive-qx22500", action="store_const", const=22500,
                               dest="m_netdrive")
    request_trial.add_argument("--m-netdrive-qx26480", action="store_const", const=26480,
                               dest="m_netdrive")
    args = parser.parse_args()
    if args.request_only and not args.vendor_match_qx22000:
        parser.error("--request-only requires --vendor-match-qx22000")
    if (args.observer_24 or args.r4 or args.m_netdrive) and not args.request_only:
        parser.error("--observer-24, --r4 and --m-netdrive require --request-only")
    name = retune_name(args.qx38000, args.s0, args.vendor_aug, args.bdf2, args.qx24000_r32,
                       args.qx20000, args.s4, args.qomega400_s4, args.vendor_match, args.vendor_match_qx22000)
    if name and not (args.bdf2 or args.m_netdrive):
        retune(name, observer_24=args.observer_24, r4=args.r4)
    generate(qx38000=args.qx38000, s0=args.s0, vendor_aug=args.vendor_aug,
             bdf2=args.bdf2, qx24000_r32=args.qx24000_r32, qx20000=args.qx20000, s4=args.s4,
             qomega400_s4=args.qomega400_s4, vendor_match=args.vendor_match,
             vendor_match_qx22000=args.vendor_match_qx22000, request_only=args.request_only,
             observer_24=args.observer_24, r4=args.r4, m_netdrive=args.m_netdrive)
