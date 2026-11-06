"""Drive two C runtimes through the existing Python wire and arithmetic contracts."""
import argparse
import ctypes as c
from dataclasses import replace
from hashlib import sha256
import json
import os
from pathlib import Path
import random
import struct
import subprocess

import numpy as np
import yaml

from check_secure_compute import (
    Element, MatrixBeaverMultiplier, MatrixPrefix, PrimeModulusEvidence, Q, ROOT,
    Round, SecureTruncation, Truncation, TwoPartySharing, _TripleLifecycle,
    integer, pack, parse_prime_certificate,
)
import p2_compact_reference as compact_wire
from p2_preload_reference import FRAGMENT, QUERY, VALID, decode_status, fragments, frame as preload_frame
from p2_seeded_reference import PERMIT, SeededReceiver, decode_result, measurement_shares, seeded_binding
from secure_control.crypto.fixed_point import FixedPointContext
from secure_control.crypto.secret_sharing import AdditiveShare
from secure_control.execution._minimal_wire import MinimalWire
from secure_control.crypto.seeded_material import PREAUTHORIZED_PROFILE_V2
from secure_control.protocol.messages import ControllerLayout, ControllerScaleLedger
from secure_control.protocol.roles import _seeded_context
from secure_control.scenarios.cart_pole.observer import (
    build_cart_pole_observer_design, load_cart_pole_observer_design,
)
from archive_board_records import parse as parse_records, compare as compare_records
from export_records_kat import render as render_record_kat


class Correction(c.Structure):
    _fields_ = [("w", Element * 5), ("masks", (Element * 2) * 4)]


class Compute(c.Union):
    _fields_ = [("matrix", Round), ("truncation", Truncation)]


class Slot(c.Structure):
    _fields_ = [("data", Correction), ("step", c.c_uint64), ("phase", c.c_uint8)]


class Pool(c.Structure):
    _fields_ = [("slots", Slot * 4), ("binding", c.c_uint8 * 32),
                ("next_step", c.c_uint64), ("active", c.c_uint8)]


class Runtime(c.Structure):
    _fields_ = [("matrix", Element * 30), ("state", Element * 4),
                ("step", c.c_uint64), ("state_version", c.c_uint64),
                ("role", c.c_int), ("phase", c.c_uint8), ("ready_flags", c.c_uint8),
                ("pool", c.POINTER(Pool)), ("correction", c.POINTER(Correction)),
                ("compute", Compute), ("scratch", Element * 34), ("masks", (Element * 2) * 4),
                ("pending", Element * 4), ("output", Element)]


class P2Slot(c.Structure):
    _fields_ = [("correction", Element * 13), ("phase", c.c_uint8), ("bitmap", c.c_uint8)]


class P2Client(c.Structure):
    _fields_ = [("runtime", c.POINTER(Runtime)), ("slots", P2Slot * 4),
                ("binding", c.c_uint8 * 32), ("key", c.c_uint8 * 32),
                ("cached_measurement", Element * 2), ("input", Element * 2),
                ("base", c.c_uint64), ("cached_step", c.c_uint64), ("last_query", c.c_uint64),
                ("status", c.c_uint8 * 41), ("busy", c.c_uint8 * 44), ("result", c.c_uint8 * 44),
                ("active", c.c_uint8), ("cached", c.c_uint8), ("query_seen", c.c_uint8),
                ("status_pending", c.c_uint8), ("applied", c.c_uint8), ("result_pending", c.c_uint8),
                ("reading", c.c_uint8), ("compact", c.c_uint8)]


class TestRecords(c.Structure):
    _fields_ = [("bytes", c.c_uint8 * 2432)]


def controller_fixture():
    current = load_cart_pole_observer_design(ROOT.parent / "secure_pid_hvac/configs/cart_pole_observer.yaml")
    period_us = 25000
    design = build_cart_pole_observer_design(replace(current.plant, sample_period_s=period_us / 10**6),
                                             current.balance, current.config)
    matrix = np.block([[design.A, design.L], [-design.K, np.zeros((1, 2))]])
    fixed = FixedPointContext(Q, 62, 16)
    encoded = fixed.encode_to_residue(matrix).tolist()
    wire_matrix = b"".join(x.to_bytes(16, "big") for row in encoded for x in row)
    profile = struct.pack("!IBBBBB", period_us, 4, 2, 1, 16, 64) + Q.to_bytes(16, "big")
    return dict(period_us=period_us, modulus=str(Q), ell=16, security_parameter=64,
                dimensions=[4, 2, 1], matrix_be_hex=wire_matrix.hex(), initial_state_q16=[0, 0, 512, 0],
                controller_sha256=sha256(b"board-controller-fixture-v1\0" + profile + wire_matrix).hexdigest(),
                measurements_q16=[[31 * (k % 7 - 3), 17 * (k % 9 - 4)] for k in range(24)])


def check(lib, seeded=False, fixture=None, compact=False, replay=None):
    rt_pointer = c.POINTER(Runtime)
    element_pointer = c.POINTER(Element)
    tx_args = [c.c_void_p, c.c_size_t, c.POINTER(c.c_size_t)]
    lib.runtime_init.argtypes = [rt_pointer, c.c_int, c.c_uint64, element_pointer,
                                 element_pointer, c.POINTER(Pool), c.c_char_p]
    lib.runtime_start.argtypes = [rt_pointer, c.c_uint64, element_pointer, element_pointer, *tx_args]
    lib.runtime_input.argtypes = [rt_pointer, c.c_char_p, c.c_size_t, *tx_args]
    lib.runtime_peer.argtypes = [rt_pointer, c.c_char_p, c.c_size_t]
    lib.runtime_emit.argtypes = [rt_pointer, c.c_uint8, *tx_args]
    lib.runtime_sent.argtypes = [rt_pointer, c.c_uint8, c.c_uint64]
    lib.material_stage.argtypes = [c.POINTER(Pool), c.c_char_p, c.c_uint64, c.POINTER(Correction)]
    lib.material_claim.argtypes = [c.POINTER(Pool), c.c_uint64]
    lib.material_claim.restype = c.POINTER(Correction)
    lib.material_credit.argtypes = [c.POINTER(Pool)]
    lib.wire_p2_result_encode.argtypes = [c.c_void_p, c.c_size_t, c.c_char_p, c.c_uint64, element_pointer]
    lib.wire_p2_result_decode.argtypes = [element_pointer, c.c_char_p, c.c_size_t, c.c_char_p, c.c_uint64]
    result_encode = lib.wire_p2_compact_result_encode if compact else lib.wire_p2_result_encode
    result_decode = lib.wire_p2_compact_result_decode if compact else lib.wire_p2_result_decode
    result_encode.argtypes = lib.wire_p2_result_encode.argtypes
    result_decode.argtypes = lib.wire_p2_result_decode.argtypes
    p2_pointer = c.POINTER(P2Client)
    record_pointer = c.POINTER(TestRecords)
    lib.test_records_begin.argtypes = [record_pointer, c.c_uint, c.c_char_p]
    lib.test_records_append.argtypes = [record_pointer, c.c_uint64, element_pointer, element_pointer, c.c_int]
    lib.test_records_finish.argtypes = [record_pointer]
    p2_init = lib.p2_client_init_compact if compact else lib.p2_client_init
    p2_init.argtypes = [p2_pointer, rt_pointer, c.c_char_p, c.c_char_p]
    send_fragments = compact_wire.fragments if compact else fragments
    lib.p2_client_prepare_measurement.argtypes = [p2_pointer, c.c_uint64]
    lib.p2_client_receive.argtypes = [p2_pointer, c.c_char_p, c.c_size_t]
    lib.p2_client_apply_input.argtypes = [p2_pointer, *tx_args]
    lib.p2_client_publish.argtypes = [p2_pointer]
    lib.p2_client_read_begin.argtypes = [p2_pointer, c.POINTER(c.c_size_t)]
    lib.p2_client_read_begin.restype = c.c_void_p
    lib.p2_client_read_end.argtypes = [p2_pointer, c.c_size_t, c.c_int]

    def encoded(call, *args):
        tx = c.create_string_buffer(553)
        n = c.c_size_t()
        assert call(*args, tx, len(tx), c.byref(n)) == 0
        return tx.raw[:n.value]

    def frame(tag, step, values=()):
        return struct.pack("!BQ", tag, step) + b"".join(int(x).to_bytes(16, "big") for x in values)

    def expect(raw, tag, step, src, dst, values=()):
        assert raw == frame(tag, step, values)
        receiver = MinimalWire(context, layout, 4, dst, src)
        sender = MinimalWire(context, layout, 4, src, dst)
        assert sender.encode(receiver.decode(raw, 0)) == raw

    def receive(rt, raw, expected=0):
        assert lib.runtime_peer(c.byref(rt), raw, len(raw)) == expected

    def check_p2_result(step, expected, value):
        tx = c.create_string_buffer(len(expected))
        item = None if value is None else pack([value])
        assert result_encode(tx, len(tx), p2_binding, step, item) == 0
        assert tx.raw == expected
        decoded = pack([42])
        assert result_decode(decoded, expected, len(expected), p2_binding, step) == (value is not None)
        assert integer(decoded[0]) == (42 if value is None else value)
        damaged = expected[:-1] + bytes([expected[-1] ^ 1])
        for invalid, number, binding in ((damaged, step, p2_binding), (expected[:-1], step, p2_binding),
                                          (expected, step + 1, p2_binding), (expected, step, bytes(32))):
            assert result_decode(decoded, invalid, len(invalid), binding, number) == -1
            assert integer(decoded[0]) == (42 if value is None else value)

    def p2_receive(client, message, expected=0):
        assert lib.p2_client_receive(c.byref(client), message, len(message)) == expected

    def p2_begin(client, expected):
        length = c.c_size_t()
        view = lib.p2_client_read_begin(c.byref(client), c.byref(length))
        assert view and c.string_at(view, length.value) == expected
        return view, length.value

    def p2_permit(step):
        return (compact_wire.frame(p2_binding, compact_wire.PERMIT, step) if compact
                else preload_frame(p2_binding, PERMIT, step))

    def p2_query(client, reference, query_id, expected_credit=None):
        old_query = preload_frame(p2_binding, QUERY, query_id)
        status = reference.receive(old_query)
        if compact:
            base, credit, states, maps = decode_status(p2_binding, status, query_id)
            if expected_credit is not None:
                assert credit == expected_credit
            slots = [(state, compact_wire.FULL if state == VALID else bitmap)
                     for state, bitmap in zip(states, maps)]
            status = compact_wire.status_frame(p2_binding, query_id, base, slots)
            assert compact_wire.decode_status(p2_binding, status, query_id) == (base, credit, slots)
            query = compact_wire.frame(p2_binding, compact_wire.QUERY, query_id)
        else:
            query = old_query
        p2_receive(client, query)
        _, length = p2_begin(client, status)
        assert lib.p2_client_read_end(c.byref(client), length, 1) == 0
        return query

    def p2_faults():
        def new_session(step):
            rt, client = Runtime(), P2Client()
            assert lib.runtime_init(c.byref(rt), 2, step, pack(matrices[1].value),
                                    pack(states[1].value), None, None) == 0
            assert p2_init(c.byref(client), c.byref(rt), p2_binding, key) == 0
            return rt, client

        rt, client = new_session(first)
        assert lib.p2_client_prepare_measurement(c.byref(client), first + 1) == -1
        assert lib.p2_client_prepare_measurement(c.byref(client), first) == 0
        sample_parts = send_fragments(p2_binding, first, bytes(208))
        p2_receive(client, sample_parts[0])
        p2_receive(client, p2_permit(first), -1)
        assert not client.active and rt.step == rt.state_version == first
        assert p2_init(c.byref(client), c.byref(rt), p2_binding, key) == -1

        for raw in (sample_parts[0], sample_parts[1][:-1] + bytes([sample_parts[1][-1] ^ 1]),
                    send_fragments(bytes(32), first, bytes(208))[0],
                    send_fragments(p2_binding, first + 4, bytes(208))[0],
                    (fragments if compact else compact_wire.fragments)(p2_binding, first, bytes(208))[0]):
            rt, client = new_session(first)
            p2_receive(client, sample_parts[0])
            p2_receive(client, raw, -1)
            assert not client.active and rt.step == first

        rt, client = new_session(first)
        invalid_residue = Q.to_bytes(16, "big")
        invalid = (compact_wire.frame(p2_binding, compact_wire.FRAGMENT, first, invalid_residue + bytes(36))
                   if compact else preload_frame(p2_binding, FRAGMENT, first, b"\x00" + invalid_residue + bytes(20)))
        p2_receive(client, invalid)
        for part in sample_parts[1:-1]:
            p2_receive(client, part)
        p2_receive(client, sample_parts[-1], -1)
        assert not client.active and not any(bytes(client.slots))

        terminal = (1 << 64) - 2
        _, client = new_session(terminal)
        reference = SeededReceiver(p2_binding, terminal, key)
        query = p2_query(client, reference, 4)
        p2_receive(client, query, -1)  # completed query identifiers cannot be reused

        if compact:
            for invalid in (sample_parts[0] + b"\0",
                            compact_wire.frame(p2_binding, compact_wire.FRAGMENT, first, bytes(51))):
                rt, client = new_session(first)
                p2_receive(client, invalid, -1)
                assert not client.active and rt.step == first
            rt, client = new_session(first)
            p2_receive(client, sample_parts[3])
            query = compact_wire.frame(p2_binding, compact_wire.QUERY, 0)
            p2_receive(client, query)
            expected = compact_wire.status_frame(p2_binding, 0, first, [(1, 8)] + [(0, 0)] * 3)
            _, length = p2_begin(client, expected)
            assert lib.p2_client_read_end(c.byref(client), length, 1) == 0

    rng = random.Random(99103)
    config = yaml.safe_load((ROOT.parent / "secure_pid_hvac/configs/mcu_prime_128_pocklington.yaml").read_text())
    evidence = config["evidence"]
    evidence["certificate"] = parse_prime_certificate(evidence["certificate"])
    sharing = TwoPartySharing(Q)
    beaver = MatrixBeaverMultiplier(sharing)
    trunc = SecureTruncation(sharing, 16, 64, PrimeModulusEvidence(**evidence))
    layout = ControllerLayout(4, 2, 1, ControllerScaleLedger(16, 16, 16, 16, 16, 16, 32, 16, 32, 32))
    context = _seeded_context(layout, "runtime-run", "runtime-session", "epoch", 0, Q, 64, PREAUTHORIZED_PROFILE_V2)
    names = ["P1", "P2"]
    if fixture is None:
        matrix = np.array([[rng.randint(-65536, 65536) for _ in range(6)] for _ in range(5)], dtype=object)
        initial_state = [1, -2, 3, -4]
    else:
        raw_matrix = bytes.fromhex(fixture["matrix_be_hex"])
        matrix = np.array([int.from_bytes(raw_matrix[i:i+16], "big")
                           for i in range(0, len(raw_matrix), 16)], dtype=object).reshape(5, 6)
        initial_state = fixture["initial_state_q16"]
    matrices = sharing.share(matrix, rng=rng)
    states = sharing.share(np.array(initial_state, dtype=object).reshape(4, 1), rng=rng)
    if replay is not None:
        replay["initial"] = [[int(x) for x in (*matrices[i].value.flat, *states[i].value.flat)] for i in range(2)]
        replay["rounds"] = [[], []]
    runtimes = [Runtime(), Runtime()]
    first = 1 << 32
    pool = Pool()
    binding = MinimalWire(context, layout, 4, "Client", "P1").binding
    if seeded:
        minimal_binding = MinimalWire(context, layout, 4, "Client", "P2").binding
        binding_buffer = c.create_string_buffer(32)
        derive_binding = lib.wire_p2_compact_binding if compact else lib.wire_seeded_measurement_binding
        derive_binding.argtypes = [c.c_void_p, c.c_char_p]
        assert derive_binding(binding_buffer, minimal_binding) == 0
        p2_binding = binding_buffer.raw
        assert p2_binding == (compact_wire.compact_binding if compact else seeded_binding)(minimal_binding)
        key = bytes(range(32))  # public host test key
        p2_receiver = SeededReceiver(p2_binding, first, key)
    for i, rt in enumerate(runtimes):
        assert lib.runtime_init(c.byref(rt), i+1, first, pack(matrices[i].value), pack(states[i].value),
                                c.byref(pool) if i == 0 else None, binding if i == 0 else None) == 0
    if seeded:
        p2 = P2Client()
        assert p2_init(c.byref(p2), c.byref(runtimes[1]), p2_binding, key) == 0
        assert lib.p2_client_prepare_measurement(c.byref(p2), first) == 0
        if fixture is None:
            p2_faults()

    stocked = {}

    def prepare(step):
        triples = beaver.create_triple(5, 6, rng=rng)
        aux = [trunc.create_auxiliary(rng=rng) for _ in range(4)]
        correction = Correction(pack(triples[0].w.value),
                                ((Element * 2) * 4)(*[pack([a[0].r.value, a[0].r_prime.value])
                                                     for a in aux]))
        stocked[step] = triples, aux, correction
        return correction

    def p2_correction(triples, aux):
        return list(triples[1].w.value.flat) + [x for a in aux for x in (a[1].r.value, a[1].r_prime.value)]

    def stage_p2(step, values):
        material = frame(1, step, values)[9:]
        for part in reversed(fragments(p2_binding, step, material)):
            p2_receiver.receive(part)
        for part in reversed(send_fragments(p2_binding, step, material)):
            p2_receive(p2, part)

    initial = prepare(first)
    invalid = Correction.from_buffer_copy(initial)
    invalid.masks[3][1] = pack([Q])[0]
    assert lib.material_stage(c.byref(pool), binding, first, c.byref(invalid)) == -1
    assert lib.material_stage(c.byref(pool), bytes(32), first, c.byref(initial)) == -1
    assert lib.material_stage(c.byref(pool), binding, first + 4, c.byref(initial)) == -1
    for step in [first + 2, first, first + 3]:
        value = initial if step == first else prepare(step)
        assert lib.material_stage(c.byref(pool), binding, step, c.byref(value)) == 0
        assert lib.material_stage(c.byref(pool), binding, step, c.byref(value)) == -1
    assert lib.material_credit(c.byref(pool)) == 1

    trace = []
    recorders = None
    if fixture is not None and compact:
        recorders = [TestRecords(), TestRecords()]
        for role, records in enumerate(recorders, 1):
            assert lib.test_records_begin(c.byref(records), role, bytes(range(16))) == 0
            assert lib.test_records_finish(c.byref(records)) == -1
    refill_credit = 0
    for step in range(first, first + 24):
        values = ([rng.randint(-65536, 65536) for _ in range(2)] if fixture is None
                  else fixture["measurements_q16"][step - first])
        measurement = np.array(values, dtype=object).reshape(2, 1)
        inputs = sharing.share(measurement, rng=rng)  # same RNG trajectory in both runs
        triples, aux, correction = stocked.pop(step)
        p2_material = p2_correction(triples, aux)
        if step == first:
            future = prepare(first + 1)
            if compact:
                stage_p2(first, p2_material)
                for offset in range(1, 4):
                    stage_p2(first + offset, p2_correction(*stocked[first + offset][:2]))
        if seeded:
            if not compact:
                stage_p2(step, p2_material)
            local = np.array(measurement_shares(key, p2_binding, step), dtype=object).reshape(2, 1)
            p2_values, received_material = p2_receiver.receive(preload_frame(p2_binding, PERMIT, step))
            p2_receive(p2, p2_permit(step), 1)
            if compact:
                if step >= first + 2 and refill_credit == 0:
                    p2_query(p2, p2_receiver, step, expected_credit=2)
                    refill_credit = 2
            elif step % 2 == 0:
                p2_query(p2, p2_receiver, step)
            assert lib.p2_client_prepare_measurement(c.byref(p2), step + 1) == 0
            generated = (Element * 2)()
            assert lib.wire_seeded_measurement_shares(generated, key, p2_binding, step) == 0
            assert tuple(map(integer, generated)) == p2_values
            assert received_material == tuple(p2_material)
            inputs = (AdditiveShare((measurement - local) % Q),
                      AdditiveShare(np.array(tuple(map(integer, generated)), dtype=object).reshape(2, 1)))
            assert np.array_equal(sharing.reconstruct(*inputs), measurement % Q)
            p2_material = received_material
        refs = [MatrixPrefix(beaver, replace(triples[i], _lifecycle=_TripleLifecycle(beaver)),
                             matrices[i], states[i]) for i in range(2)]
        if replay is not None:
            for i in range(2):
                correction_words = [*triples[i].w.value.flat,
                                    *[x for a in aux for x in (a[i].r.value, a[i].r_prime.value)]]
                replay["rounds"][i].append([int(x) for x in (*triples[i].u.value.flat, *triples[i].v.value.flat,
                                                          *correction_words, *inputs[i].value.flat)])
        u = [pack(t.u.value) for t in triples]
        v = [pack(t.v.value) for t in triples]
        prefixes = [encoded(lib.runtime_start, c.byref(rt), step, u[i], v[i])
                    for i, rt in enumerate(runtimes)]
        assert not lib.material_claim(c.byref(pool), step)
        if step == first:
            assert lib.material_stage(c.byref(pool), binding, first + 1, c.byref(future)) == 0
        assert lib.material_credit(c.byref(pool)) == 0
        suffixes, input_masks = [], []
        for i, rt in enumerate(runtimes):
            j = 1-i
            expect(prefixes[i], 2, step, names[i], names[j],
                   [*refs[i].e_share.flat, *refs[i].fx_share.flat])
            assert lib.runtime_sent(c.byref(rt), 2, step) == 0
            receive(rt, prefixes[j])
            refs[i].open_prefix(AdditiveShare(refs[j].e_share), AdditiveShare(refs[j].fx_share))
            refs[i].bind(triples[i].w)
            input_masks.append(refs[i].mask_suffix(inputs[i]))
            payload = list(inputs[i].value.flat)
            if i == 1:
                payload += p2_material
            raw = frame(1, step, payload)
            expect(raw, 1, step, "Client", names[i], payload)
            if seeded and i == 1:
                suffixes.append(encoded(lib.p2_client_apply_input, c.byref(p2)))
            else:
                suffixes.append(encoded(lib.runtime_input, c.byref(rt), raw, len(raw)))
            expect(suffixes[i], 3, step, names[i], names[j], input_masks[i].value.flat)
        assert lib.material_stage(c.byref(pool), binding, step, c.byref(correction)) == -1
        assert lib.material_credit(c.byref(pool)) == 0
        raw = [refs[i].finish(input_masks[1-i]).value.ravel() for i in range(2)]
        masks = [[trunc.mask_input(AdditiveShare(raw[i][row]), aux[row][i])
                  for row in range(4)] for i in range(2)]
        peer = [trunc.p2_send_masked(mask) for mask in masks[1]]
        next_states = [
            [trunc.finish_p1(AdditiveShare(raw[0][r]), aux[r][0],
                             trunc.p1_reconstruct_masked(masks[0][r], peer[r])).value for r in range(4)],
            [trunc.finish_p2(AdditiveShare(raw[1][r]), aux[r][1]).value for r in range(4)],
        ]
        for i, rt in enumerate(runtimes):
            assert lib.runtime_sent(c.byref(rt), 3, step) == 0
            receive(rt, suffixes[1-i])
        trunc_frame = encoded(lib.runtime_emit, c.byref(runtimes[1]), 4)
        expect(trunc_frame, 4, step, "P2", "P1", [m.value.value for m in peer])
        receive(runtimes[0], trunc_frame)
        assert lib.runtime_sent(c.byref(runtimes[1]), 4, step) == 0
        ready = [encoded(lib.runtime_emit, c.byref(rt), 5) for rt in runtimes]
        replies = []
        for i, rt in enumerate(runtimes):
            expect(ready[i], 5, step, names[i], names[1-i])
            if (step + i) % 2:
                receive(rt, ready[1-i])
                assert rt.state_version == step
                assert list(map(integer, rt.state)) == list(states[i].value.flat)
                assert lib.runtime_sent(c.byref(rt), 5, step) == 0
            else:
                assert lib.runtime_sent(c.byref(rt), 5, step) == 0
                assert rt.state_version == step
                assert list(map(integer, rt.state)) == list(states[i].value.flat)
                receive(rt, ready[1-i])
            assert rt.state_version == step + 1
            assert list(map(integer, rt.state)) == next_states[i]
            if step == first:
                duplicate = Runtime.from_buffer_copy(rt)
                if i == 0:
                    duplicate_pool = Pool.from_buffer_copy(pool)
                    duplicate.pool = c.pointer(duplicate_pool)
                receive(duplicate, ready[1-i], -1)
                assert duplicate.state_version == step + 1
                assert bytes(duplicate.state) == bytes(rt.state)
            if seeded and i == 1:
                residue = int(raw[i][4])
                legacy_busy = p2_receiver.begin_result_read()
                busy = compact_wire.result_frame(p2_binding, step, None) if compact else legacy_busy
                decode_p2 = compact_wire.decode_result if compact else decode_result
                assert decode_p2(p2_binding, step, busy) is None
                check_p2_result(step, busy, None)
                borrowed, length = p2_begin(p2, busy)
                assert lib.p2_client_publish(c.byref(p2)) == 0
                assert c.string_at(borrowed, length) == busy
                assert lib.p2_client_read_end(c.byref(p2), length, 1) == 0
                p2_receiver.publish_result(step, residue)
                assert not p2_receiver.finish_result_read(len(legacy_busy), stop=True)
                assert p2_receiver.base == step == rt.step
                legacy_result = p2_receiver.begin_result_read()
                result = compact_wire.result_frame(p2_binding, step, residue) if compact else legacy_result
                residue = decode_p2(p2_binding, step, result)
                assert residue == raw[i][4]
                check_p2_result(step, result, residue)
                if step == first:
                    for size, normal in ((len(result) - 1, 1), (len(result) + 1, 1), (len(result), 0)):
                        broken_rt = Runtime.from_buffer_copy(rt)
                        broken_p2 = P2Client.from_buffer_copy(p2)
                        broken_p2.runtime = c.pointer(broken_rt)
                        p2_begin(broken_p2, result)
                        assert lib.p2_client_read_end(c.byref(broken_p2), size, normal) == -1
                        assert not broken_p2.active and broken_p2.base == broken_rt.step == step
                        assert broken_rt.state_version == step + 1
                _, length = p2_begin(p2, result)
                assert lib.p2_client_read_end(c.byref(p2), length, 1) == 1
                assert p2_receiver.finish_result_read(len(legacy_result), stop=True)
            else:
                reply = encoded(lib.runtime_emit, c.byref(rt), 6)
                expect(reply, 6, step, names[i], "Client", [raw[i][4]])
                residue = int.from_bytes(reply[9:], "big")
                assert lib.runtime_sent(c.byref(rt), 6, step) == 0
            replies.append(residue)
        trace.append((tuple((integer(a) + integer(b)) % Q for a, b in zip(runtimes[0].state, runtimes[1].state)),
                      sum(replies) % Q))
        if recorders is not None:
            snapshots = [pack([*map(integer, rt.state), output]) for rt, output in zip(runtimes, replies)]
            if step == first:
                broken = TestRecords.from_buffer_copy(recorders[0])
                wrong = pack([0, 0, 0, 0, 0])
                assert lib.test_records_append(c.byref(broken), step, snapshots[0], wrong, 1) == -1
                assert broken.bytes[11] == 4
                assert lib.test_records_finish(c.byref(broken)) == -1
            for i, records in enumerate(recorders):
                assert lib.test_records_append(c.byref(records), step, snapshots[i], snapshots[1-i], 1) == 0
        if seeded:
            assert p2.base == p2_receiver.base == runtimes[1].step == step + 1
        if compact and refill_credit:
            material_step = step + 2
            stage_p2(material_step, p2_correction(*stocked[material_step][:2]))
            refill_credit -= 1
        assert lib.material_credit(c.byref(pool)) == 1
        assert lib.material_stage(c.byref(pool), binding, step, c.byref(correction)) == -1
        future = prepare(step + 4)
        assert lib.material_stage(c.byref(pool), binding, step + 4, c.byref(future)) == 0
        states = [AdditiveShare(np.array(rows, dtype=object).reshape(4, 1)) for rows in next_states]

    if recorders is not None:
        folder = ROOT / "tests/Build/records"
        folder.mkdir(parents=True, exist_ok=True)
        parsed = []
        kat_raw = (ROOT / "tests/cart_pole_25ms_kat.json").read_bytes()
        for role, records in enumerate(recorders, 1):
            assert records.bytes[11] == 2
            assert lib.test_records_finish(c.byref(records)) == 0
            assert records.bytes[11] == 3
            raw = bytes(records)
            (folder / f"p{role}-records.bin").write_bytes(raw)
            parsed.append(parse_records(raw, role, json.loads(kat_raw), kat_raw))
            damaged = raw[:130] + bytes([raw[130] ^ 1]) + raw[131:]
            try:
                parse_records(damaged, role, json.loads(kat_raw), kat_raw)
                raise AssertionError("damaged dump was accepted")
            except ValueError:
                pass
        comparisons, passed = compare_records(*parsed, json.loads(kat_raw))
        assert passed and len(comparisons) == 120
        print("24-step C record images: PASS only after all rows match; PC reconstructed 120 fields exactly")

    # 旧轮事件不能让新轮开始。故障后保留最后真实提交。
    for rt in runtimes:
        snapshot = bytes(rt.state)
        assert lib.runtime_sent(c.byref(rt), 6, rt.step - 1) == -1
        assert lib.runtime_start(c.byref(rt), rt.step, u[0], v[0], None, 0, None) == -1
        assert bytes(rt.state) == snapshot
    assert not pool.active and lib.material_credit(c.byref(pool)) == 0
    assert lib.material_stage(c.byref(pool), binding, pool.next_step, c.byref(initial)) == -1
    rt = Runtime()
    assert lib.runtime_init(c.byref(rt), 2, first, pack(matrices[0].value), pack(states[0].value), None, None) == 0
    encoded(lib.runtime_start, c.byref(rt), first, u[0], v[0])
    receive(rt, frame(2, first, [0]*34), -1)  # 本地前缀尚未确认发完
    receive(rt, frame(2, first, [0]*34), -1)
    assert rt.state_version == first
    assert lib.runtime_init(c.byref(rt), 2, first, pack(matrices[0].value), pack(states[0].value), None, None) == 0
    encoded(lib.runtime_start, c.byref(rt), first, u[0], v[0])
    assert lib.runtime_sent(c.byref(rt), 2, first) == 0
    receive(rt, frame(2, first + 1, [0]*34), -1)
    assert rt.state_version == first
    return trace


def check_measurement_derivation(lib):
    lib.wire_seeded_measurement_binding.argtypes = [c.c_void_p, c.c_char_p]
    lib.wire_seeded_measurement_shares.argtypes = [c.POINTER(Element), c.c_char_p, c.c_char_p, c.c_uint64]
    rng = random.Random(71825)
    result = (Element * 2)()
    for step in [0, 1 << 32, (1 << 64) - 2, *range(96)]:
        key, minimal = rng.randbytes(32), rng.randbytes(32)
        binding = c.create_string_buffer(32)
        assert lib.wire_seeded_measurement_binding(binding, minimal) == 0
        assert binding.raw == seeded_binding(minimal)
        assert lib.wire_seeded_measurement_shares(result, key, binding.raw, step) == 0
        assert tuple(map(integer, result)) == measurement_shares(key, binding.raw, step)
    snapshot = bytes(result)
    assert lib.wire_seeded_measurement_shares(result, key, binding.raw, (1 << 64) - 1) == -1
    assert bytes(result) == snapshot
    print("99 C measurement-share vectors match Python, including high step numbers")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write-25ms-kat", action="store_true")
    parser.add_argument("--write-two-board-fixture", action="store_true")
    args = parser.parse_args()
    compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
    folder = ROOT / "tests/Build/compute"
    folder.mkdir(parents=True, exist_ok=True)
    target = folder / "round_runtime.dll"
    sources = ["field.c", "wire.c", "wire_identity.c", "secure_compute.c", "material_pool.c", "round_runtime.c",
               "p2_client.c", "test_records.c"]
    assert (ROOT / "Common/test_records_kat.inc").read_text(encoding="ascii") == render_record_kat()
    subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Wconversion",
                    "-Werror", "-shared", *[str(ROOT / "Common" / name) for name in sources],
                    "-o", str(target)], env=env, check=True)
    lib = c.CDLL(str(target))
    check_measurement_derivation(lib)
    assert check(lib) == check(lib, seeded=True) == check(lib, seeded=True, compact=True)
    print("24 rounds: legacy, seeded and compact paths match; Python wire, pool and TX gates passed")
    fixture = controller_fixture()
    trace = check(lib, fixture=fixture)
    assert trace == check(lib, seeded=True, fixture=fixture) == check(lib, seeded=True, fixture=fixture, compact=True)
    if args.write_two_board_fixture:
        replay = {}
        assert trace == check(lib, fixture=fixture, replay=replay)
        output = "/* Public test-only shares. Generated by check_round_runtime.py. */\n"
        for i in range(2):
            data = b"".join(x.to_bytes(16, "big") for x in replay["initial"][i])
            data += b"".join(x.to_bytes(16, "big") for row in replay["rounds"][i] for x in row)
            output += ("#if" if i == 0 else "#elif") + f" BOARD_ROLE_P1 == {1-i}\n"
            output += "static const uint8_t replay_data[] = {\n"
            for start in range(0, len(data), 16):
                output += ",".join(f"0x{x:02x}" for x in data[start:start+16]) + ",\n"
            output += "};\n"
        output += "#endif\n"
        (ROOT / "Platform/two_board_fixture.inc").write_text(output, encoding="ascii")
    fixture["first_step"] = 1 << 32
    fixture["rounds"] = [dict(state_be_hex=[f"{x:032x}" for x in state], output_be_hex=f"{output:032x}")
                         for state, output in trace]
    target = Path(__file__).with_name("cart_pole_25ms_kat.json")
    if args.write_25ms_kat:
        target.write_text(json.dumps(fixture, indent=2) + "\n", encoding="utf-8")
    else:
        assert fixture == json.loads(target.read_text(encoding="utf-8"))
    print("25 ms controller: all three paths match the frozen fixture for 24 additional rounds")
