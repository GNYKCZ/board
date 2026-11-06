"""Run the firmware's replay and exercise client-only failure paths on the host."""
import ctypes as c
from binascii import crc_hqx
import os
from pathlib import Path
import struct
import subprocess

import p2_compact_reference as compact
from export_client_fixture import BOARD, FIRST, LIMIT_Q32, fixture, write_fixture


class ClientRound(c.Structure):
    _fields_ = [
        ("step", c.c_uint64), ("sample_ms", c.c_uint32), ("budget_ms", c.c_uint32),
        ("measurement_mask", c.c_uint32 * 8), ("output_share", c.c_uint32 * 8),
        ("binding", c.c_uint8 * 32), ("prepared", c.c_uint8), ("active", c.c_uint8),
        ("received", c.c_uint8), ("p2_reads", c.c_uint8), ("fault", c.c_int),
    ]


class InputFrames(c.Structure):
    _fields_ = [("p1", c.c_uint8 * 41), ("p2", c.c_uint8 * 19)]


def load():
    folder = BOARD / "tests/Build/client_replay"
    write_fixture(folder)
    compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
    client = BOARD / "client"
    includes = [folder, client / "App", client / "Tests", client / "Protocol", BOARD / "Common"]
    sources = [client / "App/client_round.c", client / "Tests/client_replay.c",
               client / "Protocol/client_uart_frame.c"]
    sources += [BOARD / "Common" / f"{name}.c" for name in ("field", "wire", "wire_identity")]
    target = folder / "client_replay.dll"
    subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-shared",
                    *[arg for path in includes for arg in ("-I", str(path))],
                    *map(str, sources), "-o", str(target)], env=env, check=True)
    lib = c.CDLL(str(target))
    ptr = c.POINTER(ClientRound)
    out = c.POINTER(c.c_int64)
    lib.client_replay_init.argtypes = [ptr]
    lib.client_replay_prepare.argtypes = [ptr]
    lib.client_replay_step.argtypes = [ptr, c.c_uint, c.c_uint32, out]
    lib.client_encode_q16.argtypes = [c.c_double, c.POINTER(c.c_int32)]
    lib.client_round_begin.argtypes = [ptr, c.POINTER(c.c_int32), c.c_uint32,
                                      c.c_uint32, c.POINTER(InputFrames)]
    lib.client_round_result.argtypes = [ptr, c.c_int, c.c_char_p, c.c_size_t, c.c_int, c.c_uint32]
    lib.client_round_take.argtypes = [ptr, c.c_uint32, c.c_int64, out]
    lib.client_round_poll.argtypes = [ptr, c.c_uint32]
    lib.client_uart_seal.argtypes = [c.c_void_p, c.c_size_t]
    lib.client_uart_check.argtypes = [c.c_void_p, c.c_size_t]
    return lib


def verify(lib):
    binding, rows = fixture()
    p1, p2 = 1, 2
    sequence, deadline, frame_error, transport, busy_limit, numeric = range(1, 7)
    output = c.c_int64()
    state = ClientRound()
    assert lib.client_replay_init(c.byref(state)) == 0
    for row, (_, expected, *_) in enumerate(rows):
        assert lib.client_replay_prepare(c.byref(state)) == 0
        assert lib.client_replay_step(c.byref(state), row, 25 * row, c.byref(output)) == 0
        assert state.step == FIRST + row + 1 and output.value == expected

    y, expected, p1_input, permit, p1_result, busy, p2_result = rows[0]
    values = (c.c_int32 * 2)(*y)
    frames = InputFrames()

    def start(sample=100):
        assert lib.client_replay_init(c.byref(state)) == 0
        assert lib.client_replay_prepare(c.byref(state)) == 0
        assert lib.client_round_begin(c.byref(state), values, sample, 25, c.byref(frames)) == 0
        assert bytes(frames.p1) == p1_input and bytes(frames.p2) == permit

    def receive(role, raw, now=101, normal_end=1):
        return lib.client_round_result(c.byref(state), role, raw, len(raw), normal_end, now)

    def take(now=101, limit=LIMIT_Q32):
        return lib.client_round_take(c.byref(state), now, limit, c.byref(output))

    def stopped(reason):
        output.value = 123
        assert state.fault == reason and state.step == FIRST and state.active == 0
        assert take() == -1 and output.value == 123
        assert receive(p1, p1_result) == -1 and state.fault == reason

    assert lib.client_replay_init(c.byref(state)) == 0
    assert lib.client_round_begin(c.byref(state), values, 100, 25, c.byref(frames)) == -1
    stopped(sequence)
    start()
    assert lib.client_round_begin(c.byref(state), values, 100, 25, c.byref(frames)) == -1
    stopped(sequence)
    start()
    assert receive(p1, p1_result) == 1 and take() == 0
    assert receive(p1, p1_result) == -1
    stopped(sequence)
    start()
    assert receive(p2, p2_result) == 1 and take() == 0
    assert receive(p2, p2_result) == -1
    stopped(sequence)
    start()
    assert receive(p1, p1_result) == 1 and take(125) == -1
    stopped(deadline)
    start()
    assert receive(p1, p1_result) == 1 and receive(p2, p2_result) == 1
    assert take(125) == -1
    stopped(deadline)
    start()
    assert receive(p1, p1_result, now=125) == -1
    stopped(deadline)
    start(0xFFFFFFF8)
    assert receive(p1, p1_result, now=0) == 1 and receive(p2, p2_result, now=15) == 1
    assert take(16) == 1 and output.value == expected and take(16) == 0
    start(0xFFFFFFF8)
    assert lib.client_round_poll(c.byref(state), 17) == -1
    stopped(deadline)
    start()
    assert receive(p2, busy) == 0 and take() == 0 and receive(p2, busy) == -1
    stopped(busy_limit)

    p1_bad_step = struct.pack("!BQ", 6, FIRST + 1) + p1_result[9:]
    p1_bad_value = p1_result[:9] + compact.MODULUS.to_bytes(16, "big")
    p2_bad_step = compact.frame(binding, compact.COMMITTED, FIRST + 1, p2_result[17:-2])
    p2_bad_binding = compact.frame(bytes(32), compact.COMMITTED, FIRST, p2_result[17:-2])
    p2_bad_crc = p2_result[:-1] + bytes([p2_result[-1] ^ 1])
    p2_bad_busy = compact.frame(binding, compact.BUSY, FIRST, bytes(15) + b"\x01")
    for role, raw in ((p1, p1_bad_step), (p1, p1_result[:-1]), (p1, p1_bad_value),
                      (p2, p2_bad_step), (p2, p2_bad_binding), (p2, p2_bad_crc),
                      (p2, p2_bad_busy), (p2, p2_result[:-1]), (p2, p1_result)):
        start()
        assert receive(role, raw) == -1
        stopped(frame_error)
    start()
    assert receive(p2, p2_result, normal_end=0) == -1
    stopped(transport)
    start()
    assert receive(p1, p1_result) == 1 and receive(p2, p2_result) == 1
    assert take(limit=abs(expected) - 1) == -1
    stopped(numeric)
    start()
    assert receive(p1, p1_result) == 1 and receive(p2, p2_result) == 1
    assert take(limit=abs(expected)) == 1 and output.value == expected
    assert receive(p1, p1_result) == -1 and state.step == FIRST + 1

    encoded = c.c_int32()
    for raw, result in ((-1.5, -1), (-0.75, -1), (-0.5, 0), (0.5, 1), (1.5, 2),
                        (-2147483648, -2147483648), (2147483647, 2147483647)):
        assert lib.client_encode_q16(raw / 65536, c.byref(encoded)) == 0 and encoded.value == result
    for raw in (float("nan"), float("inf"), -32769, 32768, (2147483647.5 / 65536)):
        assert lib.client_encode_q16(raw, c.byref(encoded)) == -1
    for _, _, inp, _, result, _, _ in rows:
        for app in (inp, result):
            envelope = c.create_string_buffer(app, len(app) + 2)
            assert lib.client_uart_seal(envelope, len(envelope)) == 0
            assert envelope.raw == app + crc_hqx(app, 0xFFFF).to_bytes(2, "big")
            assert lib.client_uart_check(envelope, len(envelope)) == 0
            envelope[9] = bytes([envelope.raw[9] ^ 1])
            assert lib.client_uart_check(envelope, len(envelope)) == -1
            assert lib.client_uart_check(envelope, len(envelope) - 1) == -1
    print("Client: 24 public rows match Python; sequence, deadline/wrap, framing, busy and numeric gates passed")


if __name__ == "__main__":
    verify(load())
