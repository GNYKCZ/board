"""Run the three production public-test owners over simulated transaction boundaries."""
import ctypes as c
from binascii import crc_hqx
import json
import os
from pathlib import Path
import subprocess
import sys

from archive_board_records import compare, parse
from export_client_fixture import BOARD, fixture, write_fixture


class Records(c.Structure):
    _fields_ = [("completed", c.c_uint32), ("failure", c.c_uint32), ("link_error", c.c_uint32),
                ("address_retries", c.c_uint32), ("max_round_ms", c.c_uint32),
                ("i2c_hz", c.c_uint32), ("credit_queries", c.c_uint32), ("replenished", c.c_uint32),
                ("min_stock", c.c_uint32), ("max_client_ready_ms", c.c_uint32),
                ("ready_completed", c.c_uint32),
                ("result_ms", c.c_uint16 * 24), ("client_ready_ms", c.c_uint16 * 24),
                ("output_q32", c.c_int64 * 24)]


def build():
    subprocess.run([sys.executable, str(BOARD / "tests/check_two_board_test.py")], check=True)
    folder = BOARD / "tests/Build/three_board"
    write_fixture(folder)
    compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
    common, platform, client = BOARD / "Common", BOARD / "Platform", BOARD / "client"
    frame = client / "Protocol/client_uart_frame.c"
    sources = [common / f"{name}.c" for name in ("field", "wire", "wire_identity")]

    def dll(name, includes, extra, defines=()):
        target = folder / f"{name}.dll"
        subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-shared",
                        *defines, *[arg for p in (common, platform, client / "Protocol", *includes)
                                    for arg in ("-I", str(p))],
                        *map(str, [*sources, frame, *extra]), "-o", str(target)], env=env, check=True)
        return c.CDLL(str(target))

    peers = []
    for role in (1, 2):
        extra = [platform / "two_board_test.c", BOARD / "tests/replay_host.c"]
        extra += [common / f"{name}.c" for name in
                  ("round_runtime", "material_pool", "secure_compute", "p2_client", "test_records")]
        peer = dll(f"p{role}", [BOARD / "tests/Build/replay"], extra,
                   ["-DBOARD_THREE_BOARD_TEST=1", f"-DBOARD_ROLE_P1={2-role}"])
        peer.host_complete.argtypes = [c.c_char_p, c.c_uint]
        peer.host_client_complete.argtypes = [c.c_uint, c.c_char_p, c.c_uint]
        peers.append(peer)
    runner = dll("client", [folder, client / "App", client / "Tests", client / "Platform"],
                 [client / "App/client_round.c", client / "Tests/client_replay.c",
                  client / "Tests/three_client.c", BOARD / "tests/three_client_host.c"])
    runner.link_buffer.restype = c.c_void_p
    runner.link_complete.argtypes = [c.c_uint, c.c_char_p]
    return peers, runner


def run(peers, client, damage=None, rate=300000):
    p1, p2 = peers
    _, expected = fixture()
    for peer in peers:
        peer.Transport_Stop()
        peer.TwoBoardTest_Init()
    counts = dict(material=0, permit=0, credit=0, results=0, uart=0)
    exceptions = []
    reject_credit_address_once = True

    @c.CFUNCTYPE(None, c.c_uint32)
    def pump(now):
        nonlocal reject_credit_address_once
        try:
            for peer in peers:
                peer.host_poll(now)
            if all(peer.host_pending() for peer in peers):
                length = p1.host_length()
                assert p2.host_length() == length
                frames = [bytes((c.c_uint8 * 576).in_dll(peer, "g_spi_tx"))[:length] for peer in peers]
                p1.host_complete(frames[1], length)
                p2.host_complete(frames[0], length)
            if (length := client.link_pending(0)) and p1.host_client_armed(0):
                assert length == p1.host_client_armed(0) == 43
                data = c.string_at(client.link_buffer(0), length)
                if damage == "hello" and data[0] == 0x60:
                    data = data[:-1] + bytes([data[-1] ^ 1])
                if data[0] == 1:
                    row = counts["uart"]
                    assert data[:-2] == expected[row][2]
                    counts["uart"] += 1
                    if damage == "input" and row == 0:
                        data = data[:-1] + bytes([data[-1] ^ 1])
                p1.host_client_complete(0, data, length)
                client.link_complete(0, None)
            if (length := client.link_pending(1)) and p1.host_client_armed(1):
                assert length == p1.host_client_armed(1) == 27
                data = bytes((c.c_uint8 * 64).in_dll(p1, "g_client_tx"))[:length]
                p1.host_client_complete(1, None, length)
                client.link_complete(1, data)
            if length := client.link_pending(2):
                reading = client.link_i2c_read()
                armed = p2.host_client_armed(reading)
                if not armed or (reading and length == 31 and reject_credit_address_once):
                    if armed and reading and length == 31:
                        reject_credit_address_once = False
                    client.link_nack()
                elif reading:
                    assert length == armed
                    data = bytes((c.c_uint8 * 64).in_dll(p2, "g_client_tx"))[:length]
                    if length == 35:
                        counts["results"] += 1
                        if damage == "result" and counts["results"] == 1:
                            data = data[:-1] + bytes([data[-1] ^ 1])
                    elif damage in ("credit_slot", "credit_base", "credit_query") and counts["credit"] == 2:
                        # Leave the checksum valid to exercise ledger and correlation checks.
                        index = {"credit_slot": 27, "credit_base": 24, "credit_query": 16}[damage]
                        body = bytearray(data[:-2])
                        body[index] ^= 1
                        data = bytes(body) + crc_hqx(body, 0xFFFF).to_bytes(2, "big")
                    p2.host_client_complete(1, None, length)
                    client.link_complete(2, data)
                else:
                    assert armed == 72
                    data = c.string_at(client.link_buffer(2), length)
                    tag = data[0]
                    if 0x30 <= tag <= 0x33:
                        counts["material"] += 1
                        if damage == "material" and counts["material"] == 1:
                            data = data[:-1] + bytes([data[-1] ^ 1])
                    elif tag == 0x36:
                        assert data == expected[counts["permit"]][3]
                        counts["permit"] += 1
                    elif tag == 0x34:
                        counts["credit"] += 1
                        assert int.from_bytes(data[9:17], "big") == counts["credit"]
                        if counts["credit"] > 1:
                            assert counts["results"] == 2 * (counts["credit"] - 1)
                    else:
                        raise AssertionError(f"Unexpected I2C tag {tag}")
                    p2.host_client_complete(0, data, length)
                    client.link_complete(2, None)
        except Exception as exc:
            exceptions.append(exc)
            client.client_link_abort()

    status = client.run_client(pump, rate)
    if exceptions:
        raise exceptions[0]
    for peer in peers:
        peer.host_poll(1000)
    records = Records.in_dll(client, "records")
    assert records.i2c_hz == rate
    chunks = []
    send_type = c.CFUNCTYPE(None, c.c_char_p)
    client.three_client_export.argtypes = [c.POINTER(Records), send_type]
    client.three_client_export(c.byref(records), send_type(chunks.append))
    lines = b"".join(chunks).decode("ascii").splitlines()
    assert lines[-1] == "END THREE BOARD RECORDS" and len(lines) == records.completed + 4
    if damage:
        assert status != 0 and records.failure == status
        if damage.startswith("credit_"):
            assert records.completed == 2 and counts["permit"] == 2 and counts["material"] == 16
            assert records.ready_completed == 1 and lines[-2].endswith(",")
            return
        assert records.completed == 0
        if damage in ("input", "hello"):
            assert p1.host_failure() != 0
        if damage == "material":
            assert p2.host_failure() != 0
        return
    assert status == 0, (status, records.completed, counts, [peer.host_failure() for peer in peers])
    assert records.completed == 24 and records.address_retries >= 1
    assert records.ready_completed == records.completed - 1 and lines[-2].endswith(",")
    assert (records.credit_queries, records.replenished, records.min_stock) == (11, 20, 2)
    assert all(0 < result <= ready for result, ready in
               zip(records.result_ms[:records.ready_completed], records.client_ready_ms[:records.ready_completed]))
    assert records.max_round_ms == max(records.result_ms)
    assert records.max_client_ready_ms == max(records.client_ready_ms)
    assert list(records.output_q32) == [row[1] for row in expected]
    assert [int(line.split(",")[1]) for line in lines[3:-1]] == list(records.output_q32)
    assert counts == dict(material=96, permit=24, credit=11, results=24, uart=24)
    raw = (BOARD / "tests/cart_pole_25ms_kat.json").read_bytes()
    kat = json.loads(raw)
    snapshots = []
    for role, peer in enumerate(peers, 1):
        image = bytes((c.c_uint8 * 2432).in_dll(peer, "g_test_records"))
        assert peer.host_status() == 10 and peer.host_failure() == 0 and image[11] == 3
        snapshots.append(parse(image, role, kat, raw))
    assert compare(*snapshots, kat)[1]


if __name__ == "__main__":
    boards, runner = build()
    run(boards, runner)
    run(boards, runner, rate=100000)
    for fault in ("hello", "material", "input", "result", "credit_slot", "credit_base", "credit_query"):
        run(boards, runner, fault)
    print("Three owners: both clock profiles, 24 outputs and 120 peer fields match Python; "
          "11 credit queries, 20 refills, and fault handling passed")
