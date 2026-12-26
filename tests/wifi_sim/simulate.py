"""Run the Live52 G/P1/P2 firmware against a simulated M and shared radio."""

import argparse
import csv
import ctypes as C
from dataclasses import dataclass
import heapq
import json
import math
import os
from pathlib import Path
import random
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET
import zlib


HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = ROOT / "tests/Build/wifi_sim"
TICK_US = 25
M_SPI_US = math.ceil(64 * 8 / 2.25)
LINKS = ("G-P1", "G-P2", "P1-P2")
HELLO, START, MEAS, READ, RESULT = 1, 2, 3, 4, 5
PREPARED, APPLIED, ARMED, PREVIEW = 7, 8, 9, 10


def build(cc, output_dir, bench=False):
    compiler_dir = str(Path(cc).resolve().parent)
    os.environ["PATH"] = compiler_dir + os.pathsep + os.environ.get("PATH", "")
    common = [f"Common/{name}.c" for name in (
        "field", "wire", "wire_identity", "secure_compute", "material_pool",
        "round_runtime", "p2_client", "test_records", "wire_self_test",
    )]
    peers = common + ["Platform/peer_service.c", "Platform/WIFI/peer_radio.c", "Gateway/PROTOCOL/p1_link.c",
                      "Gateway/PROTOCOL/session_wire.c", "tests/wifi_sim/peer_io.c"]
    gateway = [f"Gateway/{path}.c" for path in (
        "APP/gateway", "APP/session", "APP/control_round", "MATERIAL/dealer",
        "MATERIAL/field", "MATERIAL/refill", "PROTOCOL/wire", "PROTOCOL/wire_identity",
        "PROTOCOL/wire_self_test", "PROTOCOL/p1_link", "PROTOCOL/session_wire",
        "PROTOCOL/hardware_links", "TEST/three_board_test", "DIAGNOSTICS/records",
        "MOTOR/motor_test", "MOTOR/dz_trim",
    )] + ["motor/REMOTE/motor_wire.c", "tests/wifi_sim/gateway_io.c", "tests/wifi_sim/motor_io.c"]

    for role, project, sources, extra in (
        ("g", "Gateway/G.uvprojx", gateway, []),
        ("p1", "P1/P1.uvprojx", peers, ["Common", "Platform", "Gateway/PROTOCOL", "Gateway/HARDWARE/USART2_P1"]),
        ("p2", "P2/P2.uvprojx", peers, ["Common", "Platform", "Gateway/PROTOCOL", "Gateway/HARDWARE/USART2_P1"]),
    ):
        project = ROOT / project
        target = next(t for t in ET.parse(project).iter("Target") if t.findtext("TargetName") == "Live52")
        controls = target.find("TargetOption/TargetArmAds/Cads/VariousControls")
        defines = [f"-D{item}" for item in controls.findtext("Define").split(",")]
        if bench:
            sources = [s for s in sources if s not in ("tests/wifi_sim/gateway_io.c", "tests/wifi_sim/peer_io.c")]
            sources += ["Platform/WIFI/bench_io.c", "tests/wifi_sim/bench_host.c"]
            defines += [f"-DWIFI_ROLE={('g','p1','p2').index(role)}", "-IPlatform/WIFI"]
        includes = [HERE, *(ROOT / path for path in extra)]
        includes += [project.parent / item.replace("\\", "/") for item in controls.findtext("IncludePath").split(";") if item]
        subprocess.run([cc, "-std=c99", "-O2", "-shared", "-Wall", "-Wextra",
                        "-Wno-unused-const-variable", "-Wno-unused-parameter",
                        *defines, *(f"-I{path}" for path in includes), *sources,
                        "-o", str(output_dir / f"{role}.dll")], cwd=ROOT, check=True)


def load_firmware(output_dir):
    g, p1, p2 = [C.CDLL(str(output_dir / f"{role}.dll")) for role in ("g", "p1", "p2")]
    for lib in (g, p1, p2):
        lib.host_uart_tx_data.restype = C.c_void_p
        lib.host_uart_deliver.argtypes = [C.c_char_p, C.c_uint]
        lib.host_poll.argtypes = [C.c_uint32]
    for lib in (p1, p2):
        lib.host_peer_data.restype = lib.host_spi_tx_data.restype = C.c_void_p
        lib.host_peer_deliver.argtypes = lib.host_spi_deliver.argtypes = [C.c_char_p, C.c_uint]
    g.host_spi_tx_data.restype = C.c_void_p
    g.host_spi_complete.argtypes = [C.c_char_p, C.c_uint]
    g.host_m_cs_begin.argtypes = [C.c_void_p]
    g.host_m_cs_end.argtypes = [C.c_char_p]
    g.MrDrivePwm.argtypes = [C.c_int64, C.c_uint32]
    g.MrDrivePwm.restype = C.c_int32
    return g, p1, p2


@dataclass(frozen=True)
class Scenario:
    name: str
    rate_mbps: int = 0  # Zero selects the original independent wired links.
    overhead_us: int = 0
    jitter_us: int = 0
    drop_link: str = ""
    retry_wait_us: int = 0
    suppress_peer_dummy: bool = False
    wifi_links: tuple[str, ...] = LINKS
    peer_bridge: bool = False
    local_spi_hz: int = 0
    local_spi_setup_us: int = 0


class PeerRadioReceiver(C.Structure):
    _fields_ = [("epoch", C.c_uint64), ("last_sequence", C.c_uint32),
                ("last_length", C.c_uint16), ("last_crc", C.c_uint16)]


class PeerBridge:
    """Exercise the portable bridge with separate receivers at both peers."""

    def __init__(self, p1):
        self.api = p1
        ref = C.POINTER(PeerRadioReceiver)
        self.api.PeerRadio_Init.argtypes = [ref, C.c_uint64]
        self.api.PeerRadio_Init.restype = None
        self.api.PeerRadio_Pack.argtypes = [C.c_void_p, C.c_size_t, C.c_uint64, C.c_uint32,
                                           C.c_char_p, C.c_size_t]
        self.api.PeerRadio_MakePlaceholder.argtypes = [C.c_void_p, C.c_size_t]
        self.api.PeerRadio_Receive.argtypes = [ref, C.c_char_p, C.c_size_t, C.c_void_p, C.c_size_t]
        self.api.PeerRadio_RetryFits.argtypes = [C.c_uint64, C.c_uint64, C.c_uint32, C.c_uint]
        self.epoch = None
        self.receivers = (PeerRadioReceiver(), PeerRadioReceiver())
        self.next_sequence = [1, 1]
        self.duplicates = 0

    def check_session(self, frame1, frame2):
        if frame1[:1] == frame2[:1] == b"\x61" and len(frame1) == len(frame2) == 52:
            epoch = int.from_bytes(frame1[42:50], "big")
            if not epoch or epoch != int.from_bytes(frame2[42:50], "big"):
                raise RuntimeError("P1 and P2 presented different startup epochs")
            if epoch != self.epoch:
                self.epoch = epoch
                self.next_sequence = [1, 1]
                for receiver in self.receivers:
                    self.api.PeerRadio_Init(C.byref(receiver), epoch)
        if self.epoch is None:
            raise RuntimeError("No validated startup epoch for the peer bridge")

    def pack(self, sender, frame):
        buffer = C.create_string_buffer(1470)
        length = self.api.PeerRadio_Pack(buffer, len(buffer), self.epoch, self.next_sequence[sender], frame, len(frame))
        if length < 0:
            raise RuntimeError("Bridge refused a local SPI frame")
        if length:
            self.next_sequence[sender] += 1
        return buffer.raw[:length]

    def unpack(self, recipient, packet, frame_length):
        target = C.create_string_buffer(frame_length)
        if not packet:
            if self.api.PeerRadio_MakePlaceholder(target, frame_length) != 0:
                raise RuntimeError("Bridge could not recreate SPI placeholder")
            return target.raw
        receiver = C.byref(self.receivers[recipient])
        if self.api.PeerRadio_Receive(receiver, packet, len(packet), target, frame_length) != 1:
            raise RuntimeError("Bridge refused the next valid peer packet")
        if not self.duplicates:
            # Emulate a repeated datagram after local delivery and after its
            # acknowledgement was lost. The owner only receives the first one.
            if self.api.PeerRadio_Receive(receiver, packet, len(packet), None, 0) != 0:
                raise RuntimeError("Bridge did not detect a repeated datagram")
            self.duplicates += 1
        return target.raw


class Network:
    def __init__(self, scenario, seed, trace_slot=None, bridge=None):
        self.scenario = scenario
        self.random = random.Random(seed)
        self.events = []
        self.pending = set()
        self.available = 0
        self.sequence = 0
        self.dropped = 0
        self.retries = 0
        self.retry_expired = 0
        self.command_cutoff = None
        self.links = {name: {"frames": 0, "bytes": 0, "max_queue_us": 0, "max_payload_bytes": 0} for name in LINKS}
        self.startup_bytes = None
        self.trace_slot = trace_slot
        self.slot = -1
        self.trace = []
        self.bridge = bridge

    def sample(self, cutoff):
        self.slot += 1
        self.command_cutoff = cutoff
        if self.startup_bytes is None:
            self.startup_bytes = sum(link["bytes"] for link in self.links.values())

    def at(self, time_us, callback):
        self.sequence += 1
        heapq.heappush(self.events, (time_us, self.sequence, callback))

    def airtime(self, lengths):
        return sum(math.ceil(length * 8 / self.scenario.rate_mbps)
                   + self.scenario.overhead_us
                   + self.random.randint(0, self.scenario.jitter_us) for length in lengths)

    def local_spi_time(self, lengths):
        if not self.scenario.local_spi_hz:
            return 0
        dma_bytes = (max(lengths) + 3) & ~3
        return math.ceil(dma_bytes * 8_000_000 / self.scenario.local_spi_hz) + self.scenario.local_spi_setup_us

    def transport(self, now, lane, link, lengths, complete, frame_types):
        counts = self.links[link]
        counts["frames"] += len(lengths)
        counts["bytes"] += sum(lengths)
        counts["max_payload_bytes"] = max(counts["max_payload_bytes"], *lengths)
        self.pending.add(lane)

        def done(_now):
            self.pending.remove(lane)
            complete()

        local_us = 0
        if self.scenario.rate_mbps and link in self.scenario.wifi_links:
            local_us = self.local_spi_time(lengths)
            start = max(self.available, now + local_us)
            counts["max_queue_us"] = max(counts["max_queue_us"], start - now - local_us)
            air_end = start + self.airtime(lengths)
            self.available = air_end
            finish = air_end + local_us
            if self.trace_slot is not None and self.slot in (self.trace_slot - 1, self.trace_slot):
                payload_us = sum(math.ceil(length * 8 / self.scenario.rate_mbps) for length in lengths)
                self.trace.append({
                    "link": link, "types": [f"0x{tag:02x}" for tag in frame_types],
                    "bytes": sum(lengths), "frames": len(lengths), "queued_us": now,
                    "air_start_us": start, "air_end_us": air_end,
                    "payload_us": payload_us, "fixed_and_jitter_us": air_end - start - payload_us,
                    "local_spi_us_each_end": local_us,
                })
        else:
            finish = now + (20 * sum(lengths) if link == "G-P1" else math.ceil(max(lengths) * 8 / 2.25))
        if self.command_cutoff is None or self.scenario.drop_link != link or self.dropped:
            self.at(finish, done)
            return
        self.dropped += 1
        if not self.scenario.retry_wait_us:
            return  # The original transaction stays pending until M times out.
        cutoff = self.command_cutoff
        ready = finish + self.scenario.retry_wait_us

        def fits(now, cost):
            if self.bridge and link == "P1-P2":
                return self.bridge.api.PeerRadio_RetryFits(now, cutoff, cost, self.retries)
            return now + cost < cutoff

        if not fits(ready, M_SPI_US):
            self.retry_expired += 1
            return

        def retry(now):
            start = max(self.available, now)
            end = start + self.airtime(lengths[:1])
            delivery = end + local_us
            finish_on_tick = math.ceil(delivery / TICK_US) * TICK_US
            if not fits(now, finish_on_tick - now + M_SPI_US):
                self.retry_expired += 1
                return
            self.available = end
            self.retries += 1
            counts["frames"] += 1
            counts["bytes"] += lengths[0]
            counts["max_queue_us"] = max(counts["max_queue_us"], start - now)
            self.at(delivery, done)

        self.at(ready, retry)

    def deliver(self, now):
        while self.events and self.events[0][0] <= now:
            _, _, callback = heapq.heappop(self.events)
            callback(now)


def route(g, p1, p2, network, now):
    # The host adapters expose armed buffers. The radio model does not carry
    # SPI clocking/dummy bytes, and exchanges at most one operation per lane.
    if "peer" not in network.pending and (length := p1.host_peer_length()) and p2.host_peer_length() == length:
        raw1 = C.string_at(p1.host_peer_data(), length)
        raw2 = C.string_at(p2.host_peer_data(), length)
        bridge = network.bridge
        if bridge:
            bridge.check_session(raw1, raw2)
            packet1, packet2 = bridge.pack(0, raw1), bridge.pack(1, raw2)

        def peer_done(data1=raw1, data2=raw2):
            if bridge:
                data1 = bridge.unpack(1, packet1, len(data1))
                data2 = bridge.unpack(0, packet2, len(data2))
            p1.host_peer_deliver(data2, len(data2))
            p2.host_peer_deliver(data1, len(data1))

        # The wired peer DMA clocks an all-zero dummy body plus its CRC for
        # one-way phases. Model rebuilding that frame at the local bridge.
        # Both owners still see exactly the bytes and completion they expect.
        if bridge:
            transmitted = tuple((len(packet), raw[0]) for packet, raw in ((packet1, raw1), (packet2, raw2)) if packet)
        else:
            transmitted = tuple((len(raw), raw[0]) for raw in (raw1, raw2)
                                if not network.scenario.suppress_peer_dummy or any(raw[:-2]))
        if not transmitted:
            raise RuntimeError("Peer transaction has no real frame")
        lengths, tags = zip(*transmitted)
        network.transport(now, "peer", "P1-P2", lengths, peer_done, tags)

    for lane, src, dst in (("g-tx", g, p1), ("p1-tx", p1, g)):
        if lane not in network.pending and (length := src.host_uart_tx_length()) and dst.host_uart_rx_length() == length:
            frame = C.string_at(src.host_uart_tx_data(), length)

            def uart_done(sender=src, receiver=dst, data=frame):
                receiver.host_uart_deliver(data, len(data))
                sender.host_uart_tx_done()

            network.transport(now, lane, "G-P1", (length,), uart_done, (frame[0],))

    if "p2" in network.pending or not (length := g.host_spi_length()) or not p2.host_spi_ready():
        return
    request = C.string_at(g.host_spi_tx_data(), length)
    if p2.host_spi_transmitting():
        if request != bytes(length) or p2.host_spi_tx_length() != length:
            raise RuntimeError("G asked to write while P2 had an explicit response")
        reply = C.string_at(p2.host_spi_tx_data(), length)

        def spi_done():
            g.host_spi_complete(reply, length)
            p2.host_spi_tx_done(length)

        lengths = (length,)
        types = (reply[0],)
    else:
        if not request[0]:
            raise RuntimeError("G asked to read while P2 was listening")
        boot_bytes = g.host_boot_bytes()
        reply = C.string_at(p2.host_spi_tx_data(), min(length, boot_bytes)).ljust(length, b"\0")

        def spi_done():
            p2.host_spi_deliver(request, length)
            g.host_spi_complete(reply, length)

        lengths = (length, length) if length == boot_bytes else (length,)
        types = (request[0], reply[0]) if length == boot_bytes else (request[0],)
    network.transport(now, "p2", "G-P2", lengths, spi_done, types)


class Motor:
    """M's frame exchange and command cutoff on a modeled 2.25 MHz SPI link."""

    def __init__(self, gateway, trace_slot=None):
        self.g = gateway
        self.profile = gateway.host_m_profile()
        self.period = gateway.host_m_period()
        self.deadline = gateway.host_m_deadline()
        self.apply = gateway.host_m_apply()
        self.row = self.previews = self.session = self.offered = 0
        self.pending = self.sample = None
        self.next_sample = self.next_hello = self.next_preview = 0
        self.armed = self.signed_preview = False
        self.phase = "startup"
        self.failure = None
        self.rows = []
        self.ready_at_sample = None
        self.ready_margins = []
        self.ready_since_ack = None
        self.trace_slot = trace_slot
        self.trace_read_start = None

    def transfer(self, now, kind, session, row, payload=b""):
        if kind == READ and row == self.trace_slot:
            self.trace_read_start = now
        frame = bytearray(64)
        struct.pack_into("<2sBBIQQII", frame, 0, b"MG", 2, kind, 64, session, row, self.profile, 2)
        frame[32:32 + len(payload)] = payload
        struct.pack_into("<I", frame, 60, zlib.crc32(frame[:60]))
        reply = C.create_string_buffer(64)
        self.g.host_m_cs_begin(reply)
        self.pending = (now + M_SPI_US, kind, bytes(frame), reply.raw)

    def poll(self, now):
        if self.phase == "sample" and self.row and self.ready_since_ack is None and self.g.host_g_ready():
            self.ready_since_ack = now
        if self.pending:
            finish, kind, frame, reply = self.pending
            if now < finish:
                return
            self.pending = None
            self.g.host_m_cs_end(frame)
            if kind == HELLO and reply[3] in (PREPARED, ARMED) and int.from_bytes(reply[32:40], "little") == 1:
                self.offered = int.from_bytes(reply[8:16], "little")
                self.armed = reply[3] == ARMED
            elif kind == HELLO and reply[3] == START:
                self.session = int.from_bytes(reply[8:16], "little")
                self.validate(reply, START, 0)
                if self.session != self.offered or not self.signed_preview or int.from_bytes(reply[40:44], "little") != self.previews:
                    raise RuntimeError("START did not match M's latest preview")
                self.next_sample = max(self.next_preview, now)
                self.phase = "sample"
            elif kind == READ:
                self.validate(reply, RESULT, self.row)
                if finish - self.sample >= self.deadline:
                    self.failure = "command_deadline"
                    return
                self.command_at = finish
                self.request = int.from_bytes(reply[32:40], "little", signed=True)
                self.phase = "apply"
            elif kind == APPLIED:
                self.row += 1
                self.phase = "sample"

        if self.phase == "startup":
            if self.offered and not self.signed_preview and now >= self.next_preview:
                self.previews += 1
                self.next_preview = now + self.period
                self.signed_preview = self.armed and bool(self.g.MotorTest_KeyReady())
                self.transfer(now, PREVIEW, self.offered, self.previews,
                              struct.pack("<4iIII", 14, -28, 0, 0, 0, self.signed_preview, 0))
            elif now >= self.next_hello:
                self.next_hello = now + (1000 if self.signed_preview else 5000)
                self.transfer(now, HELLO, 0, 0, struct.pack("<QIIQI", 1, 0, 0, self.offered, 2 if self.armed else 0))
        elif self.phase == "sample" and now >= self.next_sample:
            self.sample = now
            self.ready_at_sample = bool(self.g.host_g_ready())
            if self.row and self.ready_at_sample:
                self.ready_margins.append(self.next_sample - self.ready_since_ack)
            self.ready_since_ack = None
            self.next_sample += self.period
            position = ((self.row * 3) % 121) - 60
            angle = ((self.row * 7) % 81) - 40
            self.transfer(now, MEAS, self.session, self.row, struct.pack("<iiI", position, angle, now & 65535))
            self.phase = "result"
        elif self.phase == "result":
            age = now - self.sample
            if age >= self.deadline:
                self.failure = "command_deadline"
            elif age + M_SPI_US < self.deadline and self.g.host_m_ready():
                self.transfer(now, READ, self.session, self.row)
        elif self.phase == "apply" and now >= self.sample + self.apply:
            pwm = self.g.MrDrivePwm(self.request, 12000)
            self.rows.append([self.row, self.sample, self.command_at - self.sample, self.request, pwm,
                              now - self.sample])
            self.transfer(now, APPLIED, self.session, self.row, struct.pack(
                "<qIiII", self.request, now & 65535, pwm, 12000, self.command_at & 65535,
            ))

    def validate(self, frame, kind, row):
        expected = (b"MG", 2, kind, 64, self.session, row, self.profile, 2)
        if struct.unpack_from("<2sBBIQQII", frame) != expected or zlib.crc32(frame[:60]) != struct.unpack_from("<I", frame, 60)[0]:
            raise RuntimeError(f"Invalid M response for frame {kind}, row {row}: {frame.hex()}")


def command_breakdown(motor, network, trace_slot):
    if trace_slot is None or trace_slot >= len(motor.rows) or not network.scenario.rate_mbps:
        return None
    sample, duration = motor.rows[trace_slot][1:3]
    window_start, window_end = sample + M_SPI_US, motor.trace_read_start
    events = []
    payload = fixed = 0
    for event in network.trace:
        start, end = event["air_start_us"], event["air_end_us"]
        overlap = max(0, min(window_end, end) - max(window_start, start))
        if overlap == 0:
            continue
        # The model has one combined fixed cost per frame. Keep any boundary
        # overlap explicit instead of assigning part of the cost to a component.
        if overlap == end - start:
            payload += event["payload_us"]
            fixed += event["fixed_and_jitter_us"]
        events.append({**event, "overlap_us": overlap})
    occupied = sum(event["overlap_us"] for event in events)
    return {
        "slot": trace_slot, "sample_us": sample, "read_start_us": window_end,
        "accepted_us": sample + duration, "motor_spi_us": 2 * M_SPI_US,
        "radio_payload_us": payload, "radio_fixed_and_jitter_us": fixed,
        "radio_partial_overlap_us": occupied - payload - fixed,
        "outside_radio_and_motor_spi_us": duration - 2 * M_SPI_US - occupied,
        "air_events": events,
    }


def run(scenario, slots, seed, output_dir, trace_slot=None):
    g, p1, p2 = load_firmware(output_dir)
    motor = Motor(g, trace_slot)
    bridge = PeerBridge(p1) if scenario.peer_bridge else None
    network = Network(scenario, seed, trace_slot, bridge)
    g.Gateway_Init()
    for peer in (p1, p2):
        peer.host_init()
    sampled_at = None
    for now in range(0, 15_000_000 + slots * motor.period, TICK_US):
        network.deliver(now)
        for _ in range(8):  # Software-only progress within one clock quantum.
            g.host_poll(now)
            for peer in (p1, p2):
                peer.host_poll(now)
            route(g, p1, p2, network, now)
        if motor.row < slots or motor.pending:
            motor.poll(now)
            if motor.sample != sampled_at:
                sampled_at = motor.sample
                network.sample(sampled_at + motor.deadline)
        if g.host_g_failed() or motor.failure:
            break
        if g.host_m_completed() == slots and (slots < 4096 or g.host_m_terminal()):
            break
    completed = g.host_m_completed()
    failure = motor.failure
    if g.host_g_failed():
        failure = "gateway_not_ready_at_sample" if g.host_g_error() == 405 and motor.ready_at_sample is False else f"gateway_error_{g.host_g_error()}"
    if failure is None and (completed != slots or (slots == 4096 and not g.host_m_terminal())):
        failure = "simulation_timeout"

    delays = sorted(row[2] for row in motor.rows)
    summary = {
        "scenario": scenario.name, "slots": slots, "completed": completed,
        "deadline_us": motor.deadline, "first_failed_slot": completed if failure and completed < slots else None,
        "failure": failure, "g_error": g.host_g_error(), "g_motor_error": g.host_m_error(),
        "terminal_confirmed": bool(g.host_m_terminal()), "drops": network.dropped,
        "retries": network.retries, "retry_expired": network.retry_expired,
        "payload_bytes_after_first_sample": sum(link["bytes"] for link in network.links.values()) - (network.startup_bytes or 0),
        "min_gateway_ready_margin_us": min(motor.ready_margins, default=None),
        "p99_command_us": delays[math.ceil(0.99 * len(delays)) - 1] if delays else None,
        "max_command_us": delays[-1] if delays else None,
        "min_command_margin_us": motor.deadline - delays[-1] if delays else None,
        "period_us": motor.period, "scheduled_apply_us": motor.apply,
        "max_apply_error_us": max((abs(row[5] - motor.apply) for row in motor.rows), default=None),
        "radio_mbps": scenario.rate_mbps, "overhead_us": scenario.overhead_us,
        "jitter_us": scenario.jitter_us, "drop_link": scenario.drop_link, "links": network.links,
        "suppress_peer_dummy": scenario.suppress_peer_dummy,
        "peer_bridge_duplicates_filtered": bridge.duplicates if bridge else 0,
        "local_spi_hz": scenario.local_spi_hz,
        "local_spi_setup_us": scenario.local_spi_setup_us,
        "wifi_links": scenario.wifi_links if scenario.rate_mbps else (),
    }
    if trace_slot is not None:
        summary["command_breakdown"] = command_breakdown(motor, network, trace_slot)
    with (output_dir / f"{scenario.name}.csv").open("w", newline="", encoding="utf-8") as output:
        writer = csv.writer(output)
        writer.writerow(("slot", "sample_us", "command_us", "request_q32", "simulated_pwm", "apply_age_us"))
        writer.writerows(motor.rows)
    return summary, [(row[3], row[4], row[5]) for row in motor.rows]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cc", default=os.environ.get("BOARD_HOST_CC") or shutil.which("gcc") or "D:/mingw64/bin/gcc.exe")
    parser.add_argument("--slots", type=int, default=4096)
    parser.add_argument("--seed", type=int, default=570)
    parser.add_argument("--output", type=Path, default=OUT)
    parser.add_argument("--trace-slot", type=int, help="record a per-frame command timeline for this zero-based slot")
    parser.add_argument("--cases", nargs="+", metavar="CASE", help="select scenarios, plus the wired control")
    args = parser.parse_args()
    if not 1 <= args.slots <= 4096:
        parser.error("--slots must be between 1 and 4096")
    if args.trace_slot is not None and not 0 <= args.trace_slot < args.slots:
        parser.error("--trace-slot must select one of the planned slots")
    cases = [Scenario("wired"), Scenario("wifi-fast", 24, 200, 50),
             Scenario("wifi-1mbps", 1, 200, 50), Scenario("wifi-contention", 24, 750, 300)]
    cases += [Scenario(f"drop-{link.lower()}", 24, 200, 50, link) for link in LINKS]
    if args.cases:
        cases += [Scenario("wifi-6mbps", 6, 200, 50), Scenario("wifi-12mbps", 12, 200, 50),
                  Scenario("wifi-24mbps-guarded", 24, 350, 100),
                  Scenario("wifi-54mbps", 54, 200, 50), Scenario("wifi-24mbps-low-overhead", 24, 100, 50),
                  Scenario("wifi-24mbps-no-dummy", 24, 200, 50, suppress_peer_dummy=True),
                  Scenario("wifi-p1-p2-only", 24, 200, 50, suppress_peer_dummy=True, wifi_links=("P1-P2",)),
                  Scenario("wifi-p1-p2-only-low-overhead", 24, 100, 50,
                           suppress_peer_dummy=True, wifi_links=("P1-P2",)),
                  Scenario("wifi-g-p1-only", 24, 200, 50, wifi_links=("G-P1",))]
        cases += [Scenario(f"retry-{link.lower()}", 24, 200, 50, link, 300) for link in LINKS]
        cases += [Scenario("retry-expired", 24, 200, 50, "G-P1", 9000)]
        cases += [Scenario("wifi-peer-bridge", 24, 200, 50, suppress_peer_dummy=True, peer_bridge=True),
                  Scenario("retry-peer-bridge", 24, 200, 50, "P1-P2", 300, suppress_peer_dummy=True, peer_bridge=True),
                  Scenario("retry-peer-bridge-expired", 24, 200, 50, "P1-P2", 9000, suppress_peer_dummy=True, peer_bridge=True)]
        cases += [Scenario(f"wifi-local-spi-{hz}", 24, 200, 50, suppress_peer_dummy=True, peer_bridge=True,
                           local_spi_hz=hz, local_spi_setup_us=50) for hz in (2250000, 4500000, 9000000)]
        cases += [Scenario(f"wifi-rate-{rate}-spi-{hz}", rate, 200, 50, suppress_peer_dummy=True,
                           peer_bridge=True, local_spi_hz=hz, local_spi_setup_us=50)
                  for rate in (1, 6, 12, 54) for hz in (4500000, 9000000)]
        cases += [Scenario("wifi-busy-spi-9000000", 24, 750, 300, suppress_peer_dummy=True,
                           peer_bridge=True, local_spi_hz=9000000, local_spi_setup_us=50)]
        unknown = set(args.cases) - {case.name for case in cases}
        if unknown:
            parser.error(f"unknown scenarios: {', '.join(sorted(unknown))}")
        cases = [case for case in cases if case.name == "wired" or case.name in args.cases]
    output_dir = args.output.resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    build(args.cc, output_dir)
    summaries = []
    for case in cases:
        summary, outputs = run(case, args.slots, args.seed, output_dir, args.trace_slot)
        if case.name == "wired":
            reference = outputs
        summary["matches_wired_prefix"] = outputs == reference[:len(outputs)]
        summaries.append(summary)
        print(f"{case.name}: {summary['completed']}/{args.slots} completed, "
              f"P99/max {summary['p99_command_us']}/{summary['max_command_us']} us, "
              f"{summary['failure'] or 'ok'}", flush=True)
    (output_dir / "summary.json").write_text(json.dumps({"seed": args.seed, "tick_us": TICK_US,
                                                  "runs": summaries}, indent=2) + "\n", encoding="utf-8")
    if any(not run_summary["matches_wired_prefix"] for run_summary in summaries):
        raise SystemExit("A completed command, PWM or application offset differed from the wired control")
    for result in summaries:
        name = result["scenario"]
        if name in {"wired", "wifi-fast", "wifi-54mbps", "wifi-24mbps-low-overhead", "wifi-24mbps-no-dummy",
                    "wifi-p1-p2-only", "wifi-p1-p2-only-low-overhead", "wifi-g-p1-only", "wifi-peer-bridge"} and result["failure"]:
            raise SystemExit(f"Nominal check failed: {name}")
        if name.startswith("drop-") and (result["drops"] != 1 or result["failure"] != "command_deadline"):
            raise SystemExit(f"Unexpected loss handling: {name}")
        if name.startswith("retry-") and not name.endswith("-expired"):
            if result["retries"] != 1 or result["failure"]:
                raise SystemExit(f"Retry did not recover the injected loss: {name}")
        if name.endswith("-expired") and (result["retries"], result["retry_expired"], result["failure"]) != (0, 1, "command_deadline"):
            raise SystemExit("An expired retry was not rejected")


if __name__ == "__main__":
    main()
