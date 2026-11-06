"""Host reference for the frozen p2-i2c-preload-v1 extension."""
from binascii import crc_hqx
from dataclasses import dataclass, field
from hashlib import sha256
import struct

PROFILE = "p2-i2c-preload-v1"
MODULUS = 170141183631304285516341429987394736183
FRAGMENT, QUERY, STATUS, MEASUREMENT = range(0x21, 0x25)
HEADER = struct.Struct("!B16sQ")
STATUS_BODY = struct.Struct("!QBB4B")
CAPACITY, MATERIAL_BYTES, CHUNK = 4, 208, 36
CHUNK_COUNT = (MATERIAL_BYTES + CHUNK - 1) // CHUNK
FULL = (1 << CHUNK_COUNT) - 1
MAX_STEP = (1 << 64) - 1  # 保留 UINT64_MAX，避免提交版本回绕。
EMPTY, FILLING, VALID, SPENT = range(4)


class ProtocolError(ValueError):
    pass


def profile_binding(minimal_binding):
    if len(minimal_binding) != 32:
        raise ProtocolError("minimal binding length")
    return sha256(PROFILE.encode("ascii") + b"\0" + minimal_binding).digest()


def residues(data, count):
    if len(data) != 16 * count:
        raise ProtocolError("residue length")
    result = tuple(int.from_bytes(data[i:i + 16], "big") for i in range(0, len(data), 16))
    if any(x >= MODULUS for x in result):
        raise ProtocolError("noncanonical residue")
    return result


def frame(binding, tag, number, body=b""):
    if len(binding) != 32 or not 0 <= number <= MAX_STEP or len(body) > 37:
        raise ProtocolError("frame bounds")
    message = HEADER.pack(tag, binding[:16], number) + body
    return message + crc_hqx(message, 0xFFFF).to_bytes(2, "big")


def decode(binding, raw, tags):
    if len(binding) != 32 or not 27 <= len(raw) <= 64:
        raise ProtocolError("transaction length")
    if crc_hqx(raw[:-2], 0xFFFF) != int.from_bytes(raw[-2:], "big"):
        raise ProtocolError("CRC")
    tag, token, number = HEADER.unpack_from(raw)
    if token != binding[:16] or tag not in tags:
        raise ProtocolError("binding or direction")
    return tag, number, raw[HEADER.size:-2]


def fragments(binding, step, correction):
    residues(correction, 13)
    if not 0 <= step < MAX_STEP:
        raise ProtocolError("material step")
    return [frame(binding, FRAGMENT, step, bytes([i]) + correction[i*CHUNK:(i+1)*CHUNK])
            for i in range(CHUNK_COUNT)]


def decode_status(binding, raw, query_id):
    _, number, body = decode(binding, raw, (STATUS,))
    if number != query_id or len(body) != STATUS_BODY.size:
        raise ProtocolError("status query correlation or length")
    base, credit, packed, *maps = STATUS_BODY.unpack(body)
    states = [(packed >> (2*i)) & 3 for i in range(CAPACITY)]
    for i, (state, bitmap) in enumerate(zip(states, maps)):
        if base+i >= MAX_STEP:
            valid = state == SPENT and bitmap == 0
        elif state == FILLING:
            valid = 0 < bitmap < FULL
        else:
            valid = bitmap == (FULL if state == VALID else 0)
        if not valid or (state == SPENT and i != 0 and base+i < MAX_STEP):
            raise ProtocolError("invalid slot status")
    if credit != states.count(EMPTY):
        raise ProtocolError("invalid credit")
    return base, credit, states, maps


@dataclass
class Slot:
    data: bytearray = field(default_factory=lambda: bytearray(MATERIAL_BYTES))
    bitmap: int = 0
    state: int = EMPTY


class P2MaterialReceiver:
    """Bounded four-slot assembler. Session owner supplies verified full binding."""

    measurement_tag = MEASUREMENT

    def __init__(self, binding, base):
        if len(binding) != 32 or not 0 <= base <= MAX_STEP:
            raise ProtocolError("session configuration")
        self.binding = bytes(binding)
        self.base = base
        self.active = True
        self.slots = [Slot() for _ in range(CAPACITY)]

    def receive(self, raw):
        if not self.active:
            raise ProtocolError("closed session")
        tag, number, body = decode(self.binding, raw, (FRAGMENT, QUERY, self.measurement_tag))
        if tag == QUERY:
            if body:
                raise ProtocolError("query payload")
            states, maps = [], []
            for i in range(CAPACITY):
                step = self.base + i
                slot = self.slots[step % CAPACITY]
                available = step < MAX_STEP
                states.append(slot.state if available else SPENT)
                maps.append(slot.bitmap if available and slot.state in (FILLING, VALID) else 0)
            packed = sum(state << (2*i) for i, state in enumerate(states))
            return frame(self.binding, STATUS, number,
                         STATUS_BODY.pack(self.base, states.count(EMPTY), packed, *maps))
        if not self.base <= number < min(self.base + CAPACITY, MAX_STEP):
            raise ProtocolError("step outside window")
        slot = self.slots[number % CAPACITY]
        if tag == self.measurement_tag:
            if number != self.base or slot.state != VALID:
                raise ProtocolError("current material unavailable or already claimed")
            values = self.measurement_values(number, body)
            material = residues(slot.data, 13)
            slot.data[:] = bytes(MATERIAL_BYTES)
            slot.state, slot.bitmap = SPENT, 0
            return values, material
        if not body or body[0] >= CHUNK_COUNT:
            raise ProtocolError("fragment index")
        index, data = body[0], body[1:]
        offset = index * CHUNK
        if len(data) != min(CHUNK, MATERIAL_BYTES - offset):
            raise ProtocolError("fragment length")
        bit = 1 << index
        if slot.state not in (EMPTY, FILLING) or slot.bitmap & bit:
            raise ProtocolError("duplicate fragment or occupied slot")
        slot.data[offset:offset + len(data)] = data
        slot.bitmap |= bit
        slot.state = FILLING
        if slot.bitmap == FULL:
            try:
                residues(slot.data, 13)
            except ProtocolError:
                self.abort()
                raise
            slot.state = VALID
        return None

    def measurement_values(self, step, body):
        return residues(body, 2)

    def advance(self, step):
        if not self.active or step != self.base or self.slots[step % CAPACITY].state != SPENT:
            raise ProtocolError("advance without claimed step")
        self.slots[step % CAPACITY] = Slot()
        self.base += 1

    def abort(self):
        self.active = False
        for slot in self.slots:
            slot.data[:] = bytes(MATERIAL_BYTES)
            slot.state, slot.bitmap = EMPTY, 0
