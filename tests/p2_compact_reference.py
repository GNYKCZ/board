"""Host wire reference for the independently negotiated compact 71-byte profile."""
from binascii import crc_hqx
from hashlib import sha256
import struct

from p2_preload_reference import EMPTY, FILLING, MAX_STEP, MODULUS, SPENT, VALID, ProtocolError, residues
from p2_seeded_reference import poll_result as _poll_result

PROFILE = b"p2-i2c-compact71-v1"
HEADER = struct.Struct("!B8sQ")
FRAGMENT = 0x30
QUERY, STATUS, PERMIT, BUSY, COMMITTED = range(0x34, 0x39)
CHUNK, MAX_BYTES, STATUS_BYTES, RESULT_BYTES = 52, 71, 31, 35
FULL = 0x0F


def compact_binding(minimal_binding):
    if len(minimal_binding) != 32:
        raise ProtocolError("minimal binding length")
    return sha256(PROFILE + b"\0" + minimal_binding).digest()


def frame(binding, tag, number, body=b""):
    if len(binding) != 32 or not 0 <= number <= MAX_STEP or len(body) > CHUNK:
        raise ProtocolError("compact frame bounds")
    data = HEADER.pack(tag, binding[:8], number) + body
    return data + crc_hqx(data, 0xFFFF).to_bytes(2, "big")


def decode(binding, raw, tags):
    if len(binding) != 32 or not 19 <= len(raw) <= MAX_BYTES:
        raise ProtocolError("compact transaction length")
    if crc_hqx(raw[:-2], 0xFFFF) != int.from_bytes(raw[-2:], "big"):
        raise ProtocolError("compact CRC")
    tag, token, number = HEADER.unpack_from(raw)
    if token != binding[:8] or tag not in tags:
        raise ProtocolError("compact binding or direction")
    return tag, number, raw[HEADER.size:-2]


def fragments(binding, step, correction):
    residues(correction, 13)
    if not 0 <= step < MAX_STEP:
        raise ProtocolError("compact material step")
    return [frame(binding, FRAGMENT + i, step, correction[i*CHUNK:(i+1)*CHUNK]) for i in range(4)]


def status_frame(binding, query, base, slots):
    return frame(binding, STATUS, query, base.to_bytes(8, "big") + bytes(
        (state << 6) | bitmap for state, bitmap in slots))


def decode_status(binding, raw, query):
    _, number, body = decode(binding, raw, (STATUS,))
    if number != query or len(raw) != STATUS_BYTES:
        raise ProtocolError("compact status correlation or length")
    base = int.from_bytes(body[:8], "big")
    slots = []
    for i, slot in enumerate(body[8:]):
        state, bitmap = slot >> 6, slot & FULL
        if slot & 0x30:
            raise ProtocolError("compact reserved slot bits")
        if base + i >= MAX_STEP:
            valid = state == SPENT and bitmap == 0
        elif state == FILLING:
            valid = 0 < bitmap < FULL
        elif state == SPENT:
            valid = i == 0 and bitmap == 0
        else:
            valid = bitmap == (FULL if state == VALID else 0)
        if not valid:
            raise ProtocolError("compact slot state")
        slots.append((state, bitmap))
    return base, sum(state == EMPTY for state, _ in slots), slots


def result_frame(binding, step, value):
    if not 0 <= step < MAX_STEP:
        raise ProtocolError("compact result step")
    if value is None:
        return frame(binding, BUSY, step, bytes(16))
    if not 0 <= value < MODULUS:
        raise ProtocolError("compact result residue")
    return frame(binding, COMMITTED, step, value.to_bytes(16, "big"))


def decode_result(binding, step, raw):
    tag, number, body = decode(binding, raw, (BUSY, COMMITTED))
    if number != step or number == MAX_STEP or len(raw) != RESULT_BYTES:
        raise ProtocolError("compact result step or length")
    if tag == BUSY:
        if body != bytes(16):
            raise ProtocolError("compact busy padding")
        return None
    return residues(body, 1)[0]


def poll_result(binding, step, deadline_us, transaction_bound_us, now_us, read, wait_retry):
    return _poll_result(binding, step, deadline_us, transaction_bound_us, now_us, read, wait_retry,
                        frame_bytes=RESULT_BYTES, result_decoder=decode_result)
