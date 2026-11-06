"""Host-only candidate: local measurement share and existing preload frames."""
import hmac
import struct
from hashlib import sha256

from p2_preload_reference import (
    HEADER, MAX_STEP, MODULUS, QUERY, SPENT, P2MaterialReceiver, ProtocolError,
    decode, frame, residues,
)

PROFILE = b"p2-i2c-seeded-measurement-v1"
PERMIT = 0x25
RESULT = 0x26
BUSY, COMMITTED = 0, 1
RESULT_BYTES = HEADER.size + 1 + 16 + 2
MAX_RESULT_READS = 2


def seeded_binding(minimal_binding):
    if len(minimal_binding) != 32:
        raise ProtocolError("minimal binding length")
    return sha256(PROFILE + b"\0" + minimal_binding).digest()


def measurement_shares(key, binding, step):
    if len(key) != 32 or len(binding) != 32 or not 0 <= step < MAX_STEP:
        raise ProtocolError("measurement share parameters")
    shares = []
    for channel in range(2):
        prefix = PROFILE + b"\0y-share\0" + binding + struct.pack("!QB", step, channel)
        for retry in range(256):
            digest = hmac.digest(key, prefix + struct.pack("!H", retry), "sha256")
            value = int.from_bytes(digest[:16], "big") & ((1 << MODULUS.bit_length()) - 1)
            if value < MODULUS:
                shares.append(value)
                break
        else:
            raise ProtocolError("measurement share rejection exhausted")
    return tuple(shares)


def decode_result(binding, step, raw):
    _, number, body = decode(binding, raw, (RESULT,))
    if len(raw) != RESULT_BYTES or number != step or number == MAX_STEP:
        raise ProtocolError("result step or length")
    if body[0] == BUSY and body[1:] == bytes(16):
        return None
    if body[0] != COMMITTED:
        raise ProtocolError("result status or padding")
    return residues(body[1:], 1)[0]


def poll_result(binding, step, deadline_us, transaction_bound_us, now_us, read, wait_retry,
                *, frame_bytes=RESULT_BYTES, result_decoder=decode_result):
    """Master: at most two exact reads, with retry scheduled only after BUSY."""
    if transaction_bound_us <= 0:
        raise ProtocolError("result transaction bound")
    for attempt in range(MAX_RESULT_READS):
        started = now_us()
        if started + transaction_bound_us > deadline_us:
            raise ProtocolError("result deadline before read")
        raw = read(frame_bytes)
        finished = now_us()
        if finished > deadline_us:
            raise ProtocolError("late result")
        if finished - started > transaction_bound_us:
            raise ProtocolError("result transaction timeout")
        value = result_decoder(binding, step, raw)
        if value is not None:
            return value
        if attempt + 1 < MAX_RESULT_READS:
            wait_retry()
    raise ProtocolError("result busy at poll limit")


class SeededReceiver(P2MaterialReceiver):
    measurement_tag = PERMIT

    def __init__(self, binding, base, key):
        super().__init__(binding, base)
        if len(key) != 32:
            raise ProtocolError("measurement key length")
        self._key = bytes(key)
        self._result = None
        self._read_status = None
        self._last_query = None

    def receive(self, raw):
        is_query = raw[:1] == bytes([QUERY])
        if self._read_status is not None or (self._result is not None and is_query):
            raise ProtocolError("result owns I2C transmit slot")
        response = super().receive(raw)
        if is_query:
            _, _, query = HEADER.unpack_from(raw)
            if self._last_query is not None and query <= self._last_query:
                raise ProtocolError("credit query must increase")
            self._last_query = query
        return response

    def measurement_values(self, step, body):
        if body:
            raise ProtocolError("permit payload")
        try:
            return measurement_shares(self._key, self.binding, step)
        except ProtocolError:
            self.abort()
            raise

    def _claimed(self, step):
        return (self.active and step < MAX_STEP and step == self.base and
                self.slots[step % len(self.slots)].state == SPENT)

    def publish_result(self, step, residue):
        """Called only when the local C runtime has exported a committed result."""
        if not self._claimed(step) or self._result is not None or not 0 <= residue < MODULUS:
            raise ProtocolError("result publication state, step or residue")
        self._result = residue

    def begin_result_read(self):
        if not self._claimed(self.base) or self._read_status is not None:
            raise ProtocolError("result read state")
        # Snapshot stays immutable even if compute commits during a BUSY transfer.
        self._read_status = BUSY if self._result is None else COMMITTED
        residue = 0 if self._result is None else self._result
        return frame(self.binding, RESULT, self.base, bytes([self._read_status]) + residue.to_bytes(16, "big"))

    def finish_result_read(self, transferred, *, stop):
        if self._read_status is None or transferred != RESULT_BYTES or not stop:
            self.abort()
            raise ProtocolError("incomplete result read")
        status, self._read_status = self._read_status, None
        if status == COMMITTED:
            super().advance(self.base)
            self._result = None
        return status == COMMITTED

    def advance(self, step):
        raise ProtocolError("seeded profile advances only after committed result read")

    def abort(self):
        self._result = self._read_status = None
        super().abort()
