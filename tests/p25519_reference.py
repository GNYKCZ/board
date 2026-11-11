"""P25519 material stream and truncation reference for board fixtures."""
from hashlib import sha256
from pathlib import Path
import struct
import sys

from m127_reference import PROFILE, chacha_block, hkdf

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "experiments/p25519"))
from reference import P, candidates, centered, truncate_pair

PROFILE_DIGEST = sha256(b"sc-p25519-chacha20-v1").digest()


def block(key, step, counter):
    return chacha_block(key, b"SC25" + struct.pack("<Q", step), counter)


def field_words(key, step, count):
    return candidates((block(key, step, counter) for counter in range(1, 2*count + 1)), count)


def bounded_masks(key, step):
    raw = block(key, step, 1)
    return [((int.from_bytes(raw[i:i+14], "little") & ((1 << 109)-1)) - (1 << 108),
             int.from_bytes(raw[i+14:i+16], "little") - (1 << 15))
            for i in range(0, 64, 16)]


def controller_digest(matrix, initial, *, period_us):
    header = struct.pack("<IBBB", period_us, 4, 2, 1)
    body = b"".join(int(value).to_bytes(32, "big", signed=True) for value in [*matrix, *initial])
    return sha256(b"SC-P25519-v1/controller\0" + header + body).digest()


def derive_key(root, session, controller, stream_id):
    salt = sha256(b"SC-P25519-v1/salt\0" + session).digest()
    info = b"SC-P25519-v1/key\0" + PROFILE_DIGEST + controller + bytes([stream_id])
    return hkdf(root, salt, info)
