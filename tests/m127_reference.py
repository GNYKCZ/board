"""Frozen candidate's executable math/stream specification, not MCU firmware.

大整数只用于参考；不把Python运行时间作为F103周期。所有测试密钥由调用方提供。
"""
from hashlib import sha256
import hmac
import json
from pathlib import Path
import struct

PROFILE_PATH = Path(__file__).with_name("m127_profile.json")
PROFILE = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
P = int(PROFILE["modulus"])
SCALE = 1 << PROFILE["ell"]


def canonical_json(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True).encode("ascii")


PROFILE_DIGEST = sha256(canonical_json(PROFILE)).digest()


class ContractError(ValueError):
    """带稳定原因码的候选规范错误。"""


def checked_u64(value):
    if type(value) is not int or not 0 <= value < 1 << 64:
        raise ContractError("STEP_RANGE")
    return value


def chacha_block(key, nonce, counter):
    """RFC8439原始64B块，不加Poly1305、不作为网络加密封装。"""
    if len(key) != 32 or len(nonce) != 12 or type(counter) is not int or not 0 <= counter < 1 << 32:
        raise ContractError("CHACHA_ARGUMENT")
    initial = list(struct.unpack("<4I", b"expand 32-byte k"))
    initial += list(struct.unpack("<8I", key)) + [counter] + list(struct.unpack("<3I", nonce))
    x = initial.copy()

    def rotate(v, n):
        return ((v << n) | (v >> (32-n))) & 0xffffffff

    def qr(a, b, c, d):
        x[a] = (x[a] + x[b]) & 0xffffffff
        x[d] = rotate(x[d] ^ x[a], 16)
        x[c] = (x[c] + x[d]) & 0xffffffff
        x[b] = rotate(x[b] ^ x[c], 12)
        x[a] = (x[a] + x[b]) & 0xffffffff
        x[d] = rotate(x[d] ^ x[a], 8)
        x[c] = (x[c] + x[d]) & 0xffffffff
        x[b] = rotate(x[b] ^ x[c], 7)

    for _ in range(10):
        for indexes in ((0,4,8,12),(1,5,9,13),(2,6,10,14),(3,7,11,15),
                        (0,5,10,15),(1,6,11,12),(2,7,8,13),(3,4,9,14)):
            qr(*indexes)
    return struct.pack("<16I", *[(a+b) & 0xffffffff for a, b in zip(x, initial)])


def hkdf(ikm, salt, info, length=32):
    if not 1 <= length <= 255*32:
        raise ContractError("KDF_LENGTH")
    prk = hmac.digest(salt, ikm, "sha256")
    result, previous = b"", b""
    for count in range(1, (length+31)//32+1):
        previous = hmac.digest(prk, previous+info+bytes([count]), "sha256")
        result += previous
    return result[:length]


def controller_digest(matrix, initial, *, period_us=PROFILE["period_us"]):
    # 固定16字节有符号二补码用于语义摘要；线上份额仍是规范残基大端。
    if len(matrix) != 30 or len(initial) != 4:
        raise ContractError("CONTROLLER_SHAPE")
    body = struct.pack("<IBBB", period_us, 4, 2, 1)
    body += b"".join(int(v).to_bytes(16, "big", signed=True) for v in [*matrix, *initial])
    return sha256(PROFILE["controller_domain"].encode()+b"\0"+body).digest()


def derive_key(root, session_id, controller_hash, stream_id):
    if len(root) != 32 or len(session_id) != 32 or len(controller_hash) != 32:
        raise ContractError("CONTEXT_LENGTH")
    if type(stream_id) is not int or stream_id not in {s["id"] for s in PROFILE["streams"]}:
        raise ContractError("STREAM_ID")
    salt = sha256(PROFILE["salt_domain"].encode()+b"\0"+session_id).digest()
    info = PROFILE["key_domain"].encode()+b"\0"+PROFILE_DIGEST+controller_hash+bytes([stream_id])
    return hkdf(root, salt, info)


class Stream:
    """单步单用途字节游标；尾部不跨步复用，失败后永久拒绝继续读。"""
    def __init__(self, key, step, spec, *, block_function=chacha_block):
        checked_u64(step)
        if "fixed_step" in spec and step != spec["fixed_step"]:
            raise ContractError("STATIC_STEP")
        self.key, self.spec = key, spec
        self.nonce = bytes.fromhex(PROFILE["nonce_prefix_hex"])+struct.pack("<Q", step)
        self.counter, self.buffer, self.position = 1, b"", 0
        self.fields, self.attempts, self.failed = 0, 0, False
        self.block_function = block_function

    @property
    def blocks(self):
        return self.counter-1

    def read(self, count):
        if self.failed:
            raise ContractError("STREAM_POISONED")
        limit = self.spec.get("raw_bytes", self.spec.get("fields", 0)*4*16)
        if type(count) is not int or count < 0 or self.position+count > limit:
            self.failed = True
            raise ContractError("STREAM_BYTES_EXHAUSTED")
        result = b""
        while len(result) < count:
            if not self.buffer:
                if self.blocks >= self.spec["max_blocks"] or self.counter >= 1 << 32:
                    self.failed = True
                    raise ContractError("STREAM_BLOCK_EXHAUSTED")
                self.buffer = self.block_function(self.key, self.nonce, self.counter)
                if len(self.buffer) != 64:
                    self.failed = True
                    raise ContractError("BLOCK_LENGTH")
                self.counter += 1
            take = min(count-len(result), len(self.buffer))
            result += self.buffer[:take]
            self.buffer = self.buffer[take:]
        self.position += count
        return result

    def field(self):
        if self.failed:
            raise ContractError("STREAM_POISONED")
        if self.fields >= self.spec.get("fields", 0):
            self.failed = True
            raise ContractError("FIELD_COUNT")
        for _ in range(PROFILE["max_attempts_per_field"]):
            value = int.from_bytes(self.read(16), "little") & P
            self.attempts += 1
            if value != P:
                self.fields += 1
                return value
        self.failed = True
        raise ContractError("FIELD_REJECTION_EXHAUSTED")


def field_words(key, step, spec, *, block_function=chacha_block):
    stream = Stream(key, step, spec, block_function=block_function)
    # 完整列表产生前调用方拿不到任何部分材料。
    values = [stream.field() for _ in range(spec["fields"])]
    return values, dict(blocks=stream.blocks, candidates=stream.attempts, bytes=stream.position)


def bounded_masks(key, step):
    stream = Stream(key, step, PROFILE["streams"][3])
    data = stream.read(64)
    pairs = []
    for i in range(4):
        unsigned_r = int.from_bytes(data[16*i:16*i+14], "little") & ((1 << 109)-1)
        unsigned_rp = int.from_bytes(data[16*i+14:16*i+16], "little")
        pairs.append((unsigned_r-(1 << 108), unsigned_rp-(1 << 15)))
    return pairs


def centered(value, modulus=P):
    # 奇素数与2^ell偶模数都采用论文[-q/2,q/2)约定。
    return (value+modulus//2) % modulus-modulus//2


def rotate127(value, shift):
    if not 0 <= value < P or not 0 < shift < 127:
        raise ContractError("ROTATE_RANGE")
    return ((value << shift) & P) | (value >> (127-shift))


def fused_dot(a, b, base=0):
    if len(a) != len(b) or len(a) > 10 or not 0 <= base < P:
        raise ContractError("DOT_RANGE")
    if any(not 0 <= x < P for x in [*a, *b]):
        raise ContractError("NONCANONICAL")
    value = base + sum(x*y for x, y in zip(a, b))
    if value >= 1 << 258:
        raise ContractError("ACCUMULATOR_RANGE")
    for _ in range(2):
        value = (value & P)+(value >> 127)
    return value-P if value >= P else value


def truncate_pair(raw, masks):
    """协议2双方输出；masked消息仅P1重构，不改变原消息可见性。"""
    base = [(raw[i]+masks[i][1]) % P for i in range(2)]
    masked = [(base[i]+rotate127(masks[i][0], 16)+(SCALE//2 if i == 0 else 0)) % P
              for i in range(2)]
    opened = centered(sum(masked))
    correction = centered(opened-SCALE//2, SCALE)
    out = [rotate127((base[0]-correction) % P, 111), rotate127(base[1], 111)]
    return out, opened


class MaterialLedger:
    """规范层生命周期；生产固件须把该状态机接入已有owner而非直接拷贝Python。"""
    def __init__(self, first_step, count):
        checked_u64(first_step)
        if type(count) is not int or not 1 <= count <= PROFILE["max_session_steps"]:
            raise ContractError("SESSION_LENGTH")
        if first_step+count > 1 << 64:
            raise ContractError("STEP_WRAP")
        self.next = self.consume_next = first_step
        self.end = first_step+count
        self.slots = {}
        self.failed = False

    def reserve(self, step):
        if self.failed or step != self.next or step >= self.end:
            raise ContractError("MATERIAL_SEQUENCE")
        if len(self.slots) >= PROFILE["max_material_window"]:
            raise ContractError("WINDOW_FULL")
        self.slots[step] = "RESERVED"
        self.next += 1

    def publish(self, step):
        if self.failed or self.slots.get(step) != "RESERVED":
            raise ContractError("PUBLISH_STATE")
        self.slots[step] = "READY"

    def consume(self, step):
        if self.failed or step != self.consume_next or self.slots.get(step) != "READY":
            raise ContractError("CONSUME_STATE")
        del self.slots[step]
        self.consume_next += 1

    def generate(self, step, producer):
        self.reserve(step)
        try:
            result = producer()
        except Exception:
            self.failed = True
            self.slots.clear()
            raise
        self.publish(step)
        return result
