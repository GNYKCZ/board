"""用Python精确整数检查实际C域运算，包含边界、别名、错误路径及两档优化。"""
import argparse
import ctypes as ct
import hashlib
import json
import os
from pathlib import Path
import random
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
Q = 170141183460469231731687303715884105727
MASK32 = (1 << 32) - 1


class Element(ct.Structure):
    _fields_ = [("limb", ct.c_uint32 * 4)]


def element(value):
    return Element((ct.c_uint32 * 4)(*((value >> (32 * i)) & MASK32 for i in range(4))))


def integer(value):
    return sum(int(word) << (32 * i) for i, word in enumerate(value.limb))


def load(path):
    lib = ct.CDLL(str(path))
    pointer = ct.POINTER(Element)
    lib.field_is_canonical.argtypes = [pointer]
    for name in ["field_add", "field_sub", "field_mul"]:
        function = getattr(lib, name)
        function.argtypes = [pointer, pointer, pointer]
        function.restype = ct.c_int
    lib.field_neg.argtypes = [pointer, pointer]
    lib.field_from_bytes_be.argtypes = [pointer, ct.POINTER(ct.c_uint8)]
    lib.field_to_bytes_be.argtypes = [ct.POINTER(ct.c_uint8), pointer]
    lib.field_from_i64.argtypes = [pointer, ct.c_int64]
    lib.field_to_i64.argtypes = [ct.POINTER(ct.c_int64), pointer]
    lib.field_centered_low_bits.argtypes = [ct.POINTER(ct.c_int32), pointer, ct.c_uint32]
    lib.field_self_test.restype = ct.c_uint32
    return lib


def verify(lib):
    checks = 0

    def require(condition, description):
        nonlocal checks
        checks += 1
        if not condition:
            raise AssertionError(description)

    require(ct.sizeof(Element) == 16, "FieldElement必须为16字节")
    require(integer(Element.in_dll(lib, "FIELD_MODULUS")) == Q, "C模数与配置不同")
    require(lib.field_self_test() == 0, "固件公开向量自检失败")
    edges = {0, 1, 2, Q - 1, Q - 2, Q // 2, Q // 2 + 1}
    for bit in [16, 31, 32, 63, 64, 95, 96, 126, 127]:
        edges.update(value for value in [(1 << bit) - 1, 1 << bit, (1 << bit) + 1,
                                        Q - (1 << bit)] if 0 <= value < Q)
    rng = random.Random(0xF103C8)  # 仅用于可重复测试；不参与固件随机材料。
    pairs = [(a, b) for a in sorted(edges) for b in sorted(edges)]
    pairs += [(rng.randrange(Q), rng.randrange(Q)) for _ in range(5000)]
    for index, (a, b) in enumerate(pairs):
        left, right = element(a), element(b)
        for name, expected in [("field_add", (a + b) % Q),
                               ("field_sub", (a - b) % Q),
                               ("field_mul", (a * b) % Q)]:
            function = getattr(lib, name)
            result = element(0xA5A5)
            status = function(ct.byref(result), ct.byref(left), ct.byref(right))
            require(status == 0 and integer(result) == expected, f"{name} pair {index}")
            require(lib.field_is_canonical(ct.byref(result)) == 1, "输出不canonical")
            if index % 7 == 0:
                alias = element(a)
                require(function(ct.byref(alias), ct.byref(alias), ct.byref(right)) == 0
                        and integer(alias) == expected, f"{name}左别名")
                alias = element(b)
                require(function(ct.byref(alias), ct.byref(left), ct.byref(alias)) == 0
                        and integer(alias) == expected, f"{name}右别名")
        if index % 3 == 0:
            require(lib.field_neg(ct.byref(left), ct.byref(left)) == 0
                    and integer(left) == (-a) % Q, "取负别名")

    for value in sorted(edges) + [rng.randrange(Q) for _ in range(1000)]:
        number = element(value)
        encoded = (ct.c_uint8 * 16)()
        require(lib.field_to_bytes_be(encoded, ct.byref(number)) == 0
                and bytes(encoded) == value.to_bytes(16, "big"), "大端编码")
        decoded = element(17)
        require(lib.field_from_bytes_be(ct.byref(decoded), encoded) == 0
                and integer(decoded) == value, "大端解码")
        centered = value if value <= Q // 2 else value - Q
        for bits in [1, 2, 15, 16, 17, 30, 31]:
            low = ct.c_int32(12345)
            expected = (centered + (1 << (bits - 1))) % (1 << bits) - (1 << (bits - 1))
            require(lib.field_centered_low_bits(ct.byref(low), ct.byref(number), bits) == 0
                    and low.value == expected, f"中心低位 value={value} bits={bits}")
        destination = ct.c_int64(12345)
        status = lib.field_to_i64(ct.byref(destination), ct.byref(number))
        if -(1 << 63) <= centered < (1 << 63):
            require(status == 0 and destination.value == centered, "中心整数转换")
        else:
            require(status == -3 and destination.value == 12345, "越界转换必须拒绝且不改输出")

    signed = [-(1 << 63), -(1 << 63) + 1, -65537, -32768, -1, 0, 1,
              32768, 65537, (1 << 63) - 1]
    signed += [rng.randrange(-(1 << 63), 1 << 63) for _ in range(1000)]
    for value in signed:
        result = element(0)
        recovered = ct.c_int64()
        require(lib.field_from_i64(ct.byref(result), value) == 0
                and integer(result) == value % Q, "有符号整数编码")
        require(lib.field_to_i64(ct.byref(recovered), ct.byref(result)) == 0
                and recovered.value == value, "INT64范围往返")
    for centered in [1 << 63, -(1 << 63) - 1, Q // 2, -Q // 2 + 1]:
        value, result = element(centered % Q), ct.c_int64(91)
        require(lib.field_to_i64(ct.byref(result), ct.byref(value)) == -3
                and result.value == 91, "中心化大数不应截成int64")

    good, result = element(1), element(99)
    require(lib.field_is_canonical(None) == 0, "NULL canonical")
    for value in [Q, Q + 1, (1 << 128) - 1]:
        bad = element(value)
        require(lib.field_is_canonical(ct.byref(bad)) == 0, "非canonical拒绝")
        encoded = (ct.c_uint8 * 16).from_buffer_copy(value.to_bytes(16, "big"))
        require(lib.field_from_bytes_be(ct.byref(result), encoded) == -2
                and integer(result) == 99, "非法线上数值不自动取模")
        encoded = (ct.c_uint8 * 16)(*([0xA5] * 16))
        require(lib.field_to_bytes_be(encoded, ct.byref(bad)) == -2
                and bytes(encoded) == bytes([0xA5] * 16), "非法发送值不改输出")
        for name in ["field_add", "field_sub", "field_mul"]:
            function = getattr(lib, name)
            for a, b in [(bad, good), (good, bad)]:
                require(function(ct.byref(result), ct.byref(a), ct.byref(b)) == -2
                        and integer(result) == 99, "非法运算值不改输出")
        low, wide = ct.c_int32(17), ct.c_int64(18)
        require(lib.field_neg(ct.byref(result), ct.byref(bad)) == -2
                and integer(result) == 99, "非法取负")
        require(lib.field_to_i64(ct.byref(wide), ct.byref(bad)) == -2 and wide.value == 18,
                "非法中心整数")
        require(lib.field_centered_low_bits(ct.byref(low), ct.byref(bad), 16) == -2
                and low.value == 17, "非法低位输入")
    for name in ["field_add", "field_sub", "field_mul"]:
        function = getattr(lib, name)
        require(function(None, ct.byref(good), ct.byref(good)) == -1, "NULL输出")
        require(function(ct.byref(result), None, ct.byref(good)) == -1
                and integer(result) == 99, "NULL左输入")
        require(function(ct.byref(result), ct.byref(good), None) == -1
                and integer(result) == 99, "NULL右输入")
        all_alias = element(Q - 1)
        expected = {"field_add": Q - 2, "field_sub": 0, "field_mul": 1}[name]
        require(function(ct.byref(all_alias), ct.byref(all_alias), ct.byref(all_alias)) == 0
                and integer(all_alias) == expected, "全部指针相同")
    for bits in [0, 32, 64, 0xFFFFFFFF]:
        low = ct.c_int32(17)
        require(lib.field_centered_low_bits(ct.byref(low), ct.byref(good), bits) == -3
                and low.value == 17, "非法移位范围")
    return {"assertions": checks, "binary_pairs": len(pairs)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="D:/mingw64/bin/gcc.exe")
    args = parser.parse_args()
    candidate = ROOT / "tests/m127_profile.json"
    configured = int(json.loads(candidate.read_text())["modulus"])
    if configured != Q:
        raise RuntimeError("数值候选模数已变化，必须重新审查固定域常数")
    out = ROOT / "tests/Build/field"
    out.mkdir(parents=True, exist_ok=True)
    environment = os.environ.copy()
    environment["PATH"] = str(Path(args.compiler).parent) + os.pathsep + environment.get("PATH", "")
    reports = {}
    for optimization in ["O0", "O2"]:
        library = out / f"field_{optimization}.dll"
        subprocess.run([args.compiler, "-std=c99", "-Wall", "-Wextra", "-Werror",
                        "-Wconversion", "-Wshadow", f"-{optimization}", "-shared",
                        "-I", str(ROOT / "Common"), str(ROOT / "Common/field.c"),
                        "-o", str(library)], check=True, env=environment)
        reports[optimization] = verify(load(library))
        print(f"{optimization}: {reports[optimization]['assertions']} assertions passed; "
              f"{reports[optimization]['binary_pairs']} exact integer operand pairs")
    reports["field_c_sha256"] = hashlib.sha256((ROOT / "Common/field.c").read_bytes()).hexdigest()
    reports["field_h_sha256"] = hashlib.sha256((ROOT / "Common/field.h").read_bytes()).hexdigest()
    reports["scope"] = "Host C/Python differential tests; not MCU execution or side-channel validation"
    (out / "report.json").write_text(json.dumps(reports, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
