"""Capture production OLED GPIO writes and check them against reference glyphs."""
import argparse
import os
import pathlib
import subprocess

ROOT = pathlib.Path(__file__).resolve().parents[1]
GLYPHS = {
    "P": bytes.fromhex("10 04 1f fc 10 84 10 80 10 80 10 80 0f 00 00 00"),
    "1": bytes.fromhex("00 00 08 04 08 04 1f fc 00 04 00 04 00 00 00 00"),
    "2": bytes.fromhex("00 00 0e 0c 10 14 10 24 10 44 11 84 0e 0c 00 00"),
}
COMMANDS = bytes.fromhex("ae d5 50 a8 3f d3 00 40 8d 14 20 02 a1 c0 da 12 81 ef d9 f1 db 30 a4 a6")


def expected_frame(label):
    frame = bytearray(1024)
    for index, char in enumerate(label):
        glyph = GLYPHS[char]
        for x in range(8):
            column = (glyph[2*x] << 8) | glyph[2*x+1]
            for y in range(16):
                if column & (1 << (15-y)):
                    for dx in range(2):
                        for dy in range(2):
                            px, py = 48 + 16*index + 2*x + dx, 16 + 2*y + dy
                            frame[(7-py//8)*128+px] |= 1 << (7-py % 8)
    return bytes(frame)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--compiler", default="D:/mingw64/bin/gcc.exe")
    args = parser.parse_args()
    environment = os.environ.copy()
    environment["PATH"] = str(pathlib.Path(args.compiler).parent) + os.pathsep + environment.get("PATH", "")
    for role in ["P1", "P2"]:
        out = ROOT / "tests/Build" / role
        out.mkdir(parents=True, exist_ok=True)
        include = ROOT / role / "Include"
        sources = [ROOT / "tests/oled_host.c", ROOT / role / "Source/oled.c",
                   ROOT / role / "Source/oled_graphics.c"]
        subprocess.run([args.compiler, "-std=c99", "-Wall", "-Wextra", "-Werror",
                        "-I", str(ROOT / "tests/include"), "-I", str(include),
                        *map(str, sources), "-o", str(out / "test.exe")], check=True, env=environment)
        subprocess.run([str(out / "test.exe")], cwd=out, check=True, env=environment)
        frame = (out / "frame.bin").read_bytes()
        assert frame == expected_frame(role), f"{role}: incorrect glyphs/orientation"
        expected, expected_dc = bytearray(COMMANDS), bytearray(len(COMMANDS))
        for page in range(8):
            expected += bytes([0xB0+page, 0x00, 0x10]) + frame[page*128:(page+1)*128]
            expected_dc += bytes(3) + bytes([1])*128
        expected += bytes([0xAF])
        expected_dc += bytes([0])
        assert (out / "stream.bin").read_bytes() == expected, f"{role}: invalid wire bytes"
        assert (out / "dc.bin").read_bytes() == expected_dc, f"{role}: invalid command/data flags"
        print(f"{role}: OLED GPIO trace, reset, 1073 bytes, D/C, 1024-byte frame and pin isolation passed")


if __name__ == "__main__":
    main()
