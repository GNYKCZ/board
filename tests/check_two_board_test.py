"""Run the production two-board replay loops against each other on the host."""
import ctypes as c
import json
import os
from pathlib import Path
import subprocess
import sys

from archive_board_records import ROOT, compare, decode_dump, parse

subprocess.run([sys.executable, str(ROOT / "tests/check_transport.py")], check=True)
folder = ROOT / "tests/Build/replay"
folder.mkdir(parents=True, exist_ok=True)
header = (ROOT / "tests/Build/transport/board.h").read_text()
extra = r'''
#define ENABLE 1U
#define RCC_APB2Periph_USART1 1U
#define RCC_APB2Periph_GPIOA 2U
#define GPIO_Pin_9 512U
#define GPIO_Pin_10 1024U
#define GPIO_Mode_AF_PP 1U
#define GPIO_Mode_IPU 2U
#define GPIO_Speed_10MHz 1U
typedef struct { unsigned GPIO_Pin, GPIO_Mode, GPIO_Speed; } GPIO_InitTypeDef;
typedef struct { unsigned USART_BaudRate; } USART_InitTypeDef;
static inline void RCC_APB2PeriphClockCmd(unsigned x, unsigned y) { (void)x; (void)y; }
static inline void GPIO_StructInit(GPIO_InitTypeDef *x) { (void)x; }
static inline void GPIO_Init(GPIO_TypeDef *x, GPIO_InitTypeDef *y) { (void)x; (void)y; }
static inline void USART_DeInit(USART_TypeDef *x) { (void)x; }
static inline void USART_StructInit(USART_InitTypeDef *x) { (void)x; }
static inline void USART_Init(USART_TypeDef *x, USART_InitTypeDef *y) { (void)x; (void)y; }
static inline void USART_Cmd(USART_TypeDef *x, unsigned y) { (void)x; (void)y; }
'''
(folder / "board.h").write_text(header.replace("#endif", extra + "\n#endif"))
compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
libs = []
for role in (1, 2):
    target = folder / f"replay{role}.dll"
    sources = [ROOT / "Common" / name for name in ("field.c", "wire.c", "wire_identity.c", "secure_compute.c",
                                                   "material_pool.c", "round_runtime.c", "test_records.c")]
    sources += [ROOT / "Platform/two_board_test.c", ROOT / "tests/replay_host.c"]
    subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-shared",
                    f"-DBOARD_ROLE_P1={2-role}", "-DBOARD_TWO_BOARD_TEST=1", "-I", str(folder),
                    "-I", str(ROOT / "Platform"), "-I", str(ROOT / "Common"),
                    *map(str, sources), "-o", str(target)], check=True, env=env)
    lib = c.CDLL(str(target))
    lib.host_complete.argtypes = [c.c_char_p, c.c_uint]
    lib.TwoBoardTest_Init()
    libs.append(lib)

for ms in range(2000):
    for lib in libs:
        lib.host_poll(ms)
        assert lib.host_failure() == 0, (ms, lib.host_failure())
    if all(lib.host_pending() for lib in libs):
        length = libs[0].host_length()
        assert length == libs[1].host_length()
        data = [bytes((c.c_uint8 * 576).in_dll(lib, "g_spi_tx"))[:length] for lib in libs]
        for i, lib in enumerate(libs):
            lib.host_complete(data[1-i], length)
    if all(lib.host_status() == 10 for lib in libs):
        break
else:
    raise AssertionError("replay loops did not terminate")

kat_raw = (ROOT / "tests/cart_pole_25ms_kat.json").read_bytes()
kat = json.loads(kat_raw)
parsed = []
for role, lib in enumerate(libs, 1):
    raw = bytes((c.c_uint8 * 2432).in_dll(lib, "g_test_records"))
    assert raw[11] == 3
    packet = bytes(lib.host_serial_byte(ord('D') if i == 0 else 0) for i in range(2447))
    assert decode_dump(packet) == raw
    (folder / f"p{role}-usb.packet").write_bytes(packet)
    parsed.append(parse(raw, role, kat, kat_raw))
    diagnostics = (c.c_uint * 6).in_dll(lib, "g_two_board_test")
    assert tuple(diagnostics[:4]) == (10, 24, 0, 193)
assert compare(*parsed, kat)[1]
print("Two production replay loops completed 24 SPI rounds; both PASS records and 2447-byte USB exports verified")

for lib in libs:
    lib.TwoBoardTest_Init()
for ms in range(100):
    for lib in libs:
        lib.host_poll(ms)
    if all(lib.host_pending() for lib in libs):
        length = libs[0].host_length()
        data = [bytes((c.c_uint8 * 576).in_dll(lib, "g_spi_tx"))[:length] for lib in libs]
        # Corrupt P1's HELLO while preserving the original CRC.
        damaged = data[0][:-1] + bytes([data[0][-1] ^ 1])
        libs[0].host_complete(data[1], length)
        libs[1].host_complete(damaged, length)
        libs[1].host_poll(ms + 1)
        assert libs[1].host_failure() != 0
        raw = bytes((c.c_uint8 * 2432).in_dll(libs[1], "g_test_records"))
        assert raw[11] == 4
        packet = bytes(libs[1].host_serial_byte(ord('D') if i == 0 else 0) for i in range(2447))
        assert decode_dump(packet) == raw
        print("Corrupted HELLO freezes FAIL and remains exportable over the same USB packet path")
        break
else:
    raise AssertionError("fault scenario did not exchange HELLO")
