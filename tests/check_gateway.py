"""Verify the Gateway project and migrated C code without flashing a board."""
import ctypes as c
import os
from pathlib import Path
import re
import subprocess
import struct
import xml.etree.ElementTree as ET
from stack_budget import check_stack

from check_client_replay import ClientRound, InputFrames, verify

BOARD = Path(__file__).resolve().parents[1]
GATEWAY = BOARD / "Gateway"
OUT = BOARD / "tests/Build/Gateway"
CC = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
ENV = dict(os.environ, PATH=str(CC.parent) + os.pathsep + os.environ.get("PATH", ""))

def config_variant(mode):
    text = (GATEWAY / "CONFIG/gateway_config.h").read_text()
    values = dict(GW_TEST_PUBLIC_REPLAY=0, GW_TEST_DEALER=0, GW_TEST_UART=0,
                  GW_TEST_THREE_BOARD=0, GW_ENABLE_USART1_DEBUG=0)
    if mode == "default":
        return text
    if mode == "ready_pa0":
        return re.sub(r"(^#define\s+GW_P2_READY_PIN_NUMBER\s+)\d+U",r"\g<1>0U",text,flags=re.M)
    if mode == "self":
        values.update(GW_TEST_PUBLIC_REPLAY=1, GW_TEST_DEALER=1)
    if mode == "uart_debug":
        values.update(GW_TEST_UART=1, GW_ENABLE_USART1_DEBUG=1)
    for key, value in values.items():
        text = re.sub(rf"(^#define\s+{key}\s+)\d+", rf"\g<1>{value}", text, count=1, flags=re.M)
    return text


def host_build(name, sources, includes, shared=False):
    output = OUT / (name + (".dll" if shared else ".exe"))
    subprocess.run([str(CC), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-DTHREE_BOARD_LONG_RUN=0",
                    *(["-shared"] if shared else []),
                    *[arg for path in includes for arg in ("-I", str(path))],
                    *map(str, sources), "-o", str(output)], check=True, env=ENV)
    return output


def check_host():
    self_config = OUT / "self_config"
    self_config.mkdir(exist_ok=True)
    (self_config / "gateway_config.h").write_text(config_variant("self"))
    includes = [self_config, *[GATEWAY / name for name in
                ("APP", "PROTOCOL", "MATERIAL", "TEST", "CONFIG", "DIAGNOSTICS",
                 "HARDWARE/BOARD", "HARDWARE/TIME", "HARDWARE/USART1_DEBUG", "HARDWARE/USART2_P1")]]
    core = [GATEWAY / name for name in ("MATERIAL/field.c", "PROTOCOL/wire.c", "PROTOCOL/wire_identity.c")]
    replay = c.CDLL(str(host_build("round", [*core, GATEWAY / "APP/control_round.c",
                    GATEWAY / "APP/session.c", GATEWAY / "TEST/public_replay.c",
                    GATEWAY / "PROTOCOL/p1_link.c"], includes, True)))
    pointer = c.POINTER(ClientRound)
    replay.client_replay_init.argtypes = [pointer]
    replay.client_replay_prepare.argtypes = [pointer]
    replay.client_replay_step.argtypes = [pointer, c.c_uint, c.c_uint32, c.POINTER(c.c_int64)]
    replay.client_encode_q16.argtypes = [c.c_double, c.POINTER(c.c_int32)]
    replay.client_round_begin.argtypes = [pointer, c.POINTER(c.c_int32), c.c_uint32,
                                          c.c_uint32, c.POINTER(InputFrames)]
    replay.client_round_result.argtypes = [pointer, c.c_int, c.c_char_p, c.c_size_t, c.c_int, c.c_uint32]
    replay.client_round_take.argtypes = [pointer, c.c_uint32, c.c_int64, c.POINTER(c.c_int64)]
    replay.client_round_poll.argtypes = [pointer, c.c_uint32]
    replay.client_uart_seal.argtypes = [c.c_void_p, c.c_size_t]
    replay.client_uart_check.argtypes = [c.c_void_p, c.c_size_t]
    verify(replay)
    print("Gateway migrated control/session/P1 frames: 24 public rounds and failure cases passed")

    dealer_host = (BOARD / "tests/dealer_host.c").read_text()
    dealer_host = dealer_host.replace('"client_dealer.h"', '"dealer.h"')
    dealer_host = dealer_host.replace('"dealer_benchmark.h"', '"dealer_test.h"')
    dealer_host = dealer_host.replace("g_dealer_benchmark", "g_dealer_test")
    dealer_host = dealer_host.replace("dealer_benchmark(&ticks)", "run_dealer_test(ticks)")
    wrapper = """
static int run_dealer_test(uint32_t ticks)
{
    int status = DealerTest_Init(ticks);
    unsigned count = 0U;
    if (status != 0) { return -1; }
    do { status = DealerTest_Poll(ticks); assert(++count < 50000U); } while (status == 0);
    return status == 1 ? 0 : -1;
}
"""
    dealer_host = dealer_host.replace("int main(void)", wrapper + "\nint main(void)")
    host_path = OUT / "dealer_host.c"
    host_path.write_text(dealer_host)
    binary = host_build("dealer", [core[0], core[2], GATEWAY / "MATERIAL/dealer.c",
                        GATEWAY / "TEST/dealer_test.c", host_path], includes)
    subprocess.run([str(binary)], check=True, env=ENV)
    print("Gateway migrated dealer: 8 groups / 104 residues, retries and RNG failures passed")

    stub = OUT / "scheduler_stubs.c"
    stub.write_text("""
#include <stdint.h>
volatile uint32_t g_gateway_ms;
int GatewayBoard_Init(void) { return 0; }
void USART1Debug_Poll(void) { }
""")
    scheduler = c.CDLL(str(host_build("scheduler", [*core, GATEWAY / "PROTOCOL/wire_self_test.c",
                       GATEWAY / "APP/control_round.c", GATEWAY / "APP/session.c",
                       GATEWAY / "APP/gateway.c", GATEWAY / "TEST/public_replay.c",
                       GATEWAY / "MATERIAL/refill.c", GATEWAY / "PROTOCOL/p1_link.c",
                       GATEWAY / "MATERIAL/dealer.c", GATEWAY / "TEST/dealer_test.c",
                       GATEWAY / "DIAGNOSTICS/records.c", stub], includes, True)))
    scheduler.Gateway_Init()
    records = (c.c_uint32 * 10).in_dll(scheduler, "g_gateway_records")
    tick = c.c_uint32.in_dll(scheduler, "g_gateway_ms")
    for now in range(10000):
        tick.value = now
        scheduler.Gateway_Poll()
        assert records[0] != 4, tuple(records)
        if records[0] == 3:
            break
    else:
        raise AssertionError("Gateway main scheduler did not finish")
    assert records[5:7] == [24, 8], tuple(records)
    print("Gateway actual scheduler: public 24/24 and dealer 8/8 completed together")

    import export_dealer_kat as dealer_oracle
    from export_client_fixture import FIRST, IDENTITY
    original_identity = dealer_oracle.IDENTITY
    dealer_oracle.IDENTITY = IDENTITY
    try:
        materials = [dealer_oracle.oracle(i, FIRST + i) for i in range(24)]
        random_input = b"".join(b"".join(dealer_oracle.masks(i)) for i in range(24))
    finally:
        dealer_oracle.IDENTITY = original_identity
    def c_bytes(raw):
        return "{" + ",".join(str(byte) for byte in raw) + "}"
    (OUT / "business_material.inc").write_text(
        "static const uint8_t expected_random[] = " + c_bytes(random_input) + ";\n" +
        "static const uint8_t expected_material[24][208] = {\n" +
        ",\n".join(c_bytes(raw) for raw in materials) + "};\n")
    business_sources = [*core, GATEWAY / "PROTOCOL/wire_self_test.c",
                        GATEWAY / "PROTOCOL/p1_link.c", GATEWAY / "APP/control_round.c",
                        GATEWAY / "APP/session.c", GATEWAY / "APP/gateway.c",
                        GATEWAY / "MATERIAL/refill.c", GATEWAY / "MATERIAL/dealer.c",
                        GATEWAY / "TEST/public_replay.c", GATEWAY / "TEST/dealer_test.c",
                        GATEWAY / "DIAGNOSTICS/records.c", BOARD / "tests/gateway_business_host.c"]
    binary = host_build("business", business_sources, [OUT, *includes])
    subprocess.run([str(binary)], check=True, env=ENV)


def check_adapters():
    import json
    profile = json.loads((GATEWAY / "TEST/three_session.json").read_text())
    def c_bytes(raw):
        return "{" + ",".join(str(x) for x in raw) + "}"
    text = "static const uint8_t peer_initial[2][544] = {" + ",".join(
        c_bytes(bytes.fromhex(peer["controller_share"] + peer["initial_state_share"]))
        for peer in profile["parties"]) + "};\n"
    text += "static const uint8_t peer_words[2][24][784] = {" + ",".join(
        "{" + ",".join(c_bytes(bytes.fromhex(row["words"])) for row in peer["rounds"]) + "}"
        for peer in profile["parties"]) + "};\n"
    text += "static const uint8_t peer_expected[24][80] = {" + ",".join(
        c_bytes(bytes.fromhex("".join(row["state_be_hex"]) + row["output_be_hex"]))
        for row in profile["expected_rounds"]) + "};\n"
    (OUT / "three_peer_data.inc").write_text(text)
    paths = ["APP/gateway.c", "APP/session.c", "APP/control_round.c", "MATERIAL/dealer.c",
             "MATERIAL/field.c", "MATERIAL/refill.c", "PROTOCOL/wire.c", "PROTOCOL/wire_identity.c",
             "PROTOCOL/wire_self_test.c", "PROTOCOL/p1_link.c", "PROTOCOL/session_wire.c",
             "PROTOCOL/hardware_links.c", "TEST/three_board_test.c", "DIAGNOSTICS/records.c"]
    includes = [GATEWAY / part for part in ("CONFIG", "APP", "PROTOCOL", "MATERIAL", "DIAGNOSTICS",
                "TEST", "HARDWARE/BOARD", "HARDWARE/TIME", "HARDWARE/USART1_DEBUG",
                "HARDWARE/USART2_P1", "HARDWARE/SPI2_P2")]
    peer = OUT / "peer_model.o"
    subprocess.run([str(CC), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                    *[arg for path in [BOARD / "Common", OUT, BOARD / "tests", *includes]
                      for arg in ("-I", str(path))], "-c", str(BOARD / "tests/gateway_peer_model.c"),
                    "-o", str(peer)], check=True, env=ENV)
    sources = [*[GATEWAY / part for part in paths], peer,
               *[BOARD / "Common" / part for part in ("material_pool.c", "round_runtime.c",
                                                      "secure_compute.c", "p2_client.c")],
               BOARD / "tests/gateway_adapter_host.c"]
    binary = host_build("adapters", sources, [OUT, BOARD / "tests", *includes, BOARD / "Common"])
    subprocess.run([str(binary)], check=True, env=ENV, cwd=OUT)
    from archive_gateway_records import parse_packet
    passed = (OUT / "gateway-pass.packet").read_bytes()
    _, rows, summary = parse_packet(passed, profile)
    assert summary["passed"] and summary["compared_outputs"] == 24 and len(rows) == 24
    _, _, failed = parse_packet((OUT / "gateway-fail.packet").read_bytes(), profile)
    assert not failed["passed"] and failed["first_error"] != 0
    bad = bytearray(passed)
    bad[60] ^= 1
    try:
        parse_packet(bad, profile)
    except ValueError:
        pass
    else:
        raise AssertionError("Corrupt export accepted")
    print("Gateway archive: complete PASS/FAIL exports and corrupt packet rejection passed")


def check_arm():
    project = ET.parse(GATEWAY / "G.uvprojx")
    targets = project.findall("./Targets/Target")
    assert {t.findtext("TargetName") for t in targets} == {"G", "G4096", "GM4096", "GM_IP570"}
    target = next(t for t in targets if t.findtext("TargetName") == "G4096")
    paths = [(GATEWAY / file.text.replace("\\", "/")).resolve()
             for file in target.findall(".//Groups//FilePath")]
    assert all(path.is_relative_to(BOARD) and path.is_file() for path in paths)
    assert sum(bool(re.search(r"\bint\s+main\s*\(", path.read_text(errors="replace")))
               for path in paths if path.suffix == ".c") == 1
    assert {path.resolve() for path in GATEWAY.rglob("*.uvprojx")} == {GATEWAY / "G.uvprojx"}
    includes = [GATEWAY / part.replace("\\", "/")
                for part in target.findtext(".//Cads/VariousControls/IncludePath").split(";")]
    defines = [d for d in target.findtext(".//Cads/VariousControls/Define").split(",")
               if not d.startswith("THREE_BOARD_LONG_RUN=")]
    toolchain = Path(os.environ.get("BOARD_ARMCC", "D:/Keil_v5/ARM/ARMCC"))

    def run(tool, *args):
        subprocess.run([str(toolchain / "bin" / (tool + ".exe")), *map(str, args)], check=True)

    for mode in ("default", "normal", "self", "uart_debug", "ready_pa0"):
        folder = OUT / mode
        folder.mkdir(exist_ok=True)
        variant = config_variant(mode)
        ready_irq,ready_vector=(("EXTI9_5_IRQHandler",39) if
            int(re.search(r"^#define\s+GW_P2_READY_PIN_NUMBER\s+(\d+)U",variant,re.M)[1])==8 else
            ("EXTI0_IRQHandler",22))
        (folder / "gateway_config.h").write_text(variant)
        objects = []
        for path in paths:
            obj = folder / (path.stem + ".o")
            if path.suffix == ".s":
                run("armasm", "--cpu", "Cortex-M3", "--pd", "__MICROLIB SETA 1", "-g", path, "-o", obj)
            else:
                run("armcc", "--cpu", "Cortex-M3", "--c99", "--library_type=microlib",
                    "--split_sections", "-O1", "-g", "-D__MICROLIB",
                    *["-D" + name for name in defines],
                    *["-I" + str(path) for path in [folder, *includes]], "-c", path, "-o", obj)
            objects.append(obj)
        map_path = folder / "G.map"
        run("armlink", "--cpu", "Cortex-M3", "--library_type=microlib",
            "--libpath", toolchain / "lib", "--scatter", GATEWAY / "CONFIG/memory.sct",
            "--map", "--symbols", "--callgraph", "--info=sizes", "--list", map_path,
            "--output", folder / "G.axf", *objects)
        text = map_path.read_text()
        run("fromelf", "--bin", "--output", folder / "G.bin", folder / "G.axf")
        binary = (folder / "G.bin").read_bytes()
        vectors = struct.unpack_from("<59I", binary)
        assert 0x20000000 < vectors[0] <= 0x20005000 and vectors[0] % 8 == 0
        assert all(not value or (value & 1 and 0x08000000 <= value < 0x08010000) for value in vectors[1:])
        for symbol, index in (("DMA1_Channel4_IRQHandler", 30), ("DMA1_Channel5_IRQHandler", 31),
                              ("DMA1_Channel6_IRQHandler", 32), ("DMA1_Channel7_IRQHandler", 33),
                              (ready_irq, ready_vector), ("SPI2_IRQHandler", 52),
                              ("USART2_IRQHandler", 54), ("SysTick_Handler", 15)):
            match = re.search(rf"^\s+{symbol}\s+0x([0-9a-fA-F]+)\s+Thumb Code", text, re.M)
            assert match and vectors[index] == int(match[1], 16), (mode, symbol)
        required = ["main", "Gateway_Init", "Gateway_Poll", "Gateway_LoadSession",
                    "Gateway_SubmitMeasurement", "Gateway_TakeOutput", "Gateway_ConfirmApplied",
                    "Gateway_StopSession", "session_configure", "refill_credit",
                    "DMA1_Channel6_IRQHandler",
                    "DMA1_Channel7_IRQHandler", "USART2_IRQHandler", "SysTick_Handler",
                    "DMA1_Channel4_IRQHandler", "DMA1_Channel5_IRQHandler", "SPI2_IRQHandler", ready_irq]
        if mode == "self":
            required += ["client_dealer_begin", "client_dealer_poll", "client_dealer_take",
                         "client_dealer_clear", "DealerTest_Poll", "client_round_take"]
        if mode in ("default","ready_pa0"):
            required += ["ThreeBoardTest_Start", "SPI2P2_Start", "Records_ExportNext"]
        for name in required:
            assert re.search(rf"^\s+{name}\s+0x[0-9a-fA-F]+\s+Thumb Code", text, re.M), name
        rom = int(re.search(r"Total ROM Size .*?\s(\d+)\s+\(", text)[1])
        ram = int(re.search(r"Total RW\s+Size .*?\s(\d+)\s+\(", text)[1])
        assert rom <= 65536 and ram <= 20480
        stack=check_stack(next(p for p in paths if p.suffix==".s"),text,folder/"G.htm",vectors[0])
        print(f"Gateway {mode}: ARMCC linked, ROM={rom}/65536 RAM={ram}/20480")
        print(f"Gateway {mode}: stack {stack['stack_bytes']}, known call depth {stack['known_call_depth_bytes']}, reserve check passed")


if __name__ == "__main__":
    import argparse
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm-only",action="store_true",help="Validate current Keil source targets; skip historical client fixtures")
    args=parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if not args.arm_only:
        check_host()
        check_adapters()
    from check_gateway_io import check as check_io
    check_io()
    check_arm()
