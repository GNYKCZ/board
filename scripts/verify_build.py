"""Check project source paths, C8 memory limits, HEX checksums and boot vectors."""
import pathlib
import argparse
import re
import struct
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parent


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def read_hex(path):
    memory, base, eof = {}, 0, False
    for line in path.read_text(encoding="ascii").splitlines():
        require(not eof, f"{path}: record after EOF")
        require(line.startswith(":"), f"{path}: missing record marker")
        data = bytes.fromhex(line[1:])
        require(len(data) >= 5 and len(data) == data[0] + 5 and sum(data) % 256 == 0,
                f"{path}: invalid length/checksum")
        count, offset, kind = data[0], int.from_bytes(data[1:3], "big"), data[3]
        payload = data[4:4+count]
        if kind == 0:
            for i, value in enumerate(payload):
                address = base + offset + i
                require(0x08000000 <= address < 0x08010000, f"{path}: exceeds C8 Flash")
                require(address not in memory, f"{path}: overlapping records")
                memory[address] = value
        elif kind == 4:
            require(count == 2, "Invalid extended address")
            base = int.from_bytes(payload, "big") << 16
        elif kind == 1:
            require(count == 0, "Invalid EOF")
            eof = True
        else:
            require(kind == 5, f"Unsupported HEX record type {kind}")
    require(eof, f"{path}: no EOF")
    return memory


def verify(role, output_name="Build"):
    folder = ROOT / role
    project = ET.parse(folder / f"{role}.uvprojx")
    require(project.findtext(".//Device") == "STM32F103C8", "Incorrect device")
    require("STM32F10X_MD" in project.findtext(".//Cads/VariousControls/Define"),
            "Medium-density macro missing")
    project_sources = set()
    for file in project.findall(".//Groups/Group/Files/File"):
        path = folder / file.findtext("FilePath").replace("\\", "/")
        require(path.is_file(), f"Missing project source: {path}")
        project_sources.add(path.resolve())
    expected_sources = (list((folder / "Source").glob("*.c")) + list((ROOT / "Common").glob("*.c"))
                        + list((ROOT / "Platform").glob("*.c")))
    require(all(source.resolve() in project_sources for source in expected_sources),
            "Application source not included in Keil project")
    memory = read_hex(folder / f"{output_name}/{role}.hex")
    binary = (folder / f"{output_name}/{role}.bin").read_bytes()
    require(min(memory) == 0x08000000, "Vector table not at Flash base")
    for address, value in memory.items():
        require(binary[address - 0x08000000] == value, "HEX/BIN mismatch")
    table = bytes(memory[0x08000000 + i] for i in range(59 * 4))
    vectors = struct.unpack("<59I", table)
    require(0x20000000 < vectors[0] <= 0x20005000 and vectors[0] % 8 == 0,
            "Invalid initial stack")
    map_text = (folder / f"{output_name}/{role}.map").read_text()
    required_symbols = ["field_self_test", "wire_self_test"]
    if output_name in ("BuildTest", "BuildThree"):
        required_symbols.extend(["TwoBoardTest_Init", "TwoBoardTest_Poll", "test_records_finish"])
    if output_name == "BuildThree":
        required_symbols.append("client_uart_check" if role == "P1" else "p2_client_receive")
    for name in required_symbols:
        require(re.search(rf"^\s+{name}\s+0x[0-9a-fA-F]+\s+Thumb Code", map_text, re.M),
                f"{name} was not linked")
    handlers = [("Reset_Handler", 1), ("HardFault_Handler", 3), ("SysTick_Handler", 15),
                ("DMA1_Channel2_IRQHandler", 28), ("DMA1_Channel3_IRQHandler", 29), ("SPI1_IRQHandler", 51)]
    if role == "P1":
        handlers += [("DMA1_Channel4_IRQHandler", 30), ("DMA1_Channel5_IRQHandler", 31),
                     ("USART1_IRQHandler", 53), ("EXTI0_IRQHandler", 22)]
    else:
        handlers += [("DMA1_Channel6_IRQHandler", 32), ("DMA1_Channel7_IRQHandler", 33),
                     ("I2C1_EV_IRQHandler", 47), ("I2C1_ER_IRQHandler", 48), ("EXTI15_10_IRQHandler", 56)]
    for name, index in handlers:
        match = re.search(r"^\s+" + name + r"\s+0x([0-9a-fA-F]+)\s+Thumb Code", map_text, re.M)
        require(match is not None and vectors[index] == int(match[1], 16),
                f"Incorrect boot vector for {name}")
    for address in vectors[1:]:
        require(address == 0 or (address & 1 and 0x08000000 <= address < 0x08010000),
                "Invalid exception vector")
    rom = int(re.search(r"Total ROM Size .*?\s(\d+)\s+\(", map_text)[1])
    ram = int(re.search(r"Total RW\s+Size .*?\s(\d+)\s+\(", map_text)[1])
    require(rom <= 65536 and ram <= 20480, "C8 memory overflow")
    require(not re.search(r"\b(?:warning|error):", (folder / output_name / "build.log").read_text(), re.I),
            "Compiler diagnostics need review")
    print(f"{role}: verified; ROM={rom}/65536 bytes, RAM={ram}/20480 bytes; boot vectors and HEX/BIN match")


def verify_client():
    folder = ROOT / "client/Build"
    name = folder / "ClientPublicReplay"
    project = ET.parse(name.with_suffix(".uvprojx"))
    require(project.findtext(".//Device") == "STM32F103C8", "Incorrect client device")
    require("STM32F10X_MD" in project.findtext(".//Cads/VariousControls/Define"),
            "Client medium-density macro missing")
    files = [folder / node.text.replace("\\", "/") for node in project.findall(".//Groups//FilePath")]
    require(all(path.is_file() for path in files), "Client project has missing sources")
    require({path.name for path in files} == {
        "client_round.c", "client_replay.c", "client_main.c", "field.c", "wire.c", "wire_identity.c",
        "wire_self_test.c", "system_stm32f10x.c", "stm32f10x_gpio.c", "stm32f10x_rcc.c",
        "stm32f10x_usart.c", "stm32f10x_i2c.c", "startup_stm32f10x_md.s",
        "client_link.c", "client_link_board.c", "client_probe.c", "client_uart_frame.c", "three_client.c",
        "client_dealer.c", "dealer_benchmark.c",
    }, "Unexpected replay source set")
    memory = read_hex(name.with_suffix(".hex"))
    binary = name.with_suffix(".bin").read_bytes()
    base = 0x08000000
    require(min(memory) == base and len(binary) == max(memory) - base + 1, "Client Flash image size")
    require(all(binary[addr - base] == byte for addr, byte in memory.items()), "Client HEX/BIN mismatch")
    vectors = struct.unpack_from("<59I", binary)
    require(0x20000000 < vectors[0] <= 0x20005000 and vectors[0] % 8 == 0, "Client initial stack")
    require(all(not addr or (addr & 1 and base <= addr <= max(memory)) for addr in vectors[1:]),
            "Client vector outside linked Flash")
    map_text = name.with_suffix(".map").read_text()
    stack = re.search(r"^\s+STACK\s+0x([0-9a-f]+)\s+Section\s+(\d+)\s+startup_stm32f10x_md.o",
                      map_text, re.M | re.I)
    require(stack and int(stack[2]) == 2048 and int(stack[1], 16) + 2048 == vectors[0],
            "Client replay stack reservation or initial SP is incorrect")
    for symbol, index, source in (
        ("Reset_Handler", 1, "startup_stm32f10x_md.o"),
        ("HardFault_Handler", 3, "client_main.o"),
        ("SysTick_Handler", 15, "client_main.o"),
        ("TIM1_UP_IRQHandler", 41, "startup_stm32f10x_md.o"),
        ("DMA1_Channel2_IRQHandler", 28, "client_link.o"),
        ("DMA1_Channel3_IRQHandler", 29, "client_link.o"),
        ("DMA1_Channel6_IRQHandler", 32, "client_link.o"),
        ("DMA1_Channel7_IRQHandler", 33, "client_link.o"),
        ("I2C1_EV_IRQHandler", 47, "client_link.o"),
        ("I2C1_ER_IRQHandler", 48, "client_link.o"),
        ("USART3_IRQHandler", 55, "client_link.o"),
    ):
        match = re.search(rf"^\s+{symbol}\s+0x([0-9a-f]+)\s+Thumb Code\s+\d+\s+(\S+)",
                          map_text, re.M | re.I)
        require(match and vectors[index] == int(match[1], 16) and match[2].startswith(source + "("),
                f"Unexpected client vector for {symbol}")
    for symbol in ("SystemInit", "field_self_test", "wire_self_test", "client_replay_step", "three_client_run",
                   "dealer_benchmark", "client_dealer_poll"):
        require(re.search(rf"^\s+{symbol}\s+0x[0-9a-f]+\s+Thumb Code", map_text, re.M | re.I),
                f"{symbol} was not linked")
    rom = int(re.search(r"Total ROM Size .*?\s(\d+)\s+\(", map_text)[1])
    ram = int(re.search(r"Total RW\s+Size .*?\s(\d+)\s+\(", map_text)[1])
    require(rom <= 65536 and ram <= 20480, "Client C8 memory overflow")
    require(not re.search(r"\b(?:warning|error):", (folder / "build.log").read_text(), re.I),
            "Client compiler diagnostics need review")
    print(f"Client: verified; ROM={rom}/65536 bytes, RAM={ram}/20480 bytes; boot vectors and HEX/BIN match")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    variants = parser.add_mutually_exclusive_group()
    variants.add_argument("--two-board-test", action="store_true")
    variants.add_argument("--three-board-test", action="store_true")
    parser.add_argument("--client", action="store_true")
    args = parser.parse_args()
    if args.client:
        if args.two_board_test or args.three_board_test:
            parser.error("Board test variants apply to P1/P2")
        verify_client()
    else:
        for board_role in ["P1", "P2"]:
            verify(board_role, "BuildThree" if args.three_board_test else "BuildTest" if args.two_board_test else "Build")
