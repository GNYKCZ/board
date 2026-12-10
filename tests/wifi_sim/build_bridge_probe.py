"""Build separate STM32 pin/transport diagnostics with ARM Compiler 5."""

import argparse
import os
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "tests/Build/wifi_registers"


def run(tool, *args):
    subprocess.run([str(tool), *map(str, args)], cwd=ROOT, check=True)


def host(cc, output, fast=0):
    env = dict(os.environ, PATH=str(cc.resolve().parent) + os.pathsep + os.environ.get("PATH", ""))
    exe = output / ("bridge_register_fast.exe" if fast else "bridge_register_host.exe")
    subprocess.run([str(cc), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                    "-DBRIDGE_REGISTER_MODEL", f"-DBRIDGE_FAST={fast}", "-DSTM32F10X_MD", "-IGateway/CORE", "-IGateway/USER",
                    "-Itests/wifi_sim", "-IPlatform/WIFI", "Platform/WIFI/stm32_bridge.c",
                    "tests/wifi_sim/bridge_register_host.c", "-o", str(exe)], cwd=ROOT, check=True, env=env)
    subprocess.run([str(exe)], check=True)


def target(toolchain, output, board, role):
    gateway = role == 0
    folder = ROOT / ("Gateway" if gateway else board)
    cmsis = folder / ("CORE" if gateway else "Libraries/CMSIS")
    inc = folder / ("STM32F10x_FWLib/inc" if gateway else "Libraries/STM32F10x_StdPeriph_Driver/inc")
    probe = ROOT / "Platform/WIFI"
    system = folder / "USER/system_stm32f10x.c" if gateway else cmsis / "system_stm32f10x.c"
    includes = [cmsis, inc, probe, folder / ("USER" if gateway else "Include")]
    sources = [system, probe / "stm32_bridge.c", probe / "stm32_bridge_probe.c"]
    if gateway:
        gm = folder / "HARDWARE/SPI1_M"
        includes += [gm, folder / "HARDWARE/TIME"]
        sources += [gm / "spi1_m.c", *(folder / "STM32F10x_FWLib/src" / name for name in
                                    ("stm32f10x_gpio.c", "stm32f10x_rcc.c"))]
    image = output / board
    image.mkdir(parents=True, exist_ok=True)
    objects = []
    for source in sources:
        obj = image / (source.stem + ".o")
        run(toolchain / "armcc.exe", "--cpu=Cortex-M3", "--c99", "-O1", "-DSTM32F10X_MD",
            "-DUSE_STDPERIPH_DRIVER", f"-DBRIDGE_PROBE_ROLE={role}", "-DTHREE_BOARD_IP570_DRIVE=1",
            *(f"-I{d}" for d in includes), "-c", source, "-o", obj)
        objects.append(obj)
    startup = (cmsis if gateway else folder / "Startup") / "startup_stm32f10x_md.s"
    startup_object = image / "startup.o"
    run(toolchain / "armasm.exe", "--cpu=Cortex-M3", startup, "-o", startup_object)
    binary = image / f"{board}-WifiBridgeCheck.axf"
    scatter = folder / ("CONFIG/memory.sct" if gateway else "memory.sct")
    run(toolchain / "armlink.exe", "--scatter", scatter, "--entry=Reset_Handler",
        "--map", "--list", image / "bridge.map", startup_object, *objects, "-o", binary)
    run(toolchain / "fromelf.exe", "--i32combined", "--output", binary.with_suffix(".hex"), binary)
    print(f"Built {binary.with_suffix('.hex')}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--armcc-bin", type=Path, default=Path("D:/Keil_v5/ARM/ARMCC/bin"))
    parser.add_argument("--host-cc", type=Path, default=Path("D:/mingw64/bin/gcc.exe"))
    parser.add_argument("--host-only", action="store_true")
    args = parser.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    host(args.host_cc, OUT)
    host(args.host_cc, OUT, 1)
    if not args.host_only:
        for role, board in enumerate(("G", "P1", "P2")):
            target(args.armcc_bin, OUT, board, role)


if __name__ == "__main__":
    main()
