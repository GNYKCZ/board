"""Build standalone SPL projects with the installed Keil ARM Compiler 5.

Only builds local files. Does not launch Keil, connect a probe, or flash a board.
"""
import argparse
import os
import pathlib
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parent


def run(args, cwd, log):
    result = subprocess.run([str(x) for x in args], cwd=cwd,
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    output = result.stdout.decode("utf-8", errors="replace")
    log.write("$ " + subprocess.list2cmdline([str(x) for x in args]) + "\n" + output)
    log.flush()
    if output:
        print(output, end="")
    if result.returncode:
        raise RuntimeError(f"{args[0]} exited with {result.returncode}; see {log.name}")


def client_project(project, out, includes, groups, startup, scatter):
    """Emit the uVision project from the same source list used by the CLI."""
    ET.register_namespace("xsi", "http://www.w3.org/2001/XMLSchema-instance")
    tree = ET.parse(ROOT / "P1/P1.uvprojx")
    target = tree.find("./Targets/Target")
    common = target.find("./TargetOption/TargetCommonOption")

    def relative(path):
        return os.path.relpath(project / path, out).replace("/", "\\")

    target.find("TargetName").text = "ClientPublicReplay"
    common.find("OutputName").text = "ClientPublicReplay"
    common.find("OutputDirectory").text = ".\\"
    common.find("ListingPath").text = ".\\"
    controls = target.find(".//Cads/VariousControls")
    controls.find("IncludePath").text = ";".join(relative(path) for path in includes)
    target.find(".//LDads/ScatterFile").text = relative(scatter)
    xml_groups = target.find("Groups")
    xml_groups.clear()
    for name, sources in [*groups.items(), ("Startup", [startup])]:
        group = ET.SubElement(xml_groups, "Group")
        ET.SubElement(group, "GroupName").text = name
        files = ET.SubElement(group, "Files")
        for source in sources:
            item = ET.SubElement(files, "File")
            ET.SubElement(item, "FileName").text = source.name
            ET.SubElement(item, "FileType").text = "2" if source.suffix == ".s" else "1"
            ET.SubElement(item, "FilePath").text = relative(source)
    ET.indent(tree, space="  ")
    tree.write(out / "ClientPublicReplay.uvprojx", encoding="utf-8", xml_declaration=True)


def build_client(toolchain):
    project = ROOT / "client"
    out = project / "Build"
    out.mkdir(exist_ok=True)
    name = out / "ClientPublicReplay"
    includes = ["App", "Tests", "Build", "USER", "CORE", "Protocol", "Platform", "Material", "../Common", "../Platform",
                "STM32F10x_FWLib/inc"]
    groups = {
        "Replay": ["App/client_round.c", "Tests/client_replay.c", "Tests/three_client.c", "Tests/dealer_benchmark.c",
                   "Platform/client_main.c"],
        "Material": ["Material/client_dealer.c"],
        "Link": ["Platform/client_link.c", "Platform/client_link_board.c", "Platform/client_probe.c",
                 "Protocol/client_uart_frame.c"],
        "Common": [f"../Common/{name}.c" for name in ("field", "wire", "wire_identity", "wire_self_test")],
        "SPL": ["USER/system_stm32f10x.c", *(f"STM32F10x_FWLib/src/stm32f10x_{name}.c"
                                            for name in ("rcc", "gpio", "usart", "i2c"))],
    }
    groups = {key: [pathlib.Path(path) for path in paths] for key, paths in groups.items()}
    startup = pathlib.Path("Project/startup_stm32f10x_md.s")
    scatter = pathlib.Path("Project/memory.sct")
    compiler = toolchain / "bin"
    with (out / "build.log").open("w", encoding="utf-8") as log:
        run([sys.executable, ROOT / "tests/export_client_fixture.py", out], project, log)
        run([sys.executable, ROOT / "tests/export_dealer_kat.py", out], project, log)
        client_project(project, out, includes, groups, startup, scatter)
        objects = []
        for sources in groups.values():
            for source in sources:
                obj = out / (source.stem + ".o")
                run([compiler / "armcc.exe", "--cpu", "Cortex-M3", "--c99",
                     "--library_type=microlib", "--split_sections", "-O1", "-g",
                     "-DSTM32F10X_MD", "-DUSE_STDPERIPH_DRIVER", "-D__MICROLIB",
                     *[arg for include in includes for arg in ("-I", include)],
                     "-c", source, "-o", obj], project, log)
                objects.append(obj)
        startup_obj = out / (startup.stem + ".o")
        run([compiler / "armasm.exe", "--cpu", "Cortex-M3", "--pd", "__MICROLIB SETA 1",
             "-g", startup, "-o", startup_obj], project, log)
        run([compiler / "armlink.exe", "--cpu", "Cortex-M3", "--library_type=microlib",
             "--libpath", toolchain / "lib", "--scatter", scatter, "--map", "--symbols",
             "--info=sizes", "--callgraph", "--list", name.with_suffix(".map"), "--output", name.with_suffix(".axf"),
             *objects, startup_obj], project, log)
        for fmt, extension in (("--i32combined", ".hex"), ("--bin", ".bin")):
            run([compiler / "fromelf.exe", fmt, "--output", name.with_suffix(extension),
                 name.with_suffix(".axf")], project, log)
    print(f"Client: build passed -> {name.with_suffix('.hex')}")


def build(role, toolchain, two_board_test=False, three_board_test=False):
    project = ROOT / role
    output_name = "BuildThree" if three_board_test else "BuildTest" if two_board_test else "Build"
    out = project / output_name
    out.mkdir(exist_ok=True)
    includes = ["Include", "../Common", "../Platform", "Libraries/CMSIS", "Libraries/STM32F10x_StdPeriph_Driver/inc"]
    sources = sorted((project / "Source").glob("*.c"))
    sources += sorted((project / "Libraries").rglob("*.c"))
    sources += sorted((project / "../Common").glob("*.c"))
    sources += sorted((project / "../Platform").glob("*.c"))
    if three_board_test:
        includes.append("../client/Protocol")
        sources.append(project / "../client/Protocol/client_uart_frame.c")
    objects = []
    with (out / "build.log").open("w", encoding="utf-8") as log:
        for source in sources:
            obj = out / (source.stem + ".o")
            if obj in objects:
                raise RuntimeError(f"Duplicate object name: {obj}")
            objects.append(obj)
            args = [toolchain / "bin/armcc.exe", "--cpu", "Cortex-M3", "--c99",
                    "--library_type=microlib", "--split_sections", "-O1", "-g",
                    "-DSTM32F10X_MD", "-DUSE_STDPERIPH_DRIVER", "-D__MICROLIB"]
            if two_board_test:
                args += ["-DBOARD_TWO_BOARD_TEST=1"]
            if three_board_test:
                args += ["-DBOARD_THREE_BOARD_TEST=1"]
            for inc in includes:
                args += ["-I", inc]
            args += ["-c", source.relative_to(project), "-o", obj.relative_to(project)]
            run(args, project, log)
        startup = pathlib.Path("Startup/startup_stm32f10x_md.s")
        obj = pathlib.Path(output_name) / "startup_stm32f10x_md.o"
        run([toolchain / "bin/armasm.exe", "--cpu", "Cortex-M3", "--pd",
             "__MICROLIB SETA 1", "-g", startup, "-o", obj], project, log)
        objects.append(project / obj)
        run([toolchain / "bin/armlink.exe", "--cpu", "Cortex-M3",
             "--library_type=microlib", "--libpath", toolchain / "lib",
             "--scatter", "memory.sct", "--map", "--symbols", "--info=sizes",
             "--list", f"{output_name}/{role}.map", "--output", f"{output_name}/{role}.axf",
             *[x.relative_to(project) for x in objects]], project, log)
        run([toolchain / "bin/fromelf.exe", "--i32combined", "--output",
             f"{output_name}/{role}.hex", f"{output_name}/{role}.axf"], project, log)
        run([toolchain / "bin/fromelf.exe", "--bin", "--output",
             f"{output_name}/{role}.bin", f"{output_name}/{role}.axf"], project, log)
    print(f"{role}: build passed -> {out / (role + '.hex')}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--toolchain", type=pathlib.Path,
                        default=pathlib.Path("D:/Keil_v5/ARM/ARMCC"))
    parser.add_argument("--role", choices=["P1", "P2", "both", "client"], default="both")
    variants = parser.add_mutually_exclusive_group()
    variants.add_argument("--two-board-test", action="store_true", help="public SPI replay")
    variants.add_argument("--three-board-test", action="store_true", help="public client UART/I2C replay")
    args = parser.parse_args()
    for name in ["armcc", "armasm", "armlink", "fromelf"]:
        if not (args.toolchain / f"bin/{name}.exe").is_file():
            parser.error(f"ARM Compiler 5 not found: {args.toolchain}/bin/{name}.exe")
    if args.role == "client":
        if args.two_board_test:
            parser.error("--two-board-test applies to P1/P2")
        build_client(args.toolchain.resolve())
        return
    for role in (["P1", "P2"] if args.role == "both" else [args.role]):
        build(role, args.toolchain, args.two_board_test, args.three_board_test)
    if args.three_board_test and args.role == "both":
        build_client(args.toolchain.resolve())


if __name__ == "__main__":
    try:
        main()
    except RuntimeError as exc:
        sys.exit(str(exc))
