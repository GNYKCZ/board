"""Generate isolated Keil WifiBench projects and build them with ARMCC 5."""
from pathlib import Path
import argparse
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
WIFI = ROOT / "Platform/WIFI"
OUT = ROOT / "tests/Build/WifiBench"
REMOVE = {"main.c", "spi2_p2.c", "usart2_p1.c", "board_transport.c", "peer_spi2.c", "peer_board.c"}


def project(role, name, output):
    base = ROOT / ("Gateway" if not role else name)
    tree = ET.parse(base / (name + ".uvprojx"))
    target = tree.find(".//Target")
    target.find("TargetName").text = "WifiBench"
    for key, value in [("OutputDirectory", ".\\Keil\\"), ("ListingPath", ".\\Keil\\"),
                       ("OutputName", name + "-WifiBench"), ("CreateHexFile", "1")]:
        target.find(".//" + key).text = value
    controls = target.find(".//Cads/VariousControls")
    defs = controls.find("Define")
    defs.text += f",WIFI_ROLE={role},BRIDGE_FAST=1"
    inc = controls.find("IncludePath")
    inc.text = ";".join([str(WIFI)] + [str((base / d).resolve()) for d in inc.text.split(";") if d])
    scatter = target.find(".//LDads/ScatterFile")
    scatter.text = str((base / scatter.text).resolve())
    for group in list(target.find("Groups")):
        files = group.find("Files")
        if files is None:
            continue
        for item in list(files):
            path = (base / item.findtext("FilePath")).resolve()
            if path.name in REMOVE:
                files.remove(item)
            else:
                item.find("FilePath").text = str(path)
    group = ET.SubElement(target.find("Groups"), "Group")
    ET.SubElement(group, "GroupName").text = "Wireless bench"
    files = ET.SubElement(group, "Files")
    for src in ("bench_main.c", "bench_io.c", "stm32_bridge.c"):
        item = ET.SubElement(files, "File")
        for k, v in [("FileName", src), ("FileType", "1"), ("FilePath", str(WIFI / src))]:
            ET.SubElement(item, k).text = v
    tree.write(output / (name + "-WifiBench.uvprojx"), encoding="utf-8", xml_declaration=True)
    return target, defs.text.split(","), inc.text.split(";"), scatter.text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tools", type=Path, default=Path("D:/Keil_v5/ARM/ARMCC/bin"))
    args = parser.parse_args()
    for role, name in enumerate(("G", "P1", "P2")):
        out = OUT / name
        out.mkdir(parents=True, exist_ok=True)
        target, defs, includes, scatter = project(role, name, out)
        objects = []
        for src in target.iter("FilePath"):
            path = Path(src.text)
            if path.suffix.lower() not in (".c", ".s"):
                continue
            obj = out / (path.stem + ".o")
            assert obj not in objects
            objects.append(obj)
            if path.suffix.lower() == ".s":
                cmd = [args.tools / "armasm.exe"]
            else:
                cmd = [args.tools / "armcc.exe", "--c99", "-g", "-O1", "--split_sections",
                       *("-D"+d for d in defs), *("-I"+d for d in includes)]
            subprocess.run([*cmd, "--cpu=Cortex-M3", path, "-o", obj, *([] if path.suffix.lower()==".s" else ["-c"])],
                           cwd=out, check=True)
        image = out / (name + "-WifiBench.axf")
        subprocess.run([args.tools / "armlink.exe", "--scatter", scatter, "--entry=Reset_Handler",
                        "--map", "--list", image.with_suffix(".map"), *objects, "-o", image], cwd=out, check=True)
        subprocess.run([args.tools / "fromelf.exe", "--i32combined", "--output", image.with_suffix(".hex"), image], check=True)
        print("Built", image, flush=True)


if __name__ == "__main__":
    main()
