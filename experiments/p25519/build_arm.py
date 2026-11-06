"""Build the isolated Cortex-M3 cycle probe and validate the ARM storage layout."""
import os
from pathlib import Path
import subprocess

HERE = Path(__file__).resolve().parent
OUT = HERE.parents[1] / "tests/Build/p25519/arm"
TOOLCHAIN = Path(os.environ.get("BOARD_ARMCC", "D:/Keil_v5/ARM/ARMCC")) / "bin"

def run(tool, *args):
    subprocess.run([str(TOOLCHAIN / (tool + ".exe")), *map(str,args)], check=True)

def main():
    OUT.mkdir(parents=True, exist_ok=True)
    objects = []
    for name in ("p25519", "p2_layout", "cycle_probe"):
        obj = OUT / (name + ".o")
        run("armcc", "--cpu=Cortex-M3", "--c99", "-O1", "--library_type=microlib",
            "-c", HERE / (name + ".c"), "-o", obj)
        objects.append(obj)
    image = OUT / "probe.axf"
    run("armlink", "--cpu=Cortex-M3", "--library_type=microlib",
        "--entry=p255_bench_run", "--no_remove", "--map", "--info=sizes",
        "--list", OUT / "probe.map", "--output", image, *objects)
    run("fromelf", "--text", "-c", "--output", OUT / "probe-disassembly.txt", image)
    print("ARM Cortex-M3 kernel, RAM layout and DWT probe compiled and linked.")

if __name__ == "__main__":
    main()
