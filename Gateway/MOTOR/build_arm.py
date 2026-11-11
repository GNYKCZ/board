"""Build G with installed ARMCC without launching the uVision GUI."""
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
out = root / "MOTOR/Build"
out.mkdir(exist_ok=True)
binpath = Path("D:/Keil_v5/ARM/ARMCC/bin")
project = ET.parse(root/"G.uvprojx")
target = project.find("./Targets/Target")
options = target.find("./TargetOption/TargetArmAds/Cads/VariousControls")
includes = [root/part for part in options.findtext("IncludePath").split(";")]
defines = options.findtext("Define").split(",")
objects = []
log = []

def run(args):
    result = subprocess.run([str(arg) for arg in args], cwd=root, capture_output=True, text=True)
    log.append(result.stdout+result.stderr)
    if result.returncode:
        (root/"MOTOR/arm-build.log").write_text("".join(log))
        raise SystemExit("".join(log))

for f in target.findall("./Groups/Group/Files/File"):
    src = root / f.findtext("FilePath")
    obj = out/(src.stem+".o")
    objects.append(obj)
    if f.findtext("FileType") == "2":
        run([binpath/"armasm.exe","--cpu","Cortex-M3",src,"-o",obj])
    else:
        run([binpath/"armcc.exe","--cpu","Cortex-M3","--c99","-O2","--split_sections",
             *["-D"+d for d in defines], *["-I"+str(i) for i in includes],"-c",src,"-o",obj])
scatter = out/"motor.sct"
scatter.write_text("LR_IROM1 0x08000000 0x10000 { ER_IROM1 0x08000000 0x10000 { *.o (RESET, +First) *(InRoot$$Sections) .ANY (+RO) } RW_IRAM1 0x20000000 0x5000 { .ANY (+RW +ZI) } }")
axf = out/"G_motor_dryrun.axf"
run([binpath/"armlink.exe","--cpu","Cortex-M3","--strict","--scatter",scatter,
     *objects,"--map","--symbols","--list",out/"G_motor_dryrun.map",
     "--info","sizes,totals","-o",axf])
run([binpath/"fromelf.exe","--i32combined","--output",out/"G_motor_dryrun.hex",axf])
(root/"MOTOR/arm-build.log").write_text("".join(log))
print("".join(log))
print(axf.with_suffix(".hex"))
