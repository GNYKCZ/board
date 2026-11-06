"""Compile both current peer Keil source sets and verify the linked vectors."""
import argparse
import os
import json
from pathlib import Path
import re
import struct
import subprocess
import xml.etree.ElementTree as ET
from stack_budget import check_stack

BOARD=Path(__file__).resolve().parents[1]

def check(cycle_bench=False):
    compiler=Path(os.environ.get("BOARD_ARMCC","D:/Keil_v5/ARM/ARMCC"))
    out=BOARD/("tests/Build/p25519/board-probe" if cycle_bench else "tests/Build/peers")
    out.mkdir(parents=True,exist_ok=True)
    results=[]
    def run(tool,*args):
        subprocess.run([str(compiler/"bin"/(tool+".exe")),*map(str,args)],check=True)
    for role in (("P2",) if cycle_bench else ("P1","P2")):
        folder=BOARD/role
        targets=ET.parse(folder/f"{role}.uvprojx").findall("./Targets/Target")
        assert len(targets)==1
        target=targets[0]
        paths=[(folder/node.text.replace("\\","/")).resolve() for node in target.findall(".//Groups//FilePath")]
        assert all(p.is_file() for p in paths)
        assert len({p.stem for p in paths})==len(paths),"Duplicate object names"
        assert sum(bool(re.search(r"\bint\s+main\s*\(",p.read_text(errors="replace")))
                   for p in paths if p.suffix==".c")==1
        controls=target.find(".//Cads/VariousControls")
        includes=[folder/p.replace("\\","/") for p in controls.findtext("IncludePath").split(";")]
        defines=controls.findtext("Define").split(",")
        if cycle_bench:
            defines.append("P25519_CYCLE_BENCH")
        output=out/role
        output.mkdir(exist_ok=True)
        objects=[]
        for source in paths:
            obj=output/(source.stem+".o")
            if source.suffix==".s":
                run("armasm","--cpu","Cortex-M3","--pd","__MICROLIB SETA 1","-g",source,"-o",obj)
            else:
                run("armcc","--cpu","Cortex-M3","--c99","--library_type=microlib","--split_sections","-O1","-g",
                    "-D__MICROLIB",*["-D"+d for d in defines],*["-I"+str(p) for p in includes],
                    "-c",source,"-o",obj)
            objects.append(obj)
        report=output/f"{role}.map"
        run("armlink","--cpu","Cortex-M3","--library_type=microlib","--libpath",compiler/"lib",
            "--scatter",folder/"memory.sct","--map","--symbols","--callgraph","--info=sizes","--list",report,
            "--output",output/f"{role}.axf",*objects)
        run("fromelf","--bin","--output",output/f"{role}.bin",output/f"{role}.axf")
        vectors=struct.unpack_from("<59I",(output/f"{role}.bin").read_bytes())
        text=report.read_text()
        handlers=[("Reset_Handler",1),("HardFault_Handler",3),("SysTick_Handler",15),
                  ("DMA1_Channel2_IRQHandler",28),("DMA1_Channel3_IRQHandler",29),("SPI1_IRQHandler",51)]
        handlers+=([("DMA1_Channel6_IRQHandler",32),("DMA1_Channel7_IRQHandler",33),
                    ("USART2_IRQHandler",54),("EXTI0_IRQHandler",22)] if role=="P1" else
                   [("DMA1_Channel4_IRQHandler",30),("DMA1_Channel5_IRQHandler",31),
                    ("SPI2_IRQHandler",52),("EXTI15_10_IRQHandler",56)])
        assert 0x20000000<vectors[0]<=0x20005000 and vectors[0]%8==0
        for symbol,index in handlers:
            match=re.search(rf"^\s+{symbol}\s+0x([0-9a-fA-F]+)\s+Thumb Code",text,re.M)
            assert match and vectors[index]==int(match[1],16),(role,symbol)
        required = ("p255_bench_run",) if cycle_bench else (
            "PeerService_Init","PeerService_Poll","PeerBoard_CheckIdle","PeerExport_Poll")
        for symbol in required:
            assert re.search(rf"^\s+{symbol}\s+0x[0-9a-fA-F]+\s+Thumb Code",text,re.M),symbol
        for symbol in ("TwoBoardTest_Init","TwoBoardTest_Poll","Transport_ClientReceive","Transport_ClientSend"):
            assert not re.search(rf"^\s+{symbol}\s+0x[0-9a-fA-F]+\s+Thumb Code",text,re.M),symbol
        excluded = "PeerService_Poll" if cycle_bench else "p255_bench_run"
        assert not re.search(rf"^\s+{excluded}\s+0x[0-9a-fA-F]+\s+Thumb Code",text,re.M),excluded
        rom=int(re.search(r"Total ROM Size .*?\s(\d+)\s+\(",text)[1])
        ram=int(re.search(r"Total RW\s+Size .*?\s(\d+)\s+\(",text)[1])
        assert rom<=65536 and ram<=20480
        stack=check_stack(next(p for p in paths if p.suffix==".s"),text,output/f"{role}.htm",vectors[0])
        results.append(dict(role=role,rom_bytes=rom,ram_bytes=ram,vectors_verified=True,entry_points=1,**stack))
        mode = "P25519 cycle probe" if cycle_bench else "production gateway peer"
        print(f"{role}: {mode} linked; ROM={rom}/65536 RAM={ram}/20480; vectors verified")
        print(f"{role}: stack {stack['stack_bytes']}, known call depth {stack['known_call_depth_bytes']}, reserve check passed")
    (out/"build-summary.json").write_text(json.dumps(dict(passed=True,boards=results),indent=2)+"\n")

if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--p25519-cycle-bench", action="store_true")
    check(parser.parse_args().p25519_cycle_bench)
