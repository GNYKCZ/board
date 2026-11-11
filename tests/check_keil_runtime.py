"""Verify the actual uVision 4096-step AXFs, vectors, budgets and stack maps."""
from hashlib import sha256
import json
from pathlib import Path
import re
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET

from stack_budget import check_stack

B=Path(__file__).resolve().parents[1]
OUT=B/'tests/Build/m127-runtime-keil'
PORT=B.parent/'m127-runtime-port'


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    results=[]
    for folder,project,target in (('Gateway','G','G4096'),('P1','P1','P14096'),('P2','P2','P24096')):
        root=B/folder
        config=next(t for t in ET.parse(root/(project+'.uvprojx')).findall('./Targets/Target')
                    if t.findtext('TargetName')==target)
        assert config.findtext('.//Cads/Optim')=='2'
        assert 'THREE_BOARD_LONG_RUN=1' in config.findtext('.//Cads/VariousControls/Define')
        if folder=='Gateway':
            assert 'GW_ENABLE_MOTOR_SPI=0' in config.findtext('.//Cads/VariousControls/Define')
        axf=root/'Build'/(target+'.axf')
        image=root/'Build'/(target+'.hex')
        mapfile=root/'Listings'/(target+'.map')
        graph=root/'Build'/(target+'.htm')
        log=PORT/('keil-'+target+'.log')
        assert '0 Error(s), 0 Warning(s)' in log.read_text(errors='replace')
        commands=re.findall(rb'ArmCC[^\0]* -O[0-3] [^\0]*',axf.read_bytes())
        assert commands and all(b' -O1 ' in command and b' -O0 ' not in command for command in commands)
        (OUT/(target+'-compiler-options.txt')).write_text('\n'.join(x.decode('ascii','replace') for x in commands))
        binary=OUT/(target+'.bin')
        subprocess.run(['D:/Keil_v5/ARM/ARMCC/bin/fromelf.exe','--bin','--output',str(binary),str(axf)],check=True)
        vectors=struct.unpack_from('<59I',binary.read_bytes())
        text=mapfile.read_text()
        assert 0x20000000<vectors[0]<=0x20005000 and vectors[0]%8==0
        assert all(not v or (v&1 and 0x08000000<=v<0x08010000) for v in vectors[1:])
        handlers=[('Reset_Handler',1),('HardFault_Handler',3),('SysTick_Handler',15)]
        if folder=='Gateway':
            handlers += [('DMA1_Channel4_IRQHandler',30),('DMA1_Channel5_IRQHandler',31),
                         ('DMA1_Channel6_IRQHandler',32),('DMA1_Channel7_IRQHandler',33),
                         ('EXTI9_5_IRQHandler',39),('SPI2_IRQHandler',52),('USART2_IRQHandler',54)]
        else:
            handlers += [('DMA1_Channel2_IRQHandler',28),('DMA1_Channel3_IRQHandler',29),('SPI1_IRQHandler',51)]
            handlers += ([('DMA1_Channel6_IRQHandler',32),('DMA1_Channel7_IRQHandler',33),
                          ('USART2_IRQHandler',54),('EXTI0_IRQHandler',22)] if folder=='P1' else
                         [('DMA1_Channel4_IRQHandler',30),('DMA1_Channel5_IRQHandler',31),
                          ('SPI2_IRQHandler',52),('EXTI15_10_IRQHandler',56)])
        for symbol,index in handlers:
            match=re.search(rf'^\s+{symbol}\s+0x([0-9a-fA-F]+)\s+Thumb Code',text,re.M)
            assert match and vectors[index]==int(match[1],16),(target,symbol)
        paths=[(root/node.text.replace('\\','/')).resolve() for node in config.findall('.//Groups//FilePath')]
        assert sum(bool(re.search(r'\bint\s+main\s*\(',p.read_text(errors='replace')))
                   for p in paths if p.suffix=='.c')==1
        startup=next(p for p in paths if p.suffix=='.s')
        stack=check_stack(startup,text,graph,vectors[0])
        rom=int(re.search(r'Total ROM Size .*?\s(\d+)\s+\(',text)[1])
        ram=int(re.search(r'Total RW\s+Size .*?\s(\d+)\s+\(',text)[1])
        assert rom<=65536 and ram<=20480
        symbol='image' if folder=='Gateway' else 'g_test_records'
        size=2240 if folder=='Gateway' else 2496
        assert re.search(rf'^\s+{symbol}\s+0x[0-9a-fA-F]+\s+Data\s+{size}\s',text,re.M)
        archives={}
        for source in (axf,image,mapfile,graph,log):
            dest=OUT/source.name
            shutil.copyfile(source,dest)
            archives[source.name]=sha256(dest.read_bytes()).hexdigest()
        results.append(dict(board=folder,target=target,rom_bytes=rom,ram_bytes=ram,
            ram_remaining_bytes=20480-ram,optimization='O1',actual_c_commands=len(commands),
            vectors_verified=True,record_image_bytes=size,sha256=archives,**stack))
    summary=dict(passed=True,boards=results,physical_run_completed=False,
                 scope='Actual Keil rebuilds and linked static budgets; no physical timing or runtime stack-watermark claim')
    (OUT/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
