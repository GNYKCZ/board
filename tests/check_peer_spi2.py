"""Exercise the actual P2 slave against register models, separately from G."""
import os
from pathlib import Path
import subprocess
from check_gateway_io import check

BOARD=Path(__file__).resolve().parents[1]
OUT=BOARD/"tests/Build/peers/io"

def main():
    check()
    OUT.mkdir(parents=True,exist_ok=True)
    header=(BOARD/"tests/Build/Gateway/io/stm32f10x.h").read_text()
    extra="""
#define GPIO_Pin_8 256U
#define GPIO_PortSourceGPIOB 1U
#define GPIO_PinSource12 12U
#define EXTI_Line12 4096U
#define EXTI15_10_IRQn 40U
static inline void __DSB(void) {}
"""
    (OUT/"stm32f10x.h").write_text(header.replace("#endif",extra+"\n#endif"))
    (OUT/"board.h").write_text('#include "stm32f10x.h"\n#define BOARD_ROLE_P1 0\n')
    (OUT/"stm32f10x_exti.h").write_text('#include "stm32f10x.h"\n')
    cc=Path(os.environ.get("BOARD_HOST_CC","D:/mingw64/bin/gcc.exe"))
    env=dict(os.environ,PATH=str(cc.parent)+os.pathsep+os.environ.get("PATH",""))
    for profile, defines in (
        ("default", ()),
        ("state3", ("-DTHREE_BOARD_IP570_DRIVE=1", "-DTHREE_BOARD_IP570_STATE3=1")),
    ):
        output=OUT/f"peer_spi2-{profile}.exe"
        subprocess.run([str(cc),"-std=c99","-O2","-Wall","-Wextra","-Werror","-Wno-pointer-to-int-cast",
            *defines,"-I",str(OUT),"-I",str(BOARD/"Platform"),"-I",str(BOARD/"Gateway/PROTOCOL"),
            "-I",str(BOARD/"Common"),str(BOARD/"Platform/peer_spi2.c"),
            str(BOARD/"tests/peer_spi2_io_host.c"),"-o",str(output)],check=True,env=env)
        subprocess.run([str(output)],check=True,env=env)

if __name__=="__main__":
    main()
