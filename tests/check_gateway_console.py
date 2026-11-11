"""Run the actual UART diagnostic formatter/export path without a board."""
import os
from pathlib import Path
import subprocess
import re
from check_gateway_io import check

BOARD=Path(__file__).resolve().parents[1]
G=BOARD/"Gateway"
OUT=BOARD/"tests/Build/console"

def main():
    check()
    OUT.mkdir(parents=True,exist_ok=True)
    header=(BOARD/"tests/Build/Gateway/io/stm32f10x.h").read_text()
    extra="""
#define USART1 (&uart2)
#define GPIO_Pin_9 512U
#define GPIO_Pin_10 1024U
#define RCC_APB2Periph_USART1 8U
#define USART1_IRQn 37U
static inline void USART_Cmd(USART_TypeDef *p,unsigned on) { if (on) { p->CR1|=USART_CR1_UE; } }
"""
    (OUT/"stm32f10x.h").write_text(header.replace("#endif",extra+"\n#endif"))
    cc=Path(os.environ.get("BOARD_HOST_CC","D:/mingw64/bin/gcc.exe"))
    env=dict(os.environ,PATH=str(cc.parent)+os.pathsep+os.environ.get("PATH",""))
    includes=[OUT,*[G/p for p in ("CONFIG","APP","PROTOCOL","MATERIAL","TEST","DIAGNOSTICS",
        "HARDWARE/TIME","HARDWARE/USART1_DEBUG")]]
    sources=[G/p for p in ("HARDWARE/USART1_DEBUG/usart1_debug.c","DIAGNOSTICS/records.c","PROTOCOL/wire.c","MATERIAL/field.c")]
    for automatic, drive, state3, full_trace in ((1,0,0,0),(0,0,0,0),(1,1,0,0),(1,1,1,0),(1,1,1,1)):
        variant=OUT/"drive-state3-full-trace" if full_trace else (
            OUT/"drive-state3" if state3 else OUT/"drive" if drive else OUT if automatic else OUT/"manual")
        variant.mkdir(exist_ok=True)
        config=(G/"CONFIG/gateway_config.h").read_text()
        config=re.sub(r"(^#define\s+GW_ENABLE_AUTO_PROGRESS\s+)\d+",rf"\g<1>{automatic}",config,flags=re.M)
        (variant/"gateway_config.h").write_text(config)
        binary=variant/"console.exe"
        defines = (["-DGW_ENABLE_MOTOR_SPI=1","-DMR_LONG_RUN=1","-DTHREE_BOARD_LONG_RUN=1",
                    "-DTHREE_BOARD_IP570=1","-DTHREE_BOARD_IP570_SHADOW=1",
                    "-DTHREE_BOARD_IP570_DRIVE=1","-DMR_INPUT_PUBLIC=0"] if drive else ["-DMR_LOW_SPEED_COMP=0"])
        if state3:
            defines.append("-DTHREE_BOARD_IP570_STATE3=1")
        if full_trace:
            defines.append("-DGW_STATE3_FULL_TRACE=1")
        drive_includes = [BOARD/"motor/REMOTE", G/"MOTOR", G/"HARDWARE/SPI1_M"] if drive else []
        subprocess.run([str(cc),"-std=c99","-O2","-Wall","-Wextra","-Werror",*defines,
            *[arg for p in drive_includes for arg in ("-I",str(p))],
            *[arg for p in [variant,*includes] for arg in ("-I",str(p))],*map(str,sources),str(BOARD/"tests/gateway_console_host.c"),
            "-o",str(binary)],check=True,env=env)
        subprocess.run([str(binary)],check=True,cwd=variant,env=env)
    subprocess.run(["powershell","-NoProfile","-ExecutionPolicy","Bypass","-File",
        str(BOARD/"tests/check_gateway_packet_reader.ps1")],check=True)

if __name__=="__main__":
    main()
