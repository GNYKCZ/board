"""Run the Arduino SPI task using the installed S3 SDK register layout and LL helpers."""
import os
from pathlib import Path
import re
import subprocess
import check_arduino_radio as radio

SDK = Path(os.environ.get("BOARD_S3_SDK", "E:/Arduino/BoardPackages/esp32/tools/esp32s3-libs/3.3.12-cn"))
OUT = radio.ROOT / "tests/Build/s3-register-check"


def main():
    radio.build(OUT)
    inc=SDK/"include"
    reg=inc/"soc/esp32s3/register"
    ll=(inc/"hal/esp32s3/include/hal/spi_ll.h").read_text(encoding="utf8")
    # These leaf helpers use only the register layout. Pull them verbatim from
    # the installed SDK, without compiling unrelated Xtensa-only intrinsics.
    helpers=["slave_init","slave_set_mode","dma_rx_enable","dma_tx_enable","enable_mosi",
             "enable_miso","user_start","slave_get_rcv_bitlen"]
    subset=['#include "soc/spi_struct.h"','#include "soc/spi_reg.h"',
            re.search(r"^#define SPI_LL_UNUSED_INT_MASK .*$",ll,re.M)[0]]
    for name in helpers:
        subset.append(re.search(r"^static inline [^\n]+ spi_ll_"+name+r"\([^\n]+\n\{[\s\S]*?^\}",ll,re.M)[0])
    (OUT/"s3_ll_subset.h").write_text("\n".join(subset)+"\n",encoding="utf8")
    for name in ("driver/gpio.h","driver/spi_slave.h","esp_attr.h","soc/soc.h"):
        file=OUT/name
        file.parent.mkdir(exist_ok=True)
        file.write_text("#define BIT(x) (1U<<(x))\n#define REG_SPI_BASE(i) 0U\n" if name=="soc/soc.h" else "\n")
    env=dict(os.environ,PATH=str(radio.CPP.resolve().parent)+os.pathsep+os.environ.get("PATH",""))
    flags=[str(radio.CPP),"-std=c++11","-O2","-Wall","-Wextra","-Werror",
           f"-I{OUT}",f"-I{reg}",f"-I{radio.MODEL}"]
    def invoke(*args):
        subprocess.run(args,check=True,env=env)
    invoke(*flags,"-Dmain=run_radio_regression","-c",
           radio.MODEL/"radio_host.cpp","-o",OUT/"sdk.o")
    exe=OUT/"spi_register_host.exe"
    invoke(*flags,"-Wno-unused-parameter",radio.MODEL/"spi_register_host.cpp",OUT/"sdk.o",
           *(OUT/(n+".o") for n in ("G","P1","P2")),"-o",exe)
    for case in ("echo","480","511","513","544","576","crc","driver"):
        invoke(exe,case)


if __name__=="__main__":
    main()
