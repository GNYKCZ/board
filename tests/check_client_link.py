"""Exercise the client transport ISR and main-loop state transitions with RAM registers."""
import os
from pathlib import Path
import re
import subprocess

from export_client_fixture import BOARD


def main():
    folder = BOARD / "tests/Build/client_link"
    folder.mkdir(parents=True, exist_ok=True)
    header = """
#include <stdint.h>
typedef struct { volatile uint32_t CR1, CR3, SR, DR; } USART_TypeDef;
typedef struct { volatile uint32_t CR1, CR2, SR1, SR2, DR; } I2C_TypeDef;
typedef struct { volatile uint32_t ISR, IFCR; } DMA_TypeDef;
typedef struct { volatile uint32_t CCR, CNDTR, CPAR, CMAR; } DMA_Channel_TypeDef;
extern USART_TypeDef usart3;
extern I2C_TypeDef i2c1;
extern DMA_TypeDef dma1;
extern DMA_Channel_TypeDef channels[8];
#define USART3 (&usart3)
#define I2C1 (&i2c1)
#define DMA1 (&dma1)
static inline uint32_t __get_PRIMASK(void) { return 0U; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t state) { (void)state; }
"""
    header += "".join(f"#define DMA1_Channel{i} (&channels[{i}])\n" for i in (2, 3, 6, 7))
    cmsis = (BOARD / "client/USER/stm32f10x.h").read_text(encoding="ascii", errors="replace")
    constants = re.findall(
        r"^#define\s+((?:USART_|DMA_CCR1_|I2C_)[A-Z0-9_]+)\s+\(\(uint\d+_t\)(0x[0-9a-fA-F]+)\)", cmsis, re.M
    )
    header += "".join(f"#define {name} {value}U\n" for name, value in constants)
    (folder / "stm32f10x.h").write_text(header, encoding="ascii")
    compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
    env = dict(os.environ, PATH=str(compiler.parent) + os.pathsep + os.environ.get("PATH", ""))
    target = folder / "client_link.exe"
    subprocess.run([
        str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
        *[arg for path in (folder, BOARD / "client/Platform", BOARD / "client/Protocol", BOARD / "Common")
          for arg in ("-I", str(path))],
        str(BOARD / "client/Platform/client_link.c"), str(BOARD / "tests/client_link_host.c"),
        "-o", str(target),
    ], env=env, check=True)
    subprocess.run([str(target)], env=env, check=True)
    print("Client link: concurrent UART/I2C, DMA/TC/BTF/STOP, NACK, and terminal faults passed")


if __name__ == "__main__":
    main()
