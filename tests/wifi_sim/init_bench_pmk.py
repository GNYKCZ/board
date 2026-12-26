"""Create a private PMK once for the three modules built on this bench."""
from pathlib import Path
import secrets


if __name__ == "__main__":
    header = Path(__file__).resolve().parents[2] / "ESP32" / "BenchPmk.h"
    try:
        with header.open("x", encoding="ascii") as out:
            values = ", ".join(f"0x{b:02x}" for b in secrets.token_bytes(16))
            out.write("#pragma once\nstatic constexpr uint8_t BenchPmk[] = {" + values + "};\n")
    except FileExistsError:
        print("Keeping existing private BenchPmk.h.")
    else:
        print("Created private BenchPmk.h. Use the same build for G, P1 and P2.")
