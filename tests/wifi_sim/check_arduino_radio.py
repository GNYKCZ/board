"""Link the same Arduino radio code into G, P1 and P2 SDK models."""

import os
from pathlib import Path
import subprocess


ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "tests/Build/arduino-radio-model"
CPP = Path(os.environ.get("BOARD_HOST_CXX", "D:/mingw64/bin/g++.exe"))
MODEL = ROOT / "tests/wifi_sim/arduino_model"
HEADERS = ("Arduino.h", "Preferences.h", "WiFi.h", "esp_idf_version.h", "esp_now.h", "esp_random.h", "esp_wifi.h")


def build(output, shared=False):
    output.mkdir(parents=True, exist_ok=True)
    for name in HEADERS:
        (output / name).write_text('#include "sdk.h"\n', encoding="ascii")
    env = dict(os.environ, PATH=str(CPP.resolve().parent) + os.pathsep + os.environ.get("PATH", ""))
    flags = [str(CPP), "-std=c++11", "-O2", "-Wall", "-Wextra", "-Werror", f"-I{output}", f"-I{MODEL}"]
    objects = []
    for role in ("G", "P1", "P2"):
        obj = output / f"{role}.o"
        subprocess.run([*flags, f"-DRadioProbeBegin=Begin{role}", f"-DRadioProbePoll=Poll{role}", f"-DRadioBridgeSpi=Spi{role}",
                        f"-DRadioBridgeSpiFailed=SpiFailed{role}",
                        "-c", str(ROOT / "ESP32/RadioProbe.cpp"), "-o", str(obj)], check=True, env=env)
        objects.append(str(obj))
    exe = output / ("radio.dll" if shared else "radio_host.exe")
    if shared:
        flags += ["-shared", "-static-libgcc", "-static-libstdc++"]
    subprocess.run([*flags, str(MODEL / "radio_host.cpp"), *objects, "-o", str(exe)], check=True, env=env)
    if not shared:
        subprocess.run([str(exe)], check=True, env=env)


if __name__ == "__main__":
    build(OUT)
