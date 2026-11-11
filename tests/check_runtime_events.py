"""Check event handoff interleavings at the production idle entry."""
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "tests/Build/runtime-events"


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    compiler = Path(os.environ.get("BOARD_HOST_CC", "D:/mingw64/bin/gcc.exe"))
    env = dict(os.environ, PATH=str(compiler.parent)+os.pathsep+os.environ.get("PATH", ""))
    executable = OUT / "events.exe"
    subprocess.run([str(compiler), "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror",
                    str(ROOT/"tests/run_events_host.c"), "-o", str(executable)], check=True, env=env)
    subprocess.run([str(executable)], check=True, env=env)


if __name__ == "__main__":
    main()
