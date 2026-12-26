"""Build 4-board ESP32-S3 wireless Live52 firmware (G, P1, P2) + matching STM32 M.hex.
Never opens serial ports or flashes hardware."""
import argparse
import hashlib
import json
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
CLI = Path("E:/Arduino/Arduino IDE/resources/app/node_modules/arduino-ide-extension/build/arduino-cli.exe")
FQBN = "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=disabled,USBMode=hwcdc,CDCOnBoot=cdc,PartitionScheme=default"
PARTITION_SHA256 = "148b959cbff1c38aa8e1d5c0ba9d612c54997b945e56a63f41223eef650653a1"
WORK = ROOT.parent / "tmp" / "esp32-fourboard"
OUT = HERE / "Build"

GATEWAY_SRCS = [
    "Gateway/APP/gateway.c",
    "Gateway/APP/session.c",
    "Gateway/APP/control_round.c",
    "Gateway/MATERIAL/dealer.c",
    "Gateway/MATERIAL/field.c",
    "Gateway/MATERIAL/refill.c",
    "Gateway/PROTOCOL/wire.c",
    "Gateway/PROTOCOL/wire_identity.c",
    "Gateway/PROTOCOL/wire_self_test.c",
    "Gateway/PROTOCOL/p1_link.c",
    "Gateway/PROTOCOL/session_wire.c",
    "Gateway/PROTOCOL/hardware_links.c",
    "Gateway/TEST/three_board_test.c",
    "Gateway/DIAGNOSTICS/records.c",
    "Gateway/MOTOR/motor_test.c",
    "Gateway/MOTOR/dz_trim.c",
    "motor/REMOTE/motor_wire.c",
]

PEER_SRCS = [
    "Common/field.c",
    "Common/wire.c",
    "Common/wire_identity.c",
    "Common/secure_compute.c",
    "Common/material_pool.c",
    "Common/round_runtime.c",
    "Common/p2_client.c",
    "Common/test_records.c",
    "Common/wire_self_test.c",
    "Platform/peer_service.c",
    "Gateway/PROTOCOL/p1_link.c",
    "Gateway/PROTOCOL/session_wire.c",
]

SHIM_SRCS = [
    "Esp32FourBoard/app_main.cpp",
    "Esp32FourBoard/radio_link.cpp",
    "Esp32FourBoard/hal_shim.c",
    "Esp32FourBoard/motor_spi.cpp",
]


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def put(path: Path, text: str):
    data = text.encode("utf-8")
    if not path.exists() or path.read_bytes() != data:
        path.write_bytes(data)


def ensure_receipt():
    receipt_dir = ROOT / "Build/receipt"
    if not (receipt_dir / "gateway.inc").is_file() or not (receipt_dir / "peer.inc").is_file():
        subprocess.check_call(["py", "-3.11", "-B", "-X", "utf8", str(ROOT / "tools/live52_receipt.py")], cwd=ROOT)


def project_info(role: int):
    proj = ROOT / ("Gateway/G.uvprojx", "P1/P1.uvprojx", "P2/P2.uvprojx")[role]
    tgt = next(t for t in ET.parse(proj).iter("Target") if t.findtext("TargetName") == "Live52RT07Retry")
    cads = tgt.find("TargetOption/TargetArmAds/Cads/VariousControls")
    defs = [
        x for x in cads.findtext("Define").split(",")
        if x and not x.startswith(("STM32", "USE_STDPERIPH", "LIVE52_BENCH="))
    ]
    incs = [
        (proj.parent / p.replace("\\", "/")).resolve()
        for p in cads.findtext("IncludePath").split(";")
        if p and not any(k in p for k in ("Libraries", "STM32F10x_FWLib", "CORE"))
    ]
    return defs, incs


def compile_role(role_name: str, bench: bool, fast: bool, channel: int, tx_power: int, rate_id: int, self_replay: bool = False, diag_full: bool = False):
    if diag_full and not self_replay:
        raise ValueError("diag_full is strictly forbidden outside selfreplay")
    role = {"G": 0, "P1": 1, "P2": 2}[role_name]
    mode = "selfreplay" if self_replay else ("bench" if bench else "live")
    profile = 0x52584236 if bench else 0x52584D36
    marker = f"FC4{'B' if bench else 'L'}-{role_name}"
    defs, proj_incs = project_info(role)
    defs += [
        f"LIVE52_BENCH={int(bench)}",
        "LIVE52_RECEIPT=1",
        "LIVE52_COMPACT=1",
        "LIVE52_GUARD=1",
        "LIVE52_SHARED_RETRY=1",
        "LIVE52_MG1125=1",
        "LIVE52_MG_GPIO10=1",
        f"LIVE52_ESP32_FAST={int(fast)}",
        f"FC_ROLE={role}",
        f"FC_WIRE_PROFILE={profile}UL",
        f"FC_WIFI_CHANNEL={channel}",
        f"FC_WIFI_TX_POWER={tx_power}",
        f"FC_WIFI_RATE_ID={rate_id}",
        f"FC_SELF_REPLAY={int(self_replay)}",
        f"FC_DIAG_FULL={int(diag_full)}",
    ]
    if role == 1:
        defs.append("BOARD_ROLE_P1=1")
    elif role == 2:
        defs.append("BOARD_ROLE_P2=1")

    incs = [HERE, ROOT / "ESP32"]
    if role:
        incs += [ROOT / "Common", ROOT / "Platform"]
    incs += proj_incs

    wd = WORK / f"{mode}-{role_name}"
    sketch = wd / "Esp32FourBoard"
    sketch.mkdir(parents=True, exist_ok=True)
    put(sketch / "Esp32FourBoard.ino", "#include <Arduino.h>\n#include <WiFi.h>\n#include <Preferences.h>\n")

    sources = SHIM_SRCS + (["Esp32FourBoard/sim_m.cpp"] if (role == 0 and self_replay) else []) + (GATEWAY_SRCS if role == 0 else PEER_SRCS)
    preamble = "".join(f"#define {d.split('=',1)[0]} {d.split('=',1)[1] if '=' in d else '1'}\n" for d in defs)
    # Remove any stale unit files
    for old in sketch.glob("unit*"):
        old.unlink()
    for i, src in enumerate(sources):
        sp = ROOT / src
        if not sp.is_file():
            raise FileNotFoundError(sp)
        # Skip motor_spi.cpp on P1/P2
        if src.endswith("motor_spi.cpp") and (role != 0 or self_replay):
            continue
        if diag_full and role == 0 and src.endswith("motor_test.c"):
            mt = sp.read_text(encoding="utf-8")
            mt = mt.replace("MR_COMMAND_DEADLINE_US/1000U+1U", "45U").replace("MR_ACK_DEADLINE_US/1000U+1U", "45U").replace("now-phase_started>=9U", "now-phase_started>=45U").replace("now-phase_started<9U", "now-phase_started<45U").replace("command_age>=MR_COMMAND_DEADLINE_US", "command_age>=45000U").replace("apply_age>MR_BOUNDARY_LATEST_US", "apply_age>45000U")
            tmp_mt = wd / "motor_test_diag.c"
            put(tmp_mt, mt)
            put(sketch / f"unit{i:02d}{sp.suffix}", preamble + f'#include "{tmp_mt.as_posix()}"\n')
        elif diag_full and role == 0 and src.endswith("three_board_test.c"):
            tbt = sp.read_text(encoding="utf-8")
            assert "config.round_budget_ms = MR_PERIOD_US / 1000U;" in tbt
            tbt = tbt.replace("config.round_budget_ms = MR_PERIOD_US / 1000U;", "config.round_budget_ms = 45U;")
            tmp_tbt = wd / "three_board_test_diag.c"
            put(tmp_tbt, tbt)
            put(sketch / f"unit{i:02d}{sp.suffix}", preamble + f'#include "{tmp_tbt.as_posix()}"\n')
        else:
            put(sketch / f"unit{i:02d}{sp.suffix}", preamble + f'#include "{sp.as_posix()}"\n')

    opt_flags = "-O3 -Wno-unused-function " if fast else "-O2 "
    # Prevent duplicate global symbols? Each unit is a separate TU; avoid macro redef noise.
    flags = opt_flags + " ".join(f'-iquote "{p.as_posix()}"' for p in dict.fromkeys(incs))
    put(sketch / "build_opt.h", flags + "\n")

    cmd = [
        str(CLI), "compile",
        "--config-file", str(Path.home() / ".arduinoIDE/arduino-cli.yaml"),
        "--fqbn", FQBN,
        "--build-path", str(wd / "obj"),
        "--output-dir", str(wd / "out"),
        "--verbose",
        str(sketch),
    ]
    print(f"Building [{mode}] {role_name} (fast={int(fast)}, ch={channel}, pwr={tx_power}, rate={rate_id})...", flush=True)
    log = wd / "build.log"
    with log.open("wb") as f:
        rc = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, cwd=wd).returncode
    if rc != 0:
        print(log.read_text(encoding="utf-8", errors="replace")[-4500:])
        raise RuntimeError(f"Build failed for {mode}-{role_name}, see {log}")
    tail = log.read_text(encoding="utf-8", errors="replace")[-350:]
    print(tail.strip(), flush=True)

    part = wd / "out/Esp32FourBoard.ino.partitions.bin"
    if sha256(part) != PARTITION_SHA256:
        raise RuntimeError(f"Partition table mismatch for {mode}-{role_name}")
    app = wd / "out/Esp32FourBoard.ino.bin"
    if marker.encode() not in app.read_bytes():
        raise RuntimeError(f"Role marker {marker} missing in {app}")

    dest = OUT / mode
    dest.mkdir(parents=True, exist_ok=True)
    out_bin = dest / f"{role_name}.bin"
    shutil.copyfile(app, out_bin)
    shutil.copyfile(part, dest / "partitions.bin")
    return out_bin


def build_m_board(bench: bool):
    cmd = ["py", "-3.11", "-B", "-X", "utf8", str(ROOT / "tools/build_live52.py"), "--cplus"]
    if bench:
        cmd.append("--bench")
    print(f"Building STM32 M board ({'bench' if bench else 'live'}) via build_live52.py...", flush=True)
    subprocess.check_call(cmd, cwd=ROOT)
    tgt = ("Live52Bench" if bench else "Live52RT") + "07RetryReceiptCompactGuardSharedMG1125GPIO10CPlus"
    m_hex = ROOT / "motor/USER/Build" / tgt / "M.hex"
    if not m_hex.is_file():
        raise FileNotFoundError(m_hex)
    dest = OUT / ("bench" if bench else "live")
    dest.mkdir(parents=True, exist_ok=True)
    out_hex = dest / "M.hex"
    shutil.copyfile(m_hex, out_hex)
    return out_hex


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode", choices=["bench", "live", "both", "selfreplay"], default="both")
    ap.add_argument("--roles", nargs="*", choices=["G", "P1", "P2"], default=["G", "P1", "P2"])
    ap.add_argument("--no-fast", action="store_true", help="disable LIVE52_ESP32_FAST / -O3")
    ap.add_argument("--skip-m", action="store_true", help="skip STM32 M.hex build")
    ap.add_argument("--channel", type=int, default=13)
    ap.add_argument("--power", type=int, default=78)
    ap.add_argument("--rate", type=int, default=1)
    ap.add_argument("--diag-full", action="store_true", help="selfreplay-only non-aborting tail measurement")
    args = ap.parse_args()

    ensure_receipt()
    if not (ROOT / "ESP32/BenchPmk.h").is_file():
        raise RuntimeError("Missing ESP32/BenchPmk.h (run tests/wifi_sim/init_bench_pmk.py or restore)")

    if args.mode == "selfreplay":
        out_g = compile_role("G", True, not args.no_fast, args.channel, args.power, args.rate, self_replay=True, diag_full=args.diag_full)
        put(OUT / "selfreplay" / "manifest.json", json.dumps({"mode":"selfreplay","diag_full":args.diag_full,"wire_profile":"0x52584236","esp32_fast":not args.no_fast,"channel":args.channel,"tx_power":args.power,"rate_id":args.rate,"sha256":{"G.bin":sha256(out_g)}}, indent=2)+"\n")
        print("Manifest written:", OUT / "selfreplay" / "manifest.json")
        return
    modes = [True, False] if args.mode == "both" else [args.mode == "bench"]
    for bench in modes:
        mode = "bench" if bench else "live"
        artifacts = {}
        for r in args.roles:
            p = compile_role(r, bench, not args.no_fast, args.channel, args.power, args.rate)
            artifacts[p.name] = sha256(p)
        if not args.skip_m:
            mp = build_m_board(bench)
            artifacts[mp.name] = sha256(mp)
        part = OUT / mode / "partitions.bin"
        if part.is_file():
            artifacts[part.name] = sha256(part)
        manifest = {
            "mode": mode,
            "wire_profile": f"0x{(0x52584236 if bench else 0x52584D36):08X}",
            "esp32_fast": not args.no_fast,
            "channel": args.channel,
            "tx_power": args.power,
            "rate_id": args.rate,
            "source_baseline": "board-p25519 main 34f5c94 (semi-honest Live52 CPlus)",
            "sha256": artifacts,
        }
        put(OUT / mode / "manifest.json", json.dumps(manifest, indent=2) + "\n")
        print(f"Manifest written: {OUT / mode / 'manifest.json'}")


if __name__ == "__main__":
    main()
