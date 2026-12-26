"""Build 4-board ESP32-S3 wireless Live52 firmware using native ESP-IDF v5.5
with full Wi-Fi IRAM optimization, 32 KB ICache, 64 KB DCache, -O2, no SW_COEX, and no PSRAM.
Preserves exact partition layout (app0 @ 0x10000, NVS @ 0x9000) so flash.py works seamlessly."""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import build as bld  # reuse source lists, Keil parser, receipt check, M build, sha256

IDF_PATH = Path(r"E:\esp\esp-idf")
IDF_TOOLS_PATH = Path(r"E:\esp\tools")
IDF_PROJ = bld.WORK / "idf_proj"

PARTITIONS_CSV = """# Name,   Type, SubType, Offset,  Size, Flags
nvs,      data, nvs,     0x9000,  0x5000,
otadata,  data, ota,     0xe000,  0x2000,
app0,     app,  ota_0,   0x10000, 0x140000,
app1,     app,  ota_1,   0x150000,0x140000,
spiffs,   data, spiffs,  0x290000,0x160000,
coredump, data, coredump,0x3F0000,0x10000,
"""

SDKCONFIG_DEFAULTS = """CONFIG_IDF_TARGET="esp32s3"
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
CONFIG_COMPILER_OPTIMIZATION_PERF=y
CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB=y
CONFIG_ESP32S3_INSTRUCTION_CACHE_LINE_32B=y
CONFIG_ESP32S3_DATA_CACHE_64KB=y
CONFIG_ESP32S3_DATA_CACHE_LINE_64B=y
CONFIG_ESP_WIFI_IRAM_OPT=y
CONFIG_ESP_WIFI_RX_IRAM_OPT=y
CONFIG_ESP_WIFI_EXTRA_IRAM_OPT=y
CONFIG_ESP_PHY_IRAM_OPT=y
CONFIG_ESP_TIMER_IN_IRAM=y
CONFIG_FREERTOS_PLACE_FUNCTIONS_INTO_FLASH=n
CONFIG_ESP_COEX_SW_COEXIST_ENABLE=n
CONFIG_ESP_WIFI_SOFTAP_SUPPORT=n
CONFIG_ESP_WIFI_AMPDU_TX_ENABLED=n
CONFIG_ESP_WIFI_AMPDU_RX_ENABLED=n
CONFIG_ESP_WIFI_TASK_PINNED_TO_CORE_0=y
CONFIG_ESP_WIFI_STATIC_RX_BUFFER_NUM=10
CONFIG_ESP_WIFI_DYNAMIC_RX_BUFFER_NUM=16
CONFIG_ESP_WIFI_STATIC_TX_BUFFER=y
CONFIG_ESP_WIFI_STATIC_TX_BUFFER_NUM=16
CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE=n
CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1=n
CONFIG_SPIRAM=n
CONFIG_FREERTOS_HZ=1000
CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y
CONFIG_ESP_CONSOLE_SECONDARY_NONE=y
CONFIG_LOG_DEFAULT_LEVEL_WARN=y
CONFIG_ESPTOOLPY_FLASHMODE_DIO=y
CONFIG_ESPTOOLPY_FLASHFREQ_80M=y
CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y
CONFIG_PARTITION_TABLE_CUSTOM=y
CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"
"""

ROOT_CMAKELISTS = """cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32_fourboard)
"""


def run_idf(args_str: str, cwd: Path, log_path: Path):
    env = os.environ.copy()
    env["IDF_PATH"] = str(IDF_PATH)
    env["IDF_TOOLS_PATH"] = str(IDF_TOOLS_PATH)
    cmd = f'cmd /c ""{IDF_PATH}\\export.bat" >NUL 2>&1 && {args_str}"'
    with log_path.open("wb") as f:
        rc = subprocess.run(cmd, shell=True, stdout=f, stderr=subprocess.STDOUT, cwd=cwd, env=env).returncode
    if rc != 0:
        txt = log_path.read_text(encoding="utf-8", errors="replace")
        print(txt[-5000:])
        raise RuntimeError(f"IDF command failed ({args_str}), see {log_path}")


def build_m_wireless(bench: bool, dest: Path, apply_ms: int = 13) -> Path:
    import tempfile, xml.etree.ElementTree as ET
    uv = Path("D:/Keil_v5/UV4/UV4.exe")
    proj = bld.ROOT / "motor/USER/M.uvprojx"
    folder = proj.parent
    target = ("Live52WBench20" if bench else "Live52WLive20") + str(apply_ms)
    out = folder / "Build" / target
    out.mkdir(parents=True, exist_ok=True)
    base_def = b"LIVE52_BENCH=0,LIVE52_FAST_LINKS=7,LIVE52_RETRY=1,"
    xml = proj.read_bytes().replace(b"Live52RT07Retry", target.encode())
    if xml.count(b"<Define>" + base_def) != 1:
        raise RuntimeError("M.uvprojx unexpected baseline defines")
    defines = (
        f"LIVE52_BENCH={int(bench)},LIVE52_FAST_LINKS=7,LIVE52_RETRY=1,"
        "LIVE52_RECEIPT=1,LIVE52_COMPACT=1,LIVE52_GUARD=1,LIVE52_SHARED_RETRY=1,"
        f"LIVE52_MG1125=1,LIVE52_MG_GPIO10=1,FC_WIRELESS_20_13=1,FC_WIRELESS_APPLY_MS={apply_ms},"
    )
    xml = xml.replace(base_def, defines.encode(), 1)
    controls = ET.fromstring(xml).findall(".//Cads/VariousControls/Define")
    if len(controls) != 1 or not (controls[0].text or "").startswith(defines):
        raise RuntimeError("Failed to verify M wireless 20/13 defines")
    with tempfile.NamedTemporaryFile(dir=folder, suffix=".uvprojx", delete=False) as fp:
        temp = Path(fp.name)
        fp.write(xml)
    log = out / "build.log"
    print(f"Building STM32 M ({target}, FC_WIRELESS_20_13=1) via Keil UV4...", flush=True)
    try:
        log.unlink(missing_ok=True)
        proc = subprocess.run([str(uv), "-r", temp.name, "-t", target, "-o", str(log.relative_to(folder))],
                              cwd=folder, creationflags=subprocess.CREATE_NO_WINDOW, timeout=150)
        report = log.read_text(errors="replace") if log.exists() else ""
        print("  M:", "\n  ".join(report.splitlines()[-4:]), flush=True)
        if proc.returncode or "0 Error(s), 0 Warning(s)" not in report or not (out / "M.hex").exists():
            print(report[-3000:])
            raise RuntimeError(f"M wireless build failed ({proc.returncode}), see {log}")
    finally:
        temp.unlink(missing_ok=True)
        temp.with_suffix(".uvoptx").unlink(missing_ok=True)
    dest.mkdir(parents=True, exist_ok=True)
    out_hex = dest / "M.hex"
    shutil.copyfile(out / "M.hex", out_hex)
    print(f"  Built {out_hex} ({out_hex.stat().st_size} B)", flush=True)
    return out_hex


def compile_role_idf(role_name: str, bench: bool, fast: bool, channel: int, tx_power: int,
                     rate_id: int, self_replay: bool = False, diag_full: bool = False,
                     wireless_20_13: bool = False, apply_ms: int = 13, out_mode: str = "") -> Path:
    if diag_full and not self_replay:
        raise RuntimeError("--diag-full is strictly forbidden outside --mode selfreplay")
    role = {"G": 0, "P1": 1, "P2": 2}[role_name]
    if out_mode:
        mode = out_mode
    elif self_replay:
        mode = "selfreplay"
    elif wireless_20_13:
        mode = "wbench" if bench else "wlive"
    else:
        mode = "bench" if bench else "live"
    proj_defs, proj_incs = bld.project_info(role)
    if wireless_20_13:
        if bench:
            profile = {10: 0x52585730, 11: 0x52585731, 12: 0x52585732, 13: 0x52585736}[apply_ms]
        else:
            profile = {11: 0x5258574A, 12: 0x5258574B, 13: 0x5258574C}[apply_ms]
    else:
        profile = 0x52584236 if bench else 0x52584D36
    marker = ("FC4B-" if bench else "FC4L-") + role_name

    defs = list(proj_defs) + [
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
        f"FC_WIRELESS_20_13={int(wireless_20_13)}",
        f"FC_WIRELESS_APPLY_MS={apply_ms}",
    ]
    if role == 1:
        defs.append("BOARD_ROLE_P1=1")
    elif role == 2:
        defs.append("BOARD_ROLE_P2=1")

    incs = [HERE, bld.ROOT / "ESP32"]
    if role:
        incs += [bld.ROOT / "Common", bld.ROOT / "Platform"]
    incs += proj_incs
    uniq_incs = [p.as_posix() for p in dict.fromkeys(incs)]

    main_dir = IDF_PROJ / "main"
    main_dir.mkdir(parents=True, exist_ok=True)
    bld.put(IDF_PROJ / "CMakeLists.txt", ROOT_CMAKELISTS)
    bld.put(IDF_PROJ / "partitions.csv", PARTITIONS_CSV)
    sdk_def_path = IDF_PROJ / "sdkconfig.defaults"
    old_def = sdk_def_path.read_text(encoding="utf-8") if sdk_def_path.is_file() else None
    bld.put(sdk_def_path, SDKCONFIG_DEFAULTS)
    if old_def != SDKCONFIG_DEFAULTS and (IDF_PROJ / "sdkconfig").is_file():
        (IDF_PROJ / "sdkconfig").unlink()

    sources = (
        bld.SHIM_SRCS
        + (["Esp32FourBoard/sim_m.cpp"] if (role == 0 and self_replay) else [])
        + (bld.GATEWAY_SRCS if role == 0 else bld.PEER_SRCS)
    )
    preamble = "".join(
        f"#define {d.split('=', 1)[0]} {d.split('=', 1)[1] if '=' in d else '1'}\n"
        for d in defs
    )

    # Generate unit files cleanly (only rewrite changed files so ninja stays fast)
    kept = set()
    unit_list = []
    diag_wd = bld.WORK / f"idf-diag-{mode}-{role_name}"
    diag_wd.mkdir(parents=True, exist_ok=True)
    for i, src in enumerate(sources):
        sp = bld.ROOT / src
        if not sp.is_file():
            raise FileNotFoundError(sp)
        if src.endswith("motor_spi.cpp") and (role != 0 or self_replay):
            continue
        uname = f"unit{i:02d}{sp.suffix}"
        kept.add(uname)
        unit_list.append(uname)
        if diag_full and role == 0 and src.endswith("motor_test.c"):
            mt = sp.read_text(encoding="utf-8")
            mt = (
                mt.replace("MR_COMMAND_DEADLINE_US/1000U+1U", "45U")
                .replace("MR_ACK_DEADLINE_US/1000U+1U", "45U")
                .replace("now-phase_started>=9U", "now-phase_started>=45U")
                .replace("now-phase_started<9U", "now-phase_started<45U")
                .replace("command_age>=MR_COMMAND_DEADLINE_US", "command_age>=45000U")
                .replace("apply_age>MR_BOUNDARY_LATEST_US", "apply_age>45000U")
            )
            tmp_mt = diag_wd / "motor_test_diag.c"
            bld.put(tmp_mt, mt)
            bld.put(main_dir / uname, preamble + f'#include "{tmp_mt.as_posix()}"\n')
        elif diag_full and role == 0 and src.endswith("three_board_test.c"):
            tbt = sp.read_text(encoding="utf-8")
            assert "config.round_budget_ms = MR_PERIOD_US / 1000U;" in tbt
            tbt = tbt.replace("config.round_budget_ms = MR_PERIOD_US / 1000U;", "config.round_budget_ms = 45U;")
            tmp_tbt = diag_wd / "three_board_test_diag.c"
            bld.put(tmp_tbt, tbt)
            bld.put(main_dir / uname, preamble + f'#include "{tmp_tbt.as_posix()}"\n')
        else:
            bld.put(main_dir / uname, preamble + f'#include "{sp.as_posix()}"\n')

    for old in main_dir.glob("unit*"):
        if old.name not in kept:
            old.unlink()

    opt = "-O3" if fast else "-O2"
    srcs_str = " ".join(f'"{u}"' for u in unit_list)
    iquote_str = " ".join(f'"-iquote{p}"' for p in uniq_incs)
    main_cmake = (
        f'idf_component_register(\n'
        f'    SRCS {srcs_str}\n'
        f'    INCLUDE_DIRS "."\n'
        f'    PRIV_REQUIRES esp_wifi esp_netif esp_event nvs_flash esp_timer esp_driver_spi esp_driver_gpio esp_driver_usb_serial_jtag esp_hw_support driver\n'
        f')\n'
        f'target_compile_options(${{COMPONENT_LIB}} PRIVATE {opt} -Wno-unused-function -Wno-format-truncation -Wno-missing-field-initializers -Wno-format -Wno-misleading-indentation -Wno-error=format -Wno-error=misleading-indentation {iquote_str})\n'
    )
    bld.put(main_dir / "CMakeLists.txt", main_cmake)

    print(f"Building [IDF {mode}] {role_name} (fast={int(fast)}, ch={channel}, pwr={tx_power}, rate={rate_id})...", flush=True)
    log_path = bld.WORK / f"idf-{mode}-{role_name}.log"
    if not (IDF_PROJ / "build" / "build.ninja").is_file():
        run_idf("idf.py set-target esp32s3 && idf.py build", IDF_PROJ, log_path)
    else:
        run_idf("idf.py build", IDF_PROJ, log_path)

    # Verify critical sdkconfig IRAM/cache options actually took effect
    sdk_h = IDF_PROJ / "build" / "config" / "sdkconfig.h"
    stxt = sdk_h.read_text(encoding="utf-8")
    checks = [
        ("CONFIG_ESP_WIFI_IRAM_OPT", True),
        ("CONFIG_ESP_WIFI_RX_IRAM_OPT", True),
        ("CONFIG_ESP32S3_INSTRUCTION_CACHE_32KB", True),
        ("CONFIG_ESP32S3_DATA_CACHE_64KB", True),
        ("CONFIG_COMPILER_OPTIMIZATION_PERF", True),
        ("CONFIG_SPIRAM", False),
        ("CONFIG_ESP_COEX_SW_COEXIST_ENABLE", False),
        ("CONFIG_ESP_WIFI_STATIC_TX_BUFFER", True),
        ("CONFIG_ESP_WIFI_STA_DISCONNECTED_PM_ENABLE", False),
    ]
    summary = []
    for k, want in checks:
        got = bool(re.search(rf"^#define\s+{k}\s+1\b", stxt, re.M))
        summary.append(f"{k.replace('CONFIG_', '')}={int(got)}")
        if got != want:
            raise RuntimeError(f"sdkconfig check failed: {k} expected {want}, got {got}")
    print("  SDK verified:", " ".join(summary), flush=True)

    app = IDF_PROJ / "build" / "esp32_fourboard.bin"
    boot = IDF_PROJ / "build" / "bootloader" / "bootloader.bin"
    part = IDF_PROJ / "build" / "partition_table" / "partition-table.bin"
    if bld.sha256(part) != bld.PARTITION_SHA256:
        raise RuntimeError(f"Partition table SHA mismatch: {bld.sha256(part)} != {bld.PARTITION_SHA256}")
    if marker.encode() not in app.read_bytes():
        raise RuntimeError(f"Role marker {marker} missing in {app}")

    dest = bld.OUT / mode
    dest.mkdir(parents=True, exist_ok=True)
    out_bin = dest / f"{role_name}.bin"
    shutil.copyfile(app, out_bin)
    shutil.copyfile(boot, dest / "bootloader.bin")
    shutil.copyfile(part, dest / "partitions.bin")
    print(f"  Built {out_bin.name} ({out_bin.stat().st_size} B, boot={boot.stat().st_size} B)", flush=True)
    return out_bin


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--mode", choices=["bench", "live", "both", "selfreplay", "wbench", "wbench10", "wbench11", "wbench12", "wlive", "wlive11", "wlive12"], default="both")
    ap.add_argument("--roles", nargs="*", choices=["G", "P1", "P2"], default=["G", "P1", "P2"])
    ap.add_argument("--no-fast", action="store_true")
    ap.add_argument("--skip-m", action="store_true")
    ap.add_argument("--channel", type=int, default=13)
    ap.add_argument("--power", type=int, default=78)
    ap.add_argument("--rate", type=int, default=1)
    ap.add_argument("--diag-full", action="store_true")
    args = ap.parse_args()

    if not (bld.ROOT / "ESP32/BenchPmk.h").is_file():
        raise RuntimeError("Missing ESP32/BenchPmk.h")
    bld.ensure_receipt()

    if args.mode == "selfreplay":
        out_g = compile_role_idf("G", True, not args.no_fast, args.channel, args.power, args.rate,
                                 self_replay=True, diag_full=args.diag_full)
        manifest = {
            "mode": "selfreplay",
            "builder": "esp-idf-v5.5.5",
            "diag_full": bool(args.diag_full),
            "fast": not args.no_fast,
            "channel": args.channel,
            "tx_power": args.power,
            "rate_id": args.rate,
            "sha256": {
                out_g.name: bld.sha256(out_g),
                "bootloader.bin": bld.sha256(out_g.parent / "bootloader.bin"),
                "partitions.bin": bld.sha256(out_g.parent / "partitions.bin"),
            },
        }
        (out_g.parent / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        print(f"Manifest written: {out_g.parent / 'manifest.json'}")
        return

    modes = ["bench", "live"] if args.mode == "both" else [args.mode]
    for mode in modes:
        wireless_20_13 = mode.startswith("w")
        bench = mode.startswith("bench") or mode.startswith("wbench")
        apply_ms = {"wbench10": 10, "wbench11": 11, "wbench12": 12, "wlive11": 11, "wlive12": 12}.get(mode, 13)
        dest = bld.OUT / mode
        manifest_path = dest / "manifest.json"
        sha = json.loads(manifest_path.read_text(encoding="utf-8")).get("sha256", {}) if manifest_path.is_file() else {}
        for r in args.roles:
            b = compile_role_idf(r, bench, not args.no_fast, args.channel, args.power, args.rate,
                                 wireless_20_13=wireless_20_13, apply_ms=apply_ms, out_mode=mode)
            sha[b.name] = bld.sha256(b)
        sha["bootloader.bin"] = bld.sha256(dest / "bootloader.bin")
        sha["partitions.bin"] = bld.sha256(dest / "partitions.bin")
        if not args.skip_m:
            mhex = build_m_wireless(bench, dest, apply_ms=apply_ms) if wireless_20_13 else bld.build_m_board(bench)
            sha[mhex.name] = bld.sha256(mhex)
        prof = ({10: 0x52585730, 11: 0x52585731, 12: 0x52585732, 13: 0x52585736}[apply_ms] if bench else {11: 0x5258574A, 12: 0x5258574B, 13: 0x5258574C}[apply_ms]) if wireless_20_13 else (0x52584236 if bench else 0x52584D36)
        manifest = {
            "mode": mode,
            "wire_profile": f"0x{prof:08X}",
            "apply_ms": apply_ms if wireless_20_13 else 10,
            "builder": "esp-idf-v5.5.5",
            "fast": not args.no_fast,
            "channel": args.channel,
            "tx_power": args.power,
            "rate_id": args.rate,
            "sha256": sha,
        }
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
        print(f"Manifest written: {manifest_path}")


if __name__ == "__main__":
    main()
