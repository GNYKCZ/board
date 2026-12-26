"""Upgrade paired modules in place or by swapping a single native USB cable."""
import argparse
import re
import subprocess
import time

import flash_and_pair as usb
from start_bench import ROLES, ask, serial


# Factory addresses reported by this bench's original OnePass provisioning run.
FACTORY = {"G": "a4:cb:8f:f4:4e:c8", "P1": "a4:cb:8f:f3:49:74", "P2": "98:c3:77:ba:1f:7c"}
APP = ("0x10000", "ESP32.ino.bin")
TABLE = ("0x8000", "ESP32.ino.partitions.bin")
FAILURES = (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired)


def connected():
    """Use the S3 native USB serial, never a remembered COM number or enumeration order."""
    by_mac = {mac: role for role, mac in FACTORY.items()}
    found = {}
    for info in usb.list_ports.comports():
        if (info.vid, info.pid) != (0x303a, 0x1001):
            continue
        role = by_mac.get((info.serial_number or "").lower())
        if not role:
            continue
        if role in found or info.device in found.values():
            raise ValueError(f"{role} USB 身份或端口重复，已停止。")
        found[role] = info.device
    return found


def locate(role, timeout=15):
    deadline = time.monotonic()+timeout
    while time.monotonic()<deadline:
        name = connected().get(role)
        if name:
            return name
        time.sleep(.25)
    raise RuntimeError(f"未找到 {role} 的原生 USB，检查数据线、供电及设备管理器。")


def paired_station(port, role, require_join=False):
    peers = [r for r in ROLES if r != role]
    reply = ask(port, "status", rf"(?m)^paired={peers[-1]}\r?\n", timeout=4)
    air5 = "air5=1" in reply and "transport_version=4" in reply and "paced=1" in reply
    channel = 5 if air5 else 4 if "paced=1" in reply else 6
    station = re.search(rf"(?m)^role={role} MAC=({usb.MAC}) channel={channel}\b", reply)
    paired = re.findall(r"(?m)^paired=(\w+)\r?$", reply)
    if not station or paired != peers or not re.search(r"(?m)^auto_next_boot=1\r?$", reply):
        raise ValueError(f"{role} 的已存角色、自动启动或两个已配对节点未通过检查。")
    rate = "65M" if air5 else "(?:6M/24M|24M)"
    if require_join and not re.search(r"(?m)^(?:join=2 .*|bridge run=[0-9a-fA-F]{8} rate=" + rate + r") fault=0 ", reply):
        raise ValueError(f"{role} 未确认新版握手协议或本地 SPI 初始化失败。")
    return station[1].lower()


def read_station(role, reboot=False):
    """Wait for USB CDC after reset, but never accept another board's reply."""
    deadline = time.monotonic()+(45 if reboot else 6)
    last = "未识别到原生 USB"
    while time.monotonic()<deadline:
        name = connected().get(role)
        if name:
            try:
                with usb.open_port(name) as port:
                    reply = ask(port, "factory", rf"factory={usb.MAC}\r?\n", timeout=1.5)
                    actual = re.search(rf"factory=({usb.MAC})", reply)[1].lower()
                    if actual != FACTORY[role]:
                        raise ValueError(f"{role} {name} 固件返回的出厂地址与 USB 身份不符。")
                    station = paired_station(port, role, require_join=reboot)
                    return name, station
            except (OSError, RuntimeError) as error:
                last = f"{name} {error}"
        time.sleep(.35)
    raise RuntimeError(f"{role} 无法读取状态，请关闭串口监视器和回放窗口。{last}")


def check_group():
    stations = {}
    for role in ROLES:
        name, station = read_station(role)
        if station.split(":")[-1] != f"{ROLES.index(role)+1:02x}" or (
                stations and station[:-2] != stations["G"][:-2]):
            raise ValueError(f"{role} 配对地址与本套角色不匹配，未开始烧录。")
        stations[role] = station
        print(f"{role} {name} 出厂地址 {FACTORY[role]}，已确认角色、两个对端及自动启动。",flush=True)
    return stations


def program_app(tool, role, find_port):
    """Re-resolve the USB identity on ROM entry and before each flash operation."""
    name = find_port()
    if usb.factory_mac(tool, name) != FACTORY[role]:
        raise ValueError(f"出厂 MAC 与 {role} 不符，停止升级。")

    def rom_port():
        nonlocal name
        current = find_port()
        if current != name:
            if usb.factory_mac(tool, current, "--before", "no-reset") != FACTORY[role]:
                raise ValueError(f"{role} 下载端口已变化，出厂 MAC 不匹配。")
            name = current
        return current

    stay = ("--before", "no-reset", "--no-stub", "--after", "no-reset")
    usb.esptool(tool, rom_port(), *stay, "verify-flash", *TABLE)
    print(f"{role} {name} 身份和分区表已确认，正在更新应用，请保持连接。", flush=True)
    usb.esptool(tool, rom_port(), *stay, "write-flash", *APP)
    usb.esptool(tool, rom_port(), "--before", "no-reset", "--after", "hard-reset", "verify-flash", *APP)


def upgrade_batch(tool, stations):
    for idx, role in enumerate(ROLES,1):
        print(f"[{idx}/3] 正在升级 {role}，其他板保持连接。", flush=True)
        verified = False
        while True:
            try:
                if not verified:
                    program_app(tool, role, lambda: locate(role))
                    verified = True
                name, station = read_station(role, reboot=True)
                if station != stations[role]:
                    raise ValueError(f"{role} 重启后的配对地址与升级前不同。")
                break
            except FAILURES as exc:
                print(f"{role} 未完成，已暂停，后续板未写入。{exc}",flush=True)
                action = "重新读取重启状态" if verified else "重新校验身份并重试升级"
                if input(f"排查后按回车仅对 {role} {action}，输入 Q 退出。").strip():
                    raise RuntimeError(f"已停止，{role} 未通过全部校验。") from exc
        print(f"[{idx}/3] {role} {name} 镜像及重启状态校验通过，无需拔线。",flush=True)


def upgrade(tool, baseline, role, stations):
    factory = FACTORY[role]
    if role not in stations:
        with usb.runtime_port(baseline, factory) as port:
            station = paired_station(port, role)
        if stations and station.rsplit(":", 1)[0] != stations["G"].rsplit(":", 1)[0]:
            raise ValueError(f"{role} 的配对地址与 G 不属于同一组。")
        stations[role] = station

    # A failed write can leave the application unbootable. A retry in this
    # window can use the ROM and the station address captured before the write.
    program_app(tool, role, lambda: usb.wait_insert(baseline, timeout=15))
    with usb.runtime_port(baseline, factory) as port:
        if paired_station(port, role, require_join=True) != stations[role]:
            raise ValueError(f"{role} 重启后的配对地址与升级前不同。")


def main(check_only=False):
    tool = usb.preflight((TABLE,APP))
    if not 0 < (usb.ROOT / APP[1]).stat().st_size <= 0x140000:
        raise ValueError("应用镜像超出 OnePass 的 app0 分区。")
    found = connected()
    if found or check_only:
        print("三板模式。请保持三颗 ESP 原生 USB 连接，关闭其他串口窗口。",flush=True)
        if set(found)!=set(ROLES):
            missing = "、".join(r for r in ROLES if r not in found)
            raise ValueError(f"缺少 {missing}，尚未写入。请接齐三颗后重新打开，或从三颗都未插入开始单线升级。")
        stations = check_group()
        if check_only:
            print("三板只读预检通过，未复位或写入。")
            return
        upgrade_batch(tool,stations)
        print("三颗全部升级成功。无需拔 USB。重新开始回放前确认各板就绪。",flush=True)
        return
    print("单线模式。关闭回放向导，只按提示接一颗 ESP 的原生 USB。升级保留配对。", flush=True)
    baseline = usb.usb_ports()
    stations = {}
    for role in ROLES:
        while True:
            print(f"现在请插入 {role} 的原生 USB，只接这一颗，等待自动识别。", flush=True)
            try:
                usb.wait_insert(baseline)
                upgrade(tool, baseline, role, stations)
            except FAILURES as error:
                print(f"{role} 未完成：{error}\n请拔下本次插入的板，保持窗口打开，按下次提示重试 {role}。", flush=True)
            else:
                print(f"{role} 升级成功，镜像、重启后的角色、配对地址、两个对端及自动启动均已校验。可以拔线。", flush=True)
                break
            while usb.usb_ports() - baseline:
                time.sleep(.2)
        if role != ROLES[-1]:
            while usb.usb_ports() - baseline:
                time.sleep(.2)
    print("三颗全部升级成功。断电接回各自的 STM32 后可依次上电，再运行一键四板回放验证。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check",action="store_true",help="仅校验本地文件和三颗 ESP 的运行身份，不烧录")
    try:
        main(parser.parse_args().check)
    except (KeyboardInterrupt, EOFError):
        raise SystemExit("升级中断，未通过校验的板需要重新检查。")
    except FAILURES as error:
        raise SystemExit(str(error))
