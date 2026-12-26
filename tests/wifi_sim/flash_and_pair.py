"""Flash and provision G, P1 and P2 on successive insertions of one USB cable."""
import hashlib
from pathlib import Path
import re
import secrets
import shutil
import subprocess
import time

from serial.tools import list_ports
from start_bench import ROLES, ask, open_port, serial

ROOT = Path(__file__).resolve().parent
IMAGES = (("0x0", "ESP32.ino.bootloader.bin"), ("0x8000", "ESP32.ino.partitions.bin"),
          ("0xe000", "boot_app0.bin"), ("0x10000", "ESP32.ino.bin"))
MAC = r"(?:[0-9a-fA-F]{2}:){5}[0-9a-fA-F]{2}"


def usb_ports():
    return {p.device for p in list_ports.comports() if p.vid is not None}


def added_port(baseline):
    added = usb_ports() - baseline
    if len(added) > 1:
        raise ValueError("发现多个新 USB 串口。请只保留当前要烧录的 ESP。")
    return next(iter(added), None)


def wait_insert(baseline, timeout=None):
    start = time.monotonic()
    while timeout is None or time.monotonic()-start < timeout:
        port = added_port(baseline)
        if port:
            time.sleep(.4)
            if added_port(baseline) == port:
                return port
        time.sleep(.2)
    raise RuntimeError("等待 ESP 的 USB 串口超时。")


def preflight(required=IMAGES):
    tool = Path("E:/Arduino/BoardPackages/esp32/tools/esptool_py/5.3.1-cn/esptool.exe")
    if not tool.is_file():
        tool = shutil.which("esptool") or shutil.which("esptool.exe")
    if not tool:
        raise RuntimeError("未找到 esptool 5。请检查 Arduino ESP32 工具安装。")
    manifest = {}
    for line in (ROOT/"SHA256SUMS.txt").read_text(encoding="utf8").splitlines():
        digest, name = line.split(maxsplit=1)
        manifest[name] = digest.lower()
    for _, name in required:
        if not (ROOT/name).is_file() or hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != manifest.get(name):
            raise RuntimeError("固件哈希不符，请重新解压上板包：" + name)
    return str(tool)


def esptool(tool, port, *args):
    result = subprocess.run([tool, "--chip", "esp32s3", "--port", port, *args],
                            cwd=ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            timeout=180)
    output = re.sub(r"\x1b\[[0-9;]*[a-zA-Z]", "", result.stdout.decode("utf8", "replace"))
    if result.returncode:
        raise RuntimeError(output[-1200:])
    return output


def runtime_port(baseline, factory):
    end = time.monotonic()+45
    while time.monotonic() < end:
        name = added_port(baseline)
        if name:
            try:
                port = open_port(name)
            except serial.SerialException:
                time.sleep(.3)
                continue
            try:
                reply = ask(port, "factory", rf"factory=({MAC})\r?\n", timeout=2)
            except (serial.SerialException, RuntimeError):
                port.close()
            else:
                if re.search(rf"factory=({MAC})", reply)[1].lower() == factory:
                    return port
                port.close()
                raise ValueError("USB 设备身份已变化，请重新连接当前模块。")
        time.sleep(.3)
    raise RuntimeError("烧录后的固件未通过 USB CDC 响应，请检查原生 USB 口。")


def factory_mac(tool, port_name, *reset_args):
    info = esptool(tool, port_name, *reset_args, "--no-stub", "--after", "no-reset", "read-mac")
    match = re.search(rf"(?im)^\s*(?:Base\s+)?MAC:\s*({MAC})", info)
    if not match:
        raise RuntimeError("未读出 ESP32-S3 的出厂 MAC。")
    return match[1].lower()


def program(tool, baseline, port_name, role, prefix, keys, finished):
    factory = factory_mac(tool, port_name)
    if factory in finished:
        raise RuntimeError("这颗板已经配置为 " + finished[factory] + "，请换到 " + role)
    rom_port = wait_insert(baseline, timeout=12)
    if rom_port != port_name and factory_mac(tool, rom_port, "--before", "no-reset") != factory:
        raise ValueError("下载端口的出厂 MAC 不匹配，请重新连接当前模块。")
    print(f"{rom_port} 已识别 ESP32-S3 {factory}，正在烧录 {role}，请保持连接。", flush=True)
    esptool(tool, rom_port, "--before", "no-reset", "write-flash",
            "--flash-mode", "dio", "--flash-freq", "80m", "--flash-size", "16MB",
            *(part for image in IMAGES for part in image))
    params = " ".join([role, prefix, *(keys[tuple(sorted((role, other)))]
                                        for other in ROLES if other != role)])
    with runtime_port(baseline, factory) as port:
        ask(port, "benchset "+params, f"Saved bench {role}\r?\n", timeout=4)
        port.write(b"benchboot\n")
        try:
            port.flush()
        except serial.SerialException:
            pass  # Native USB can disconnect as soon as the restart command is read.
    time.sleep(1.5)
    with runtime_port(baseline, factory) as port:
        ask(port, "benchverify "+params, f"Verified bench {role}\r?\n", timeout=4)
    return factory


def main():
    tool = preflight()
    prefix = bytearray(secrets.token_bytes(5))
    prefix[0] = (prefix[0] & 0xfc) | 2
    keys = {(a,b): secrets.token_hex(16) for a in ROLES for b in ROLES if a<b}
    baseline = usb_ports()
    finished = {}
    print("USB 向导已就绪。请从三个 ESP 都未接电脑的状态开始。", flush=True)
    for role in ROLES:
        while True:
            print(f"现在请插入 {role}，只接这一颗，等待自动识别。", flush=True)
            try:
                name = wait_insert(baseline)
                factory = program(tool, baseline, name, role, prefix.hex(), keys, finished)
            except (RuntimeError, ValueError, serial.SerialException, subprocess.TimeoutExpired) as error:
                print(f"{role} 未完成：{error}\n请拔下本次接入的设备，等下次插入提示后重试。", flush=True)
            else:
                finished[factory] = role
                print(f"{role} 烧录成功，重启后角色、地址、两个对端密钥及自动启动已校验。可以拔线。", flush=True)
            if role in finished.values() and role == ROLES[-1]:
                break
            while usb_ports()-baseline:
                time.sleep(.2)
            if role in finished.values():
                break
    print("三颗全部完成。整套上电后自动建立会话，电脑只接四个 STM32 采集口。")


if __name__=="__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError) as error:
        raise SystemExit(str(error))
