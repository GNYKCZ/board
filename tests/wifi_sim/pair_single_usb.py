"""Provision one bench with one USB data cable; keep link keys in process memory."""
import re
import secrets
import time

from start_bench import ROLES, ask, open_port, serial, status


def connect(role, action):
    name=input(f"{action}：请只连接 ESP-{role}，输入它当前的 COM 号：").strip()
    port=open_port(name)
    time.sleep(1.5)
    return port


def identity(port, role):
    reply=status(port)
    match=re.search(r"role=(\w+) MAC=([0-9a-fA-F:]{17}) channel=6 ESP-NOW=\d+ limit=1470",reply)
    if not match or "auto_next_boot=" not in reply:
        raise RuntimeError("请先烧录本包的 ESP32-S3 自动会话固件。")
    if match[1] not in ("unset",role):
        raise RuntimeError(f"模块已有角色 {match[1]}，与 {role} 不符，请核对标签。")
    return match[2].lower()


def provision():
    macs={}
    for role in ROLES:
        with connect(role,"登记 MAC") as port:
            mac=identity(port,role)
            if mac in macs.values():
                raise RuntimeError("重复的 MAC，请检查模块标签。")
            macs[role]=mac
            ask(port,"auto off",r"auto_next_boot=0\r?\n")
            print(role,mac)
    keys={(a,b): secrets.token_hex(16) for a in ROLES for b in ROLES if a<b}
    for role in ROLES:
        with connect(role,"请先复位该 ESP，再写入配对") as port:
            if identity(port,role)!=macs[role]:
                raise RuntimeError("模块 MAC 与登记结果不同。")
            ask(port,"role "+role,"Role "+role+r"\r?\n")
            for dest in ROLES:
                if dest==role:
                    continue
                key=keys[tuple(sorted((role,dest)))]
                ask(port,f"peer {dest} {macs[dest]} {key}","Stored encrypted peer "+dest+r"\r?\n")
            ask(port,"auto on",r"auto_next_boot=1\r?\n")
            print(f"{role} 配对已写入，下次上电自动启动。")
    print("三颗配置完毕。整套断电，拔下 ESP 的 USB，再按台架步骤启动。")


if __name__=="__main__":
    try:
        provision()
    except (RuntimeError,serial.SerialException,EOFError) as error:
        raise SystemExit(str(error))
