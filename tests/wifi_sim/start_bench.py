"""Pair three USB-connected ESP32-S3 modules and start one isolated bench run."""
import argparse
from contextlib import ExitStack
import re
import secrets
import time

import serial
from serial.tools import list_ports

ROLES = ("G", "P1", "P2")


def open_port(name):
    port = serial.Serial(port=None, baudrate=115200, timeout=.06, write_timeout=1)
    port.port = name
    port.dtr = True
    port.rts = False
    port.open()
    return port


def ask(port, command, pattern, timeout=2):
    port.reset_input_buffer()
    port.write((command+"\n").encode("ascii"))
    end = time.monotonic()+timeout
    lines = ""
    while time.monotonic()<end:
        lines += port.readline().decode("ascii",errors="replace")
        if re.search(pattern,lines):
            return lines
    # Never echo peer commands or the secret keys in errors.
    raise RuntimeError(f"{port.port} did not confirm {command.split()[0]}. Check firmware, USB and reset state.")


def status(port):
    return ask(port,"status",r"rx_queue_drops=\d+\r?\n")


def run(ports, pair, check_only, monitor):
    mac = {}
    for role,port in ports.items():
        reply = status(port)
        if "bridge run=" in reply:
            raise RuntimeError(f"{role} already in bridge mode. Reset all modules and STM32s for a new run.")
        match = re.search(r"role=(\w+) MAC=([0-9a-fA-F:]{17}) channel=6 ESP-NOW=\d+ limit=1470",reply)
        if not match:
            raise RuntimeError(f"{role} needs the ESP32-S3 v2 sketch on channel 6")
        if match[1] not in ("unset",role):
            raise RuntimeError(f"{port.port} reports {match[1]}, expected {role}. Check port assignments.")
        mac[role] = match[2].lower()
        print(role,port.port,mac[role],flush=True)
    if len(set(mac.values()))!=3:
        raise RuntimeError("Expected three distinct station MACs")
    if pair:
        for role,port in ports.items():
            ask(port,"role "+role,"Role "+role+r"\r?\n")
        for a,b in (("G","P1"),("G","P2"),("P1","P2")):
            key = secrets.token_hex(16)
            for local,remote in ((a,b),(b,a)):
                ask(ports[local],f"peer {remote} {mac[remote]} {key}","Stored encrypted peer "+remote+r"\r?\n")
    for a in ROLES:
        for b in ROLES:
            if a!=b:
                print(a,ask(ports[a],f"ping {b} 759",rf"PONG {b} 759 bytes rtt=\d+ us\r?\n").strip(),flush=True)
    if check_only:
        return
    token = f"{secrets.randbelow(0xffffffff)+1:08x}"
    print("Session",token,flush=True)
    # Start G last. Refuse to launch it until both other local SPI links are live.
    for name in ("P1","P2","G"):
        port = ports[name]
        ask(port,"bridge "+token,f"bridge run={token} rate=24M fault=0 ")
        for _ in range(25):
            reply = status(port)
            if f"bridge run={token} rate=24M fault=0 " not in reply:
                raise RuntimeError(name+" bridge fault or reset. "+reply)
            if "spi_online=1 " in reply:
                print(name,reply.strip(),flush=True)
                break
            time.sleep(.1)
        else:
            raise RuntimeError(name+" has no local SPI handshake. Check WifiBench HEX, wiring and g_wifi_fault.")
    print("All three local handshakes passed. Check four-board startup separately.",flush=True)
    end=time.monotonic()+monitor
    while time.monotonic()<end:
        time.sleep(2)
        for name,port in ports.items():
            reply=status(port)
            print(name,reply.strip(),flush=True)
            if f"bridge run={token} rate=24M fault=0 " not in reply or "spi_online=1 " not in reply:
                raise RuntimeError(name+" lost bridge state")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--list",action="store_true")
    for role in ROLES:
        p.add_argument("--"+role.lower())
    p.add_argument("--pair",action="store_true",help="replace all three pairs of stored link keys")
    p.add_argument("--check-only",action="store_true",help="ping only, leave the modules in echo mode")
    p.add_argument("--monitor",type=int,default=0,help="print status every two seconds for N seconds")
    args=p.parse_args()
    if args.list:
        for port in list_ports.comports():
            print(port.device,port.description)
        raise SystemExit()
    names=[args.g,args.p1,args.p2]
    if not all(names) or len(set(s.upper() for s in names))!=3:
        p.error("Supply distinct --g, --p1 and --p2 USB serial ports")
    try:
        with ExitStack() as stack:
            ports={r:stack.enter_context(open_port(n)) for r,n in zip(ROLES,names)}
            time.sleep(1.5)
            run(ports,args.pair,args.check_only,args.monitor)
    except (RuntimeError,serial.SerialException) as error:
        raise SystemExit(str(error))
