"""Feed the real first-run pairing script through the Arduino serial parser."""
import binascii
import ctypes as C
import io
import os
import sys
from pathlib import Path

import check_arduino_radio as radio
import start_bench as start


def main():
    out=Path(sys.argv[1]).resolve()
    radio.build(out,shared=True)
    with os.add_dll_directory(str(radio.CPP.resolve().parent)):
        sdk=C.CDLL(str(out/"radio.dll"))
    sdk.bench_command.argtypes=[C.c_uint,C.c_char_p]
    sdk.bench_command.restype=C.c_char_p
    sdk.bench_begin()
    class Port:
        def __init__(self,i):
            self.i=i
            self.port=start.ROLES[i]
            self.buffer=io.BytesIO()
        def reset_input_buffer(self):
            self.buffer=io.BytesIO()
        def write(self,data):
            reply=sdk.bench_command(self.i,data.strip())
            self.buffer=io.BytesIO(reply)
            if data.startswith(b"bridge "):
                tx=C.create_string_buffer(64)
                def cell(kind):
                    s=bytes((0xb7,self.i,kind,1))+bytes(58)
                    return s+binascii.crc_hqx(s,0xffff).to_bytes(2,"little")
                sdk.bench_spi(self.i,tx,cell(4))
                sdk.bench_spi(self.i,tx,cell(0))
        def readline(self):
            return self.buffer.readline()
    start.run({r:Port(i) for i,r in enumerate(start.ROLES)},True,False,0)
    print("PASS: role configuration, three symmetric keys, six radio pings and three local handshakes")


if __name__=="__main__":
    main()
