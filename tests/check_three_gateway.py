"""Connect actual G and P1/P2 owners over modeled transport boundaries."""
import ctypes as c
from binascii import crc_hqx
import json
import os
from pathlib import Path
import subprocess
import sys

from archive_board_records import compare, parse, decode_dump
from archive_gateway_records import parse_packet
from verify_three_gateway_records import verify_packets

BOARD=Path(__file__).resolve().parents[1]
G=BOARD/"Gateway"
OUT=BOARD/"tests/Build/three_gateway"
CC=Path(os.environ.get("BOARD_HOST_CC","D:/mingw64/bin/gcc.exe"))
ENV=dict(os.environ,PATH=str(CC.parent)+os.pathsep+os.environ.get("PATH",""))

def build(gateway_owner=None):
    OUT.mkdir(parents=True,exist_ok=True)
    subprocess.run([sys.executable,str(BOARD/"tests/check_transport.py")],check=True)
    old=(BOARD/"tests/check_two_board_test.py").read_text()
    import ast
    extra=next(ast.literal_eval(node.value) for node in ast.parse(old).body
               if isinstance(node,ast.Assign) and any(isinstance(t,ast.Name) and t.id=="extra" for t in node.targets))
    mock=(BOARD/"tests/Build/transport/board.h").read_text().replace("#endif",extra+"\n#endif")
    mock=mock.replace("#endif","#define BOARD_SPI_BUFFER_SIZE 576U\n#define BOARD_DMA_BUFFER_SIZE 64U\n#endif")
    (OUT/"board.h").write_text(mock)
    def dll(name,sources,includes,defines=()):
        path=OUT/f"{name}.dll"
        subprocess.run([str(CC),"-std=c99","-O2","-Wall","-Wextra","-Werror","-shared",*defines,
            *[arg for include in includes for arg in ("-I",str(include))],
            *map(str,sources),"-o",str(path)],check=True,env=ENV)
        return c.CDLL(str(path))
    common=BOARD/"Common"
    peer_sources=[common/f"{name}.c" for name in ("field","wire","wire_identity","secure_compute","material_pool",
                                                 "round_runtime","p2_client","test_records")]
    peer_sources += [BOARD/"Platform/peer_service.c",BOARD/"Platform/peer_export.c",
                     G/"PROTOCOL/p1_link.c",G/"PROTOCOL/session_wire.c",BOARD/"tests/peer_service_host.c"]
    peers=[dll(f"p{role}",peer_sources,[OUT,common,BOARD/"Platform",G/"PROTOCOL",
                G/"HARDWARE/USART2_P1"],[f"-DBOARD_ROLE_P1={2-role}"]) for role in (1,2)]
    paths=["APP/gateway.c","APP/session.c","APP/control_round.c","MATERIAL/dealer.c","MATERIAL/field.c",
           "MATERIAL/refill.c","PROTOCOL/wire.c","PROTOCOL/wire_identity.c","PROTOCOL/wire_self_test.c",
           "PROTOCOL/p1_link.c","PROTOCOL/session_wire.c","PROTOCOL/hardware_links.c",
           "TEST/three_board_test.c","DIAGNOSTICS/records.c"]
    gateway_sources=[gateway_owner if p=="APP/gateway.c" and gateway_owner else G/p for p in paths]
    gateway=dll("gateway",gateway_sources+[BOARD/"tests/gateway_bridge_host.c"],
                [G/p for p in ("CONFIG","APP","PROTOCOL","MATERIAL","DIAGNOSTICS","TEST","HARDWARE/BOARD",
                    "HARDWARE/TIME","HARDWARE/USART1_DEBUG","HARDWARE/USART2_P1","HARDWARE/SPI2_P2")])
    configure_abi(gateway,peers)
    return gateway,peers

def configure_abi(gateway,peers):
    for lib in [gateway,*peers]:
        for name in ("host_uart_tx_data",):
            getattr(lib,name).restype=c.c_void_p
        lib.host_uart_deliver.argtypes=[c.c_char_p,c.c_uint]
    for peer in peers:
        peer.host_peer_data.restype=peer.host_spi_tx_data.restype=c.c_void_p
        peer.host_peer_deliver.argtypes=peer.host_spi_deliver.argtypes=[c.c_char_p,c.c_uint]
    gateway.host_spi_tx_data.restype=c.c_void_p
    gateway.host_spi_complete.argtypes=[c.c_char_p,c.c_uint]

def run(gateway,peers,damage=None,slow=False):
    evidence=OUT/"slow-schedule" if slow else OUT
    evidence.mkdir(parents=True,exist_ok=True)
    p1,p2=peers
    gateway.Gateway_Init()
    assert gateway.ThreeBoardTest_Start(0)==-1
    started=False
    for peer in peers:
        peer.host_init()
    corrupted=False
    counts=dict(peer=0,material=0,uart=0,spi2=0,early_input=0)
    gs=(c.c_uint32*10).in_dll(gateway,"g_gateway_records")
    ps=[(c.c_uint*10).in_dll(peer,"g_peer_service") for peer in peers]
    for now in range(40000):
        for pulse in range(8):
            gateway.host_poll(now)
            if not started and gateway.Gateway_State()==3:
                started=gateway.ThreeBoardTest_Start(now)==0
            for index,peer in enumerate(peers):
                if not slow or (pulse==0 if index==0 else pulse%2==0):
                    peer.host_poll(now)
            if all(peer.host_peer_length() for peer in peers):
                length=p1.host_peer_length()
                assert length==p2.host_peer_length(),(now,length,p2.host_peer_length(),tuple(ps[0]),tuple(ps[1]))
                raw=[c.string_at(peer.host_peer_data(),length) for peer in peers]
                if damage in ("duplex_prefix","duplex_suffix") and started and not corrupted:
                    expected=2 if damage=="duplex_prefix" else 3
                    if raw[0][0]==expected:
                        assert raw[1][0]==expected,"Both directions must carry real frames"
                        changed=bytearray(raw[1]); changed[10]^=1
                        raw[1]=bytes(changed); corrupted=True
                if damage=="peer_manifest" and not corrupted:
                    changed=bytearray(raw[0]); changed[10]^=1
                    changed[-2:]=crc_hqx(changed[:-2],0xffff).to_bytes(2,"big")
                    raw[0]=bytes(changed); corrupted=True
                p1.host_peer_deliver(raw[1],length); p2.host_peer_deliver(raw[0],length)
                counts["peer"]+=1
            if (length:=p1.host_uart_tx_length()):
                raw=c.string_at(p1.host_uart_tx_data(),length)
                if damage=="drop_output" and raw[0]==6:
                    corrupted=True
                else:
                    assert gateway.host_uart_rx_length()==length,(now,"G RX unarmed",tuple(ps[0]))
                    gateway.host_uart_deliver(raw,length)
                    p1.host_uart_tx_done()
            if (length:=gateway.host_uart_tx_length()):
                if damage and ps[0][6]:
                    # A peer that failed CRC has stopped reception; the sender's
                    # physical TX still completes, then its result wait expires.
                    gateway.host_uart_tx_done()
                    continue
                assert p1.host_uart_rx_length()==length,(now,"P1 RX unarmed",tuple(ps[0]))
                if c.string_at(gateway.host_uart_tx_data(),1)==b"\x01" and ps[0][0]!=4:
                    counts["early_input"]+=1
                p1.host_uart_deliver(c.string_at(gateway.host_uart_tx_data(),length),length)
                gateway.host_uart_tx_done(); counts["uart"]+=1
            if (length:=gateway.host_spi_length()) and p2.host_spi_ready():
                raw=c.string_at(gateway.host_spi_tx_data(),length)
                if p2.host_spi_transmitting():
                    assert raw==bytes(length) and p2.host_spi_tx_length()==length,(now,"SPI stage")
                    gateway.host_spi_complete(c.string_at(p2.host_spi_tx_data(),length),length)
                    p2.host_spi_tx_done(length)
                else:
                    assert raw[0]!=0,(now,"P2 RX while G reads")
                    if 0x30<=raw[0]<=0x33:
                        counts["material"]+=1
                        if damage=="material" and started and not corrupted:
                            raw=raw[:-1]+bytes([raw[-1]^1]); corrupted=True
                    p2.host_spi_deliver(raw,length)
                    reply=c.string_at(p2.host_spi_tx_data(),min(length,43))
                    gateway.host_spi_complete(reply+bytes(max(0,length-43)),length)
                counts["spi2"]+=1
        if gs[0] in (3,4) and all(p[6] for p in ps):
            break
        if not damage or damage=="peer_manifest":
            assert gs[0]!=4 and all(p[2]==0 for p in ps),(now,list(gs),[list(p) for p in ps])
    else:
        raise AssertionError((list(gs),[list(p) for p in ps],counts))
    if damage and damage!="peer_manifest":
        assert gs[0]==4 and all(p[2] for p in ps)
        for role,peer in enumerate(peers,1):
            packet=bytes(peer.host_export_byte(ord("D") if i==0 else 0) for i in range(2447))
            record=parse(decode_dump(packet),role,
                json.loads((BOARD/"tests/cart_pole_m127_kat.json").read_bytes()),
                (BOARD/"tests/cart_pole_m127_kat.json").read_bytes())
            assert record["status"]!=3 and record["first_error"]!=0,record
            (OUT/f"p{role}-{damage}-fault.packet").write_bytes(packet)
        assert corrupted
        print(f"Three production owners: {damage} closes G/P1/P2 and preserves frozen failure records")
        return
    assert gs[0]==3 and all(p[1:4]==[24,0,121] for p in ps),(list(gs),[list(p) for p in ps])
    assert all((c.c_uint*13).in_dll(peer,"g_peer_service")[12]>0 for peer in peers),"Lookahead cache was never consumed"
    assert counts["peer"]>=121 and counts["material"]>=96
    if slow:
        assert counts["early_input"]>0,"Asymmetric scheduling did not exercise pending input"
    kat_raw=(BOARD/"tests/cart_pole_m127_kat.json").read_bytes()
    kat=json.loads(kat_raw)
    profile=json.loads((G/"TEST/three_session.json").read_text())
    records=[]
    for role,peer in enumerate(peers,1):
        packet=bytes(peer.host_export_byte(ord("D") if i==0 else 0) for i in range(2447))
        repeat=bytes(peer.host_export_byte(ord("D") if i==0 else 0) for i in range(2447))
        assert repeat==packet,"Frozen export changed"
        data=decode_dump(packet)
        record=parse(data,role,kat,kat_raw)
        assert record["run_id"]==profile["manifest_sha256"][:32]
        records.append(record)
        (evidence/f"p{role}-usb.packet").write_bytes(packet)
    rows,passed=compare(*records,kat)
    assert passed and len(rows)==120
    assert gateway.Records_ExportStart()==0
    byte=c.c_uint8()
    packet=bytearray()
    while gateway.Records_ExportNext(c.byref(byte)):
        packet.append(byte.value)
    _,_,summary=parse_packet(packet,profile)
    assert summary["passed"] and summary["compared_outputs"]==24,summary
    (evidence/"g-usb.packet").write_bytes(packet)
    summary,_,_=verify_packets(packet,(evidence/"p1-usb.packet").read_bytes(),
        (evidence/"p2-usb.packet").read_bytes(),profile,kat_raw)
    assert summary["passed"] and summary["gateway_outputs_match_peers"]
    summary["execution_environment"]="Host transport model; timestamps are simulated, not board measurements"
    summary["asymmetric_schedule"]=slow
    (evidence/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    print("Three actual production owners: 24 outputs, 120 fields, 121 SPI1 transactions, 96 fragments, G and both USB exports passed")
    print("Asymmetric modeled counts" if slow else "Modeled transport counts",counts)

if __name__=="__main__":
    gateway,peers=build()
    run(gateway,peers)
    # Reload fresh DLL instances for a new public fault experiment.
    import shutil
    for damage in ("material","peer_manifest","drop_output","duplex_prefix","duplex_suffix"):
        fault_libs=[]
        for name in ("gateway","p1","p2"):
            source=OUT/f"{name}.dll"
            target=OUT/f"{name}-{damage}-fault.dll"
            shutil.copyfile(source,target)
            fault_libs.append(c.CDLL(str(target)))
        configure_abi(fault_libs[0],fault_libs[1:])
        run(fault_libs[0],fault_libs[1:],damage)
    slow_libs=[]
    for name in ("gateway","p1","p2"):
        target=OUT/f"{name}-slow.dll"
        shutil.copyfile(OUT/f"{name}.dll",target)
        slow_libs.append(c.CDLL(str(target)))
    configure_abi(slow_libs[0],slow_libs[1:])
    run(slow_libs[0],slow_libs[1:],slow=True)
