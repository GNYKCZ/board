"""Connect actual G and P1/P2 owners over modeled transport boundaries."""
import ctypes as c
import argparse
from binascii import crc_hqx
import json
import os
from pathlib import Path
import subprocess
import sys
from p25519_reference import field_words, bounded_masks, P

from archive_board_records import compare, parse, decode_dump
from archive_gateway_records import parse_packet
from verify_three_gateway_records import verify_packets

BOARD=Path(__file__).resolve().parents[1]
G=BOARD/"Gateway"
OUT=BOARD/"tests/Build/three_gateway"
BOOT_BYTES = 75
CC=Path(os.environ.get("BOARD_HOST_CC","D:/mingw64/bin/gcc.exe"))
ENV=dict(os.environ,PATH=str(CC.parent)+os.pathsep+os.environ.get("PATH",""))

def build(gateway_owner=None, long_run=False):
    OUT.mkdir(parents=True,exist_ok=True)
    subprocess.run([sys.executable,str(BOARD/"tests/check_transport.py")],check=True)
    old=(BOARD/"tests/check_two_board_test.py").read_text()
    import ast
    extra=next(ast.literal_eval(node.value) for node in ast.parse(old).body
               if isinstance(node,ast.Assign) and any(isinstance(t,ast.Name) and t.id=="extra" for t in node.targets))
    mock=(BOARD/"tests/Build/transport/board.h").read_text().replace("#endif",extra+"\n#endif")
    mock=mock.replace("#endif","#define BOARD_SPI_BUFFER_SIZE 1100U\n#define BOARD_DMA_BUFFER_SIZE 80U\n#endif")
    (OUT/"board.h").write_text(mock)
    def dll(name,sources,includes,defines=()):
        path=OUT/f"{name}{'-long' if long_run else ''}.dll"
        subprocess.run([str(CC),"-std=c99","-O2","-Wall","-Wextra","-Werror","-shared",*defines,
            f"-DTHREE_BOARD_LONG_RUN={int(long_run)}",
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

def run(gateway,peers,damage=None,slow=False,long_run=False,ip570=False):
    evidence=OUT/"long-run" if long_run else OUT/"slow-schedule" if slow else OUT
    if damage=="peer_manifest":
        evidence=evidence/"manifest-recovery"
    evidence.mkdir(parents=True,exist_ok=True)
    suffix="_ip570" if ip570 else "_long" if long_run else ""
    kat_name="ip570_p25519_long_kat.json" if ip570 else f"cart_pole_p25519{suffix}_kat.json"
    kat_raw=(BOARD/"tests"/kat_name).read_bytes()
    kat=json.loads(kat_raw)
    profile=json.loads((G/f"TEST/three_session{suffix}.json").read_text())
    n=profile.get("state_dim",4)
    cols=n+2
    uv=(n+1)*cols+cols
    matrix_words=uv-cols
    correction_words=n+1+2*n
    steps=profile["steps"]
    checked_outputs=0
    checked_material=0
    material_parts={}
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
    for now in range(steps*25+40000):
        for pulse in range(8):
            gateway.host_poll(now)
            if not started and gateway.Gateway_State()==3:
                started=gateway.ThreeBoardTest_Start(now)==0
            for index,peer in enumerate(peers):
                if not slow or (pulse==0 if index==0 else pulse%2==0):
                    peer.host_poll(now)
            if not damage and gs[5]>checked_outputs:
                assert gs[5]==checked_outputs+1
                outputs=(c.c_int64*24).from_address(c.addressof(gs)+40)
                expected=int(profile["expected_rounds"][checked_outputs]["output_be_hex"],16)
                q=int(profile["modulus"])
                if expected>q//2: expected-=q
                assert outputs[checked_outputs%24]==expected,(checked_outputs,outputs[checked_outputs%24],expected)
                checked_outputs+=1
            damage_ready=not long_run or ps[0][1]>=32
            if all(peer.host_peer_length() for peer in peers):
                length=p1.host_peer_length()
                assert length==p2.host_peer_length(),(now,length,p2.host_peer_length(),tuple(ps[0]),tuple(ps[1]))
                raw=[c.string_at(peer.host_peer_data(),length) for peer in peers]
                if damage in ("duplex_prefix","duplex_suffix") and started and damage_ready and not corrupted:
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
                if damage=="drop_output" and raw[0]==6 and damage_ready:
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
                        if not damage:
                            material_step=int.from_bytes(raw[9:17],"big")
                            part=raw[0]-0x30
                            chunks=material_parts.setdefault(material_step,[])
                            assert part==len(chunks) and len(raw)==19+8*correction_words
                            chunks.append(raw[17:-2])
                            if part==3:
                                actual=b"".join(chunks)
                                if long_run:
                                    words=[field_words(bytes.fromhex(key),material_step,uv+(correction_words if i==0 else 0))
                                           for i,key in enumerate(profile["dealer_keys"])]
                                    u=[(a+b)%P for a,b in zip(words[0][:matrix_words],words[1][:matrix_words])]
                                    v=[(a+b)%P for a,b in zip(words[0][matrix_words:uv],words[1][matrix_words:uv])]
                                    correction=[(sum(u[cols*r+j]*v[j] for j in range(cols))-words[0][uv+r])%P
                                                for r in range(n+1)]
                                    masks=bounded_masks(bytes.fromhex(profile["mask_key"]),material_step)
                                    correction += [(value-words[0][uv+n+1+2*r+j])%P
                                                   for r,pair in enumerate(masks[:n]) for j,value in enumerate(pair)]
                                    expected_material=b"".join(v.to_bytes(32,"big") for v in correction)
                                else:
                                    expected_material=bytes.fromhex(profile["correction"][material_step-profile["first_step"]])
                                assert actual==expected_material,("material mismatch",material_step)
                                checked_material+=1
                                del material_parts[material_step]
                        if damage=="material" and started and damage_ready and not corrupted:
                            raw=raw[:-1]+bytes([raw[-1]^1]); corrupted=True
                    p2.host_spi_deliver(raw,length)
                    reply=c.string_at(p2.host_spi_tx_data(),min(length,BOOT_BYTES))
                    gateway.host_spi_complete(reply+bytes(max(0,length-BOOT_BYTES)),length)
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
            packet=bytes(peer.host_export_byte(ord("D") if i==0 else 0) for i in range(4431 if long_run else 4367))
            record=parse(decode_dump(packet),role,
                kat,kat_raw)
            assert record["status"]!=3 and record["first_error"]!=0,record
            (evidence/f"p{role}-{damage}-fault.packet").write_bytes(packet)
        assert gateway.Records_ExportStart()==0
        byte=c.c_uint8()
        packet=bytearray()
        while gateway.Records_ExportNext(c.byref(byte)):
            packet.append(byte.value)
        _,_,failed=parse_packet(packet,profile)
        assert not failed["passed"] and failed["first_error"]!=0,failed
        if long_run:
            assert failed["total_records"]>24,failed
        (evidence/f"g-{damage}-fault.packet").write_bytes(packet)
        assert corrupted
        print(f"Three production owners: {damage} closes G/P1/P2 and preserves frozen failure records")
        return
    assert gs[0]==3 and all(p[1:4]==[steps,0,1+5*steps] for p in ps),(list(gs),[list(p) for p in ps])
    assert counts["peer"]>=1+5*steps and counts["material"]>=4*steps
    if not damage:
        assert checked_outputs==steps
        assert checked_material==steps and not material_parts
        assert all((c.c_uint*13).in_dll(peer,"g_peer_service")[12]>0 for peer in peers), "P25519 ahead-prefix cache never used"
    if slow:
        assert counts["early_input"]>0,"Asymmetric scheduling did not exercise pending input"
    records=[]
    for role,peer in enumerate(peers,1):
        packet=bytes(peer.host_export_byte(ord("D") if i==0 else 0) for i in range(4431 if long_run else 4367))
        repeat=bytes(peer.host_export_byte(ord("D") if i==0 else 0) for i in range(4431 if long_run else 4367))
        assert repeat==packet,"Frozen export changed"
        data=decode_dump(packet)
        record=parse(data,role,kat,kat_raw)
        if long_run:
            changed=bytearray(data)
            changed[112:116]=((int.from_bytes(changed[112:116],"big")+1)%24).to_bytes(4,"big")
            header_size=len(changed)-24*176
            changed[header_size-2:header_size]=crc_hqx(changed[:header_size-2],0xffff).to_bytes(2,"big")
            try:
                parse(changed,role,kat,kat_raw)
            except ValueError:
                pass
            else:
                raise AssertionError("Inconsistent ring head accepted")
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
    assert summary["credit_queries"]==steps+1 and summary["fragments"]==4*steps,summary
    (evidence/"g-usb.packet").write_bytes(packet)
    summary,_,_=verify_packets(packet,(evidence/"p1-usb.packet").read_bytes(),
        (evidence/"p2-usb.packet").read_bytes(),profile,kat_raw)
    assert summary["passed"] and summary["gateway_outputs_match_peers"]
    summary["execution_environment"]="Host transport model; timestamps are simulated, not board measurements"
    summary["asymmetric_schedule"]=slow
    summary["host_checked_full_run_outputs"]=checked_outputs
    summary["host_checked_material_groups"]=checked_material
    summary["ahead_prefix_hits"]=[(c.c_uint*13).in_dll(peer,"g_peer_service")[12] for peer in peers]
    (evidence/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(f"Three actual production owners: {steps} outputs, tail {summary['compared_fields']} fields, {1+5*steps} SPI1 transactions, {4*steps} fragments, G and both USB exports passed")
    print("Asymmetric modeled counts" if slow else "Modeled transport counts",counts)

if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--long-run",action="store_true")
    long_run=parser.parse_args().long_run
    gateway,peers=build(long_run=long_run)
    run(gateway,peers,long_run=long_run)
    # Reload fresh DLL instances for a new public fault experiment.
    import shutil
    for damage in ("material","peer_manifest","drop_output","duplex_prefix","duplex_suffix"):
        fault_libs=[]
        for name in ("gateway","p1","p2"):
            source=OUT/f"{name}{'-long' if long_run else ''}.dll"
            target=OUT/f"{name}{'-long' if long_run else ''}-{damage}-fault.dll"
            shutil.copyfile(source,target)
            fault_libs.append(c.CDLL(str(target)))
        configure_abi(fault_libs[0],fault_libs[1:])
        run(fault_libs[0],fault_libs[1:],damage,long_run=long_run)
    if long_run:
        raise SystemExit(0)
    slow_libs=[]
    for name in ("gateway","p1","p2"):
        target=OUT/f"{name}-slow.dll"
        shutil.copyfile(OUT/f"{name}.dll",target)
        slow_libs.append(c.CDLL(str(target)))
    configure_abi(slow_libs[0],slow_libs[1:])
    run(slow_libs[0],slow_libs[1:],slow=True)
