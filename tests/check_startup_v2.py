"""Actual three C owners: staggered power, dropped startup frames and reset recovery.
Transport boundaries are modeled; these tests do not claim physical SPI timing.
"""
import ctypes as c
import json
import shutil
from pathlib import Path
from check_three_gateway import OUT, BOARD, build, configure_abi
from verify_three_gateway_records import verify_packets


def scenario(name, power=(0,0,0), action=None):
    folder=OUT/'startup-v2'/name
    folder.mkdir(parents=True,exist_ok=True)
    def fresh(kind,suffix):
        target=folder/f'{kind}-{suffix}.dll'
        shutil.copyfile(OUT/f'{kind}.dll',target)
        return c.CDLL(str(target))
    gateway=fresh('gateway','initial')
    peers=[fresh(f'p{i}','initial') for i in (1,2)]
    configure_abi(gateway,peers)
    if action=='poll_tick':
        for peer in peers: peer.host_set_poll_tick(1)
    online=[False]*3; origins=list(power); states=[]
    acted=False; started=False; ready_at=None; drops=0; connects=[]; boot_epoch=1
    events=[]
    def capture_states():
        return [(c.c_uint*12).in_dll(p,'g_peer_service') for p in peers]
    states=capture_states()
    for now in range(180000):
        for i in range(3):
            if not online[i] and now>=power[i]:
                online[i]=True
                if i==0:
                    gateway.Gateway_Init(); gateway.GatewayLinks_SetBootEpoch(boot_epoch)
                else: peers[i-1].host_init()
        for pulse in range(3):
            if online[0]: gateway.host_poll(now-origins[0])
            for i,p in enumerate(peers):
                if online[i+1]: p.host_poll(now-origins[i+1])
            if all(online[1:]) and all(p.host_peer_length() for p in peers):
                n=peers[0].host_peer_length()
                if n==peers[1].host_peer_length():
                    packets=[c.string_at(p.host_peer_data(),n) for p in peers]
                    peers[0].host_peer_deliver(packets[1],n); peers[1].host_peer_deliver(packets[0],n)
            if online[0] and (n:=gateway.host_uart_tx_length()):
                data=c.string_at(gateway.host_uart_tx_data(),n)
                omit=action=='drop' and data[0]==0xb0 and drops<3
                if omit: drops+=1
                if online[1] and peers[0].host_uart_rx_length()==n and not omit:
                    peers[0].host_uart_deliver(data,n)
                gateway.host_uart_tx_done()
            if online[1] and (n:=peers[0].host_uart_tx_length()):
                data=c.string_at(peers[0].host_uart_tx_data(),n)
                omit=action=='drop' and data[0]==0xb1 and 3<=drops<6
                if omit: drops+=1
                if online[0] and gateway.host_uart_rx_length()==n and not omit:
                    gateway.host_uart_deliver(data,n)
                peers[0].host_uart_tx_done()
            if online[0] and online[2] and (n:=gateway.host_spi_length()) and peers[1].host_spi_ready():
                p=peers[1]; data=c.string_at(gateway.host_spi_tx_data(),n)
                if data[0]==0xb0 and data[2]==1: connects.append(data)
                if p.host_spi_transmitting():
                    if p.host_spi_tx_length()==n:
                        gateway.host_spi_complete(c.string_at(p.host_spi_tx_data(),n),n); p.host_spi_tx_done(n)
                else:
                    reply=c.string_at(p.host_spi_tx_data(),min(n,75))+bytes(max(0,n-75))
                    if action=='drop' and data[0]==0xb0 and 6<=drops<9:
                        drops+=1; data=bytes(n)
                    p.host_spi_deliver(data,n); gateway.host_spi_complete(reply,n)
            if not acted and all(online):
                if action=='reset_p2_handshake' and states[1][10]==2:
                    peers[1].host_init(); origins[2]=now; acted=True; events.append('P2 reset during peer handshake')
                elif action=='reset_p1_prepare' and states[0][10]==4:
                    peers[0].host_init(); origins[1]=now; acted=True; events.append('P1 reset during preparation')
            if online[0] and gateway.Gateway_State()==3:
                if ready_at is None: ready_at=now
                if not acted and action in ('reset_p2_ready','reset_g_ready','power_g_ready','duplicate_connect') and now-ready_at>1200:
                    if action=='reset_p2_ready': peers[1].host_init(); origins[2]=now
                    elif action in ('reset_g_ready','power_g_ready'):
                        gateway=fresh('gateway','reset'); configure_abi(gateway,peers)
                        origins[0]=now; boot_epoch=0 if action=='power_g_ready' else boot_epoch+1; gateway.Gateway_Init();gateway.GatewayLinks_SetBootEpoch(boot_epoch)
                    else:
                        assert connects and peers[1].host_spi_ready()
                        peers[1].host_spi_deliver(connects[0],75)
                        peers[1].host_poll(now-origins[2])
                        assert states[1][10]==5,tuple(states[1])
                    acted=True; ready_at=None; events.append(action)
                if ready_at is not None and now-ready_at>= (65000 if action=='wait_s' else 2000) and not started:
                    started=gateway.ThreeBoardTest_Start(now-origins[0])==0
            if online[0]:
                gs=(c.c_uint32*10).in_dll(gateway,'g_gateway_records')
                assert gs[0]!=4,(name,now,list(gs),[list(s) for s in states])
        if started and gs[0]==3 and all(s[6] for s in states): break
    else: raise AssertionError((name,'did not finish',gateway.Gateway_State(),[list(s) for s in states]))
    assert all(s[1]==24 and s[2]==0 for s in states)
    if action and action.startswith('reset_'): assert acted
    if action=='drop': assert drops==9
    packets=[]
    for p in peers:
        packets.append(bytes(p.host_export_byte(ord('D') if i==0 else 0) for i in range(4367)))
    assert gateway.Records_ExportStart()==0
    b=c.c_uint8(); raw=bytearray()
    while gateway.Records_ExportNext(c.byref(b)): raw.append(b.value)
    result,_,_=verify_packets(raw,*packets,json.loads((BOARD/'Gateway/TEST/three_session.json').read_text()),
                              (BOARD/'tests/cart_pole_p25519_kat.json').read_bytes())
    assert result['passed'] and result['compared_fields']==120
    result.update(scenario=name,simulated_finish_ms=now,events=events,execution_environment='Host transport model')
    (folder/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(name,'PASS',now,'simulated ms',flush=True)

if __name__=='__main__':
    build()
    for name,power,action in [
        ('staggered_g_p1_p2',(0,40000,70000),None),
        ('peers_before_g',(70000,0,10000),None),
        ('lost_requests_and_ack',(0,0,0),'drop'),
        ('p2_reset_in_handshake',(0,0,0),'reset_p2_handshake'),
        ('p1_reset_in_prepare',(0,0,0),'reset_p1_prepare'),
        ('p2_reset_after_ready',(0,0,0),'reset_p2_ready'),
        ('g_reset_after_ready',(0,0,0),'reset_g_ready'),
        ('g_loses_backup_power',(0,0,0),'power_g_ready'),
        ('late_duplicate_connect',(0,0,0),'duplicate_connect'),
        ('ready_waits_65_seconds',(0,0,0),'wait_s'),
        ('systick_during_poll',(0,0,0),'poll_tick'),
    ]: scenario(name,power,action)
