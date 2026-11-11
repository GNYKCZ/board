# Last modified: 2026-11-08 12:21:33 UTC+8.
"""Run actual G/P1/P2 owners with an M frame actor. Writes only under Gateway."""
import ast
import ctypes as c
import importlib.util
import json
import os
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import zlib

G = Path(__file__).resolve().parents[2]
BOARD = G.parent
DRIVE = os.environ.get("BOARD_MOTOR_IP570_DRIVE") == "1"
STATE3 = DRIVE and os.environ.get("BOARD_MOTOR_IP570_STATE3") == "1"
QX20000 = STATE3 and os.environ.get("BOARD_MOTOR_QX20000") == "1"
QX24000_R32 = STATE3 and os.environ.get("BOARD_MOTOR_QX24000_R32") == "1"
QX38000 = STATE3 and os.environ.get("BOARD_MOTOR_QX38000") == "1"
QOMEGA400_S4 = STATE3 and os.environ.get("BOARD_MOTOR_QOMEGA400_S4") == "1"
VENDOR_MATCH = int(os.environ.get("BOARD_MOTOR_VENDOR_MATCH", "0")) if STATE3 else 0
REQUEST_ONLY = VENDOR_MATCH >= 3
OBSERVER_24 = VENDOR_MATCH == 4
R4 = VENDOR_MATCH == 5
M_NETDRIVE = {6: True, 7: 22500, 8: 26480}.get(VENDOR_MATCH, False)
S4 = STATE3 and os.environ.get("BOARD_MOTOR_S4") == "1"
S0 = STATE3 and os.environ.get("BOARD_MOTOR_S0") == "1"
VENDOR_AUG = STATE3 and os.environ.get("BOARD_MOTOR_VENDOR_AUG") == "1"
BDF2 = STATE3 and os.environ.get("BOARD_MOTOR_BDF2") == "1"
LOW_SPEED = STATE3 and os.environ.get("BOARD_MOTOR_LOW_SPEED") == "1"
POSITION_INTEGRAL = STATE3 and os.environ.get("BOARD_MOTOR_POSITION_INTEGRAL") == "1"
DEADZONE = STATE3 and os.environ.get("BOARD_MOTOR_DEADZONE_TRIM") == "1"
SHADOW = DRIVE or os.environ.get("BOARD_MOTOR_IP570_SHADOW") == "1"
LIMIT_TEST = SHADOW and not DRIVE and os.environ.get("BOARD_MOTOR_SHADOW_LIMIT_TEST") == "1"
IP570 = SHADOW or os.environ.get("BOARD_MOTOR_IP570") == "1"
LONG_RUN = IP570 or os.environ.get("BOARD_MOTOR_LONG_RUN") == "1"
STEPS = 4096 if LONG_RUN else 24
PROFILE = 0x4950443c if BDF2 else 0x4950443a if LOW_SPEED else 0x49504439 if DRIVE else 0x49505330 if SHADOW else 0x49503230 if IP570 else 0x4c32304d if LONG_RUN else 0x43544d53
SUFFIX = "_ip570_drive" if DRIVE else "_ip570_shadow" if SHADOW else "_ip570" if IP570 else "_long" if LONG_RUN else ""
KAT_NAME = "ip570_p25519_drive_kat.json" if DRIVE else "ip570_p25519_shadow_kat.json" if SHADOW else "ip570_p25519_long_kat.json" if IP570 else f"cart_pole_p25519{SUFFIX}_kat.json"
OUT = G/"MOTOR/tests/Build"/("ip570-drive" if DRIVE else "ip570-shadow" if SHADOW else "ip570-4096" if IP570 else "four-board-4096" if LONG_RUN else "")
if STATE3:
    OUT = OUT / ("state3-low-speed" if LOW_SPEED else "state3-qx38000" if QX38000 else "state3-integral" if POSITION_INTEGRAL else "state3-deadzone" if DEADZONE else "state3")
    if QX20000:
        OUT = OUT.with_name(OUT.name + "-qx20000")
    if QX24000_R32:
        OUT = OUT.with_name(OUT.name + "-qx24000-r32")
    if QOMEGA400_S4:
        OUT = OUT.with_name(OUT.name + "-qomega400-s4")
    if VENDOR_MATCH:
        suffix = "-vendor-match-qx22000" if VENDOR_MATCH >= 2 else "-vendor-match"
        if REQUEST_ONLY:
            suffix += "-request-only"
        if OBSERVER_24:
            suffix += "-obs24"
        if R4:
            suffix += "-r4"
        if M_NETDRIVE:
            suffix += "-m-netdrive" if M_NETDRIVE is True else f"-m-netdrive-qx{M_NETDRIVE}"
        OUT = OUT.with_name(OUT.name + suffix)
    if S4:
        OUT = OUT.with_name(OUT.name + "-s4")
    if S0:
        OUT = OUT.with_name(OUT.name + "-s0")
    if VENDOR_AUG:
        OUT = OUT.with_name(OUT.name + "-vendor-aug")
    if BDF2:
        OUT = OUT.with_name(OUT.name + "-bdf2")
if LIMIT_TEST:
    OUT = OUT / 'limit-rejection'
OUT.mkdir(parents=True,exist_ok=True)
sys.path.insert(0,str(BOARD/"tests"))
spec=importlib.util.spec_from_file_location("three",BOARD/"tests/check_three_gateway.py")
three=importlib.util.module_from_spec(spec)
# Suppress bytecode outside the authorized directories.
sys.dont_write_bytecode=True
spec.loader.exec_module(three)
three.OUT=OUT
sys.path.insert(0,str(G/"MOTOR"))
import verify_run
if M_NETDRIVE:
    PROFILE = verify_run.M_NETDRIVE_PROFILE
elif OBSERVER_24:
    PROFILE = verify_run.OBSERVER_24_PROFILE
elif VENDOR_MATCH:
    PROFILE = verify_run.REQUEST_ONLY_PROFILE if REQUEST_ONLY else verify_run.VENDOR_MATCH_PROFILE
from archive_gateway_records import drive_correction, drive_pwm
three.parse_packet=verify_run.parse_packet
three.verify_packets=verify_run.verify_packets
(OUT/"board.h").write_text((BOARD/"tests/Build/three_gateway/board.h").read_text()+"\nint GatewayBoard_Init(void);\n")
(OUT/"stm32f10x.h").write_text("""
#include <stdint.h>
struct MockBkp { unsigned DR2,DR3; };
extern struct MockBkp mock_bkp;
#define BKP (&mock_bkp)
""")
CC=Path("D:/mingw64/bin/gcc.exe")
env=dict(os.environ,PATH=str(CC.parent)+os.pathsep+os.environ.get("PATH",""))
def dll(name,sources,includes,defines=()):
    path=OUT/(name+".dll")
    subprocess.run([str(CC),"-std=c99","-O2","-Wall","-Wextra","-Wno-unused-const-variable",
        "-shared",f"-DTHREE_BOARD_LONG_RUN={int(LONG_RUN)}",f"-DMR_LONG_RUN={int(LONG_RUN)}",
        f"-DTHREE_BOARD_IP570={int(IP570)}",
        f"-DTHREE_BOARD_IP570_SHADOW={int(SHADOW)}",f"-DMR_INPUT_PUBLIC={int(not SHADOW)}",
        f"-DTHREE_BOARD_IP570_DRIVE={int(DRIVE)}",f"-DTHREE_BOARD_IP570_STATE3={int(STATE3)}",
        f"-DTHREE_BOARD_IP570_QX20000={int(QX20000)}",
        f"-DTHREE_BOARD_IP570_QX24000_R32={int(QX24000_R32)}",
        f"-DTHREE_BOARD_IP570_QX38000={int(QX38000)}",
        f"-DTHREE_BOARD_IP570_QOMEGA400_S4={int(QOMEGA400_S4)}",
        f"-DTHREE_BOARD_IP570_VENDOR_MATCH={int(VENDOR_MATCH)}",
        f"-DTHREE_BOARD_IP570_S4={int(S4)}",
        f"-DTHREE_BOARD_IP570_S0={int(S0)}",
        f"-DTHREE_BOARD_IP570_VENDOR_AUG={int(VENDOR_AUG)}",
        f"-DTHREE_BOARD_IP570_BDF2={int(BDF2)}",
        "-DIP570_PUBLIC_CORRECTION_TEST_SEED",*defines,*[a for p in includes for a in ("-I",str(p))],
        *map(str,sources),"-o",str(path)],check=True,env=env)
    return c.CDLL(str(path))
common=BOARD/"Common"
ps=[common/(n+".c") for n in ("field","wire","wire_identity","secure_compute","material_pool",
                             "round_runtime","p2_client","test_records","wire_self_test")]
ps += [BOARD/"Platform/peer_service.c",BOARD/"Platform/peer_export.c",G/"PROTOCOL/p1_link.c",
       G/"PROTOCOL/session_wire.c",BOARD/"tests/peer_service_host.c"]
peers=[dll("p"+str(role),ps,[OUT,common,BOARD/"Platform",G/"PROTOCOL",G/"HARDWARE/USART2_P1"],
           [f"-DBOARD_ROLE_P1={2-role}"]) for role in (1,2)]
paths=["APP/gateway.c","APP/session.c","APP/control_round.c","MATERIAL/dealer.c","MATERIAL/field.c",
       "MATERIAL/refill.c","PROTOCOL/wire.c","PROTOCOL/wire_identity.c","PROTOCOL/wire_self_test.c",
       "PROTOCOL/p1_link.c","PROTOCOL/session_wire.c","PROTOCOL/hardware_links.c",
       "TEST/three_board_test.c","DIAGNOSTICS/records.c","MOTOR/motor_test.c","MOTOR/dz_trim.c"]
sources=[G/p for p in paths]+[BOARD/"tests/gateway_bridge_host.c",G/"MOTOR/tests/gm_host.c",
                             BOARD/"motor/REMOTE/motor_wire.c"]
includes=[OUT]+[G/p for p in ("CONFIG","APP","PROTOCOL","MATERIAL","DIAGNOSTICS","TEST",
          "HARDWARE/BOARD","HARDWARE/TIME","HARDWARE/USART1_DEBUG","HARDWARE/USART2_P1",
          "HARDWARE/SPI2_P2","HARDWARE/SPI1_M","MOTOR")]+[BOARD/"motor/REMOTE"]
gateway=dll("gateway",sources,includes,["-DGW_ENABLE_MOTOR_SPI=1",
                                        f"-DGW_POSITION_INTEGRAL={int(POSITION_INTEGRAL)}",
                                        f"-DGW_DEADZONE_TRIM={int(DEADZONE)}",
                                        f"-DMR_LOW_SPEED_COMP={int(LOW_SPEED)}",
                                        f"-DGW_STATE3_FULL_TRACE={int(LOW_SPEED or DEADZONE or BDF2 or QX24000_R32 or QX20000 or S4 or QOMEGA400_S4 or VENDOR_MATCH)}"])
three.configure_abi(gateway,peers)
gateway.host_m_transfer.argtypes=[c.c_char_p,c.c_void_p]
session_profile=json.loads((G/f"TEST/three_session{SUFFIX}.json").read_text())
if STATE3:
    from export_ip570_state3 import project

    class BootFrame(c.Structure):
        _fields_ = [("command",c.c_uint),("role",c.c_uint),("state",c.c_uint),("error",c.c_uint),
                    ("sequence",c.c_uint32),("epoch",c.c_uint64)]

    old_profile=project(s0=VENDOR_AUG) if QOMEGA400_S4 or S4 or QX20000 or QX24000_R32 or QX38000 or S0 or VENDOR_AUG else session_profile
    if M_NETDRIVE == 26480:
        old_profile=project(vendor_match_qx22000=True, request_only=True, m_netdrive=22500)
    elif M_NETDRIVE == 22500:
        old_profile=project(vendor_match_qx22000=True, request_only=True, m_netdrive=True)
    elif OBSERVER_24 or R4 or M_NETDRIVE:
        old_profile=project(vendor_match_qx22000=True, request_only=True)
    elif REQUEST_ONLY:
        old_profile=project(vendor_match_qx22000=True)
    elif VENDOR_MATCH == 2:
        old_profile=project(vendor_match=True)
    elif VENDOR_MATCH == 1:
        old_profile=project(qomega400_s4=True)
    session_profile=project(qx38000=QX38000, s0=S0, vendor_aug=VENDOR_AUG, bdf2=BDF2,
                            qx24000_r32=QX24000_R32, qx20000=QX20000, s4=S4,
                            qomega400_s4=QOMEGA400_S4, vendor_match=VENDOR_MATCH == 1,
                            vendor_match_qx22000=VENDOR_MATCH >= 2, request_only=REQUEST_ONLY,
                            observer_24=OBSERVER_24, r4=R4, m_netdrive=M_NETDRIVE)
    assert old_profile["binding"]!=session_profile["binding"]
    for instance in [gateway,*peers]:
        assert instance.wire_self_test()==0
    gateway.boot_encode.argtypes=[c.c_void_p,c.c_uint,c.POINTER(BootFrame),c.c_char_p]
    gateway.boot_decode.argtypes=[c.POINTER(BootFrame),c.c_void_p,c.c_size_t,c.c_uint,c.c_uint,c.c_char_p]
    for old,new in zip(old_profile["boot_fingerprints"],session_profile["boot_fingerprints"]):
        request=c.create_string_buffer(three.BOOT_BYTES)
        frame=BootFrame(1,0,0,0,1,1)
        gateway.boot_encode(request,0,c.byref(frame),bytes.fromhex(old))
        assert request.raw[1]==6
        assert gateway.boot_decode(c.byref(frame),request,three.BOOT_BYTES,0,0,bytes.fromhex(old))==0
        assert gateway.boot_decode(c.byref(frame),request,three.BOOT_BYTES,0,0,bytes.fromhex(new))!=0
        for legacy_version in (3, 4, 5):
            old_wire=bytearray(request.raw)
            old_wire[1]=legacy_version
            old_wire[-2:]=three.crc_hqx(old_wire[:-2],0xffff).to_bytes(2,"big")
            assert gateway.boot_decode(c.byref(frame),bytes(old_wire),three.BOOT_BYTES,0,0,bytes.fromhex(old))!=0
    print("PASS: three-state wire self-tests and rejection of legacy boot fingerprints")
n=session_profile.get("state_dim",4)
ys=session_profile['measurements_q16'][:24]
capture_path=os.environ.get("BOARD_MOTOR_CAPTURE_MEASUREMENTS")
capture=json.loads(Path(capture_path).read_text()) if DRIVE and capture_path else []
modulus=int(session_profile['modulus'])
expected_rounds=session_profile['expected_rounds']

def measurement(index):
    if BDF2:
        # Start with an angle reversal to exercise PWM saturation under the
        # BDF2 recurrence, then use small signed motion throughout the run.
        if index < 2:
            return (0, -600 if index == 0 else 600)
        phase = index % 120
        return (8 * (min(phase, 120-phase) - 30), 4 * (min(phase, 120-phase) - 30))
    if DRIVE and index<2:
        return ((0,-7742),(0,-7842))[index]
    if LOW_SPEED and index<180:
        return (983,0)
    if LOW_SPEED and index>=STEPS-72:
        return (-1311,0)
    if DEADZONE:
        # A parked cart: 200 steps at +47.5 mm, then 200 at -47.5 mm, then back.
        # The supplement must burst in both directions, then lock out after two
        # bursts without motion and re-arm only after the 2 mm change.
        phase=index%400
        return (3114,-70) if phase<200 else (-3114,60)
    if POSITION_INTEGRAL:
        phase=index%1024
        position=3146 if phase<512 else -3146
        if phase==55:
            return position,2000
        if phase==65:
            return position,-2000
        angle=3431 if 250<=phase<280 else 0
        return position,angle
    if 2<=index<2+len(capture):
        return capture[index-2]
    return ys[index%24]

def drive_supply(index):
    return (12000,7000,14000)[index%3]

sent_expected=[]
pwm_expected=[]
if LOW_SPEED:
    class LowSpeedState(c.Structure):
        _fields_ = [("positions",c.c_int32*4),("attempt_position",c.c_int32),
                    *[(name,c.c_uint) for name in ("samples","next","dwell","active","cooldown","attempts")],
                    ("direction",c.c_int),("ramp_q14",c.c_int32)]

    low_speed_state = LowSpeedState()
    trim_step = gateway.MrLowSpeedTrim
    trim_step.argtypes = [c.POINTER(LowSpeedState),c.c_int32,c.c_int32,c.c_int64]
    trim_step.restype = c.c_int16
if DEADZONE:
    class DeadZoneTrim:
        """Exact integer mirror of Gateway/MOTOR/dz_trim.c."""
        POS_MV, NEG_MV, MAX_MV = 2600, 3100, 1500
        ENTER, EXIT, LIMIT, ANGLE = 328, 164, 5243, 2288
        QUIET, MOVED, PROGRESS, UNLOCK = 15, 7, 66, 131
        DWELL, PULSE, COOLDOWN, ATTEMPTS = 10, 6, 15, 2

        def __init__(self):
            self.positions = [0] * 4
            self.attempt_position = 0
            self.dwell = self.active = self.cooldown = self.attempts = 0
            self.bursts = self.active_steps = 0
            self.started = False
            self.last_mv = 0

        @staticmethod
        def _q32(mv):
            return mv * (1 << 32) // 1000

        def _lift(self, request, direction):
            breakaway = self._q32(self.POS_MV if direction > 0 else self.NEG_MV)
            lift = breakaway - abs(request)
            cap = self._q32(self.MAX_MV)
            if lift > cap:
                lift = cap
            return lift if lift > 0 else 0

        def update(self, position, angle, request):
            if not self.started:
                self.positions = [position] * 4
                self.started = True
            ae = abs(position)
            quiet = max(abs(position - value) for value in self.positions)
            moved = abs(position - self.positions[3]) >= self.MOVED
            direction = -1 if request < 0 else 1
            trim = 0
            if self.active:
                lift = self._lift(request, direction)
                leaves = (ae < self.EXIT or ae > self.LIMIT or abs(angle) > self.ANGLE
                          or lift == 0)
                if moved:
                    self.active, self.cooldown, self.attempts = 0, self.COOLDOWN, 0
                elif leaves:
                    self.active, self.cooldown = 0, self.COOLDOWN
                    if ae > self.attempt_position - self.PROGRESS:
                        self.attempts += 1
                else:
                    trim = direction * lift
                    self.active -= 1
                    if not self.active:
                        self.cooldown = self.COOLDOWN
                        if ae > self.attempt_position - self.PROGRESS:
                            self.attempts += 1
            elif self.cooldown:
                self.cooldown -= 1
            else:
                lift = self._lift(request, direction)
                inside = (self.ENTER <= ae <= self.LIMIT and abs(angle) <= self.ANGLE
                          and quiet <= self.QUIET and lift != 0
                          and self.attempts < self.ATTEMPTS)
                if inside:
                    self.dwell += 1
                    if self.dwell >= self.DWELL:
                        self.dwell = 0
                        self.active = self.PULSE - 1
                        self.attempt_position = ae
                        self.bursts += 1
                        trim = direction * lift
                else:
                    self.dwell = 0
                    if ae < self.EXIT:
                        self.attempts = 0
                    elif (self.attempts >= self.ATTEMPTS
                          and abs(ae - self.attempt_position) >= self.UNLOCK):
                        self.attempts = 0
            self.positions = [*self.positions[1:], position]
            if trim:
                self.active_steps += 1
            self.last_mv = trim * 1000 // (1 << 32)
            return trim

    dz_trim = DeadZoneTrim()
if SHADOW:
    from p25519_reference import bounded_masks
    # Deliberately differ from the session's host fixture.
    ys=[(y[0]//2+3,y[1]//2-5) for y in ys]
    if LIMIT_TEST:
        # Real samples whose second result exceeds the restored 6 V bound.
        ys[:2]=[(0,-7742),(0,-7842)]
    state=[14,-28,0,0][:n] if DRIVE else [0]*n
    expected_rounds=[]
    key=bytes.fromhex(session_profile['mask_key'])
    trim=dwell=0
    motion_ff=0
    if M_NETDRIVE:
        feedforward=gateway.MrMotionFeedforwardMv
        feedforward.argtypes=[c.c_int32,c.c_int64,c.c_int32]
        feedforward.restype=c.c_int32
        assert feedforward(1000,1<<31,0)==0 and feedforward(0,2<<32,520)==370
        assert feedforward(1000,2<<32,450)==520
        assert feedforward(-1000,-(2<<32),-450)==-520
    sent_trims=[]
    sent_dz=[]
    for index in range(STEPS):
        step=session_profile['first_step']+index
        inputs=state+list(measurement(index))
        matrix=session_profile['matrix_q16']
        dots=[sum(a*b for a,b in zip(line,inputs)) for line in matrix]
        masks=bounded_masks(key,step)
        state=[(dots[i]+masks[i][1]+32768)//65536 for i in range(n)]
        expected_rounds.append(dict(step=step,state_be_hex=[f'{v%modulus:032x}' for v in state+[0]*(4-n)],
                                    output_be_hex=f'{dots[n]%modulus:032x}'))
        if DRIVE:
            supply=drive_supply(index)
            q14=(abs(trim)>>18)*(-1 if trim<0 else 1)
            command=dots[n]+(q14<<18)
            sample=measurement(index)
            actuator_trim=trim_step(c.byref(low_speed_state),*sample,command) if LOW_SPEED else 0
            if DEADZONE:
                dz_value=dz_trim.update(sample[0],sample[1],dots[n])
                command+=dz_value
                sent_dz.append(dz_value)
            sent_expected.append(command)
            sent_trims.append(q14)
            if M_NETDRIVE:
                old=measurement(index-3)[0] if index>=3 else sample[0]
                motion_ff=feedforward(sample[0]-old,command,motion_ff)
            motion_q32=(abs(motion_ff)<<32)//1000 * (-1 if motion_ff<0 else 1)
            pwm=drive_pwm(command+(actuator_trim<<18)+motion_q32,supply,
                          limit_q32=session_profile.get("drive_voltage_limit_q32", 23 << 31))
            pwm_expected.append(pwm)
            if POSITION_INTEGRAL:
                x,angle=sample
                dwell=min(25,dwell+1) if abs(x)<=7864 and abs(angle)<=2288 else 0
                saturated=(pwm==6900 or command>(23<<31)) if x>0 else (
                           pwm==-6900 or command<-(23<<31))
                if dwell==25 and abs(x)>131 and not saturated:
                    trim=max(-(3<<31),min(3<<31,trim+17039*x))
            correction=drive_correction(dots[n],pwm,supply,
                gain_q30=session_profile['drive_correction_q30'],pending_r=state[2])
            state=[a+b for a,b in zip(state,correction)]
expected=[int(r['output_be_hex'],16) for r in expected_rounds]
expected=[v if v<=modulus//2 else v-modulus for v in expected]
if M_NETDRIVE:
    limit=session_profile["drive_voltage_limit_q32"]
    assert any(pwm != drive_pwm(u,drive_supply(i),limit_q32=limit)
               for i,(u,pwm) in enumerate(zip(sent_expected,pwm_expected)))
if not DRIVE:
    sent_expected=expected
if LOW_SPEED:
    assert any(pwm > drive_pwm(u,drive_supply(i)) for i,(u,pwm) in enumerate(zip(sent_expected,pwm_expected)))
    assert any(pwm < drive_pwm(u,drive_supply(i)) for i,(u,pwm) in enumerate(zip(sent_expected,pwm_expected)))
if DEADZONE:
    assert dz_trim.bursts>0 and dz_trim.active_steps>0, (dz_trim.bursts,dz_trim.active_steps)
    assert max(abs(value) for value in sent_dz) <= 1500*(1<<32)//1000
if POSITION_INTEGRAL:
    assert min(sent_trims)==-24576 and max(sent_trims)==24576
    assert sent_trims[24]==0 and sent_trims[280]==sent_trims[250]
    assert drive_pwm(sent_expected[55],drive_supply(55))==6900 and sent_trims[56]==sent_trims[55]
    assert sent_expected[65]<-(23<<31) and sent_trims[66]>sent_trims[65], (
        sent_expected[65]/2**32, sent_trims[65:67])
if LIMIT_TEST:
    assert expected[1] < -(6<<32)
if DRIVE:
    nominal_gateway=gateway
    assert abs(expected[1]) > (6<<32) and abs(drive_pwm(expected[1],drive_supply(1)))==6900
    assert max(map(abs,expected)) <= (128<<32)
class Actor:
    def __init__(self, fault=None):
        self.session=0; self.row=0; self.mode="hello"; self.next=0; self.prepared=0; self.boot=1; self.sent_s=False; self.allow_s=True; self.key_armed=False; self.pre_next=0; self.pre_counter=0
        self.fault=fault
        self.withdrawn_session=0
    def tx(self,kind,session,step,payload=b""):
        f=bytearray(64)
        import struct
        struct.pack_into("<2sBBIQQII",f,0,b"MG",2,kind,64,session,step,PROFILE,2 if DRIVE else 1)
        f[32:32+len(payload)]=payload
        struct.pack_into("<I",f,60,zlib.crc32(f[:60]))
        reply=c.create_string_buffer(64)
        gateway.host_m_transfer(bytes(f),reply)
        return reply.raw
    def accept_reply(self,reply,now):
        if reply[3] in (7,9):
            offered=int.from_bytes(reply[8:16],'little')
            if DRIVE and int.from_bytes(reply[32:40],'little')!=self.boot: return
            if self.prepared!=offered: self.sent_s=False
            self.prepared=offered; self.key_armed=reply[3]==9
        if reply[3]==2:
            assert zlib.crc32(reply[:60])==int.from_bytes(reply[60:],'little')
            self.session=int.from_bytes(reply[8:16],'little')
            assert self.sent_s and self.session==self.prepared and int.from_bytes(reply[32:40],'little')==self.boot
            assert self.session!=self.withdrawn_session
            if DRIVE:
                assert int.from_bytes(reply[40:44],'little')==self.pre_counter, ('stale snapshot',now,self.pre_counter,reply[40:44])
                if self.fault=="stale_start":
                    self.tx(1,0,0,struct.pack("<QIIQI",self.boot,9,6,0,0))
                    self.mode="done"
                    return
                if self.fault=="stationary_retry":
                    self.withdrawn_session=self.session
                    self.tx(1,0,0,struct.pack("<QIIQI",self.boot,0,0,0,0))
                    self.fault=None
                    self.prepared=0
                    self.key_armed=self.sent_s=False
                    self.next=now+1
                    return
            self.mode='sample'; self.next=self.pre_next if DRIVE else now+20
    def poll(self,now):
        import struct
        if self.mode=='hello' and DRIVE and self.prepared and now>=self.pre_next:
            self.pre_counter+=1; self.pre_next=now+20
            if self.key_armed and self.allow_s and (c.c_uint32*7).in_dll(gateway,'g_motor_test')[5]: self.sent_s=True
            if self.sent_s: self.next=min(self.next,now+1)
            payload=struct.pack('<4iIII',14,-28,0,0,0,int(self.sent_s),0)
            self.accept_reply(self.tx(10,self.prepared,self.pre_counter,payload),now)
            return
        if self.mode=='hello' and now>=self.next:
            payload=bytearray(28); struct.pack_into('<Q',payload,0,self.boot)
            struct.pack_into('<Q',payload,16,self.prepared)
            if DRIVE: struct.pack_into('<I',payload,24,2 if self.key_armed else 0)
            reply=self.tx(1,0,0,bytes(payload)); self.next=now+(1 if DRIVE and self.sent_s else 100 if LONG_RUN else 5)
            self.accept_reply(reply,now)
            ready=(c.c_uint32*7).in_dll(gateway,'g_motor_test')[5]
            if ready and not self.sent_s and self.allow_s and not DRIVE:
                assert gateway.MotorTest_Start(c.c_uint32.in_dll(gateway,'g_gateway_ms').value)==0
                self.sent_s=True
        elif self.mode=="sample" and now>=self.next:
            self.sample=now
            self.tx(3,self.session,self.row,struct.pack("<iiI",*measurement(self.row),(now*1000)&65535))
            self.next+=20; self.mode="result"
        elif self.mode=="result" and gateway.host_m_ready():
            reply=self.tx(4,self.session,self.row)
            assert reply[3]==5 and zlib.crc32(reply[:60])==int.from_bytes(reply[60:],"little")
            self.u=reply[32:40]
            assert int.from_bytes(self.u,'little',signed=True)==sent_expected[self.row]
            self.command=now
            self.mode="ack"; self.ack=self.sample+11 if DRIVE else now+1
            if DRIVE:
                assert now-self.sample<9
        elif self.mode=="ack" and now>=self.ack:
            payload=self.u
            if DRIVE:
                supply=drive_supply(self.row)
                pwm=pwm_expected[self.row]
                boundary=(self.sample*1000+session_profile['apply_delay_us']+50)&65535
                payload+=struct.pack('<IiII',boundary,pwm,supply,(self.command*1000)&65535)
                if self.fault=="missing_ack":
                    self.mode="done"
                    return
                if self.fault=="ff_out_of_bounds":
                    # Valid echo and timing. Reject a PWM just beyond the allowed window.
                    u=int.from_bytes(self.u,'little',signed=True)
                    max_pwm=drive_pwm(u+((520<<32)//1000),supply,limit_q32=12<<32)
                    min_pwm=drive_pwm(u-((520<<32)//1000),supply,limit_q32=12<<32)
                    pwm=max_pwm+1 if max_pwm<6900 else min_pwm-1
                    payload=self.u+struct.pack('<IiII',boundary,pwm,supply,(self.command*1000)&65535)
                if self.fault=="early_pwm":
                    payload=self.u+struct.pack('<IiII',(self.sample*1000+9999)&65535,
                                                pwm,supply,(self.command*1000)&65535)
            self.tx(8 if DRIVE else 6,self.session,self.row,payload)
            self.row+=1; self.mode="done" if self.row==STEPS else "sample"
            if self.fault=="duplicate_ack":
                self.mode="duplicate"
                self.duplicate_payload=payload
        elif self.mode=="duplicate":
            self.tx(8,self.session,self.row-1,self.duplicate_payload)
            self.mode="done"
actor=Actor()
# Reuse the production transport exercise and its independent packet verification.
source=Path(three.__file__).read_text()
node=next(n for n in ast.parse(source).body if isinstance(n,ast.FunctionDef) and n.name=="run")
run_source=ast.get_source_segment(source,node)
run_source=run_source.replace("            if not started and gateway.Gateway_State()==3:\n                started=gateway.ThreeBoardTest_Start(now)==0",
                             "            actor.poll(now)\n            started=bool(actor.session)")
if SHADOW:
    run_source=run_source.replace('suffix="_ip570" if ip570 else "_long" if long_run else ""','suffix="_ip570_shadow"')
    run_source=run_source.replace('kat_name="ip570_p25519_long_kat.json" if ip570 else f"cart_pole_p25519{suffix}_kat.json"',
                                  'kat_name="ip570_p25519_shadow_kat.json"')
    run_source=run_source.replace('summary["compared_outputs"]==24','summary["compared_outputs"]==0')
    run_source=run_source.replace('profile["expected_rounds"][checked_outputs]', 'shadow_expected_rounds[checked_outputs]')
    run_source=run_source.replace('compare(*records,kat)','compare(*records,dict(kat,rounds=shadow_expected_rounds))')
    three.__dict__['shadow_expected_rounds']=expected_rounds
    if DRIVE:
        run_source=run_source.replace('_ip570_shadow','_ip570_drive').replace('ip570_p25519_shadow_kat.json','ip570_p25519_drive_kat.json')
if STATE3:
    run_source=run_source.replace('profile=json.loads((G/f"TEST/three_session{suffix}.json").read_text())',
                                  'profile=state3_profile')
    three.__dict__["state3_profile"]=session_profile
    from hashlib import sha256
    from p25519_reference import chacha_block, field_words

    correction_steps=set()

    def check_correction(frame):
        assert frame[0]!=0xb8, "plaintext correction on the state3 wire"
        if frame[0]!=0xba:
            return
        assert len(frame)==115
        step,epoch=struct.unpack_from(">QQ",frame,1)
        index=step-session_profile["first_step"]-1
        assert 0<=index<STEPS-1 and epoch and index not in correction_steps
        supply=drive_supply(index)
        pwm=pwm_expected[index]
        r=int(expected_rounds[index]["state_be_hex"][2],16)
        if r>modulus//2:
            r-=modulus
        delta=drive_correction(expected[index],pwm,supply,
            gain_q30=session_profile["drive_correction_q30"],pending_r=r)
        key=sha256(b"IP570 state3 public correction test seed v1").digest()
        epoch_key=chacha_block(key,b"CR02"+epoch.to_bytes(8,"little"),1)[:32]
        masks=field_words(epoch_key,step,3)
        received=[int.from_bytes(frame[i:i+32],"big") for i in (17,49,81)]
        assert received==[(value-mask)%modulus for value,mask in zip(delta,masks)]
        if index==0:
            output=(c.c_uint32*24)()
            decode=nominal_gateway.client_drive_share_decode
            decode.argtypes=[c.c_char_p,c.c_uint64,c.c_uint64,c.c_void_p]
            assert decode(frame,step,epoch,output)==0
            assert decode(frame,step+1,epoch,output)!=0
            assert decode(frame,step,epoch+1,output)!=0
        correction_steps.add(index)

    checked_run_source=run_source.replace(
        '                    p2.host_spi_deliver(raw,length)',
        '                    check_correction(raw)\n'
        '                    p2.host_spi_deliver(raw,length)')
    three.__dict__["check_correction"]=check_correction
else:
    checked_run_source=run_source
three.__dict__["actor"]=actor
if LIMIT_TEST:
    run_source=run_source.replace('            gateway.host_poll(now)',
        '            gateway.host_poll(now)\n'
        '            if gs[0]==4:\n'
        '                assert gs[1]==107 and gs[5]==1, list(gs)\n'
        '                return')
exec(checked_run_source if not LIMIT_TEST else run_source,three.__dict__)
three.run(gateway,peers,long_run=LONG_RUN,ip570=IP570)
if STATE3:
    assert len(correction_steps)==STEPS-1
    print("PASS: each P2 correction matches the independently calculated field share")
if LIMIT_TEST:
    assert actor.row==1
    print('PASS: real over-limit input stops G with 107 before second result publication')
    raise SystemExit(0)
assert actor.row==STEPS and actor.mode=="done"
print(f"PASS: M SPI frame actor -> actual G/P1/P2 owners -> {STEPS} results/{'PWM' if DRIVE else 'virtual'} acknowledgements")

if DRIVE:
    drive_faults=[("missing_ack",428,0), ("early_pwm",408,0), ("duplicate_ack",404,1)]
    if M_NETDRIVE:
        drive_faults.append(("ff_out_of_bounds",408,0))
    for fault, error, applied in drive_faults:
        target=OUT/f"gateway-drive-{fault}.dll"
        shutil.copyfile(OUT/"gateway.dll",target)
        gateway=c.CDLL(str(target))
        three.configure_abi(gateway,peers)
        gateway.host_m_transfer.argtypes=[c.c_char_p,c.c_void_p]
        three.__dict__["actor"]=Actor(fault)
        fault_source=run_source.replace('            gateway.host_poll(now)',
            '            gateway.host_poll(now)\n'
            '            if gs[0]==4:\n'
            '                assert (gs[1],gs[5])==expected_fault, list(gs)\n'
            '                return')
        three.__dict__["expected_fault"]=(error,applied)
        exec(fault_source,three.__dict__)
        three.run(gateway,peers,long_run=True,ip570=True)
        print(f"PASS: {fault} stops G with {error}, accepted applied rounds {applied}")
    target=OUT/"gateway-drive-stale-start.dll"
    shutil.copyfile(OUT/"gateway.dll",target)
    gateway=c.CDLL(str(target))
    three.configure_abi(gateway,peers)
    gateway.host_m_transfer.argtypes=[c.c_char_p,c.c_void_p]
    three.__dict__["actor"]=Actor("stale_start")
    stale_source=run_source.replace('            gateway.host_poll(now)',
        '            gateway.host_poll(now)\n'
        '            frozen=(c.c_uint32*16).in_dll(gateway,"g_motor_first_failure")\n'
        '            if frozen[4]:\n'
        '                assert frozen[4]==3 and frozen[2] and frozen[12]==6 and frozen[15]==5, list(frozen)\n'
        '                assert (c.c_uint32*15).in_dll(gateway,"g_motor_timing")[4]==0\n'
        '                return')
    exec(stale_source,three.__dict__)
    three.run(gateway,peers,long_run=True,ip570=True)
    print("PASS: G automatic restart preserves first START timing and M sequence fault")
    if REQUEST_ONLY:
        target=OUT/"gateway-drive-stationary-retry.dll"
        shutil.copyfile(OUT/"gateway.dll",target)
        gateway=c.CDLL(str(target))
        three.configure_abi(gateway,peers)
        gateway.host_m_transfer.argtypes=[c.c_char_p,c.c_void_p]
        retry_actor=Actor("stationary_retry")
        retry_actor.material_reset=False
        three.__dict__["actor"]=retry_actor
        retry_source=run_source.replace("            actor.poll(now)",
            "            actor.poll(now)\n"
            "            if actor.withdrawn_session and not actor.material_reset:\n"
            "                checked_material=0\n"
            "                material_parts.clear()\n"
            "                actor.material_reset=True")
        exec(retry_source,three.__dict__)
        three.run(gateway,peers,long_run=True,ip570=True)
        assert retry_actor.withdrawn_session and retry_actor.row==STEPS
        print("PASS: withdrawing an uncommitted startup allows a fresh session and 4096 rounds")
    target=OUT/"gateway-drive-corrupt-correction.dll"
    shutil.copyfile(OUT/"gateway.dll",target)
    gateway=c.CDLL(str(target))
    three.configure_abi(gateway,peers)
    gateway.host_m_transfer.argtypes=[c.c_char_p,c.c_void_p]
    three.__dict__["actor"]=Actor()
    if STATE3:
        corrupt_source=run_source.replace(
            '                    p2.host_spi_deliver(raw,length)',
            '                    if raw[0]==0xba and not corrupted:\n'
            '                        changed=bytearray(raw); changed[20]^=1\n'
            '                        raw=bytes(changed); corrupted=True\n'
            '                    p2.host_spi_deliver(raw,length)')
    else:
        corrupt_source=run_source.replace(
            '                p1.host_uart_deliver(c.string_at(gateway.host_uart_tx_data(),length),length)',
            '                raw=bytearray(c.string_at(gateway.host_uart_tx_data(),length))\n'
            '                if raw[0]==0xb8 and not corrupted:\n'
            '                    raw[20]^=1; corrupted=True\n'
            '                p1.host_uart_deliver(bytes(raw),length)')
    receiving_peer=int(STATE3)
    corrupt_source=corrupt_source.replace(
        '            if not damage and gs[5]>checked_outputs:',
        f'            if ps[{receiving_peer}][2]:\n'
        f'                assert corrupted and ps[{receiving_peer}][2]==300 and actor.row==1\n'
        '                return\n'
        '            if not damage and gs[5]>checked_outputs:')
    exec(corrupt_source,three.__dict__)
    three.run(gateway,peers,long_run=True,ip570=True)
    print("PASS: a corrupted correction frame is rejected before the next prefix")
    if STATE3:
        from archive_board_records import decode_dump, parse
        kat_raw=(BOARD/"tests"/KAT_NAME).read_bytes()
        dump=bytes(peers[1].host_export_byte(ord("D") if i==0 else 0) for i in range(4431))
        failed=parse(decode_dump(dump),2,json.loads(kat_raw),kat_raw)
        assert (failed["status"],failed["count"],failed["first_error"])==(4,1,300)
        print("PASS: fault export seals the retained row and preserves the original error")
        target=OUT/"gateway-drive-wrong-correction-ack.dll"
        shutil.copyfile(OUT/"gateway.dll",target)
        gateway=c.CDLL(str(target))
        three.configure_abi(gateway,peers)
        gateway.host_m_transfer.argtypes=[c.c_char_p,c.c_void_p]
        three.__dict__["actor"]=Actor()
        wrong_ack_source=run_source.replace(
            '                    gateway.host_uart_deliver(raw,length)',
            '                    if raw[0]==0xb9:\n'
            '                        wrong=bytearray(raw); wrong[16]^=1\n'
            '                        wrong[-2:]=crc_hqx(wrong[:-2],0xffff).to_bytes(2,"big")\n'
            '                        raw=bytes(wrong); corrupted=True\n'
            '                    gateway.host_uart_deliver(raw,length)')
        wrong_ack_source=wrong_ack_source.replace(
            '            gateway.host_poll(now)',
            '            gateway.host_poll(now)\n'
            '            if gs[0]==4:\n'
            '                assert corrupted and (gs[1],gs[5])==(102,1)\n'
            '                return')
        exec(wrong_ack_source,three.__dict__)
        three.run(gateway,peers,long_run=True,ip570=True)
        print("PASS: a correction ACK for the wrong epoch is rejected even with valid CRC")
    gateway=nominal_gateway
    three.__dict__["actor"]=actor
    exec(run_source,three.__dict__)

for index,kind in enumerate(("crc","profile","old_session","dma")):
    target=OUT/f"gateway-fault-{kind}.dll"
    shutil.copyfile(OUT/"gateway.dll",target)
    instance=c.CDLL(str(target))
    instance.Gateway_Init()
    instance.host_m_transfer.argtypes=[c.c_char_p,c.c_void_p]
    if kind=="dma":
        diag=(c.c_uint32*6).in_dll(instance,"g_gm")
        diag[0]=3
    else:
        import struct
        wrong_profile = 0x4c32304d if IP570 or not LONG_RUN else 0x43544d53
        if R4:
            wrong_profile = verify_run.OBSERVER_24_PROFILE
        elif OBSERVER_24:
            wrong_profile = verify_run.REQUEST_ONLY_PROFILE
        elif REQUEST_ONLY:
            wrong_profile = verify_run.VENDOR_MATCH_PROFILE
        elif VENDOR_MATCH:
            wrong_profile = 0x49504439
        f=bytearray(64)
        struct.pack_into("<2sBBIQQII",f,0,b"MG",2,1 if kind!="old_session" else 3,
                         64,0 if kind!="old_session" else 99,0,
                         PROFILE if kind!="profile" else wrong_profile,2 if DRIVE else 1)
        struct.pack_into("<I",f,60,zlib.crc32(f[:60]))
        if kind=="crc": f[32]^=1
        instance.host_m_transfer(bytes(f),c.create_string_buffer(64))
    instance.host_poll(0)
    diagnostic=(c.c_uint32*5).in_dll(instance,"g_motor_test")
    assert not (c.c_uint32*7).in_dll(instance,"g_motor_test")[5],(kind,list(diagnostic))
print("PASS: bad startup CRC/profile/session and DMA errors never publish four-board READY")
