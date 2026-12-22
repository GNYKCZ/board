"""Exercise the actual G/M Thumb code with simulated SPI, DMA and timer events."""
import struct
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from bench_live52 import Image, ROOT, RAM

CPLUS = '--cplus' in sys.argv
GPIO10 = CPLUS or "--gpio10" in sys.argv
MG1125 = GPIO10 or "--mg1125" in sys.argv
SHARED = MG1125 or "--shared" in sys.argv
SLOT, MEAS, APPLIED = (15, 17, 27) if MG1125 else (24, 28, 40)
BENCH = "--bench" in sys.argv
MODE = 0xd2 if BENCH else 0xd1
PROFILE = 0x52584234 if BENCH else 0x52584d34
TARGET = ("Live52Bench" if BENCH else "Live52RT") + "07RetryReceiptCompactGuard"
if SHARED:
    TARGET += "Shared"
    MODE += 0x10
    PROFILE += 1
if MG1125:
    TARGET += "MG1125"
    MODE += 0x10
    PROFILE += 1
if GPIO10:
    TARGET += "GPIO10"
if CPLUS:
    TARGET += "CPlus"
IMAGES = {role: (ROOT / folder / "Build" / TARGET / (role+".axf")).read_bytes()
          for role, folder in (("G", "Gateway"), ("M", "motor/USER"))}
TIM2, CCR1 = 0x40000024, 0x40000034
PWM, CCER = 0x40000440, 0x40000420
CS, PR, SR, DR = 0x40010808, 0x40010414, 0x40013008, 0x4001300c
RXLEFT, TXLEFT, DMAISR = 0x40020020, 0x40020034, 0x40020000
# Original compact logs: sample clock, READY, end of READ, G RX tail, G TX.
# M's actual damaged input was not captured. Its error cases below are synthetic.
CASES = [
    (12918, 15834, 15962, "69143dd3", "5003c105010000003200000042401c64fffffffff66073c9"),
    (12182, 15108, 15228, "419f2c6f", "fd02c1050300000034000000080a2fccfeffffff84447393"),
]


def load(role):
    im = Image(IMAGES[role])
    im.cpu.mem_map(0x40000000, 0x21000)
    if "--cost" in sys.argv:
        from unicorn import UC_HOOK_CODE
        im.total = 0
        def count(cpu, address, size, data):
            im.total += 1
        im.cpu.hook_add(UC_HOOK_CODE, count)
    return im


def addr(im, key):
    return im.symbols[key] if isinstance(key, str) else key


def put(im, key, value, fmt="I"):
    im.cpu.mem_write(addr(im, key), struct.pack("<"+fmt, value))


def read(im, key, length):
    return bytes(im.cpu.mem_read(addr(im, key), length))


def get(im, key, fmt="I"):
    return struct.unpack("<"+fmt, read(im, key, struct.calcsize("<"+fmt)))[0]


def packet(i, session, kind, value=0, mode=MODE):
    if MG1125:
        body = struct.pack("<HBq", i, kind, value)
        return body + struct.pack("<I", zlib.crc32(struct.pack("<QB", session, mode)+body))
    return legacy(i, session, kind, value, mode)


def legacy(i, session, kind, value, mode):
    body = struct.pack("<HBBQq", i, mode, kind, session, value)
    return body + struct.pack("<I", zlib.crc32(body))


def shift_crc(frame):
    return frame[:-4] + (int.from_bytes(frame[-4:], "big") >> 1).to_bytes(4, "big")


def cs(g, high):
    put(g, PR, 16)
    put(g, CS, 16 if high else 0)
    g.call("GmCSIRQ")
    put(g, PR, 0)  # emulate W1C


def transfer(g, data, status=2, flags=0):
    cs(g, False)
    n = len(data) - (status & 1)
    g.cpu.mem_write(get(g, RXLEFT+8), data[:n])
    put(g, RXLEFT, 65-n)
    put(g, TXLEFT, max(0, 63-len(data)))
    put(g, DR, data[-1] if data else 0)
    put(g, SR, status)
    put(g, DMAISR, flags)
    cs(g, True)
    put(g, SR, 2)  # reading DR cleared RXNE


def gateway(i, session, request, result, rxne=0, masks=True, used=False, polled=False):
    g = load("G")
    put(g, CS, 16)
    if used:
        put(g, g.symbols["g_motor_budget"]+48, 1)
        put(g, g.symbols["g_motor_budget"]+52, i+1)
    for field, value in [("committed", 1), ("hello_seen", 1), ("row", i)]:
        put(g, field, value)
    d = g.symbols["g_motor_test"]
    put(g, d, 3)  # WAIT_READ
    put(g, d+8, PROFILE)
    put(g, d+32, session, "Q")
    # Seed the ARMCC RT07 business struct at GW_FLOW_APPLY. Run the real
    # Gateway_PrepareDriveMasks function and verify its mask_epoch write.
    b = g.symbols["business"]
    put(g, b+0xbe8, 5 if masks else 0, "B")
    put(g, b+0xe0, 20)
    put(g, b+0xc28, 1)
    put(g, b+0xc10, (1 << 32)+i, "Q")
    put(g, b+0xd0, (1 << 32)+4096, "Q")
    put(g, b+0xf8, (1 << 32)+i+1, "Q")
    put(g, "boot_epoch_counter", session, "Q")
    p = g.symbols["response"]
    g.cpu.mem_write(p, result)
    assert g.call("GmReply", p, 1) == 0
    assert read(g, get(g, TXLEFT+8), SLOT) == result
    transfer(g, request, 2+rxne)
    if polled:
        g.call("MotorTest_Poll", 1)
    else:
        dest = RAM+0x4000
        assert g.call("GmTake", dest) == 1 and read(g, dest, SLOT) == request
        g.call("receive", dest, 1)
    if SHARED and get(g, d) == 12:
        assert get(g, b+0xc98, "Q") == 0
        assert get(g, "confirm_slot") == 1
    elif not get(g, d+4):
        assert get(g, b+0xc98, "Q") == (0 if i == 4095 else session) and get(g, d) == 4, (i, get(g, d))
        assert get(g, "confirm_slot") == 1
    return g


def motor(i, session, sample, ready):
    m = load("M")
    d = m.symbols["g_mr"]
    put(m, d, 4)
    put(m, d+24, session, "Q")
    put(m, "step", i)
    rec = d+32+i%24*48
    put(m, rec+4, sample, "H")
    put(m, rec+44, 12331)
    put(m, "last_cs", (sample+174) & 65535, "H")
    put(m, "have_cs", 1, "B")
    put(m, "spi_done", 1, "B")
    put(m, CS, 1 << 14)
    put(m, CCR1, (sample+9000) & 65535)
    for dt in (0, 7, 8):
        put(m, TIM2, (ready+dt) & 65535)
        m.call("MrPoll")
        assert get(m, d) == (5 if dt == 8 else 4)
    assert get(m, RXLEFT) == get(m, TXLEFT) == SLOT
    assert read(m, "tx", SLOT) == packet(i, session, 4)
    return m


def finish(m, data, tick):
    m.cpu.mem_write(m.symbols["rx"], data)
    put(m, TIM2, tick & 65535)
    put(m, RXLEFT, 0)
    put(m, TXLEFT, 0)
    put(m, SR, 130)
    put(m, DMAISR, 32)
    m.call("DMA1_Channel2_IRQHandler")
    m.call("MrPoll")
    assert get(m, "spi_active", "B")
    put(m, SR, 2)
    m.call("MrPoll")
    assert not get(m, "spi_active", "B")


def fetch(m, start):
    for offset in (0, 7, 8):
        put(m, TIM2, (start+offset) & 65535)
        m.call("MrPoll")
        assert get(m, "spi_active", "B") == (offset == 8)
    assert get(m, RXLEFT) == get(m, TXLEFT) == SLOT
    assert read(m, "tx", SLOT) == bytes(SLOT)


def stopped(m, fault):
    assert get(m, "g_mr") == 9 and get(m, m.symbols["g_mr"]+4) == fault
    assert not get(m, PWM) and not get(m, CCER) & 4096


def check_spi():
    request = packet(848, (50 << 32)+1, 4)
    for status, flags, error in [(130, 0, 7), (66, 0, 4), (34, 0, 4), (18, 0, 4),
                                 (2, 128, 3), (2, 2048, 3)]:
        g = load("G")
        g.call("arm")
        transfer(g, request, status, flags)
        assert get(g, "g_gm") == error and not get(g, "armed") and not get(g, "produced")
        assert get(g, "g_gm_failure") == error
    for channel, flag in ((2, 128), (3, 2048)):
        g = load("G")
        g.call("arm")
        cs(g, False)
        put(g, DMAISR, flag)
        g.call("GmDmaIRQ")
        assert get(g, "g_gm") == 3 and get(g, g.symbols["g_gm_failure"]+16) == flag
        m = motor(848, (50 << 32)+1, 62550, 65466)
        put(m, DMAISR, flag)
        m.call(f"DMA1_Channel{channel}_IRQHandler")
        stopped(m, 4)
        assert get(m, m.symbols["g_mr_failure"]+20) == flag
    for length in (0, SLOT-1, SLOT, SLOT+1, 64, 65):
        g = load("G")
        put(g, CS, 16)
        g.cpu.mem_write(g.symbols["response"], packet(848, (50 << 32)+1, 12))
        assert g.call("GmReply", g.symbols["response"], 1) == 0
        transfer(g, bytes(length))
        assert get(g, "g_gm") == (0 if length == SLOT else 5) and not get(g, "produced")
    for elapsed, rx, tx, flags, status, expected in [
        (90, 0, 0, 32, 2, (0, 1, 0)), (90, 1, 0, 0, 2, (1, 0, 0)),
        (599, 0, 0, 32, 130, (1, 0, 0)), (599, 0, 0, 32, 0, (1, 0, 0)),
        (600, 0, 0, 32, 130, (0, 0, 4)), (600, 0, 0, 32, 0, (0, 0, 4)),
        (90, 1, 0, 32, 2, (0, 0, 4)), (90, 0, 1, 32, 2, (0, 0, 4)),
        (90, 0, 0, 128, 2, (0, 0, 4)), (90, 0, 0, 2080, 2, (0, 0, 4)),
        (90, 0, 0, 32, 3, (0, 0, 4)), (90, 0, 0, 32, 34, (0, 0, 4)),
        (90, 0, 0, 32, 66, (0, 0, 4))]:
        m = motor(848, (50 << 32)+1, 62550, 65466)
        put(m, TIM2, (get(m, "spi_started", "H")+elapsed) & 65535)
        put(m, RXLEFT, rx)
        put(m, TXLEFT, tx)
        put(m, SR, status)
        put(m, DMAISR, flags)
        m.call("DMA1_Channel2_IRQHandler")
        m.call("finish_spi")
        assert (get(m, "spi_active", "B"), get(m, "spi_done", "B"),
                get(m, m.symbols["g_mr"]+4)) == expected
    print("PASS CS length, DMA, RXNE, TXE, BSY, error flags, timer wrap and 600 us timeout")


def check_dump(m, frozen):
    uart = 0x40013800
    put(m, uart+4, ord("F"))
    data = bytearray()
    for index in range(321):
        put(m, uart, 0xa0 if not index else 0x80)
        m.call("dump_poll")
        data.append(get(m, uart+4, "B"))
    assert data == frozen.hex().upper().encode()+b"\n"


def check_boundary(m, sample):
    put(m, TIM2, sample+10000)
    put(m, 0x4000000c, 2)
    put(m, 0x40000010, 2)
    m.call("TIM2_IRQHandler")
    assert get(m, "g_mr") == 6
    put(m, 0x40000410, 1)
    put(m, TIM2, sample+10006)
    m.call("TIM3_IRQHandler")
    assert bool(get(m, CCER) & 4096) == (not BENCH)
    assert bool(get(m, PWM)) == (not BENCH)
    for age in (10009, 10015):
        put(m, TIM2, sample+age)
        m.call("MrPoll")
    assert get(m, TXLEFT) == get(m, RXLEFT) == APPLIED
    assert read(m, "tx", 4)[2 if MG1125 else 3] == 8


def run_case(sample, ready, end, tail, captured):
    old = bytes.fromhex(captured)
    i, mode, kind, session, u = struct.unpack("<HBBQq", old[:20])
    assert old == legacy(i, session, 5, u, 0xc1)
    assert shift_crc(legacy(i, session, 4, 0, 0xc1))[20:].hex() == tail
    result = packet(i, session, 5, u)
    grant = packet(i, session, 12, u)
    request = packet(i, session, 4)
    bad = shift_crc(request)
    for rxne in (0, 1):
        g = gateway(i, session, bad, result, rxne, used=SHARED)
        assert get(g, g.symbols["g_motor_test"]+4) == 404
        assert not get(g, "confirm_slot") and not get(g, "armed")
        frozen = read(g, "g_gm_failure", 160)
        assert frozen[32:32+SLOT] == bad and frozen[96:96+SLOT] == result
        cs(g, False)
        cs(g, True)
        assert not get(g, "g_gm") and read(g, "g_gm_failure", 160) == frozen
        g = gateway(i, session, request, result, rxne)
        assert read(g, get(g, TXLEFT+8), SLOT) == grant
        transfer(g, bytes(SLOT))
        assert get(g, "g_gm") == 0 and get(g, "confirm_slot") == 0
        assert g.call("GmTake", RAM+0x4000) == 0 and read(g, "tx", SLOT) == bytes(SLOT)
    g = gateway(i, session, request, result, masks=False)
    assert get(g, g.symbols["g_motor_test"]+4) == 409 and not get(g, "confirm_slot")
    m = motor(i, session, sample, ready)
    finish(m, result, end)
    assert get(m, "g_mr") == 5 and get(m, CCR1) == (sample+9000) & 65535
    if not BENCH:
        put(m, PWM, 715)  # the previous row may still be driving
        put(m, CCER, 4096)
    put(m, CS, 0)
    put(m, TIM2, sample+8999)
    m.call("MrPoll")
    assert get(m, "g_mr") == 5 and get(m, PWM) == (0 if BENCH else 715)
    put(m, TIM2, sample+9000)
    put(m, 0x4000000c, 2)
    put(m, 0x40000010, 2)
    m.call("TIM2_IRQHandler")
    stopped(m, 12)
    m = motor(i, session, sample, ready)
    if SHARED:
        put(m, "resent_row", i+1)
    finish(m, shift_crc(result), end)
    stopped(m, 5)
    frozen = read(m, "g_mr_failure", 160)
    assert frozen[32:32+SLOT] == shift_crc(result) and frozen[96:96+SLOT] == request
    m.cpu.mem_write(m.symbols["rx"], bytes(64))
    m.call("stop", 4)
    assert read(m, "g_mr_failure", 160) == frozen
    check_dump(m, frozen)
    for wrong in (shift_crc(grant), result, packet(i, session, 12, u+1),
                  packet(i-1, session, 12, u), packet(i, session+1, 12, u),
                  packet(i, session, 12, u, 0xc1), packet(i, session, 11)):
        m = motor(i, session, sample, ready)
        finish(m, result, end)
        fetch(m, end+100)
        if SHARED and (wrong == shift_crc(grant) or
                       (MG1125 and wrong in (packet(i, session+1, 12, u), packet(i, session, 12, u, 0xc1)))):
            put(m, "resent_row", i+1)
        finish(m, wrong, end+230)
        stopped(m, 5)
    for age in (3300, 8999, 9000):
        m = motor(i, session, sample, ready)
        finish(m, result, end)
        fetch(m, sample+age-130)
        finish(m, grant, sample+age)
        if age == 9000:
            stopped(m, 12)
        else:
            assert get(m, "g_mr") == 10 and get(m, CCR1) == (sample+10000) & 65535
            rec = m.symbols["g_mr"]+32+i%24*48
            assert get(m, rec+32, "q") == u and get(m, rec+12, "H") == sample+age
            check_boundary(m, sample)
    print("PASS row", i+1, "shifted CRC, missing/wrong grant, mask failure, freeze and deadline")


def service(g, data, now=3):
    transfer(g, data)
    assert not get(g, "g_gm")
    g.call("MotorTest_Poll", now)
    assert get(g, "consumed") == get(g, "produced")
    return get(g, "g_motor_test")


def do_retry(i, session, u, damage, sample=12500, injected=False, second=None,
             launch=3400, checked=4050):
    # Cross-connect the M/G DMA buffers. The first request and repeated
    # request share the original sample clock and the real mask state.
    end = sample+3050
    m = motor(i, session, sample, sample+2930)
    result = packet(i, session, 5, u)
    grant = packet(i, session, 12, u)
    request = read(m, "tx", SLOT)
    if 4 in damage and not injected:
        request = shift_crc(request)
    g = gateway(i, session, request, result, polled=True)
    b = g.symbols["business"]
    budget = g.symbols["g_motor_budget"]
    sent = get(m, m.symbols["g_mr"]+32+i%24*48+8, "H")
    if 4 in damage:
        assert get(g, "g_motor_test") == 12 and get(g, b+0xc98, "Q") == 0
    else:
        assert get(g, "g_motor_test") == 4 and get(g, b+0xc98, "Q") == (0 if i == 4095 else session)
    finish(m, shift_crc(result) if 5 in damage and not injected else result, end)
    assert get(m, "g_mr") == 5 and not get(m, PWM)
    fetch(m, end+100)
    slot = read(g, "tx", SLOT)
    assert slot == (packet(i, session, 13) if 4 in damage else grant)
    transfer(g, read(m, "tx", SLOT))
    assert not get(g, "confirm_slot") and get(g, "produced") == 1
    if (12 in damage and not injected) or second == "slot":
        slot = shift_crc(slot)
    finish(m, slot, end+230)
    if second == "slot":
        stopped(m, 5)
        return
    assert get(m, "g_mr") == 5 and get(m, CCR1) == (sample+9000) & 65535
    assert not get(m, "resend_count") and get(m, "read_stage", "B") == 3
    put(m, TIM2, end+329)
    m.call("MrPoll")
    assert not get(m, "spi_active", "B")
    put(m, TIM2, sample+launch)
    m.call("MrPoll")
    if launch >= 7500:
        stopped(m, 12)
        assert not get(m, "resend_count") and not get(m, "spi_active", "B")
        return
    reason = 4 if 4 in damage else damage[0]
    replay = read(m, "tx", SLOT)
    assert replay == packet(i, session, 14, reason)
    assert get(m, "resend_count") == 1 and get(m, "resent_row") == i+1
    if second == "bad_request":
        assert service(g, shift_crc(replay)) == 8
        return
    if second == "unexpected_reason":
        assert service(g, packet(i, session, 14, 4 if reason != 4 else 5)) == 8
        return
    assert service(g, replay, launch//1000) == (3 if reason == 4 else 13)
    assert get(g, budget+48) == 1 and get(g, budget+52) == i+1
    assert get(g, budget+44) == reason and get(g, budget+40) == 16
    assert get(g, "phase_started") == 0
    assert read(g, "tx", SLOT) == result
    finish(m, bytes(SLOT), sample+launch+125)
    assert get(m, m.symbols["g_mr"]+32+i%24*48+8, "H") == sent
    if second == "duplicate":
        assert service(g, replay) == 8 and get(g, budget+48) == 1
        return
    for delta in (225, 232, 233):
        put(m, TIM2, sample+launch+delta)
        m.call("MrPoll")
        assert get(m, "spi_active", "B") == (delta == 233)
    req = read(m, "tx", SLOT)
    assert req == packet(i, session, 4)
    if second == "read":
        assert service(g, shift_crc(req)) == 8 and get(g, budget+48) == 1
        return
    assert service(g, req, (launch+360)//1000) == 4
    assert get(g, b+0xc98, "Q") == (0 if i == 4095 else session) and read(g, "tx", SLOT) == grant
    if second == "result":
        result = shift_crc(result)
    if second == "conflict":
        result = packet(i, session, 5, u+1)
    finish(m, result, sample+launch+360)
    if second in ("result", "conflict"):
        stopped(m, 5)
        return
    fetch(m, sample+checked-130)
    transfer(g, read(m, "tx", SLOT))
    finish(m, shift_crc(grant) if second == "grant" else grant, sample+checked)
    if second == "grant":
        stopped(m, 5)
        return
    if checked >= 9000:
        stopped(m, 12)
        return
    rec = m.symbols["g_mr"]+32+i%24*48
    assert get(m, "g_mr") == 10 and get(m, CCR1) == (sample+10000) & 65535
    assert get(m, rec+32, "q") == u and get(m, rec+12, "H") == (sample+checked) & 65535
    assert get(m, "resend_count") == get(g, budget+48) == 1
    assert get(g, g.symbols["g_gm"]+4) == 5 and get(g, "row") == get(m, "step") == i
    check_boundary(m, sample)
    receipt = read(m, "tx", APPLIED)
    assert receipt[:SLOT-4] == packet(i, session, 8, u)[:-4]
    if i != 4095:  # final shutdown requires the physical peer session
        put(g, "sample_tick", sample, "H")
        put(g, g.symbols["g_motor_test"]+520+8*(i%24), u, "q")
        assert service(g, receipt, 10) == 5, (get(g, g.symbols["g_motor_test"]+4), i)
        assert get(g, "row") == i+1 and get(g, b+0xc98, "Q") == 0
        assert get(g, b+0xbe8, "B") == 6  # GW_FLOW_MAINTENANCE
        assert service(g, receipt, 11) == 8 and get(g, "row") == i+1


def check_measurement():
    i, session = 127, (41 << 32)+9
    m, g = load("M"), load("G")
    d, a = m.symbols["g_mr"], g.symbols["g_motor_test"]
    put(m, "step", i)
    put(m, d, 3)
    put(m, d+24, session, "Q")
    put(m, TIM2, 100)
    put(m, CCR1, 9000)
    put(m, CS, 1 << 14)
    m.call("MrPoll")
    y = read(m, "tx", MEAS)
    put(g, a, 5)
    put(g, a+8, PROFILE)
    put(g, a+32, session, "Q")
    for field, value in [("committed", 1), ("hello_seen", 1), ("row", i)]:
        put(g, field, value)
    g.call("arm")
    assert service(g, y if BENCH else y[:-1]+bytes([y[-1]^1]), 1) == 10
    finish(m, bytes(MEAS), 235)
    for t in (340, 348):
        put(m, TIM2, t)
        m.call("MrPoll")
    notice = read(g, "tx", SLOT)
    assert notice == packet(i, session, 11)
    assert service(g, read(m, "tx", SLOT), 1) == 11
    finish(m, notice, 475)
    assert get(m, d) == 3 and get(m, "resent_row") == i+1
    put(m, TIM2, 585)
    m.call("MrPoll")
    assert read(m, "tx", MEAS) == y
    finish(m, bytes(MEAS), 720)
    # Model the completed computation. Keep both endpoints' real counters.
    assert get(g, g.symbols["g_motor_budget"]+52) == i+1
    put(g, a, 3)
    for t in (2860, 2868):
        put(m, TIM2, t)
        m.call("MrPoll")
    assert service(g, shift_crc(read(m, "tx", SLOT))) == 8
    finish(m, shift_crc(packet(i, session, 5, 123)), 3010)
    stopped(m, 5)
    assert get(m, "resend_count") == get(g, g.symbols["g_motor_budget"]+48) == 1
    print("PASS identical MEAS retransmission exhausts both budgets before READ/RESULT")


def check_wire():
    for role in ("G", "M"):
        im = load(role)
        for offset in range(4):
            p = RAM+0x4000+offset
            data = bytes((x*103+offset*7) % 256 for x in range(64))
            im.cpu.mem_write(p, data)
            for size in range(65):
                assert im.call("MrCrc", p, size) == zlib.crc32(data[:size])
            im.call("MrPut64", p, 0, 0x103090ef, 0xf0dc4567)
            assert read(im, p, 8) == bytes.fromhex("ef9030106745dcf0")
    print("PASS both ARM images CRC lengths 0..64 and all byte alignments")


def check_replay_rejections():
    i, s, sample = 848, (50 << 32)+1, 12500
    result = packet(i, s, 5, 1234)
    # Mix metadata faults and CRC faults. A bad CRC cannot excuse a bad header.
    for buf in (packet(i+1, s, 5), packet(i, s+1, 5), packet(i, s, 5, 0, 0xd1),
                packet(i, s, 12), packet(i, s, 13), packet(i, s, 14)):
        m = motor(i, s, sample, sample+2930)
        if MG1125:
            put(m, "resent_row", i+1)  # no second chance for a failed context CRC
        finish(m, shift_crc(buf), sample+3050)
        stopped(m, 5)
        assert not get(m, "resend_count")
    for buf in (packet(i-1, s, 4), packet(i, s+1, 4), packet(i, s, 4, 0, 0xd1)):
        g = gateway(i, s, shift_crc(buf), result, used=MG1125)
        assert get(g, "g_motor_test") == 8 and get(g, g.symbols["g_motor_budget"]+48) == int(MG1125)
    m = motor(i, s, sample, sample+2930)
    finish(m, packet(i, s, 5, 2**62), sample+3050)
    stopped(m, 7)
    g = gateway(i, s, packet(i, s, 4), result)
    transfer(g, bytes(SLOT))
    assert service(g, packet(i, s, 14, 5), 9) == 8
    # A CONFIRM CRC fault after a previous measurement retry is terminal.
    m = motor(i, s, sample, sample+2930)
    put(m, "resent_row", i+1)
    finish(m, result, sample+3050)
    fetch(m, sample+3150)
    finish(m, shift_crc(packet(i, s, 12, 1234)), sample+3280)
    stopped(m, 5)
    # Reject a measurement request accepted early if actual resend slips to 2 ms.
    for age in (1999, 2000):
        m = motor(i, s, sample, sample+1660)
        finish(m, packet(i, s, 11), sample+1780)
        put(m, TIM2, sample+age)
        m.call("MrPoll")
        if age == 2000:
            stopped(m, 12)
        else:
            assert get(m, TXLEFT) == MEAS and get(m, "spi_active", "B")
    print("PASS identity+CRC faults, range, late G request, shared budget and 1999/2000 us")


def check_shared():
    check_wire()
    check_replay_rejections()
    check_measurement()
    for _, _, _, _, captured in CASES:
        i, _, _, s, u = struct.unpack("<HBBQq", bytes.fromhex(captured)[:20])
        for damage in [(4,), (5,), (4, 5), (12,)]:
            do_retry(i, s, u, damage)
        print("PASS row", i+1, "READ, RESULT, simultaneous READ+RESULT, CONFIRM recovered")
    for damage in [(4,), (5,), (12,)]:
        for second in ("bad_request", "unexpected_reason", "duplicate", "read",
                       "result", "conflict", "grant"):
            do_retry(i, s, u, damage, second=second)
    for damage in [(4,), (5,)]:
        do_retry(i, s, u, damage, second="slot")
    do_retry(i, s, u, (5,), launch=7499, checked=8999)
    do_retry(i, s, u, (4,), launch=7500)
    do_retry(i, s, u, (12,), launch=7499, checked=9000)
    if BENCH:
        for index, kind in [(255, 4), (383, 5), (511, 12), (4095, 12)]:
            do_retry(index, s, u, (kind,), injected=True)
    print("PASS second faults, duplicate requests, disagreement, 7499/7500 and 8999/9000 us")


def check_cs33():
    # MG1125 drive session 13/1. Model the two sampled low interrupts,
    # without assuming anything about the physical edges between them.
    i, session = 32, (13 << 32) + 1
    request = bytes.fromhex("2000040000000000000000329ea067")
    result = bytes.fromhex("200005374c60f9000000006ef2a831")
    received = bytes.fromhex("200000000000000000000000000000")
    assert request == packet(i, session, 4)
    assert result == packet(i, session, 5, 0xf9604c37)
    g = load("G")
    for key, val in [("committed", 1), ("hello_seen", 1), ("row", i), ("g_motor_test", 3), (CS, 16)]:
        put(g, key, val)
    g.cpu.mem_write(g.symbols["response"], result)
    assert g.call("GmReply", g.symbols["response"], 1) == 0
    cs(g, False)
    put(g, SR, 128)
    put(g, TXLEFT, 63)
    cs(g, False)
    snapshot = struct.pack("<8I", 2, 0, 0, 128, 0, 65, 63, 0) + bytes(128)
    assert read(g, "g_gm_failure", 160) == snapshot
    g.call("MotorTest_Poll", 3)
    assert get(g, "g_gm") == 2 and get(g, g.symbols["g_motor_test"]+4) == 414
    assert not get(g, "produced") and not get(g, "confirm_slot")
    m = motor(i, session, 20286, 23188)
    finish(m, received, 23325)
    stopped(m, 5)
    assert not get(m, "resend_count")
    print("PASS row 33 repeated CS-low event, 160-byte snapshot, G 2/414, M 5, PWM off")

    # Same request with a clean CS pair and undamaged reply.
    g = gateway(i, session, request, result, polled=True)
    m = motor(i, session, 20286, 23188)
    finish(m, result, 23325)
    fetch(m, 23425)
    grant = read(g, "tx", SLOT)
    assert grant == packet(i, session, 12, 0xf9604c37)
    transfer(g, bytes(SLOT))
    finish(m, grant, 23560)
    assert get(m, "g_mr") == 10 and not get(m, "resend_count")
    print("PASS row 33 clean CS and valid frames reach WAIT_APPLY without retry")


def check_mg1125():
    from unicorn import UC_HOOK_MEM_READ, UC_HOOK_MEM_WRITE
    from unicorn.arm_const import UC_ARM_REG_SP

    # Run the real clock and GPIO initialization, emulating HSE/PLL ready
    # and the hardware SWS bits. Stop at the SPI1 CR1 write, before ADC init.
    m = load("M")
    rcc = 0x40021000
    m.cpu.mem_map(rcc, 0x2000)
    put(m, rcc, (1 << 17) | (1 << 25))
    control = []

    def on_read(cpu, access, address, size, value, data):
        cfg = get(m, rcc+4)
        if cfg & 3 == 2:
            put(m, rcc+4, cfg | 8)

    def on_write(cpu, access, address, size, value, data):
        control.append(value)
        cpu.emu_stop()

    m.cpu.hook_add(UC_HOOK_MEM_READ, on_read, begin=rcc+4, end=rcc+4)
    m.cpu.hook_add(UC_HOOK_MEM_WRITE, on_write, begin=SR-8, end=SR-8)
    m.cpu.reg_write(UC_ARM_REG_SP, RAM+0x4f00)
    m.cpu.emu_start(m.symbols["MrInit"] | 1, 0x0800ff00, count=200000)
    assert control == [0x36c], control
    assert get(m, rcc+4) == (7 << 18 | 1 << 16 | 4 << 8 | 2 << 14 | 10)
    assert 72000000 >> (1+((control[0] >> 3) & 7)) == 1125000
    print("PASS M MrInit, 72 MHz APB2, SPI1 CR1=0x036c, /64, 1.125 MHz nominal")

    # Assert actual MODE/CNF bits, including the unchanged M CS, PWM-safe
    # idle level configuration, UART and direction outputs.
    af = 9 if GPIO10 else 11
    assert (get(m, 0x40010c00) & 0xfffff0f0) == (0x44040020 | af << 20 | af << 12)
    assert get(m, 0x40010804) & 0xff000ff0 == 0x280004b0
    assert get(m, 0x40010c04) & 0x00ff0000 == 0x00220000
    g = load("G")
    g.cpu.mem_map(rcc, 0x2000)
    g.cpu.mem_map(0xe000e000, 0x2000)
    put(g, CS, 16)
    assert g.call("GmInit") == 0
    assert get(g, 0x40010800) >> 16 == (0x4048 | af << 8)
    assert get(g, 0x40010c04) & 15 == (1 if GPIO10 else 3)
    assert get(g, SR-8) == 0x40  # enabled mode-0 slave with hardware NSS
    for reg in (0x40010400, 0x40010408, 0x4001040c):
        assert get(g, reg) & 16  # EXTI4 enabled, rising and falling
    print("PASS G/M SCK MOSI MISO READY", 10 if GPIO10 else 50,
          "MHz, PA15 CS 2 MHz, mode-0 slave, both CS edges enabled")
    i, s, u = 3923, (9 << 32)+2, -0x127bd6086
    for role in ("G", "M"):
        im = load(role)
        p = RAM+0x4000

        def valid(frame, kind, session=s, step=i, profile=PROFILE):
            im.cpu.mem_write(p, frame.ljust(64, b"\xa5"))
            return im.call("MrValidProfile", p, kind, session & 0xffffffff, session >> 32,
                           step, 0, profile)

        for kind in (1, 2, 7, 9, 10):
            sess = 0 if kind == 1 else s
            seq = 988 if kind == 10 else 0
            im.call("MrFrameProfile", p, kind, sess & 0xffffffff, sess >> 32, seq, 0, PROFILE)
            im.call("MrSealFor", p, 0, sess & 0xffffffff, sess >> 32)
            frame = read(im, p, 64)
            body = struct.pack("<2sBBIQQII", b"MG", 2, kind, 64, sess, seq, PROFILE, 2)+bytes(28)
            assert frame == body+struct.pack("<I", zlib.crc32(body))
            assert valid(frame, kind, sess, seq)
            assert not valid(frame, kind, sess, seq, PROFILE-1)
        for kind in (4, 5, 11, 12, 13, 14):
            frame = packet(i, s, kind, u if kind in (5, 12) else 0)
            assert len(frame) == 15 and valid(frame, kind)
            assert not valid(frame, kind, s+1) and not valid(frame, kind, s+(1 << 32))
            assert not valid(frame, kind, step=i+1)
            assert not valid(frame, kind, profile=PROFILE-1)
            assert valid(frame, kind)  # switch the CRC context back
            for bit in range(len(frame)*8):
                wrong = bytearray(frame)
                wrong[bit//8] ^= 1 << (bit % 8)
                assert not valid(bytes(wrong), kind), (role, kind, bit)
        for step in (0, 255, 256, 4095, 4096):
            assert valid(packet(step, s, 5, u), 5, step=step) == int(step < 4096)
    print("PASS startup 64 B, opposite contexts, step bounds, 1440 single-bit short-frame errors")

    # A stale context fails the bound CRC. At most one retry can follow.
    for old_session, mode in ((s+1, MODE), (s, MODE ^ 3)):
        m = motor(i, s, 1000, 3900)
        finish(m, packet(i, old_session, 5, u, mode), 4030)
        assert get(m, "g_mr") == 5 and get(m, "read_stage", "B") == 1
        fetch(m, 4130)
        finish(m, packet(i, old_session, 12, u, mode), 4260)
        stopped(m, 5)
        g = gateway(i, s, packet(i, old_session, 4, 0, mode), packet(i, s, 5, u))
        assert get(g, "g_motor_test") == 12 and read(g, "tx", SLOT) == packet(i, s, 13)
        transfer(g, bytes(SLOT))
        assert service(g, packet(i, old_session, 14, 4, mode)) == 8
    print("PASS stale mode/session cannot grant, apply, or authorize a replay")

    # Real M DMA payloads, including two 16-bit timestamps spanning wrap.
    for state, kind, body in [
        (3, 3, struct.pack("<iiH", -23, 42, 65530)),
        (7, 8, struct.pack("<qHiIH", u, 9994, -600, 12329, 3401))]:
        m = load("M")
        d = m.symbols["g_mr"]
        rec = d+32+i%24*48
        put(m, d, state)
        put(m, d+24, s, "Q")
        put(m, "step", i)
        put(m, rec+4, 65530, "H")
        put(m, rec+12, 3401, "H")
        put(m, rec+14, 9994, "H")
        m.cpu.mem_write(rec+20, struct.pack("<iiiqII", -23, 42, -600, u, 0, 12329))
        put(m, TIM2, 120 if kind == 3 else 10004)
        m.call("MrPoll")
        data = struct.pack("<HB", i, kind)+body
        data += struct.pack("<I", zlib.crc32(struct.pack("<QB", s, MODE)+data))
        assert get(m, RXLEFT) == get(m, TXLEFT) == len(data)
        assert read(m, "tx", len(data)) == data
    print("PASS M MEAS=17 B and APPLIED=27 B match independent packed reference")
    # Same failure class as row 3924: CS high while the slave remains busy.
    g = load("G")
    g.call("arm")
    transfer(g, shift_crc(packet(i, s, 4)), 128, 0x55000)
    assert get(g, "g_gm") == 7 and not get(g, "produced") and not get(g, "armed")
    assert get(g, g.symbols["g_gm_failure"]+28) == SLOT
    print("PASS persistent BSY retains the SPI 7 stop, no automatic recovery")
    do_retry(i, s, u, (4, 5), sample=62000)
    print("PASS G/M paired retry, 16-bit timer wrap, PWM and duplicate receipt rejection")


def measure_clean_path():
    # Identical register events and polling schedule for Guard and Shared.
    # Instruction counts exclude idle polls, DMA latency and physical IRQ entry.
    i, s, u = 848, (50 << 32)+1, -2**32
    m = motor(i, s, 1000, 3900)
    result = packet(i, s, 5, u)
    g = gateway(i, s, read(m, "tx", SLOT), result, polled=True)
    finish(m, result, 4020)
    fetch(m, 4120)
    grant = read(g, "tx", SLOT)
    transfer(g, read(m, "tx", SLOT))
    finish(m, grant, 4250)
    assert get(m, "g_mr") == 10 and get(g, "g_motor_test") == 4
    assert get(g, g.symbols["g_gm"]+4) == 2
    assert not get(m, "resend_count") and not get(g, g.symbols["g_motor_budget"]+48)
    print(TARGET, "clean read+grant, 2 transfers, Thumb instructions G", g.total, "M", m.total)


if __name__ == "__main__":
    if "--cost" in sys.argv:
        measure_clean_path()
        sys.exit()
    if MG1125:
        check_mg1125()
        if not BENCH:
            check_cs33()
    if SHARED:
        check_shared()
    check_spi()
    for case in CASES:
        run_case(*case)
