"""Four-node ARM Cortex-M3 Unicorn co-simulation for Research 3 v4.5.

Directly executes the compiled Thumb-2 ELF machine code of G.elf, P1.elf, and P2.elf
alongside an exact MG1125 GPIO10 M-board actuator simulator:
  1. 128-bit signed feedback accumulator boundary tests (incl. 68-71 bit sums).
  2. 4096-step real inverted pendulum trajectory replay with per-step u_k, X_k^obs,
     and MAC invariant verification against an independent pure-Python oracle.
  3. 22 single-board malicious tampering & missing-frame tests (Stage 0, Rounds 1/2,
     Rounds 4/5, and final step k=N): 22/22 immediate ABORT, 0 bad commands to M.
  4. 0xA5 stack painting high-water mark measurement on G/P1/P2 + wire byte and
     Thumb-2 instruction budget accounting.
  5. Warm-start (b_warm=1) protocol and tamper-detection verification.
"""
import argparse
import json
from pathlib import Path
import struct
import sys
import time
import zipfile

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_SP

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests"))
sys.path.insert(0, str(ROOT / "tools"))
from receipt_reference import nearest

P = (1 << 255) - 19
SCALE = 65536
FLASH_BASE = 0x08000000
FLASH_SIZE = 65536
RAM_BASE = 0x20000000
RAM_SIZE = 20480
STACK_SIZE = 4096
STACK_TOP = RAM_BASE + RAM_SIZE
STACK_BOTTOM = STACK_TOP - STACK_SIZE
RET_SENTINEL = FLASH_BASE + 0xFF00

# Message tags / flags / error codes matching Common/r3_v45_types.h
R3_MSG_ABORT = 0xE0
R3_MSG_DONE = 0xE1
R3_FLAG_MISSING_PEER = 0x02

R3_PEER_DONE = 11
R3_PEER_ABORTED = 12
R3_GW_DONE = 8
R3_GW_ABORTED = 9

R3_OK = 0
R3_ERR_TAG = -3
R3_ERR_MISSING_PEER = -7
R3_ERR_GATE0 = -8
R3_ERR_GATE1 = -9
R3_ERR_GATE2_MAC = -10
R3_ERR_GATE2_ALPHA = -11

# Verified ARM EABI offsets from Common/r3_v45_types.h
PEER_OFF_X_OBS = 1632
PEER_OFF_GAMMA_X_OBS = 1696
PEER_OFF = {
    0: {"step": 2436, "phase": 2441, "last_error": 2450, "tx_bytes": 2452, "rx_bytes": 2456},
    1: {"step": 3108, "phase": 3113, "last_error": 3122, "tx_bytes": 3124, "rx_bytes": 3128},
}
GW_OFF = {
    "last_u_q32": 2272,
    "last_a_q32": 2280,
    "last_d_q16": 2288,
    "step": 2300,
    "precomputed_step": 2304,
    "phase": 2306,
    "last_error": 2309,
    "delivered_commands": 2312,
    "tx_bytes": 2316,
    "rx_bytes": 2320,
}


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def resign_frame(frame: bytes) -> bytes:
    """Recompute valid CRC16 after malicious payload modification."""
    body = frame[:-2]
    return body + struct.pack(">H", crc16_ccitt_false(body))


def tamper_frame_elem(frame: bytes, elem_idx: int, delta: int = 1) -> bytes:
    """Modify canonical field element elem_idx by +delta mod P with valid CRC16."""
    off = 8 + 32 * elem_idx
    val = int.from_bytes(frame[off:off + 32], "big")
    new_val = (val + delta) % P
    mut = bytearray(frame)
    mut[off:off + 32] = new_val.to_bytes(32, "big")
    return resign_frame(bytes(mut))


def rr_pow2_py(x: int, shift: int) -> int:
    """Exact away-from-zero half-value rounding rr(x, 2^shift)."""
    half = 1 << (shift - 1)
    if x >= 0:
        return (x + half) >> shift
    return -((-x + half) >> shift)


def mr_drive_pwm(u_q32: int, supply_mv: int = 12000) -> int:
    """Exact MG1125 GPIO10 M-board MrDrivePwm actuator quantization."""
    # Mirrors motor/REMOTE/motor_remote.h: voltage = u_q32 / 2^32, pwm = round(voltage * 7200 / (supply_mv / 1000))
    num = u_q32 * 7200000
    den = supply_mv * (1 << 32)
    if num >= 0:
        pwm = (num + den // 2) // den
    else:
        pwm = -((-num + den // 2) // den)
    return max(-7200, min(7200, pwm))


def mr_applied_q32(pwm: int, supply_mv: int = 12000) -> int:
    """Exact G-side receipt conversion matching motor_test.c:638."""
    num = pwm * supply_mv * (1 << 32)
    return int(num / 7200000) if num >= 0 else -((-num) // 7200000)


# ---- Pure-Python ChaCha20 matching Common/wire_identity.c ----
def _rotl32(v, n):
    return ((v << n) & 0xFFFFFFFF) | (v >> (32 - n))


def _qr(st, a, b, c, d):
    st[a] = (st[a] + st[b]) & 0xFFFFFFFF; st[d] = _rotl32(st[d] ^ st[a], 16)
    st[c] = (st[c] + st[d]) & 0xFFFFFFFF; st[b] = _rotl32(st[b] ^ st[c], 12)
    st[a] = (st[a] + st[b]) & 0xFFFFFFFF; st[d] = _rotl32(st[d] ^ st[a], 8)
    st[c] = (st[c] + st[d]) & 0xFFFFFFFF; st[b] = _rotl32(st[b] ^ st[c], 7)


def chacha20_block(key: bytes, nonce: bytes, counter: int) -> bytes:
    const = (0x61707865, 0x3320646E, 0x79622D32, 0x6B206574)
    kw = struct.unpack("<8I", key)
    nw = struct.unpack("<3I", nonce)
    init = list(const) + list(kw) + [counter & 0xFFFFFFFF] + list(nw)
    x = init[:]
    for _ in range(10):
        _qr(x, 0, 4, 8, 12); _qr(x, 1, 5, 9, 13); _qr(x, 2, 6, 10, 14); _qr(x, 3, 7, 11, 15)
        _qr(x, 0, 5, 10, 15); _qr(x, 1, 6, 11, 12); _qr(x, 2, 7, 8, 13); _qr(x, 3, 4, 9, 14)
    out = [(x[i] + init[i]) & 0xFFFFFFFF for i in range(16)]
    return struct.pack("<16I", *out)


def sample_ell_py(key_mask: bytes, step: int) -> list[int]:
    nonce = b"R3" + bytes([0x03, 0x00]) + step.to_bytes(8, "little")
    blk = chacha20_block(key_mask, nonce, 1)
    u0, u1 = struct.unpack_from("<2H", blk, 0)
    return [u0 - 32768, u1 - 32768]


def load_real_trace_4096() -> list[tuple[int, int, int]]:
    """Read real 4096-step inverted pendulum trace from docs/results evidence.zip."""
    from decimal import Decimal
    zip_path = ROOT / "docs/results/live52-cplus-20261222/evidence.zip"
    with zipfile.ZipFile(zip_path) as z:
        lines = z.read("reference/trace.log").decode("ascii").splitlines()
    samples = []
    for line in lines:
        if not line or line.startswith("G "):
            continue
        row, pos, angle, volt = line.split(",")
        assert int(row) == len(samples) + 1
        raw = [int(Decimal(x) * 1000) for x in (pos, angle, volt)]
        vals = [nearest(x * SCALE, sc) for x, sc in zip(raw, (1000000, 5729578, 10000))]
        samples.append((vals[0], vals[1], vals[2]))
    assert len(samples) == 4096
    return samples


class BoardVM:
    """Isolated ARM Cortex-M3 Unicorn VM executing a real linked STM32F103 ELF."""

    def __init__(self, elf_path: Path, name: str):
        self.name = name
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.cpu.mem_map(FLASH_BASE, FLASH_SIZE)
        self.cpu.mem_map(RAM_BASE, RAM_SIZE)
        with elf_path.open("rb") as f:
            elf = ELFFile(f)
            for s in elf.iter_sections():
                if (s["sh_flags"] & 2) and s["sh_type"] == "SHT_PROGBITS":
                    self.cpu.mem_write(s["sh_addr"], s.data())
            self.symbols = {
                s.name: s["st_value"]
                for s in elf.get_section_by_name(".symtab").iter_symbols()
                if s.name
            }
        self.ebss = self.symbols["_ebss"]
        assert self.ebss + 1024 <= STACK_BOTTOM, f"{name}: insufficient gap before 4 KB stack"
        # Scratch area safely between _ebss and 0x20004000 (never overlaps .bss or 4 KB stack)
        self.scratch = (self.ebss + 63) & ~31
        self.paint_stack()
        self.instructions = 0
        self._hook = None

    def paint_stack(self):
        self.cpu.mem_write(STACK_BOTTOM, bytes([0xA5]) * STACK_SIZE)

    def peak_stack_bytes(self) -> int:
        mem = bytes(self.cpu.mem_read(STACK_BOTTOM, STACK_SIZE))
        for i, b in enumerate(mem):
            if b != 0xA5:
                return STACK_SIZE - i
        return 0

    def enable_icount(self, enable: bool):
        if enable and self._hook is None:
            def _cb(_uc, _addr, _size, _ud):
                self.instructions += 1
            self._hook = self.cpu.hook_add(UC_HOOK_CODE, _cb)
            self.cpu.ctl_flush_tb()
        elif not enable and self._hook is not None:
            self.cpu.hook_del(self._hook)
            self._hook = None
            self.cpu.ctl_flush_tb()

    def call(self, func: str, *args, max_insns: int = 5_000_000) -> int:
        cpu = self.cpu
        sp = STACK_TOP
        extra = max(0, len(args) - 4)
        if extra:
            # AAPCS requires 8-byte SP alignment at public function entry
            frame_sz = ((extra * 4) + 7) & ~7
            sp -= frame_sz
            for idx in range(extra):
                cpu.mem_write(sp + 4 * idx, struct.pack("<I", args[4 + idx] & 0xFFFFFFFF))
        cpu.reg_write(UC_ARM_REG_SP, sp)
        cpu.reg_write(UC_ARM_REG_LR, RET_SENTINEL | 1)
        for idx in range(min(4, len(args))):
            cpu.reg_write(UC_ARM_REG_R0 + idx, args[idx] & 0xFFFFFFFF)
        self.instructions = 0
        cpu.emu_start(self.symbols[func] | 1, RET_SENTINEL, count=max_insns)
        pc = cpu.reg_read(UC_ARM_REG_PC)
        assert pc == RET_SENTINEL, f"{self.name}.{func} did not return cleanly (PC=0x{pc:08x})"
        r0 = cpu.reg_read(UC_ARM_REG_R0)
        return r0 - (1 << 32) if (r0 & 0x80000000) else r0

    def read_field(self, addr: int) -> int:
        return int.from_bytes(self.cpu.mem_read(addr, 32), "little")

    def write_field(self, addr: int, val: int):
        self.cpu.mem_write(addr, (val % P).to_bytes(32, "little"))

    def read_u8(self, addr: int) -> int:
        return self.cpu.mem_read(addr, 1)[0]

    def read_i8(self, addr: int) -> int:
        v = self.cpu.mem_read(addr, 1)[0]
        return v - 256 if v >= 128 else v

    def read_u16(self, addr: int) -> int:
        return struct.unpack("<H", self.cpu.mem_read(addr, 2))[0]

    def read_u32(self, addr: int) -> int:
        return struct.unpack("<I", self.cpu.mem_read(addr, 4))[0]

    def read_i64(self, addr: int) -> int:
        return struct.unpack("<q", self.cpu.mem_read(addr, 8))[0]


class FourNodeSystem:
    """Runs G.elf, P1.elf, P2.elf Thumb-2 code + MG1125 M-board simulator."""

    def __init__(self, target: str, fixture: dict):
        self.fixture = fixture
        self.g = BoardVM(ROOT / f"Gateway/Build/{target}/G.elf", "G")
        self.p1 = BoardVM(ROOT / f"P1/Build/{target}/P1.elf", "P1")
        self.p2 = BoardVM(ROOT / f"P2/Build/{target}/P2.elf", "P2")
        self.g_st = self.g.symbols["g_r3_gateway"]
        self.p1_st = self.p1.symbols["g_r3_peer"]
        self.p2_st = self.p2.symbols["g_r3_peer"]

        self.g_buf0 = self.g.scratch
        self.g_buf1 = self.g.scratch + 160
        self.g_buf2 = self.g.scratch + 320
        self.g_len = self.g.scratch + 480
        self.g_aux = self.g.scratch + 512

        self.p1_tx = self.p1.scratch
        self.p1_rx = self.p1.scratch + 160
        self.p1_len = self.p1.scratch + 320

        self.p2_tx = self.p2.scratch
        self.p2_rx = self.p2.scratch + 160
        self.p2_len = self.p2.scratch + 320

        self.m_commands = []
        self.wire_bytes = {"G_P1": 0, "G_P2": 0, "P1_P2": 0}
        self.max_frame_seen = 0

    def _record_wire(self, link: str, frame: bytes):
        assert len(frame) <= 138, f"Frame on {link} exceeds 138 B (<= 140 B): {len(frame)}"
        self.wire_bytes[link] += len(frame)
        if len(frame) > self.max_frame_seen:
            self.max_frame_seen = len(frame)

    def init_session(self, total_steps: int, warm_start: int = 0,
                     init_x_obs: tuple[int, int] = (0, 0), init_a0_q16: int = 0):
        self.g.cpu.mem_write(self.g_aux, struct.pack("<2i", init_x_obs[0], init_x_obs[1]))
        rc = self.g.call(
            "r3_gw_init",
            self.g_st,
            total_steps,
            self.g.symbols["r3_gw_delta"],
            self.g.symbols["r3_gw_alpha"],
            self.g.symbols["r3_gw_L_q30"],
            self.g.symbols["r3_gw_key_p1"],
            self.g.symbols["r3_gw_key_p2"],
            self.g.symbols["r3_gw_key_mask"],
            warm_start,
            self.g_aux,
            init_a0_q16,
        )
        assert rc == R3_OK, f"r3_gw_init failed: {rc}"

        for party, vm, st_addr in ((0, self.p1, self.p1_st), (1, self.p2, self.p2_st)):
            rc = vm.call(
                "r3_peer_init",
                st_addr,
                party,
                total_steps,
                vm.symbols["r3_peer_delta_share"],
                vm.symbols["r3_peer_key"],
                vm.symbols["r3_peer_M_share"],
                vm.symbols["r3_peer_gamma_M_share"],
            )
            assert rc == R3_OK, f"{vm.name} r3_peer_init failed: {rc}"

    def _call_build(self, vm: BoardVM, func: str, buf_addr: int, len_addr: int, *prefix_args) -> tuple[int, bytes]:
        rc = vm.call(func, *prefix_args, buf_addr, 140, len_addr)
        if rc != R3_OK:
            return rc, b""
        n = vm.read_u32(len_addr)
        return rc, bytes(vm.cpu.mem_read(buf_addr, n))

    def broadcast_abort_to_peers(self, stage: str):
        rc, frame = self._call_build(self.g, "r3_gw_build_control_msg", self.g_buf0, self.g_len, self.g_st, R3_MSG_ABORT)
        assert rc == R3_OK
        self._record_wire("G_P1", frame)
        self._record_wire("G_P2", frame)
        for vm, st_addr, rx_addr in ((self.p1, self.p1_st, self.p1_rx), (self.p2, self.p2_st, self.p2_rx)):
            phase = vm.read_u8(st_addr + PEER_OFF[0 if vm is self.p1 else 1]["phase"])
            if phase in (R3_PEER_ABORTED, R3_PEER_DONE):
                continue
            vm.cpu.mem_write(rx_addr, frame)
            if stage == "S0":
                vm.call("r3_peer_s05_recv", st_addr, rx_addr, len(frame))
            elif stage == "R2":
                vm.call("r3_peer_r3_recv_fm_and_suffix", st_addr, rx_addr, len(frame))
            elif stage == "R5":
                vm.call("r3_peer_r6_recv_and_commit", st_addr, rx_addr, len(frame))

    def read_peer_x_and_mac(self):
        x1 = [self.p1.read_field(self.p1_st + PEER_OFF_X_OBS + 32 * j) for j in range(2)]
        x2 = [self.p2.read_field(self.p2_st + PEER_OFF_X_OBS + 32 * j) for j in range(2)]
        g1 = [self.p1.read_field(self.p1_st + PEER_OFF_GAMMA_X_OBS + 32 * j) for j in range(2)]
        g2 = [self.p2.read_field(self.p2_st + PEER_OFF_GAMMA_X_OBS + 32 * j) for j in range(2)]
        return [(x1[j] + x2[j]) % P for j in range(2)], [(g1[j] + g2[j]) % P for j in range(2)]

    def gw_status(self):
        return (
            self.g.read_u8(self.g_st + GW_OFF["phase"]),
            self.g.read_i8(self.g_st + GW_OFF["last_error"]),
            self.g.read_u32(self.g_st + GW_OFF["delivered_commands"]),
        )

    def peer_status(self, party: int):
        vm = self.p1 if party == 0 else self.p2
        st = self.p1_st if party == 0 else self.p2_st
        return (
            vm.read_u8(st + PEER_OFF[party]["phase"]),
            vm.read_i8(st + PEER_OFF[party]["last_error"]),
        )

    def run_stage0(self, total_steps: int, warm_start: int = 0, fault: dict | None = None) -> int:
        fault = fault or {}
        for frag in range(5):
            rc, f = self._call_build(self.g, "r3_gw_s0_build_gamma_u2_frag", self.g_buf0, self.g_len, self.g_st, frag)
            assert rc == R3_OK
            self._record_wire("G_P2", f)
            self.p2.cpu.mem_write(self.p2_rx, f)
            assert self.p2.call("r3_peer_s0_recv_gamma_u2", self.p2_st, self.p2_rx, len(f)) == R3_OK

        for frag in range(5):
            rc1, f1 = self._call_build(self.p1, "r3_peer_s0_build_e_frag", self.p1_tx, self.p1_len, self.p1_st, frag)
            rc2, f2 = self._call_build(self.p2, "r3_peer_s0_build_e_frag", self.p2_tx, self.p2_len, self.p2_st, frag)
            assert rc1 == R3_OK and rc2 == R3_OK
            p1_present, p2_present = 1, 1
            if fault.get("kind") == "S0_P1_TAMPER_E1" and frag == 0:
                f1 = tamper_frame_elem(f1, 0, 1)
            elif fault.get("kind") == "S0_P2_TAMPER_E2" and frag == 3:
                f2 = tamper_frame_elem(f2, 2, 7)
            elif fault.get("kind") == "S0_P1_MISSING_E1" and frag == 1:
                p1_present = 0
            if p1_present:
                self._record_wire("P1_P2", f1)
            if p2_present:
                self._record_wire("P1_P2", f2)
            self.p1.cpu.mem_write(self.p1_rx, f2)
            self.p2.cpu.mem_write(self.p2_rx, f1)
            assert self.p1.call("r3_peer_s0_recv_e_frag", self.p1_st, self.p1_rx, len(f2), p2_present) == R3_OK
            assert self.p2.call("r3_peer_s0_recv_e_frag", self.p2_st, self.p2_rx, len(f1), p1_present) == R3_OK

        for frag in range(5):
            rc1, f1 = self._call_build(self.p1, "r3_peer_s0_build_sigma0_frag", self.p1_tx, self.p1_len, self.p1_st, frag)
            rc2, f2 = self._call_build(self.p2, "r3_peer_s0_build_sigma0_frag", self.p2_tx, self.p2_len, self.p2_st, frag)
            assert rc1 == R3_OK and rc2 == R3_OK
            p1_present, p2_present = 1, 1
            if fault.get("kind") == "S0_P1_TAMPER_SIGMA0" and frag == 2:
                f1 = tamper_frame_elem(f1, 1, 13)
            elif fault.get("kind") == "S0_P2_TAMPER_SIGMA0" and frag == 4:
                f2 = tamper_frame_elem(f2, 3, 19)
            elif fault.get("kind") == "S0_P2_MISSING_SIGMA0" and frag == 0:
                p2_present = 0
            if p1_present:
                self._record_wire("G_P1", f1)
            if p2_present:
                self._record_wire("G_P2", f2)
            self.g.cpu.mem_write(self.g_buf0, f1)
            self.g.cpu.mem_write(self.g_buf1, f2)
            rc = self.g.call("r3_gw_s0_recv_sigma0_pair", self.g_st, frag,
                             self.g_buf0, len(f1), p1_present,
                             self.g_buf1, len(f2), p2_present)
            if rc != R3_OK:
                for rem_f in range(frag + 1, 5):
                    self._call_build(self.p1, "r3_peer_s0_build_sigma0_frag", self.p1_tx, self.p1_len, self.p1_st, rem_f)
                    self._call_build(self.p2, "r3_peer_s0_build_sigma0_frag", self.p2_tx, self.p2_len, self.p2_st, rem_f)
                self.broadcast_abort_to_peers("S0")
                return rc

        rc, fp1 = self._call_build(self.g, "r3_gw_s05_build_p1_init", self.g_buf0, self.g_len, self.g_st)
        assert rc == R3_OK
        self._record_wire("G_P1", fp1)
        self.p1.cpu.mem_write(self.p1_rx, fp1)
        assert self.p1.call("r3_peer_s05_recv", self.p1_st, self.p1_rx, len(fp1)) == R3_OK

        rc, fp2 = self._call_build(self.g, "r3_gw_s05_build_p2_init", self.g_buf0, self.g_len, self.g_st)
        assert rc == R3_OK
        self._record_wire("G_P2", fp2)
        self.p2.cpu.mem_write(self.p2_rx, fp2)
        assert self.p2.call("r3_peer_s05_recv", self.p2_st, self.p2_rx, len(fp2)) == R3_OK

        if warm_start:
            rc, fw = self._call_build(self.g, "r3_gw_s05_build_p2_warm", self.g_buf0, self.g_len, self.g_st)
            assert rc == R3_OK
            self._record_wire("G_P2", fw)
            self.p2.cpu.mem_write(self.p2_rx, fw)
            assert self.p2.call("r3_peer_s05_recv", self.p2_st, self.p2_rx, len(fw)) == R3_OK

        prep_frags = 3 if total_steps == 1 else 5
        for frag in range(prep_frags):
            rc, fp = self._call_build(self.g, "r3_gw_build_prep_frag", self.g_buf0, self.g_len, self.g_st, 1, frag)
            assert rc == R3_OK
            self._record_wire("G_P2", fp)
            self.p2.cpu.mem_write(self.p2_rx, fp)
            assert self.p2.call("r3_peer_s05_recv", self.p2_st, self.p2_rx, len(fp)) == R3_OK

        return R3_OK

    def run_step(self, step: int, total_steps: int, m_q16: tuple[int, int],
                 applied_fn, fault: dict | None = None,
                 icount_log: dict | None = None) -> tuple[int, int | None, int | None]:
        fault = fault or {}
        attack_here = (fault.get("step") == step)
        kind = fault.get("kind") if attack_here else None

        def _rec(tag: str, vm: BoardVM):
            if icount_log is not None:
                icount_log[tag] = icount_log.get(tag, 0) + vm.instructions

        if kind == "R1_P1_MEM_CORRUPT_XOBS":
            orig = self.p1.read_field(self.p1_st + PEER_OFF_X_OBS)
            self.p1.write_field(self.p1_st + PEER_OFF_X_OBS, (orig + 12345) % P)

        rc1, f1 = self._call_build(self.p1, "r3_peer_r1_build_fobs", self.p1_tx, self.p1_len, self.p1_st); _rec("P1_R1", self.p1)
        rc2, f2 = self._call_build(self.p2, "r3_peer_r1_build_fobs", self.p2_tx, self.p2_len, self.p2_st); _rec("P2_R1", self.p2)
        assert rc1 == R3_OK and rc2 == R3_OK
        p1_present, p2_present = 1, 1
        if kind == "R1_P1_TAMPER_FOBS":
            f1 = tamper_frame_elem(f1, 0, 3)
        elif kind == "R1_P2_TAMPER_FOBS":
            f2 = tamper_frame_elem(f2, 1, 5)
        elif kind == "R1_P2_MISSING_FOBS":
            p2_present = 0
        if p1_present:
            self._record_wire("P1_P2", f1)
        if p2_present:
            self._record_wire("P1_P2", f2)
        self.p1.cpu.mem_write(self.p1_rx, f2)
        self.p2.cpu.mem_write(self.p2_rx, f1)
        assert self.p1.call("r3_peer_r1_recv_fobs", self.p1_st, self.p1_rx, len(f2), p2_present) == R3_OK; _rec("P1_R1", self.p1)
        assert self.p2.call("r3_peer_r1_recv_fobs", self.p2_st, self.p2_rx, len(f1), p1_present) == R3_OK; _rec("P2_R1", self.p2)

        rc1, f1 = self._call_build(self.p1, "r3_peer_r2_build_sigmaf_and_prefix", self.p1_tx, self.p1_len, self.p1_st); _rec("P1_R2", self.p1)
        rc2, f2 = self._call_build(self.p2, "r3_peer_r2_build_sigmaf_and_prefix", self.p2_tx, self.p2_len, self.p2_st); _rec("P2_R2", self.p2)
        assert rc1 == R3_OK and rc2 == R3_OK
        p1_present, p2_present = 1, 1
        if kind == "R2_P1_TAMPER_SIGMAF":
            f1 = tamper_frame_elem(f1, 0, 11)
        elif kind == "R2_P2_MISSING_SIGMAF":
            p2_present = 0
        if p1_present:
            self._record_wire("G_P1", f1)
        if p2_present:
            self._record_wire("G_P2", f2)
        self.g.cpu.mem_write(self.g_buf0, f1)
        self.g.cpu.mem_write(self.g_buf1, f2)
        rc = self.g.call("r3_gw_r2_verify_gate1", self.g_st,
                         self.g_buf0, len(f1), p1_present,
                         self.g_buf1, len(f2), p2_present); _rec("G_R2_G1", self.g)
        if rc != R3_OK:
            self.broadcast_abort_to_peers("R2")
            return rc, None, None

        self.g.cpu.mem_write(self.g_aux, struct.pack("<2i", m_q16[0], m_q16[1]))
        rc, fm = self._call_build(self.g, "r3_gw_r3_build_fm", self.g_buf0, self.g_len, self.g_st, self.g_aux); _rec("G_R3", self.g)
        assert rc == R3_OK
        self._record_wire("G_P1", fm)
        self._record_wire("G_P2", fm)
        self.p1.cpu.mem_write(self.p1_rx, fm)
        self.p2.cpu.mem_write(self.p2_rx, fm)
        assert self.p1.call("r3_peer_r3_recv_fm_and_suffix", self.p1_st, self.p1_rx, len(fm)) == R3_OK; _rec("P1_R3", self.p1)
        assert self.p2.call("r3_peer_r3_recv_fm_and_suffix", self.p2_st, self.p2_rx, len(fm)) == R3_OK; _rec("P2_R3", self.p2)

        if step < total_steps:
            rc1, f1 = self._call_build(self.p1, "r3_peer_r4_build_o", self.p1_tx, self.p1_len, self.p1_st); _rec("P1_R4", self.p1)
            rc2, f2 = self._call_build(self.p2, "r3_peer_r4_build_o", self.p2_tx, self.p2_len, self.p2_st); _rec("P2_R4", self.p2)
            assert rc1 == R3_OK and rc2 == R3_OK
            p1_present, p2_present = 1, 1
            if kind == "R4_P1_TAMPER_O":
                f1 = tamper_frame_elem(f1, 0, 29)
            elif kind == "R4_P2_TAMPER_O":
                f2 = tamper_frame_elem(f2, 1, 31)
            elif kind == "R4_P1_MISSING_O":
                p1_present = 0
            if p1_present:
                self._record_wire("P1_P2", f1)
            if p2_present:
                self._record_wire("P1_P2", f2)
            self.p1.cpu.mem_write(self.p1_rx, f2)
            self.p2.cpu.mem_write(self.p2_rx, f1)
            assert self.p1.call("r3_peer_r4_recv_o", self.p1_st, self.p1_rx, len(f2), p2_present) == R3_OK; _rec("P1_R4", self.p1)
            assert self.p2.call("r3_peer_r4_recv_o", self.p2_st, self.p2_rx, len(f1), p1_present) == R3_OK; _rec("P2_R4", self.p2)

        rc1, f1 = self._call_build(self.p1, "r3_peer_r5_build_verify", self.p1_tx, self.p1_len, self.p1_st); _rec("P1_R5", self.p1)
        rc2, f2 = self._call_build(self.p2, "r3_peer_r5_build_verify", self.p2_tx, self.p2_len, self.p2_st); _rec("P2_R5", self.p2)
        assert rc1 == R3_OK and rc2 == R3_OK
        p1_present, p2_present = 1, 1
        if kind == "R5_P1_TAMPER_SIGMAO":
            f1 = tamper_frame_elem(f1, 0, 41)
        elif kind == "R5_P1_TAMPER_U":
            f1 = tamper_frame_elem(f1, 2, 1000000)
        elif kind == "R5_P2_TAMPER_U_AND_T_GUESS":
            f2 = tamper_frame_elem(f2, 2, 1000000)
            f2 = tamper_frame_elem(f2, 3, 123456789)
        elif kind == "R5_P2_MISSING_VERIFY":
            p2_present = 0
        elif kind == "FINAL_P1_TAMPER_UN":
            f1 = tamper_frame_elem(f1, 0, 777777)
        elif kind == "FINAL_P2_TAMPER_TN":
            f2 = tamper_frame_elem(f2, 1, 888888)
        elif kind == "FINAL_P1_WRONG_STEP":
            mut = bytearray(f1)
            struct.pack_into(">H", mut, 2, step - 1)
            f1 = resign_frame(bytes(mut))

        if p1_present:
            self._record_wire("G_P1", f1)
        if p2_present:
            self._record_wire("G_P2", f2)
        self.g.cpu.mem_write(self.g_buf0, f1)
        self.g.cpu.mem_write(self.g_buf1, f2)
        u_out_addr = self.g_aux + 16
        rc = self.g.call("r3_gw_r5_verify_gate2", self.g_st,
                         self.g_buf0, len(f1), p1_present,
                         self.g_buf1, len(f2), p2_present,
                         u_out_addr); _rec("G_R5_G2", self.g)
        if rc != R3_OK:
            self.broadcast_abort_to_peers("R5")
            return rc, None, None

        u_q32 = self.g.read_i64(u_out_addr)
        self.m_commands.append((step, u_q32))

        if step == total_steps:
            rc, fdone = self._call_build(self.g, "r3_gw_build_control_msg", self.g_buf0, self.g_len, self.g_st, R3_MSG_DONE)
            assert rc == R3_OK
            self._record_wire("G_P1", fdone)
            self._record_wire("G_P2", fdone)
            self.p1.cpu.mem_write(self.p1_rx, fdone)
            self.p2.cpu.mem_write(self.p2_rx, fdone)
            assert self.p1.call("r3_peer_r6_recv_and_commit", self.p1_st, self.p1_rx, len(fdone)) == R3_OK
            assert self.p2.call("r3_peer_r6_recv_and_commit", self.p2_st, self.p2_rx, len(fdone)) == R3_OK
            return R3_OK, u_q32, None

        a_q32 = applied_fn(step, u_q32)
        a_u64 = a_q32 & ((1 << 64) - 1)
        rc = self.g.call("r3_gw_r6_prepare_feedback", self.g_st, 0, a_u64 & 0xFFFFFFFF, (a_u64 >> 32) & 0xFFFFFFFF); _rec("G_R6", self.g)
        assert rc == R3_OK

        rc, fp1 = self._call_build(self.g, "r3_gw_r6_build_p1", self.g_buf0, self.g_len, self.g_st); _rec("G_R6", self.g)
        assert rc == R3_OK
        self._record_wire("G_P1", fp1)
        self.p1.cpu.mem_write(self.p1_rx, fp1)
        assert self.p1.call("r3_peer_r6_recv_and_commit", self.p1_st, self.p1_rx, len(fp1)) == R3_OK; _rec("P1_R6", self.p1)

        rc, ffb = self._call_build(self.g, "r3_gw_r6_build_p2_fb", self.g_buf0, self.g_len, self.g_st); _rec("G_R6", self.g)
        assert rc == R3_OK
        self._record_wire("G_P2", ffb)
        self.p2.cpu.mem_write(self.p2_rx, ffb)
        assert self.p2.call("r3_peer_r6_recv_and_commit", self.p2_st, self.p2_rx, len(ffb)) == R3_OK; _rec("P2_R6", self.p2)

        rc, ffa = self._call_build(self.g, "r3_gw_r6_build_p2_fa", self.g_buf0, self.g_len, self.g_st); _rec("G_R6", self.g)
        assert rc == R3_OK
        self._record_wire("G_P2", ffa)
        self.p2.cpu.mem_write(self.p2_rx, ffa)
        assert self.p2.call("r3_peer_r6_recv_and_commit", self.p2_st, self.p2_rx, len(ffa)) == R3_OK; _rec("P2_R6", self.p2)

        next_step = step + 1
        prep_frags = 3 if next_step == total_steps else 5
        for frag in range(prep_frags):
            rc, fp = self._call_build(self.g, "r3_gw_build_prep_frag", self.g_buf0, self.g_len, self.g_st, next_step, frag); _rec("G_R6", self.g)
            assert rc == R3_OK
            self._record_wire("G_P2", fp)
            self.p2.cpu.mem_write(self.p2_rx, fp)
            assert self.p2.call("r3_peer_r6_recv_and_commit", self.p2_st, self.p2_rx, len(fp)) == R3_OK; _rec("P2_R6", self.p2)

        return R3_OK, u_q32, a_q32


def test_128bit_feedback_boundaries(target: str, fixture: dict):
    vm = BoardVM(ROOT / f"Gateway/Build/{target}/G.elf", "G")
    L_q30 = fixture["L_q30"]
    L0, L1 = L_q30[0][0], L_q30[1][0]
    L_addr = vm.scratch
    a_addr = vm.scratch + 32
    u_addr = vm.scratch + 64
    d_addr = vm.scratch + 96
    i128_addr = vm.scratch + 128
    out64_addr = vm.scratch + 160

    vm.cpu.mem_write(L_addr, struct.pack("<2i", L0, L1))
    cases = [
        (0, 0),
        (1 << 45, 0),
        (-(1 << 45), 0),
        ((1 << 45) - 1, 0),
        (-((1 << 45) - 1), 0),
        (10**12, -10**12),
        (1 << 44, -(1 << 44)),
        (-(1 << 45), (1 << 45)),
        ((1 << 46) - 1, -(1 << 46) + 1),
        (51539607552, -51539607552),
        (-51539607552, 51539607552),
    ]
    for a_q32, u_q32 in cases:
        vm.cpu.mem_write(a_addr, struct.pack("<q", a_q32))
        vm.cpu.mem_write(u_addr, struct.pack("<q", u_q32))
        rc = vm.call("r3_compute_feedback_q16", d_addr, L_addr, a_addr, u_addr)
        assert rc == R3_OK
        d0, d1 = struct.unpack("<2i", vm.cpu.mem_read(d_addr, 8))
        exp0 = rr_pow2_py(L0 * (a_q32 - u_q32), 46)
        exp1 = rr_pow2_py(L1 * (a_q32 - u_q32), 46)
        assert (d0, d1) == (exp0, exp1), f"128-bit feedback mismatch: got {(d0, d1)}, exp {(exp0, exp1)}"

    for val in (1 << 45, -(1 << 45), (1 << 45) - 1, -(1 << 45) + 1, (1 << 45) + 1, -(1 << 45) - 1,
                (1 << 70) + (1 << 45), -((1 << 70) + (1 << 45))):
        u128 = val & ((1 << 128) - 1)
        vm.cpu.mem_write(i128_addr, u128.to_bytes(16, "little"))
        assert vm.call("r3_i128_rr_pow2", i128_addr, 46, out64_addr) == R3_OK
        assert vm.read_i64(out64_addr) == rr_pow2_py(val, 46)

    for val in (0, 32768, -32768, 32767, -32767, 98304, -98304, 51539607552, -51539607552):
        u64 = val & ((1 << 64) - 1)
        assert vm.call("r3_round_q32_to_q16", u64 & 0xFFFFFFFF, (u64 >> 32) & 0xFFFFFFFF, d_addr) == R3_OK
        got = struct.unpack("<i", vm.cpu.mem_read(d_addr, 4))[0]
        assert got == rr_pow2_py(val, 16)
    print("PASS [1/5] 128-bit signed feedback accumulator & rr(x, 2^46)/rr(x, 2^16) incl. 68-71 bit sums", flush=True)


def test_4096_trajectory_and_budgets(target: str, fixture: dict):
    samples = load_real_trace_4096()
    M_obs = fixture["M_obs"]
    R_u = fixture["R_u"]
    L_q30 = fixture["L_q30"]
    delta = int(fixture["delta"])
    key_mask = bytes.fromhex(fixture["key_mask"])

    sys4 = FourNodeSystem(target, fixture)
    t0 = time.monotonic()

    sys4.init_session(4096, warm_start=0)
    assert sys4.run_stage0(4096, warm_start=0) == R3_OK
    s0_wire = dict(sys4.wire_bytes)

    x_obs_ref = [0, 0]
    a_prev_q16 = 0
    x_obs_arm, gx_obs_arm = sys4.read_peer_x_and_mac()
    assert x_obs_arm == [0, 0] and gx_obs_arm == [0, 0]

    steady_icount = {}
    final_icount = {}

    def m_actuator(step: int, u_q32: int) -> int:
        return mr_applied_q32(mr_drive_pwm(u_q32, 12000), 12000)

    for idx, (pos_q16, angle_q16, _trace_a) in enumerate(samples):
        step = idx + 1
        ic_target = None
        if step == 1:
            ic_target = steady_icount
            for vm in (sys4.g, sys4.p1, sys4.p2):
                vm.enable_icount(True)
        elif step == 4096:
            ic_target = final_icount
            for vm in (sys4.g, sys4.p1, sys4.p2):
                vm.enable_icount(True)

        rc, u_q32, a_q32 = sys4.run_step(step, 4096, (pos_q16, angle_q16), m_actuator, icount_log=ic_target)
        assert rc == R3_OK, f"Honest step {step} failed with {rc}"

        if step in (1, 4096):
            for vm in (sys4.g, sys4.p1, sys4.p2):
                vm.enable_icount(False)

        s_vec = [x_obs_ref[0], x_obs_ref[1], a_prev_q16, pos_q16, angle_q16]
        y_obs_ref = [sum(M_obs[r][c] * s_vec[c] for c in range(5)) for r in range(2)]
        u_ref = sum(R_u[c] * s_vec[c] for c in range(5))
        assert u_q32 == u_ref, f"Step {step}: u_k mismatch ARM={u_q32} vs ref={u_ref}"

        if step < 4096:
            ell = sample_ell_py(key_mask, step)
            d_ref = [rr_pow2_py(L_q30[j][0] * (a_q32 - u_ref), 46) for j in range(2)]
            a_next_q16 = rr_pow2_py(a_q32, 16)
            x_next_ref = [((y_obs_ref[j] + ell[j] + 32768) // SCALE) + d_ref[j] for j in range(2)]
            x_arm, gx_arm = sys4.read_peer_x_and_mac()
            for j in range(2):
                assert x_arm[j] == (x_next_ref[j] % P), f"Step {step} row {j}: X_obs mismatch"
                assert gx_arm[j] == ((delta * (x_next_ref[j] % P)) % P), f"Step {step} row {j}: MAC invariant mismatch"
            x_obs_ref = x_next_ref
            a_prev_q16 = a_next_q16

    elapsed = time.monotonic() - t0
    g_phase, g_err, delivered = sys4.gw_status()
    p1_phase, p1_err = sys4.peer_status(0)
    p2_phase, p2_err = sys4.peer_status(1)
    assert g_phase == R3_GW_DONE and g_err == 0 and delivered == 4096
    assert p1_phase == R3_PEER_DONE and p1_err == 0
    assert p2_phase == R3_PEER_DONE and p2_err == 0
    assert len(sys4.m_commands) == 4096

    stacks = {
        "G": sys4.g.peak_stack_bytes(),
        "P1": sys4.p1.peak_stack_bytes(),
        "P2": sys4.p2.peak_stack_bytes(),
    }
    for b, used in stacks.items():
        assert 0 < used < STACK_SIZE, f"{b} stack invalid/overflow: {used}/{STACK_SIZE}"

    print(f"PASS [2/5] 4096-step real inverted pendulum ARM replay in {elapsed:.1f}s (u_k, X_obs, MAC 100% exact)", flush=True)
    print("PASS [3/5] 0xA5 stack high-water marks (out of 4096 B Stack_Size):", flush=True)
    for b in ("G", "P1", "P2"):
        print(f"       {b}: peak={stacks[b]} B, free={STACK_SIZE - stacks[b]} B ({100.0*stacks[b]/STACK_SIZE:.1f}% used)", flush=True)
    print(f"       Max single wire frame: {sys4.max_frame_seen} B (limit <= 140 B)", flush=True)
    print(f"       Stage 0+0.5 wire bytes: G<->P1={s0_wire['G_P1']:,} B, G<->P2={s0_wire['G_P2']:,} B, P1<->P2={s0_wire['P1_P2']:,} B", flush=True)
    print(f"       Total wire bytes (Stage 0 + 4096 steps): "
          f"G<->P1={sys4.wire_bytes['G_P1']:,} B, G<->P2={sys4.wire_bytes['G_P2']:,} B, P1<->P2={sys4.wire_bytes['P1_P2']:,} B", flush=True)
    g_ins = sum(v for k, v in steady_icount.items() if k.startswith("G_"))
    p1_ins = sum(v for k, v in steady_icount.items() if k.startswith("P1_"))
    p2_ins = sum(v for k, v in steady_icount.items() if k.startswith("P2_"))
    print(f"       Per-step Thumb-2 instructions (steady state): "
          f"G={g_ins:,} ({g_ins/72000:.2f} ms@1CPI/72MHz), "
          f"P1={p1_ins:,} ({p1_ins/72000:.2f} ms@1CPI/72MHz), "
          f"P2={p2_ins:,} ({p2_ins/72000:.2f} ms@1CPI/72MHz)", flush=True)
    print(f"       Steady-state breakdown: {steady_icount}", flush=True)


def test_22_malicious_attacks(target: str, fixture: dict):
    samples = load_real_trace_4096()

    def m_act(step: int, u_q32: int) -> int:
        return mr_applied_q32(mr_drive_pwm(u_q32, 12000), 12000)

    attacks = [
        ("01_S0_P1_TAMPER_E1",              "S0", 0, 8,  R3_ERR_GATE0),
        ("02_S0_P2_TAMPER_E2",              "S0", 0, 8,  R3_ERR_GATE0),
        ("03_S0_P1_TAMPER_SIGMA0",          "S0", 0, 8,  R3_ERR_GATE0),
        ("04_S0_P2_TAMPER_SIGMA0",          "S0", 0, 8,  R3_ERR_GATE0),
        ("05_S0_P1_MISSING_E1",             "S0", 0, 8,  R3_ERR_MISSING_PEER),
        ("06_S0_P2_MISSING_SIGMA0",         "S0", 0, 8,  R3_ERR_MISSING_PEER),
        ("07_R1_P1_TAMPER_FOBS",            "OP", 3, 8,  R3_ERR_GATE1),
        ("08_R1_P2_TAMPER_FOBS",            "OP", 3, 8,  R3_ERR_GATE1),
        ("09_R1_P1_MEM_CORRUPT_XOBS",       "OP", 3, 8,  R3_ERR_GATE1),
        ("10_R1_P2_MISSING_FOBS",           "OP", 3, 8,  R3_ERR_MISSING_PEER),
        ("11_R2_P1_TAMPER_SIGMAF",          "OP", 3, 8,  R3_ERR_GATE1),
        ("12_R2_P2_MISSING_SIGMAF",         "OP", 3, 8,  R3_ERR_MISSING_PEER),
        ("13_R4_P1_TAMPER_O",               "OP", 4, 8,  R3_ERR_GATE2_MAC),
        ("14_R4_P2_TAMPER_O",               "OP", 4, 8,  R3_ERR_GATE2_MAC),
        ("15_R4_P1_MISSING_O",              "OP", 4, 8,  R3_ERR_MISSING_PEER),
        ("16_R5_P1_TAMPER_SIGMAO",          "OP", 4, 8,  R3_ERR_GATE2_MAC),
        ("17_R5_P1_TAMPER_U",               "OP", 4, 8,  R3_ERR_GATE2_ALPHA),
        ("18_R5_P2_TAMPER_U_AND_T_GUESS",   "OP", 4, 8,  R3_ERR_GATE2_ALPHA),
        ("19_R5_P2_MISSING_VERIFY",         "OP", 4, 8,  R3_ERR_MISSING_PEER),
        ("20_FINAL_P1_TAMPER_UN",           "OP", 8, 8,  R3_ERR_GATE2_ALPHA),
        ("21_FINAL_P2_TAMPER_TN",           "OP", 8, 8,  R3_ERR_GATE2_ALPHA),
        ("22_FINAL_P1_WRONG_STEP",          "OP", 8, 8,  R3_ERR_TAG),
    ]
    assert len(attacks) == 22

    for label, stage_kind, attack_step, total_steps, expect_err in attacks:
        kind = label.split("_", 1)[1]
        sys4 = FourNodeSystem(target, fixture)
        sys4.init_session(total_steps, warm_start=0)
        if stage_kind == "S0":
            rc = sys4.run_stage0(total_steps, warm_start=0, fault={"kind": kind})
            assert rc == expect_err, f"{label}: expected {expect_err}, got {rc}"
            g_phase, g_err, delivered = sys4.gw_status()
            assert g_phase == R3_GW_ABORTED and g_err == expect_err and delivered == 0
            assert len(sys4.m_commands) == 0
            assert sys4.peer_status(0)[0] == R3_PEER_ABORTED
            assert sys4.peer_status(1)[0] == R3_PEER_ABORTED
        else:
            assert sys4.run_stage0(total_steps, warm_start=0) == R3_OK
            aborted = False
            for s in range(1, total_steps + 1):
                pos, ang, _ = samples[s - 1]
                rc, _, _ = sys4.run_step(s, total_steps, (pos, ang), m_act,
                                         fault={"step": attack_step, "kind": kind})
                if s < attack_step:
                    assert rc == R3_OK, f"{label}: unexpected fail before attack at step {s}: {rc}"
                else:
                    assert rc == expect_err, f"{label}: expected {expect_err} at step {s}, got {rc}"
                    g_phase, g_err, delivered = sys4.gw_status()
                    assert g_phase == R3_GW_ABORTED and g_err == expect_err
                    assert delivered == attack_step - 1, f"{label}: bad cmd leaked!"
                    assert len(sys4.m_commands) == attack_step - 1
                    assert sys4.peer_status(0)[0] == R3_PEER_ABORTED
                    assert sys4.peer_status(1)[0] == R3_PEER_ABORTED
                    aborted = True
                    break
            assert aborted, f"{label}: attack did not trigger ABORT!"

    print("PASS [4/5] 22/22 single-board malicious tampering & missing-frame cases ABORT immediately with 0 bad commands to M", flush=True)


def test_warm_start(target: str, fixture: dict):
    samples = load_real_trace_4096()
    M_obs = fixture["M_obs"]
    R_u = fixture["R_u"]
    L_q30 = fixture["L_q30"]
    delta = int(fixture["delta"])
    key_mask = bytes.fromhex(fixture["key_mask"])

    init_x = (123456, -789012)
    init_a0 = 45678
    total_steps = 64

    sys4 = FourNodeSystem(target, fixture)
    sys4.init_session(total_steps, warm_start=1, init_x_obs=init_x, init_a0_q16=init_a0)
    assert sys4.run_stage0(total_steps, warm_start=1) == R3_OK

    x_arm, gx_arm = sys4.read_peer_x_and_mac()
    for j in range(2):
        assert x_arm[j] == (init_x[j] % P), f"Warm start initial X_obs[{j}] mismatch"
        assert gx_arm[j] == ((delta * (init_x[j] % P)) % P), f"Warm start initial MAC[{j}] mismatch"

    x_obs_ref = list(init_x)
    a_prev_q16 = init_a0

    def m_act(step: int, u_q32: int) -> int:
        return mr_applied_q32(mr_drive_pwm(u_q32, 12000), 12000)

    for idx in range(total_steps):
        step = idx + 1
        pos_q16, angle_q16, _ = samples[idx]
        rc, u_q32, a_q32 = sys4.run_step(step, total_steps, (pos_q16, angle_q16), m_act)
        assert rc == R3_OK
        s_vec = [x_obs_ref[0], x_obs_ref[1], a_prev_q16, pos_q16, angle_q16]
        y_obs_ref = [sum(M_obs[r][c] * s_vec[c] for c in range(5)) for r in range(2)]
        u_ref = sum(R_u[c] * s_vec[c] for c in range(5))
        assert u_q32 == u_ref, f"Warm step {step}: u_k mismatch"
        if step < total_steps:
            ell = sample_ell_py(key_mask, step)
            d_ref = [rr_pow2_py(L_q30[j][0] * (a_q32 - u_ref), 46) for j in range(2)]
            a_next_q16 = rr_pow2_py(a_q32, 16)
            x_next_ref = [((y_obs_ref[j] + ell[j] + 32768) // SCALE) + d_ref[j] for j in range(2)]
            x_arm, gx_arm = sys4.read_peer_x_and_mac()
            for j in range(2):
                assert x_arm[j] == (x_next_ref[j] % P)
                assert gx_arm[j] == ((delta * (x_next_ref[j] % P)) % P)
            x_obs_ref = x_next_ref
            a_prev_q16 = a_next_q16

    assert sys4.gw_status() == (R3_GW_DONE, 0, total_steps)

    # Verify tampering with P1's warm-start state is caught at step 1 Gate 1 (0 commands to M)
    sys_bad = FourNodeSystem(target, fixture)
    sys_bad.init_session(8, warm_start=1, init_x_obs=init_x, init_a0_q16=init_a0)
    assert sys_bad.run_stage0(8, warm_start=1) == R3_OK
    rc, _, _ = sys_bad.run_step(1, 8, (samples[0][0], samples[0][1]), m_act,
                                fault={"step": 1, "kind": "R1_P1_MEM_CORRUPT_XOBS"})
    assert rc == R3_ERR_GATE1 and sys_bad.gw_status() == (R3_GW_ABORTED, R3_ERR_GATE1, 0)
    assert len(sys_bad.m_commands) == 0
    print("PASS [5/5] Warm start (b_warm=1): 64-step exact replay + initial state MAC tamper ABORT (0 commands to M)", flush=True)


def main():
    if not __debug__:
        raise SystemExit("Run without -O to enable assertions")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bench", action="store_true")
    args = parser.parse_args()
    target = ("Live52Bench" if args.bench else "Live52RT") + "07RetryReceiptCompactGuardSharedMG1125GPIO10R3V45"
    fixture = json.loads((ROOT / "Build/r3_v45/fixture.json").read_text(encoding="ascii"))
    print(f"=== Running Four-Node ARM Thumb-2 Emulation on {target} ===", flush=True)
    test_128bit_feedback_boundaries(target, fixture)
    test_4096_trajectory_and_budgets(target, fixture)
    test_22_malicious_attacks(target, fixture)
    test_warm_start(target, fixture)
    print("=== ALL RESEARCH 3 v4.5 ARM EMULATION TESTS PASSED ===", flush=True)


if __name__ == "__main__":
    main()
