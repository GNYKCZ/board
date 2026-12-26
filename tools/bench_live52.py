"""Compare actual Thumb code from two AXF sets. Requires unicorn and pyelftools."""
import argparse
from io import BytesIO
import json
import subprocess
from pathlib import Path
import struct
import random
import sys
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'Build/benchlib'))
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0, UC_ARM_REG_SP

RAM = 0x20000000
FLASH = 0x08000000
END = FLASH + 0xff00
A = RAM + 0x1000
B = A + 0x800
C = B + 0x800
D = C + 0x800
Q = 2**255 - 19


class Image:
    def __init__(self, path):
        self.cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.cpu.mem_map(FLASH, 65536)
        self.cpu.mem_map(RAM, 20480)
        with (BytesIO(path) if isinstance(path, bytes) else path.open('rb')) as f:
            elf = ELFFile(f)
            for s in elf.iter_sections():
                if s['sh_flags'] & 2 and s['sh_type'] == 'SHT_PROGBITS':
                    self.cpu.mem_write(s['sh_addr'], s.data())
            self.symbols = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols()}

    def count(self, *args):
        self.instructions += 1

    def call(self, name, *args):
        self.instructions = 0
        cpu = self.cpu
        cpu.reg_write(UC_ARM_REG_SP, RAM + 0x4f00)
        cpu.reg_write(UC_ARM_REG_LR, END | 1)
        for i, arg in enumerate(args):
            if i < 4:
                cpu.reg_write(UC_ARM_REG_R0 + i, arg)
            else:
                cpu.mem_write(RAM + 0x4f00 + 4*(i-4), struct.pack('<I', arg))
        cpu.emu_start(self.symbols[name] | 1, END, count=2_000_000)
        assert cpu.reg_read(UC_ARM_REG_PC) == END, name
        return cpu.reg_read(UC_ARM_REG_R0)


def run(path, board, receipt=False):
    image = Image(path)
    cpu = image.cpu
    results = {}
    rng = random.Random(52)

    def fields(n):
        return b''.join(rng.randrange(Q).to_bytes(32, 'little') for _ in range(n))

    def save(name, ptr, size):
        results[name] = image.instructions, bytes(cpu.mem_read(ptr, size))

    if board == 'P1':
        for test in ('field_self_test', 'wire_self_test'):
            assert image.call(test) == 0, test
    cpu.ctl_flush_tb()
    cpu.hook_add(UC_HOOK_CODE, image.count)
    if board == 'M':
        data = rng.randbytes(60)
        cpu.mem_write(A, data)
        assert image.call('MrCrc', A, len(data)) == zlib.crc32(data)
        save('MrCrc(60)', A, 60)
        for n in (20, 24, 36):
            assert image.call('MrCrc', A, n) == zlib.crc32(data[:n])
            save(f'MrCrc({n})', A, n)
    elif board == 'P1':
        cpu.mem_write(B, rng.randbytes(44))
        assert image.call('wire_chacha_block', A, B, B+32, 1) == 0
        save('ChaCha20(64)', A, 64)
        cpu.mem_write(B, fields(2))
        image.call('p255_acc_add', C, B, B+32)
        save('p255_acc_add', C, 68)
        cpu.mem_write(B, fields(1)[::-1])
        assert image.call('p255_decode', A, B) == 0
        save('p255_decode', A, 32)
        image.call('p255_encode', C, A)
        save('p255_encode', C, 32)
        # Give both layouts identical operands for their first three rows.
        # The last three prefix values follow the variable-length matrix.
        rows = 3 if receipt else 4
        matrix_bytes = rows * 5 * 32
        cpu.mem_write(A, bytes(1536))
        cpu.mem_write(B, fields(23))
        cpu.mem_write(C, fields(25))
        cpu.mem_write(D, fields(29))
        if receipt:
            cpu.mem_write(D+matrix_bytes, bytes(cpu.mem_read(D+640, 96)))
        assert image.call('sc_prefix_cached', A, 0, B, B+640, C, C+640, D+1024, 0) == 0
        save('sc_prefix_cached(NULL)', A, 1200)
        # Repeat with the current-step matrix prefix cache used in steady state.
        cpu.mem_write(D+1100, bytes(cpu.mem_read(A+8, matrix_bytes)))
        cpu.mem_write(A, bytes(1536))
        assert image.call('sc_prefix_cached', A, 0, B, B+640, C, C+640, D+1024, D+1100) == 0
        save('sc_prefix_cached(hit)', A, 1200)
        assert image.call('sc_open_prefix', A, D) == 0
        save('sc_open_prefix', A, 1200)
        assert image.call('sc_bind', A, D+736) == 0
        assert image.call('sc_suffix', A, D+864, B) == 0
        assert image.call('sc_finish', A, D, C) == 0
        save('sc_finish', C, rows*32)
        if receipt:
            cpu.mem_write(A, bytes(512))
            assert image.call('sc_trunc_prepare', A, 0, C, B, D) == 0
            save('sc_trunc_prepare', A, 160)
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--links', type=int, choices=range(16),
                        help='compare a non-retry RT build instead of the default RT07Retry')
    parser.add_argument('--receipt', action='store_true', help='compare RT07 receipt with local RT07 retry')
    parser.add_argument('--compact', action='store_true', help='compare compact against two-state RT07')
    parser.add_argument('--cplus', action='store_true', help='compare GPIO10 with its CPlus build')
    args = parser.parse_args()
    if args.cplus:
        print('GPIO10 -> GPIO10CPlus, simulated Thumb instruction counts (not CPU cycles)')
    args.compact |= args.cplus
    args.receipt |= args.compact
    if args.receipt and args.links is not None:
        parser.error('--receipt uses RT07')
    projects = json.loads((ROOT / 'firmware/live52-rt07-retry/build.json').read_bytes())['boards']
    reference = '70f9a909a439d8b5e342695bfc4f7f28020bb460'
    for board in ('M', 'P1'):
        target = projects[board]['target'] if args.links is None else f'Live52RT{args.links:02d}'
        if args.cplus:
            target += 'ReceiptCompactGuardSharedMG1125GPIO10'
        elif args.compact:
            target += 'Receipt'
        if args.receipt:
            axf = (ROOT / projects[board]['project']).parent / 'Build' / target / f'{board}.axf'
            if not axf.exists():
                parser.error(f'Build the baseline first: missing {axf}')
            target += 'CPlus' if args.cplus else 'Compact' if args.compact else 'Receipt'
        else:
            try:
                axf = subprocess.check_output(
                    ['git', 'show', f'{reference}:firmware/live52-s2/{board}.axf'], cwd=ROOT)
            except (FileNotFoundError, subprocess.CalledProcessError):
                parser.error('S2 comparison needs a Git checkout containing commit 70f9a90')
        folder = (ROOT / projects[board]['project']).parent / 'Build' / target
        old = run(axf, board, args.compact)
        new = run(folder / f'{board}.axf', board, args.receipt)
        for name, (before, output) in old.items():
            after, actual = new[name]
            # Scratch structures have different layouts. Compare finished rows.
            if args.compact:
                assert actual == output, name
            elif args.receipt and name == 'sc_finish':
                assert actual == output[:96], name
            elif not args.receipt or not name.startswith('sc_'):
                assert actual == output, name
            print(f'{name:24s} {before:7d} -> {after:7d}  {(after/before-1):+.1%}')
