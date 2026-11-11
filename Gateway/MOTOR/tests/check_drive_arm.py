# Last modified: 2026-11-09 21:20:00 UTC+8.
"""Compile/link the default target of every project without producing HEX files.

The default targets use Qx26480 R=5.21 feedback and the original M-local feedforward.
The BDF2 targets can be checked separately.
"""
import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

BOARD = Path(__file__).resolve().parents[3]
OUT = BOARD / 'Gateway/MOTOR/tests/Build/ip570-drive/arm'
TC = Path('D:/Keil_v5/ARM/ARMCC')
sys.path.insert(0, str(BOARD / 'tests'))
from stack_budget import check_stack  # noqa: E402

PROJECTS = ['Gateway/G.uvprojx', 'motor/USER/WHEELTEC.uvprojx', 'P1/P1.uvprojx', 'P2/P2.uvprojx']
STATE3 = {
    'Gateway/G.uvprojx': dict(required=['THREE_BOARD_IP570_STATE3=1', 'GW_STATE3_FULL_TRACE=1'],
                              forbidden=['THREE_BOARD_IP570_VENDOR_AUG=1', 'THREE_BOARD_IP570_QX38000=1',
                                         'THREE_BOARD_IP570_S0=1', 'MR_LOW_SPEED_COMP=1',
                                         'GW_POSITION_INTEGRAL=1', 'GW_DEADZONE_TRIM=1']),
    'motor/USER/WHEELTEC.uvprojx': dict(required=[], forbidden=['MR_LOW_SPEED_COMP=1']),
    'P1/P1.uvprojx': dict(required=['THREE_BOARD_IP570_STATE3=1'],
                          forbidden=['THREE_BOARD_IP570_VENDOR_AUG=1', 'THREE_BOARD_IP570_QX38000=1',
                                     'THREE_BOARD_IP570_S0=1']),
    'P2/P2.uvprojx': dict(required=['THREE_BOARD_IP570_STATE3=1'],
                          forbidden=['THREE_BOARD_IP570_VENDOR_AUG=1', 'THREE_BOARD_IP570_QX38000=1',
                                     'THREE_BOARD_IP570_S0=1']),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bdf2', action='store_true', help='compile the separate four-board BDF2 targets')
    args = parser.parse_args()
    results = []
    for project in PROJECTS:
        p = BOARD / project
        targets = ET.parse(p).findall('.//Targets/Target')
        target = next(t for t in targets if t.findtext('TargetName').endswith('_IP570_BDF2')) if args.bdf2 else targets[0]
        output = target.findtext('.//OutputName')
        defines = (target.findtext('.//Cads/VariousControls/Define') or '').split(',')
        rule = STATE3[project]
        if args.bdf2:
            rule = dict(required=rule['required'] + ['THREE_BOARD_IP570_BDF2=1', 'THREE_BOARD_IP570_STATE3=1'],
                        forbidden=rule['forbidden'])
        required, forbidden = rule['required'], rule['forbidden']
        m_netdrive = 'THREE_BOARD_IP570_VENDOR_MATCH=6'
        qx22500 = 'THREE_BOARD_IP570_VENDOR_MATCH=7'
        qx26480 = 'THREE_BOARD_IP570_VENDOR_MATCH=8'
        retune = m_netdrive if project == 'motor/USER/WHEELTEC.uvprojx' else qx26480
        forbidden = forbidden + ['THREE_BOARD_IP570_QX24000_R32=1', 'THREE_BOARD_IP570_QX20000=1',
                                  'THREE_BOARD_IP570_S4=1', 'THREE_BOARD_IP570_QOMEGA400_S4=1']
        if args.bdf2:
            forbidden = forbidden + [m_netdrive, qx22500, qx26480]
        else:
            required = required + [retune]
            if project == 'motor/USER/WHEELTEC.uvprojx':
                required = required + ['MR_STATIONARY_TAKEOVER=1']
        forbidden = forbidden + ['THREE_BOARD_IP570_VENDOR_MATCH=1', 'THREE_BOARD_IP570_VENDOR_MATCH=2',
                                  'THREE_BOARD_IP570_VENDOR_MATCH=3', 'THREE_BOARD_IP570_VENDOR_MATCH=4',
                                  'THREE_BOARD_IP570_VENDOR_MATCH=5']
        if not args.bdf2:
            forbidden = forbidden + ['THREE_BOARD_IP570_BDF2=1']
        missing = [d for d in required if d not in defines]
        present = [d for d in forbidden if d in defines]
        if 'THREE_BOARD_IP570_DRIVE=1' not in defines or missing or present:
            raise SystemExit(f'{project} [{target.findtext("TargetName")}] is not the unified '
                             f'candidate build: missing={missing} forbidden={present}')
        folder = OUT / output
        folder.mkdir(parents=True, exist_ok=True)
        base = p.parent
        paths = [(base / f.text.replace('\\', '/')).resolve() for f in target.findall('.//Groups//FilePath')]
        includes = [(base / i.replace('\\', '/')).resolve()
                    for i in target.findtext('.//Cads/VariousControls/IncludePath').split(';') if i]
        objects = []
        log = []
        for index, source in enumerate(paths):
            obj = folder / f'{index}-{source.stem}.o'
            if source.suffix.lower() == '.s':
                cmd = [str(TC / 'bin/armasm.exe'), '--cpu', 'Cortex-M3', '--pd', '__MICROLIB SETA 1',
                       str(source), '-o', str(obj)]
            elif source.suffix.lower() == '.c':
                cmd = [str(TC / 'bin/armcc.exe'), '--cpu', 'Cortex-M3', '--c99', '--library_type=microlib',
                       '--split_sections', '-O1', '-D__MICROLIB', *['-D' + d for d in defines],
                       *['-I' + str(i) for i in includes], '-c', str(source), '-o', str(obj)]
            else:
                continue
            r = subprocess.run(cmd, capture_output=True, text=True, errors='replace')
            log.append(r.stdout + r.stderr)
            if r.returncode:
                (folder / 'build.log').write_text('\n'.join(log), encoding='utf-8')
                raise RuntimeError(r.stdout + r.stderr)
            objects.append(obj)
        scatter = target.findtext('.//LDads/ScatterFile')
        if scatter:
            scatter = (base / scatter.replace('\\', '/')).resolve()
        else:
            scatter = folder / 'memory.sct'
            scatter.write_text('LR_IROM1 0x08000000 0x10000 { ER_IROM1 0x08000000 0x10000 { *.o (RESET, +First) *(InRoot$$Sections) .ANY (+RO) } RW_IRAM1 0x20000000 0x5000 { .ANY (+RW +ZI) } }\n')
        mapfile = folder / (output + '.map')
        cmd = [str(TC / 'bin/armlink.exe'), '--cpu', 'Cortex-M3', '--library_type=microlib',
               '--libpath', str(TC / 'lib'), '--scatter', str(scatter), '--map', '--symbols',
               '--callgraph', '--info=sizes', '--list', str(mapfile),
               '--output', str(folder / (output + '.axf')), *map(str, objects)]
        r = subprocess.run(cmd, capture_output=True, text=True, errors='replace')
        log.append(r.stdout + r.stderr)
        (folder / 'build.log').write_text('\n'.join(log), encoding='utf-8')
        if r.returncode:
            raise RuntimeError(r.stdout + r.stderr)
        text = mapfile.read_text(errors='replace')
        rom = int(re.search(r'Total ROM Size .*?\s(\d+)\s+\(', text)[1])
        ram = int(re.search(r'Total RW\s+Size .*?\s(\d+)\s+\(', text)[1])
        assert rom <= 65536 and ram <= 20480, (output, rom, ram)
        startup = next(source for source in paths if source.suffix.lower() == '.s')
        known = int(re.search(r'Maximum Stack Usage\s*=\s*(\d+)\s+bytes', (folder / (output + '.htm')).read_text())[1])
        allocated = int(re.search(r'Stack_Size\s+EQU\s+(\S+)', startup.read_text())[1], 0)
        motor = project == 'motor/USER/WHEELTEC.uvprojx'
        assert known + (512 if motor else 1024) <= allocated, (output, known, allocated)
        if not motor:
            section = re.search(r'^\s+0x([0-9a-fA-F]+)\s+(?:(?:-|0x[0-9a-fA-F]+)\s+)?0x([0-9a-fA-F]+)\s+Zero\s+RW\s+\d+\s+STACK\s+', text, re.M)
            assert section
            check_stack(startup, text, folder / (output + '.htm'), int(section[1], 16) + int(section[2], 16))
        results.append(dict(board=output, target=target.findtext('TargetName'), rom_bytes=rom,
                            ram_bytes=ram, optimization='O1', hex_generated=False,
                            allocated_stack=allocated, known_call_depth=known,
                            stack_runtime_measured=False))
        print(results[-1], flush=True)
    summary = OUT / ('summary-bdf2.json' if args.bdf2 else 'summary.json')
    summary.write_text(json.dumps(results, indent=2) + '\n', encoding='utf-8')
    print('PASS: four BDF2 targets' if args.bdf2 else 'PASS: four default targets use the Qx=22000 Qomega=400 R=3 S=4 observer configuration')


if __name__ == '__main__':
    main()
