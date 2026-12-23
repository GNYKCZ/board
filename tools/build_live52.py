"""Build matched RT images from the four original Keil projects. No flashing."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
BASELINE = ROOT / 'firmware/live52-rt07-retry/build.json'
BASE_DEFINES = b'LIVE52_BENCH=0,LIVE52_FAST_LINKS=7,LIVE52_RETRY=1,'


def build(uv, mask, bench=False, retry=False, receipt=False, compact=False, guard=False, shared=False, mg1125=False, gpio10=False, cplus=False, r3_v45=False):
    cplus = cplus or r3_v45
    gpio10 = gpio10 or cplus
    mg1125 = mg1125 or gpio10
    shared = shared or mg1125
    guard = guard or shared
    compact = compact or guard
    receipt = receipt or compact
    boards = json.loads(BASELINE.read_text())['boards']
    target = f'Live52Bench{mask:02d}' if bench else f'Live52RT{mask:02d}'
    if retry:
        target += 'Retry'
    variant = {}
    if receipt:
        if mask != 7 or not retry:
            raise ValueError('Receipt requires --links 7 --retry')
        from live52_receipt import generate
        target += 'Receipt'
        variant = {'controller': generate(), 'receipt': True,
                   'wire_profile': '0x52584232' if bench else '0x52584D32'}
    if compact:
        target += 'Compact'
        variant.update(compact=True, wire_profile='0x52584233' if bench else '0x52584D33')
    if guard:
        target += 'Guard'
        variant.update(guard=True, wire_profile='0x52584234' if bench else '0x52584D34')
    if shared:
        target += 'Shared'
        variant.update(shared=True, wire_profile='0x52584235' if bench else '0x52584D35')
    if mg1125:
        target += 'MG1125'
        variant.update(mg1125=True, motor_spi_hz=1125000, wire_profile='0x52584236' if bench else '0x52584D36')
    if gpio10:
        target += 'GPIO10'
        variant.update(motor_gpio_mhz=dict(sck=10, mosi=10, miso=10, ready=10, cs=2))
    if r3_v45:
        from live52_r3_v45_fixture import generate as generate_r3_v45
        target += 'R3V45'
        variant.update(cplus=True, r3_v45=True, r3_v45_fixture=generate_r3_v45(),
                       arithmetic='p25519-cortex-m3-fused',
                       arithmetic_boards=['G', 'P1', 'P2'], dot_lengths=[5, 8, 2])
    elif cplus:
        target += 'CPlus'
        variant.update(cplus=True, arithmetic='p25519-cortex-m3-fused',
                       arithmetic_boards=['G', 'P1', 'P2'], dot_lengths=[5, 8, 2])
    manifest = ROOT / 'Build' / target / 'manifest.json'
    manifest.parent.mkdir(parents=True, exist_ok=True)
    archive = manifest.with_name(target + '.zip')
    archive.unlink(missing_ok=True)
    manifest.unlink(missing_ok=True)
    hashes = {}
    for board, spec in boards.items():
        project = ROOT / spec['project']
        folder = project.parent
        out = folder / 'Build' / target
        out.mkdir(parents=True, exist_ok=True)
        # Keep all relative include, source and scatter paths in the same directory.
        xml = project.read_bytes().replace(spec['target'].encode(), target.encode())
        if xml.count(b'<Define>' + BASE_DEFINES) != 1:
            raise RuntimeError(f'{board}: unexpected baseline configuration')
        defines = f'LIVE52_BENCH={int(bench)},LIVE52_FAST_LINKS={mask},LIVE52_RETRY={int(retry)},'
        if receipt:
            defines += 'LIVE52_RECEIPT=1,'
        if compact:
            defines += 'LIVE52_COMPACT=1,'
        if guard and board in ('G', 'M'):
            defines += 'LIVE52_GUARD=1,'
            if shared:
                defines += 'LIVE52_SHARED_RETRY=1,'
            if mg1125:
                defines += 'LIVE52_MG1125=1,'
            if gpio10:
                defines += 'LIVE52_MG_GPIO10=1,'
        if cplus and board in variant['arithmetic_boards']:
            defines += 'LIVE52_CPLUS=1,'
            if r3_v45:
                defines += 'LIVE52_R3_V45=1,'
            # Add the assembler (and R3 v4.5 C files) next to field.c in the board's own Keil group.
            tree = ET.fromstring(xml)
            groups = [files for files in tree.findall('.//Group/Files')
                      if any(f.findtext('FileName') == 'field.c' for f in files.findall('File'))]
            if len(groups) != 1:
                raise RuntimeError(f'{board}: missing or ambiguous field.c group')
            source = ET.SubElement(groups[0], 'File')
            ET.SubElement(source, 'FileName').text = 'p25519_m3.s'
            ET.SubElement(source, 'FileType').text = '2'
            ET.SubElement(source, 'FilePath').text = r'..\experiments\p25519\p25519_m3.s'
            if r3_v45:
                extra_c = [('r3_v45_common.c', r'..\Common\r3_v45_common.c')]
                if board == 'G':
                    extra_c.append(('r3_v45_gateway.c', r'.\APP\r3_v45_gateway.c'))
                    inc = tree.find('.//Cads/VariousControls/IncludePath')
                    if inc is not None and r'..\Common' not in (inc.text or ''):
                        inc.text = (inc.text or '') + r';..\Common'
                else:
                    extra_c.append(('r3_v45_peer.c', r'..\Common\r3_v45_peer.c'))
                for fname, fpath in extra_c:
                    cnode = ET.SubElement(groups[0], 'File')
                    ET.SubElement(cnode, 'FileName').text = fname
                    ET.SubElement(cnode, 'FileType').text = '1'
                    ET.SubElement(cnode, 'FilePath').text = fpath
            xml = ET.tostring(tree, encoding='utf-8', xml_declaration=True)
        xml = xml.replace(BASE_DEFINES, defines.encode(), 1)
        controls = ET.fromstring(xml).findall('.//Cads/VariousControls/Define')
        if len(controls) != 1 or not (controls[0].text or '').startswith(defines):
            raise RuntimeError(f'{board}: cannot verify C compiler bench and link flags')
        if cplus:
            # Keep a directly openable project next to the baseline for this target.
            (folder / f'{board}_{target}.uvprojx').write_bytes(xml)
        with tempfile.NamedTemporaryFile(dir=folder, suffix='.uvprojx', delete=False) as fp:
            temp = Path(fp.name)
            fp.write(xml)
        log = out / 'build.log'
        try:
            log.unlink(missing_ok=True)
            proc = subprocess.run([uv, '-r', temp.name, '-t', target, '-o', str(log.relative_to(folder))],
                                  cwd=folder, creationflags=subprocess.CREATE_NO_WINDOW, timeout=150)
            report = log.read_text(errors='replace') if log.exists() else ''
            print(board, target, '\n'.join(report.splitlines()[-4:]), flush=True)
            if proc.returncode or '0 Error(s), 0 Warning(s)' not in report or not (out / f'{board}.hex').exists():
                raise RuntimeError(f'Build failed ({proc.returncode}), see {log}')
            for ext in ('axf', 'hex'):
                path = out / f'{board}.{ext}'
                hashes[path.relative_to(ROOT).as_posix()] = hashlib.sha256(path.read_bytes()).hexdigest()
        finally:
            temp.unlink(missing_ok=True)
            temp.with_suffix('.uvoptx').unlink(missing_ok=True)
    manifest.write_text(json.dumps({'links': mask, 'bench': bench, 'retry': retry, 'sha256': hashes, **variant}, indent=2) + '\n')
    package(manifest)


def package(manifest):
    info = json.loads(manifest.read_text())
    target = manifest.parent.name
    with zipfile.ZipFile(manifest.with_name(target + '.zip'), 'w', zipfile.ZIP_DEFLATED) as z:
        checks = []
        for name, digest in info['sha256'].items():
            if name.endswith('.hex'):
                data = (ROOT / name).read_bytes()
                if hashlib.sha256(data).hexdigest() != digest:
                    raise RuntimeError(f'Build changed during packaging: {name}')
                entry = target + '-' + Path(name).name
                z.writestr(entry, data)
                checks.append(f'{digest}  {entry}')
        z.writestr('SHA256SUMS.txt', '\n'.join(checks) + '\n')
        mode = "Motor disabled, synthetic inputs." if info.get('bench') else "Motor-drive build. Compare all four HEX hashes with firmware/live52-rt07-retry before use."
        if info.get('receipt'):
            mode = ('Motor disabled, synthetic inputs.' if info['bench'] else 'Experimental drive build, pending hardware validation.')
            mode += f" Two states, previous applied voltage. Wire profile {info['wire_profile']}."
        if info.get('mg1125'):
            mode += " M-G SPI 1.125 MHz, 15-byte grants. Session and mode bound to CRC32."
        elif info.get('guard'):
            mode += " G and M require the matching 24-byte command confirmation."
        if info.get('motor_gpio_mhz'):
            mode += " M-G GPIO outputs SCK/MOSI/MISO/READY at 10 MHz, CS at 2 MHz."
        if info.get('cplus'):
            mode += " CPlus Cortex-M3 P25519 on G/P1/P2. M firmware unchanged from GPIO10."
            z.writestr('manifest.json', manifest.read_bytes())
        if info.get('retry'):
            mode += (" One shared MEAS/READ/RESULT/CONFIRM retry per sample." if info.get('shared')
                     else " Single measurement retry enabled.")
            if info.get('bench'):
                mode += " First copy corrupted every 128 rounds."
        z.writestr('README.txt', f"Profile 52 S2, LIVE52_FAST_LINKS={info['links']}. "
                   f"Public test seed. {mode} "
                   "Keep all four boards matched. See docs/LIVE52_RT.md.\n")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--uv', type=Path, default=Path('D:/Keil_v5/UV4/UV4.exe'))
    parser.add_argument('--links', type=int, choices=range(16),
                        help='explicit link mask, add --retry to enable retransmission')
    parser.add_argument('--bench', action='store_true', help='disable motor outputs and use fixed test inputs')
    parser.add_argument('--retry', action='store_true', help='one CRC-only measurement retry per round, bench injects faults')
    parser.add_argument('--receipt', action='store_true', help='two-state RT07 retry with previous applied voltage')
    parser.add_argument('--compact', action='store_true', help='short online frames, implies --receipt')
    parser.add_argument('--guard', action='store_true', help='require validated READ confirmation, implies --compact')
    parser.add_argument('--shared', action='store_true', help='share one retry across four frame types, implies --guard')
    parser.add_argument('--mg1125', action='store_true', help='short M-G frames at 1.125 MHz, implies --shared')
    parser.add_argument('--gpio10', action='store_true', help='10 MHz M-G outputs except 2 MHz CS, implies --mg1125')
    parser.add_argument('--cplus', action='store_true', help='Cortex-M3 fused arithmetic on G/P1/P2, implies --gpio10')
    parser.add_argument('--r3-v45', action='store_true', help='Research 3 v4.5 malicious-secure protocol on G/P1/P2, implies --cplus')
    args = parser.parse_args()
    args.cplus |= args.r3_v45
    args.gpio10 |= args.cplus
    args.mg1125 |= args.gpio10
    args.shared |= args.mg1125
    args.guard |= args.shared
    args.compact |= args.guard
    args.receipt |= args.compact
    if args.receipt:
        if args.links not in (None, 7):
            parser.error('--receipt requires RT07')
        args.links, args.retry = 7, True
    # Preserve existing explicit experiment and bench commands, including fault injection opt-in.
    if args.links is None:
        args.links = 0 if args.bench else 7
        args.retry = args.retry or not args.bench
    build(args.uv.resolve(), args.links, args.bench, args.retry, args.receipt, args.compact, args.guard, args.shared, args.mg1125, args.gpio10, args.cplus, args.r3_v45)
