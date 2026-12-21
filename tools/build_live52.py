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


def build(uv, mask, bench=False, retry=False):
    boards = json.loads(BASELINE.read_text())['boards']
    target = f'Live52Bench{mask:02d}' if bench else f'Live52RT{mask:02d}'
    if retry:
        target += 'Retry'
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
        xml = xml.replace(BASE_DEFINES, defines.encode(), 1)
        controls = ET.fromstring(xml).findall('.//Cads/VariousControls/Define')
        if len(controls) != 1 or not (controls[0].text or '').startswith(defines):
            raise RuntimeError(f'{board}: cannot verify C compiler bench and link flags')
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
    manifest.write_text(json.dumps({'links': mask, 'bench': bench, 'retry': retry, 'sha256': hashes}, indent=2) + '\n')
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
        if info.get('retry'):
            mode += " Single measurement retry enabled."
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
    args = parser.parse_args()
    # Preserve existing explicit experiment and bench commands, including fault injection opt-in.
    if args.links is None:
        args.links = 0 if args.bench else 7
        args.retry = args.retry or not args.bench
    build(args.uv.resolve(), args.links, args.bench, args.retry)
