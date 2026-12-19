"""Build matched RT images from the four original Keil projects. No flashing."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import zipfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]


def build(uv, mask):
    boards = json.loads((ROOT / 'firmware/live52-s2/build.json').read_text())['boards']
    target = f'Live52RT{mask:02d}'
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
        xml = project.read_bytes().replace(b'Live52', target.encode())
        xml = xml.replace(b'<Define>', f'<Define>LIVE52_FAST_LINKS={mask},'.encode(), 1)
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
    manifest.write_text(json.dumps({'links': mask, 'sha256': hashes}, indent=2) + '\n')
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
        z.writestr('README.txt', f"Profile 52 S2, LIVE52_FAST_LINKS={info['links']}. "
                   "Public test seed. Experimental motor-drive build. Not hardware validated. "
                   "Keep all four boards matched. See docs/LIVE52_RT.md.\n")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--uv', type=Path, default=Path('D:/Keil_v5/UV4/UV4.exe'))
    parser.add_argument('--links', type=int, default=0, choices=range(16))
    args = parser.parse_args()
    build(args.uv.resolve(), args.links)
