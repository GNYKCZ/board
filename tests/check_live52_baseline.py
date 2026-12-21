"""Check the published RT07Retry images and optionally a fresh Keil build."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / 'firmware/live52-rt07-retry'


def check(built):
    info = json.loads((ARCHIVE / 'build.json').read_bytes())
    if (info['links'], info['retry'], info['bench'], info['wire_profile']) != (7, True, False, '0x52544D31'):
        raise ValueError('unexpected baseline profile')
    if set(info['boards']) != {'G', 'M', 'P1', 'P2'}:
        raise ValueError('expected four boards')
    checks = []
    for board, spec in info['boards'].items():
        project = ROOT / spec['project']
        target = ET.parse(project).find('./Targets/Target')
        if target.findtext('TargetName') != spec['target'] or spec['target'] != 'Live52RT07Retry':
            raise ValueError(f'{board}: wrong default target')
        defines = target.findtext('.//Cads/VariousControls/Define').split(',')
        flags = [flag for flag in defines if flag.startswith('LIVE52_')]
        if flags != ['LIVE52_BENCH=0', 'LIVE52_FAST_LINKS=7', 'LIVE52_RETRY=1']:
            raise ValueError(f'{board}: incorrect default configuration')
        name = board + '.hex'
        data = (ARCHIVE / name).read_bytes()
        digest = hashlib.sha256(data).hexdigest()
        if digest != spec['sha256'][name]:
            raise ValueError(f'{board}: archived HEX hash mismatch')
        checks.append(f'{digest}  {name}')
        if built:
            image = project.parent / 'Build' / spec['target'] / name
            if image.read_bytes() != data:
                raise ValueError(f'{board}: rebuilt HEX differs from the tested image')
    if (ARCHIVE / 'SHA256SUMS.txt').read_text().splitlines() != checks:
        raise ValueError('SHA256SUMS.txt differs from build.json')
    print('PASS four RT07Retry projects and archive hashes' + (' and rebuilt HEX files' if built else ''))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--built', action='store_true', help='compare local HEX files with the archive')
    check(parser.parse_args().built)
