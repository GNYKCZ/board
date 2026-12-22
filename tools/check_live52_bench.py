"""Compare G serial traces and paired G/M timing summaries. No device access."""
import argparse
from hashlib import sha256
from pathlib import Path
import re

from live52_budget import check, record


def validate(folder, receipt=False, compact=False, guard=False, shared=False, mg1125=False):
    shared = shared or mg1125
    guard = guard or shared
    compact = compact or guard
    receipt = receipt or compact
    summary = folder / 'summary.log'
    g = record(summary, 'RT ')
    m = record(summary, 'MT RT ')
    check(g, m, shared)
    refill = record(summary, 'RF ')
    if (refill['stock'], refill['n'], refill['empty'], refill['invalid'], refill['min_after']) != (2, 4094, 0, 0, 1):
        raise ValueError(f'{folder}: unexpected material counters')
    status = [s for s in summary.read_text().splitlines() if s.startswith('MOTOR ')]
    if len(status) != 1:
        raise ValueError(f'{folder}: expected one MOTOR line')
    fields = dict(token.split('=', 1) for token in status[0].split()[1:])
    retry = receipt or fields.get('profile') == str(0x52544231)
    profile = 0x52584236 if mg1125 else 0x52584235 if shared else 0x52584234 if guard else 0x52584233 if compact else 0x52584232 if receipt else 0x52544230 + int(retry)
    if receipt and g['links'] != 7:
        raise ValueError(f'{folder}: expected RT07 links')
    if retry and (g.get('retries'), g.get('last_retry'), g.get('bad_row'),
                  g.get('bad_type'), g.get('bad_fields')) != (32, 4096, 4096, 12 if shared else 3, 16):
        raise ValueError(f'{folder}: unexpected injection or recovery count')
    expected = dict(profile=profile, count=4096, phase=7, mstate=8, err=0, mfault=0, spi_err=0)
    if any(fields.get(k) != str(v) for k, v in expected.items()):
        raise ValueError(f'{folder}: wrong profile, incomplete or faulted run')
    rows = []
    for line in (folder / 'trace.log').read_text(encoding='ascii').splitlines():
        if not line or (line.startswith('G ') and 'FAIL' not in line and 'G LOG GAP' not in line):
            continue
        if not re.fullmatch(r'\d+(?:,-?\d+\.\d{3}){3}', line) or int(line.split(',')[0]) != len(rows)+1:
            raise ValueError(f'{folder}: invalid trace at row {len(rows)+1}')
        rows.append(line)
    if len(rows) != 4096:
        raise ValueError(f'{folder}: expected 4096 rows')
    print(f"{folder.name} links={g['links']} command_margin_us={9000-m['checked_us']} "
          f"ack_margin_us={12000-m['ack_us']} gap_min_us={g['gap_min_us']}")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+', help='directories containing summary.log and trace.log')
    parser.add_argument('--receipt', action='store_true', help='verify the two-state RT07 bench profile')
    parser.add_argument('--compact', action='store_true', help='verify the short-frame bench profile')
    parser.add_argument('--guard', action='store_true', help='verify the guarded bench profile')
    parser.add_argument('--shared', action='store_true', help='share one retry across four frame types, implies --guard')
    parser.add_argument('--mg1125', action='store_true', help='short M-G frames at 1.125 MHz, implies --shared')
    args = parser.parse_args()
    args.shared |= args.mg1125
    args.guard |= args.shared
    reference = validate(args.folders[0], args.receipt, args.compact, args.guard, args.shared, args.mg1125)
    for folder in args.folders[1:]:
        for i, (a, b) in enumerate(zip(reference, validate(folder, args.receipt, args.compact, args.guard, args.shared, args.mg1125)), 1):
            if a != b:
                raise ValueError(f'{folder}: row {i} differs from {args.folders[0]}')
    digest = sha256(('\n'.join(reference)+'\n').encode('ascii')).hexdigest()
    print(f'PASS {len(args.folders)} runs, 4096 rows, SHA256 (numeric lines, LF) {digest}')


if __name__ == '__main__':
    main()
