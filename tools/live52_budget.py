"""Wire-time model and optional post-run checks. No serial or device access."""
import argparse
from pathlib import Path
import re


def estimate(links, extra_bytes, receipt=False, compact=False, guard=False, mg1125=False):
    guard = guard or mg1125
    compact = compact or guard
    uart = 1.0 if links & 1 else 0.5
    peer, gp2, mg = (4.5 if links & bit else 2.25 for bit in (2, 4, 8))
    if mg1125:
        if links != 7:
            raise ValueError('MG1125 requires links=7')
        mg = 1.125
    # Microseconds. UART is 8N1. Full-duplex SPI counts the longer direction once.
    truncation, feedback, prefix, fragment = (75, 51, 587, 75) if receipt else (107, 115, 747, 99)
    command = (2 * 64 * 8 / mg + max(75 * 10 / uart, 19 * 8 / gp2)
               + (75 + truncation + 11 + 11) * 8 / peer + max(43 * 10 / uart, 51 * 8 / gp2))
    prepare = 64 * 8 / mg + feedback * 8 / gp2 + prefix * 8 / peer + 19 * 10 / uart
    refill = (4 * fragment + 19 + 31) * 8 / gp2
    if compact:
        meas, slot, ack = (17, 15, 27) if mg1125 else (28, 24, 40)
        command = ((meas+slot) * 8 / mg + max(69 * 10 / uart, 13 * 8 / gp2)
                   + (69 + 69 + 5 + 5) * 8 / peer + max(37 * 10 / uart, 45 * 8 / gp2))
        prepare = ack * 8 / mg + 45 * 8 / gp2 + 581 * 8 / peer + 13 * 10 / uart
        refill = (4 * 69 + 13 + 25) * 8 / gp2
    if guard:
        command += slot * 8 / mg
    extra = extra_bytes * 8 / peer
    return command, prepare, refill, extra


def record(path, prefix):
    lines = [line for line in path.read_text(errors='replace').splitlines() if line.startswith(prefix)]
    if len(lines) != 1:
        raise ValueError(f'Expected exactly one {prefix} record in {path}')
    result = {}
    for token in lines[0][len(prefix):].split():
        if not re.fullmatch(r'[a-z_]+=\d+', token):
            raise ValueError(f'Invalid field {token}')
        key, value = token.split('=')
        if key in result:
            raise ValueError(f'Duplicate field {key}')
        result[key] = int(value)
    return result


def check(g, m, shared=False):
    if any(g[k] != m[k] for k in ('links', 'hi', 'lo')) or g['links'] > 15:
        raise ValueError('Mismatched session or link selection')
    if (g['n'], m['n'], g['gaps'], g['missing'], g['done'], m['fault']) != (4096, 4096, 4095, 0, 1, 0):
        raise ValueError('Incomplete or faulted run')
    if any(k in g or k in m for k in ('retries', 'last_retry', 'resent', 'last_resent')):
        retry = g.get('retries')
        last = g.get('last_retry')
        if (retry is None or last is None or (retry, last) != (m.get('resent'), m.get('last_resent'))
                or not (retry == last == 0 or 0 < retry <= last <= 4096 and (shared or retry < last))):
            raise ValueError('Invalid or mismatched retry counters')
        types = (3, 4, 5, 12) if shared else (3,)
        if retry and (g.get('bad_row') != last or g.get('bad_type') not in types or g.get('bad_fields') != 16):
            raise ValueError('Unexpected rejected frame')
    if not (0 < g['cmd_max_us'] <= m['checked_us'] < 9000 and
            10000 <= m['boundary_us'] <= 10150 and m['boundary_us'] <= m['ack_us'] < 12000 and
            0 < g['gap_min_us'] < 65536 and 0 < g['prep_max_us'] < 65536 and
            1 <= m['row'] <= 4096 and 1 <= g['cmd_row'] <= 4096 and
            1 <= g['gap_row'] <= 4095 and 1 <= g['prep_row'] <= 4095):
        raise ValueError('Invalid timing or deadline miss')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--extra-bytes', type=int, default=0,
                        help='total additional P1-P2 clocked bytes including framing')
    parser.add_argument('--gateway', type=Path)
    parser.add_argument('--motor', type=Path)
    parser.add_argument('--receipt', action='store_true', help='use RT07 two-state frame sizes')
    parser.add_argument('--compact', action='store_true', help='use RT07 short frames')
    parser.add_argument('--guard', action='store_true', help='include one 24-byte confirmation per row')
    parser.add_argument('--shared', action='store_true', help='four frame types share one retry')
    parser.add_argument('--mg1125', action='store_true', help='short frames on M-G SPI at 1.125 MHz')
    args = parser.parse_args()
    args.shared |= args.mg1125
    args.guard |= args.shared
    if args.mg1125:
        print('M-G 74 B, 526.2 us wire time. Command retry adds 3 x 15 B (320 us) and >=3 x 100 us CS gaps.')
    elif args.shared:
        print('On a command retry only, add 3 x 24 B (256 us wire time) and >=3 x 100 us CS gaps.')
    args.compact |= args.guard
    if args.guard:
        print('Guard also requires >=100 us between READ and CONFIRM, excluded from wire time.')
    args.receipt |= args.compact
    if args.extra_bytes < 0 or bool(args.gateway) != bool(args.motor):
        parser.error('Use nonnegative byte counts and provide both logs or neither')
    print('Wire estimates (us), excluding CPU, IRQ, startup, stalls and jitter')
    print('links   command   apply-to-ready   refill   extra-peer')
    for links in ((7,) if args.receipt else (0, 1, 3, 7, 15)):
        cmd, prep, refill, extra = estimate(links, args.extra_bytes, args.receipt, args.compact, args.guard, args.mg1125)
        print(f'{links:5d} {cmd:9.1f} {prep:16.1f} {refill:8.1f} {extra:12.1f}')
    if args.gateway:
        try:
            g = record(args.gateway, 'RT ')
            m = record(args.motor, 'MT RT ')
            check(g, m, args.shared)
        except (KeyError, ValueError) as error:
            parser.error(str(error))
        slack = 9000 - m['checked_us']
        print(f"Measured command margin {slack} us at row {m['row']}, ACK margin {12000-m['ack_us']} us")
        print(f"G minimum READY-to-next-receipt gap {g['gap_min_us']} us, after row {g['gap_row']}")
        if args.extra_bytes:
            extra = estimate(g['links'], args.extra_bytes)[3]
            print(f'Command margin minus extra wire time only {slack-extra:.1f} us')
            print('Additional compute, turnaround and jitter still need measurement.')


if __name__ == '__main__':
    main()
