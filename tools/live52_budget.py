"""Wire-time model and optional post-run checks. No serial or device access."""
import argparse
from pathlib import Path
import re


def estimate(links, extra_bytes):
    uart = 1.0 if links & 1 else 0.5
    peer, gp2, mg = (4.5 if links & bit else 2.25 for bit in (2, 4, 8))
    # Microseconds. UART is 8N1. Full-duplex SPI counts the longer direction once.
    command = (2 * 64 * 8 / mg + max(75 * 10 / uart, 19 * 8 / gp2)
               + (75 + 107 + 11 + 11) * 8 / peer + max(43 * 10 / uart, 51 * 8 / gp2))
    prepare = 64 * 8 / mg + 115 * 8 / gp2 + 747 * 8 / peer + 19 * 10 / uart
    refill = (4 * 99 + 19 + 31) * 8 / gp2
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


def check(g, m):
    if any(g[k] != m[k] for k in ('links', 'hi', 'lo')) or g['links'] > 15:
        raise ValueError('Mismatched session or link selection')
    if (g['n'], m['n'], g['gaps'], g['missing'], g['done'], m['fault']) != (4096, 4096, 4095, 0, 1, 0):
        raise ValueError('Incomplete or faulted run')
    if any(k in g or k in m for k in ('retries', 'last_retry', 'resent', 'last_resent')):
        retry = g.get('retries')
        last = g.get('last_retry')
        if (retry is None or last is None or (retry, last) != (m.get('resent'), m.get('last_resent'))
                or not (retry == last == 0 or 0 < retry < last <= 4096)):
            raise ValueError('Invalid or mismatched retry counters')
        if retry and (g.get('bad_row'), g.get('bad_type'), g.get('bad_fields')) != (last, 3, 16):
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
    args = parser.parse_args()
    if args.extra_bytes < 0 or bool(args.gateway) != bool(args.motor):
        parser.error('Use nonnegative byte counts and provide both logs or neither')
    print('Wire estimates (us), excluding CPU, IRQ, startup, stalls and jitter')
    print('links   command   apply-to-ready   refill   extra-peer')
    for links in (0, 1, 3, 7, 15):
        cmd, prep, refill, extra = estimate(links, args.extra_bytes)
        print(f'{links:5d} {cmd:9.1f} {prep:16.1f} {refill:8.1f} {extra:12.1f}')
    if args.gateway:
        try:
            g = record(args.gateway, 'RT ')
            m = record(args.motor, 'MT RT ')
            check(g, m)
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
