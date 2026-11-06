"""Independent exact-integer field, bounded material and truncation oracle."""
P = (1 << 255) - 19
S = 1 << 16

def centered(value):
    value %= P
    return value if value <= P // 2 else value - P

def candidates(blocks, count):
    """Two little-endian candidates per block, four draws per element."""
    draws = (int.from_bytes(block[i:i+32], "little") & ((1 << 255)-1)
             for block in blocks for i in (0, 32))
    values = []
    for _ in range(count):
        for _ in range(4):
            value = next(draws, None)
            if value is None:
                raise ValueError("stream exhausted")
            if value < P:
                values.append(value)
                break
        else:
            raise ValueError("four rejected candidates")
    return values

def truncate_pair(messages, masks):
    m1, m2 = messages
    (r1, rp1), (r2, rp2) = masks
    opened = centered(m1 + m2 + S*(r1+r2) + rp1 + rp2 + S//2)
    correction = opened % S - S//2
    inverse = pow(S, -1, P)
    return ((m1+rp1-correction)*inverse % P, (m2+rp2)*inverse % P)

def split_dot(a, x, u, v, w):
    """Beaver row with four state coordinates and two measurement coordinates."""
    e = [(a[0][j]+a[1][j]-u[0][j]-u[1][j]) % P for j in range(6)]
    d = [(x[0][j]+x[1][j]-v[0][j]-v[1][j]) % P for j in range(6)]
    result = []
    for i in range(2):
        left = [(u[i][j]+(e[j] if i==0 else 0)) % P for j in range(6)]
        prefix = sum(e[j]*v[i][j] for j in range(6))
        prefix += sum(left[j]*d[j] for j in range(4))
        result.append((prefix+w[i]+sum(left[j]*d[j] for j in (4,5))) % P)
    return result
