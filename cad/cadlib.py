"""Tiny pure-Python CAD kit: polygon-with-holes extrusion, watertight check, STL writer, PNG renderer."""
import math, os, struct, zlib

# ---------------------------------------------------------------- 2D helpers
def orient(p, q, r):
    return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

def signed_area(poly):
    return 0.5 * sum(poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1]
                     for i in range(len(poly)))

def as_ccw(p): return p if signed_area(p) > 0 else p[::-1]
def as_cw(p): return p if signed_area(p) < 0 else p[::-1]

def rect(u0, u1, v0, v1):
    return [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]

def circle(cu, cv, r, n=32):
    return [(cu + r * math.cos(2 * math.pi * i / n), cv + r * math.sin(2 * math.pi * i / n)) for i in range(n)]

def rounded_rect(u0, u1, v0, v1, r, n=10):
    pts = []
    for (cu, cv, a0) in [(u1 - r, v0 + r, -90), (u1 - r, v1 - r, 0), (u0 + r, v1 - r, 90), (u0 + r, v0 + r, 180)]:
        for i in range(n + 1):
            a = math.radians(a0 + 90 * i / n)
            pts.append((cu + r * math.cos(a), cv + r * math.sin(a)))
    return pts

def seg_cross(a, b, c, d):
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    return o1 * o2 < -1e-12 and o3 * o4 < -1e-12

def pt_seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    t = max(0, min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)

def bridge_holes(outer, holes):
    """Merge CW holes into a CCW outer loop with zero-width bridges."""
    poly = list(outer)
    pending = sorted(holes, key=lambda h: -max(p[0] for p in h))
    for hi, hole in enumerate(pending):
        others = pending[hi + 1:]
        mi = max(range(len(hole)), key=lambda i: hole[i][0])
        M = hole[mi]
        cands = sorted(range(len(poly)), key=lambda i: math.dist(poly[i], M))
        chosen = None
        for vi in cands:
            V = poly[vi]
            ok = True
            loops = [poly, hole] + others
            for lp in loops:
                for k in range(len(lp)):
                    a, b = lp[k], lp[(k + 1) % len(lp)]
                    if seg_cross(M, V, a, b):
                        ok = False; break
                    for w in (a,):
                        if w != V and w != M and pt_seg_dist(w, M, V) < 1e-7:
                            ok = False; break
                    if not ok: break
                if not ok: break
            if ok:
                chosen = vi; break
        if chosen is None:
            raise RuntimeError("no bridge found")
        vi = chosen
        poly = poly[:vi + 1] + hole[mi:] + hole[:mi + 1] + poly[vi:]
    return poly

def in_tri(p, a, b, c):
    return orient(a, b, p) >= -1e-9 and orient(b, c, p) >= -1e-9 and orient(c, a, p) >= -1e-9

def earclip(poly):
    idx = list(range(len(poly)))
    tris = []
    while len(idx) > 3:
        n = len(idx)
        found = False
        for allow_flat in (False, True):
            for k in range(n):
                i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % n]
                a, b, c = poly[i0], poly[i1], poly[i2]
                o = orient(a, b, c)
                if (o <= 1e-10 and not allow_flat) or o < -1e-10:
                    continue
                ok = True
                if o > 1e-10:
                    for j in idx:
                        if j in (i0, i1, i2): continue
                        p = poly[j]
                        if p == a or p == b or p == c: continue
                        if in_tri(p, a, b, c):
                            ok = False; break
                if ok:
                    if o > 1e-10:
                        tris.append((i0, i1, i2))
                    idx.pop(k); found = True; break
            if found: break
        if not found:
            raise RuntimeError("ear clipping stalled")
    if orient(*(poly[i] for i in idx)) > 1e-10:
        tris.append(tuple(idx))
    return tris

# ---------------------------------------------------------------- 3D solids
MAPS = {
    'xy': (lambda u, v, w: (u, v, w), False),   # profile in XY (u=x, v=y), extruded along Z
    'yz': (lambda u, v, w: (w, u, v), False),   # profile in YZ (u=y, v=z), extruded along X
    'xz': (lambda u, v, w: (u, w, v), True),    # profile in XZ (u=x, v=z), extruded along Y
}

def extrude(outer, holes, w0, w1, plane='xy'):
    """Watertight prism of a 2D polygon-with-holes. Returns list of triangles (3 xyz tuples)."""
    outer = as_ccw(outer)
    holes = [as_cw(h) for h in holes]
    merged = bridge_holes(outer, holes) if holes else outer
    m, flip = MAPS[plane]
    T = []
    for i, j, k in earclip(merged):
        a, b, c = merged[i], merged[j], merged[k]
        T.append((m(*a, w1), m(*b, w1), m(*c, w1)))
        T.append((m(*a, w0), m(*c, w0), m(*b, w0)))
    for lp in [outer] + holes:
        for i in range(len(lp)):
            p, q = lp[i], lp[(i + 1) % len(lp)]
            T.append((m(*p, w0), m(*q, w0), m(*q, w1)))
            T.append((m(*p, w0), m(*q, w1), m(*p, w1)))
    if flip:
        T = [(a, c, b) for a, b, c in T]
    return T

def box(x0, x1, y0, y1, z0, z1):
    return extrude(rect(x0, x1, y0, y1), [], z0, z1)

def check_shell(T, name):
    edges = {}
    key = lambda p: tuple(round(c, 6) for c in p)
    for t in T:
        for i in range(3):
            e = (key(t[i]), key(t[(i + 1) % 3]))
            edges[e] = edges.get(e, 0) + 1
    bad = [e for e, c in edges.items() if c != 1 or edges.get((e[1], e[0]), 0) != 1]
    vol = sum((a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6
              for a, b, c in T)
    if bad or vol <= 0:
        raise RuntimeError(f"shell {name} not watertight/oriented: {len(bad)} bad edges, vol={vol:.2f}")
    return vol

class Part:
    def __init__(self): self.shells = []
    def add(self, name, T):
        check_shell(T, name)
        self.shells.append((name, T))
    def tris(self): return [t for _, T in self.shells for t in T]

def write_stl(path, tris):
    with open(path, 'wb') as f:
        f.write(b'tremor spoon handle'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for a, b, c in tris:
            ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
            vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
            n = (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)
            l = math.sqrt(sum(x * x for x in n)) or 1
            f.write(struct.pack('<12fH', *(x / l for x in n), *a, *b, *c, 0))

# ---------------------------------------------------------------- preview renderer
def render(parts, path, eye, size=(900, 620), colors=None):
    Wd, Ht = size
    cx = sum(p[0] for T in parts for t in T for p in t) / sum(3 * len(T) for T in parts)
    cy = sum(p[1] for T in parts for t in T for p in t) / sum(3 * len(T) for T in parts)
    cz = sum(p[2] for T in parts for t in T for p in t) / sum(3 * len(T) for T in parts)
    f = [-e for e in eye]; fl = math.sqrt(sum(x * x for x in f)); f = [x / fl for x in f]
    up = (0, 0, 1)
    rgt = (f[1] * up[2] - f[2] * up[1], f[2] * up[0] - f[0] * up[2], f[0] * up[1] - f[1] * up[0])
    rl = math.sqrt(sum(x * x for x in rgt)); rgt = [x / rl for x in rgt]
    u = (rgt[1] * f[2] - rgt[2] * f[1], rgt[2] * f[0] - rgt[0] * f[2], rgt[0] * f[1] - rgt[1] * f[0])
    proj = lambda p: ((p[0] - cx) * rgt[0] + (p[1] - cy) * rgt[1] + (p[2] - cz) * rgt[2],
                      (p[0] - cx) * u[0] + (p[1] - cy) * u[1] + (p[2] - cz) * u[2],
                      (p[0] - cx) * f[0] + (p[1] - cy) * f[1] + (p[2] - cz) * f[2])
    allp = [proj(p) for T in parts for t in T for p in t]
    sx = max(abs(p[0]) for p in allp); sy = max(abs(p[1]) for p in allp)
    sc = min(Wd / (2.2 * sx), Ht / (2.2 * sy))
    zb = [[1e9] * Wd for _ in range(Ht)]
    img = [[(245, 247, 250)] * Wd for _ in range(Ht)]
    light = (-0.4, -0.6, 0.7); ll = math.sqrt(sum(x * x for x in light)); light = [x / ll for x in light]
    for pi, T in enumerate(parts):
        base = colors[pi] if colors else (120, 170, 210)
        for t in T:
            a, b, c = t
            n = ((b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1]),
                 (b[2] - a[2]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[2] - a[2]),
                 (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
            nl = math.sqrt(sum(x * x for x in n)) or 1
            d = abs(sum(n[i] * light[i] for i in range(3)) / nl)
            shade = 0.35 + 0.65 * d
            col = tuple(min(255, int(ch * shade)) for ch in base)
            P = [proj(p) for p in t]
            S = [(Wd / 2 + p[0] * sc, Ht / 2 - p[1] * sc, p[2]) for p in P]
            x0 = max(0, int(min(s[0] for s in S))); x1 = min(Wd - 1, int(max(s[0] for s in S)) + 1)
            y0 = max(0, int(min(s[1] for s in S))); y1 = min(Ht - 1, int(max(s[1] for s in S)) + 1)
            (ax, ay, az), (bx, by, bz), (qx, qy, qz) = S
            den = (by - qy) * (ax - qx) + (qx - bx) * (ay - qy)
            if abs(den) < 1e-9: continue
            for yy in range(y0, y1 + 1):
                py = yy + 0.5
                row, zrow = img[yy], zb[yy]
                for xx in range(x0, x1 + 1):
                    px = xx + 0.5
                    w1 = ((by - qy) * (px - qx) + (qx - bx) * (py - qy)) / den
                    w2 = ((qy - ay) * (px - qx) + (ax - qx) * (py - qy)) / den
                    w3 = 1 - w1 - w2
                    if w1 < -1e-6 or w2 < -1e-6 or w3 < -1e-6: continue
                    z = w1 * az + w2 * bz + w3 * qz
                    if z < zrow[xx] - 1e-6:
                        zrow[xx] = z; row[xx] = col
    raw = b''.join(b'\x00' + bytes(c for px in row for c in px) for row in img)
    chunk = lambda tag, data: struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)
    with open(path, 'wb') as fh:
        fh.write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', Wd, Ht, 8, 2, 0, 0, 0))
                 + chunk(b'IDAT', zlib.compress(raw, 9)) + chunk(b'IEND', b''))


def move(T, dx=0, dy=0, dz=0):
    return [tuple((p[0] + dx, p[1] + dy, p[2] + dz) for p in t) for t in T]

def rotz180(T):
    return [tuple((-p[0], -p[1], p[2]) for p in t) for t in T]

def rotx(T, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [tuple((p[0], c * p[1] - s * p[2], s * p[1] + c * p[2]) for p in t) for t in T]

def roty(T, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [tuple((c * p[0] + s * p[2], p[1], -s * p[0] + c * p[2]) for p in t) for t in T]

def bbox(T):
    xs = [p[0] for t in T for p in t]; ys = [p[1] for t in T for p in t]; zs = [p[2] for t in T for p in t]
    return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))
