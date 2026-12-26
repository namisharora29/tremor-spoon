"""
Tremor-stabilizing spoon handle -- parametric STL generator (pure Python, no dependencies).

Outputs (in ./out):
  handle_base.stl   - tray that holds breadboard, SG90 servo, MPU6050 IMU
  handle_lid.stl    - screw-on lid with locating lip
  preview_*.png     - rendered previews

All units are millimetres. Change the PARAMETERS block and re-run:
  python3 make_handle.py

Coordinate system: X = along the handle (x=0 is the FRONT, where the servo shaft comes out),
Y = across the handle, Z = up.  Print the base floor-down and the lid plate-down: no supports.

Each part is a union of overlapping watertight solids. Slicers (Cura, PrusaSlicer, Bambu,
Orca) merge overlapping volumes automatically.
"""
import math, os, struct, zlib

# ============================ PARAMETERS ============================
# Components
BB_L, BB_W, BB_H = 50.0, 35.0, 10.0        # mini breadboard (user-supplied 5 x 3.5 x 1 cm)
SERVO_BODY_W, SERVO_BODY_T = 22.8, 12.2    # SG90 body cross-section (long side, short side)
SERVO_TAB_SPAN = 32.2                      # SG90 tab-to-tab length
SERVO_TAB_HOLE_PITCH = 27.5                # SG90 tab screw-hole centre distance
SERVO_BELOW_TAB = 15.9                     # SG90 body length from tab to bottom
IMU_L, IMU_W = 21.2, 16.4                  # GY-521 / MPU6050 board

# Fit / print settings
CLR = 0.4            # clearance per side for pockets
T_SIDE = 2.5         # side wall thickness
T_FRONT = 3.0        # front wall (servo mount) thickness
T_REAR = 2.5         # rear wall thickness
T_FLOOR = 2.5        # floor thickness
T_LID = 2.5          # lid plate thickness
CORNER_R = 5.0       # rounded vertical edges of the handle (grip comfort)
INNER_H = 26.0       # inside height (breadboard 10 mm + room for jumper wires)

# Internal layout along X (inside, starting at the inner face of the front wall)
SERVO_BAY = 20.0     # servo body behind its tabs (15.9) + wire exit
IMU_ZONE = 22.0
REAR_ZONE = 10.0     # cable exit + zip-tie anchor + lid screw bosses
CABLE_HOLE_D = 8.0
SCREW_PILOT_D = 1.8  # M2 self-tapping into bosses
LID_HOLE_D = 2.4     # M2 clearance in lid
SERVO_SCREW_D = 2.2  # M2 through holes in front wall for servo tabs
BOSS_R = 3.2
LIP_T, LIP_H, LIP_CLR = 1.5, 3.0, 0.3
# ====================================================================

W_IN = BB_W + 1.0                          # 0.5 mm clearance each side
L_IN = SERVO_BAY + IMU_ZONE + (BB_L + 2 * CLR) + REAR_ZONE
W = W_IN + 2 * T_SIDE
L = T_FRONT + L_IN + T_REAR
H = T_FLOOR + INNER_H                       # top of walls
X_IN0, X_IN1 = T_FRONT, L - T_REAR
Y_IN = W_IN / 2
SERVO_ZC = T_FLOOR + INNER_H / 2            # servo shaft height (= middle of closed handle)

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
    'xy': lambda u, v, w: (u, v, w),   # profile in XY, extruded along Z
    'yz': lambda u, v, w: (w, u, v),   # profile in YZ, extruded along X
}

def extrude(outer, holes, w0, w1, plane='xy'):
    """Watertight prism of a 2D polygon-with-holes. Returns list of triangles (3 xyz tuples)."""
    outer = as_ccw(outer)
    holes = [as_cw(h) for h in holes]
    merged = bridge_holes(outer, holes) if holes else outer
    m = MAPS[plane]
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

# ---------------------------------------------------------------- the design
def corner_piece(t_end, rear):
    """Rounded vertical corner (+y side); mirrored for the others."""
    r = CORNER_R
    pts = [(r + r * math.cos(math.radians(a)), W / 2 - r + r * math.sin(math.radians(a)))
           for a in [90 + 90 * i / 10 for i in range(11)]]
    pts += [(t_end, W / 2 - r), (t_end, Y_IN), (r, Y_IN)]
    return pts

def mirror(poly, mx, my):
    return [((L - x) if mx else x, (-y) if my else y) for x, y in poly]

def build_base():
    P = Part()
    r = CORNER_R
    ys = W / 2 - r                                         # straight part of end walls
    P.add('floor', extrude(rounded_rect(0, L, -W / 2, W / 2, r), [], 0, T_FLOOR))
    # side walls
    P.add('wall+y', box(r, L - r, Y_IN, W / 2, 0, H))
    P.add('wall-y', box(r, L - r, -W / 2, -Y_IN, 0, H))
    # 4 rounded corners
    for rear in (False, True):
        for neg in (False, True):
            poly = corner_piece(T_REAR if rear else T_FRONT, rear)
            P.add(f'corner{rear}{neg}', extrude(mirror(poly, rear, neg), [], 0, H))
    # front wall: rectangular window for SG90 body + 2 tab screw holes
    win = rect(-(SERVO_BODY_W / 2 + CLR), SERVO_BODY_W / 2 + CLR,
               SERVO_ZC - SERVO_BODY_T / 2 - CLR, SERVO_ZC + SERVO_BODY_T / 2 + CLR)
    holes = [win] + [circle(s * SERVO_TAB_HOLE_PITCH / 2, SERVO_ZC, SERVO_SCREW_D / 2, 16) for s in (-1, 1)]
    P.add('front', extrude(rect(-ys, ys, 0, H), holes, 0, T_FRONT, 'yz'))
    # rear wall: cable hole
    cz = T_FLOOR + CABLE_HOLE_D / 2 + 1.0
    P.add('rear', extrude(rect(-ys, ys, 0, H), [circle(0, cz, CABLE_HOLE_D / 2)], L - T_REAR, L, 'yz'))
    # servo cradle under the servo body (stops it sagging / twisting)
    cr_top = SERVO_ZC - SERVO_BODY_T / 2 - 0.2
    P.add('cradle', box(X_IN0 + 5, X_IN0 + SERVO_BELOW_TAB - 1, -10, 10, T_FLOOR - 0.5, cr_top))
    # IMU locating rim
    xi = X_IN0 + SERVO_BAY + IMU_ZONE / 2
    iu, iv = IMU_W / 2 + CLR, IMU_L / 2 + CLR     # IMU long side across the handle
    rt, rz = 1.2, T_FLOOR + 2.0
    P.add('imu_f', box(xi - iu - rt, xi - iu, -iv - rt, iv + rt, T_FLOOR - 0.5, rz))
    P.add('imu_b', box(xi + iu, xi + iu + rt, -iv - rt, iv + rt, T_FLOOR - 0.5, rz))
    P.add('imu_l', box(xi - iu - rt, xi + iu + rt, iv, iv + rt, T_FLOOR - 0.5, rz))
    P.add('imu_r', box(xi - iu - rt, xi + iu + rt, -iv - rt, -iv, T_FLOOR - 0.5, rz))
    # breadboard end stops (side walls locate it across)
    bb0 = X_IN0 + SERVO_BAY + IMU_ZONE
    bb1 = bb0 + BB_L + 2 * CLR
    P.add('bb_stop_f', box(bb0 - 1.5, bb0, -10, 10, T_FLOOR - 0.5, T_FLOOR + 3))
    P.add('bb_stop_r', box(bb1, bb1 + 1.5, -10, 10, T_FLOOR - 0.5, T_FLOOR + 3))
    # zip-tie bridge for cable strain relief
    xz = X_IN1 - REAR_ZONE / 2 - 0.5
    P.add('tie_post1', box(xz - 2, xz + 2, -5, -3, T_FLOOR - 0.5, T_FLOOR + 5))
    P.add('tie_post2', box(xz - 2, xz + 2, 3, 5, T_FLOOR - 0.5, T_FLOOR + 5))
    P.add('tie_bar', box(xz - 2, xz + 2, -5, 5, T_FLOOR + 3, T_FLOOR + 5))
    # lid screw bosses (overlap side walls by 0.7 mm so they fuse)
    for bx in boss_xs():
        for s in (-1, 1):
            by = s * (Y_IN - BOSS_R + 0.7)
            P.add(f'boss{bx}{s}', extrude(circle(bx, by, BOSS_R, 24), [circle(bx, by, SCREW_PILOT_D / 2, 12)],
                                          T_FLOOR - 0.5, H))
    return P

def boss_xs():
    return [X_IN0 + SERVO_BAY + IMU_ZONE / 2, X_IN1 - REAR_ZONE / 2 + 0.5]

def build_lid():
    P = Part()
    r = CORNER_R
    holes = [circle(bx, s * (Y_IN - BOSS_R + 0.7), LID_HOLE_D / 2, 16) for bx in boss_xs() for s in (-1, 1)]
    P.add('plate', extrude(rounded_rect(0, L, -W / 2, W / 2, r), holes, 0, T_LID))
    # locating lip (sits just inside the walls), broken around the bosses
    lo = Y_IN - LIP_CLR                      # lip outer y
    li = lo - LIP_T
    x0, x1 = X_IN0 + LIP_CLR, X_IN1 - LIP_CLR
    z0, z1 = T_LID - 0.5, T_LID + LIP_H
    P.add('lip_front', box(x0, x0 + LIP_T, -lo, lo, z0, z1))
    P.add('lip_rear', box(x1 - LIP_T, x1, -lo, lo, z0, z1))
    gaps = sorted([(bx - BOSS_R - 0.6, bx + BOSS_R + 0.6) for bx in boss_xs()])
    segs, cur = [], x0
    for g0, g1 in gaps:
        segs.append((cur, g0)); cur = g1
    segs.append((cur, x1))
    for i, (a, b) in enumerate(segs):
        if b - a > 2:
            P.add(f'lip+{i}', box(a, b, li, lo, z0, z1))
            P.add(f'lip-{i}', box(a, b, -lo, -li, z0, z1))
    return P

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

# ---------------------------------------------------------------- main
if __name__ == '__main__':
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'out')
    os.makedirs(out, exist_ok=True)
    base, lid = build_base(), build_lid()
    write_stl(os.path.join(out, 'handle_base.stl'), base.tris())
    write_stl(os.path.join(out, 'handle_lid.stl'), lid.tris())
    print(f"Outer size (closed): {L:.1f} x {W:.1f} x {H + T_LID:.1f} mm  (L x W x H)")
    print(f"Inside: {L_IN:.1f} x {W_IN:.1f} x {INNER_H:.1f} mm")
    print(f"Base: {len(base.shells)} solids, {len(base.tris())} triangles; Lid: {len(lid.shells)} solids")
    print(f"Servo shaft height: {SERVO_ZC:.1f} mm (handle centre = {(H + T_LID) / 2:.1f})")
    bt, lt = base.tris(), lid.tris()
    shifted_lid = [tuple((p[0], p[1] + W + 15, p[2]) for p in t) for t in lt]
    render([bt, shifted_lid], os.path.join(out, 'preview_iso.png'), eye=(-1.0, -1.2, 1.1),
           colors=[(110, 165, 210), (200, 170, 110)])
    render([bt], os.path.join(out, 'preview_front.png'), eye=(-1.0, -0.35, 0.35))
    render([bt], os.path.join(out, 'preview_top.png'), eye=(-0.35, -0.25, 1.0))
    print("wrote", out)
