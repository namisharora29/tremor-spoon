"""
Tremor spoon v2 -- all 3D-printable parts + assembly preview.
    python3 make_parts.py          -> STLs + PNG previews in ../out_v2/

Parts
  handle_base.stl, handle_lid.stl  slim 120 x 34 x 30 mm grip (XIAO ESP32-S3, no breadboard, no Uno)
  gimbal_bracket.stl               joins roll servo horn -> holds pitch servo
  spoon_clamp.stl                  on pitch servo horn: clamps spoon shank + carries bowl IMU
  rig_crank.stl, rig_rod.stl, rig_cradle.stl, rig_tower.stl (x2), rig_motor_saddle.stl
                                   motorised "fake wrist" tremor simulator
All mm. Edit PARAMETERS, re-run. Measure YOUR parts first (calipers) - clones vary.
Handle frame: x=0 front face (spoon side), +x toward the user's wrist, z up.
"""
import os, math
from cadlib import *

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'out_v2')

# ============================ PARAMETERS ============================
# Servo (SG90 / MG90S family)
SV_W, SV_T = 22.8, 12.2        # body long side, short side
SV_BELOW_TAB = 15.9            # body length below the mounting tabs
SV_TAB_PITCH = 27.5            # tab screw-hole spacing
SV_TAB_TO_HORN = 16.0          # tab plane -> top face of horn
SV_SHAFT_OFF = 5.5             # shaft offset from body centre along the long side
HORN_L, HORN_W = 37.0, 9.5     # groove for the double-arm horn (~1.25 mm buffer each side)
SV_CLR_L, SV_CLR_T = 0.6, 1.0  # servo window buffer per side (along long side / thin side)
TAB_SLOT_IN, TAB_SLOT_OUT = 0.5, 1.5   # tab holes are slots: hole pitch 26.5-30.5 mm fits
# Boards
IMU_BOARD = (26.0, 15.0)       # user-measured MPU-6050 board (L x W)
IMU_L, IMU_W = IMU_BOARD[0] + 2.0, IMU_BOARD[1] + 2.0   # pocket: 1 mm buffer each side
XIAO_L, XIAO_W = 21.2, 18.0    # XIAO ESP32-S3 pocket
# Handle
HW, HH, HR = 34.0, 30.0, 11.0  # outer width, height, corner radius (nearly oval)
L = 120.0
WALL, FLOOR, TOPW = 2.5, 2.5, 2.5
FRONT_T, REAR_T = 4.0, 3.0
SPLIT = 24.0                   # base/lid split height
CLR = 0.3
SERVO_Z = 15.0                 # roll servo centre height (= middle of handle)
SCREW_X = [56.0, 88.0]         # lid screw positions (centre line)
# Spoon
SHANK_W, SHANK_T = 13.5, 3.5   # slot for the spoon handle (measure your spoon)
# Rig
RIG_PIVOT_H = 55.0             # pivot axle height above the board
RIG_LEVER = 110.0              # pivot -> rod pin distance (horizontal lever)
CRANK_E = [8.5, 11.0, 15.0]    # eccentric pin offsets -> about +-4.4, 5.7, 7.8 deg tremor
MOTOR_D = 25.0                 # gear-motor body diameter (25GA370 type)
MOTOR_SHAFT_D, MOTOR_SHAFT_FLAT = 4.0, 3.5   # D-shaft
# ====================================================================

YI = HW / 2 - WALL             # inner half width (14.5)
ZI_TOP = HH - TOPW             # inner roof (27.5)

def clip_half(poly, axis, val, keep_below):
    """Sutherland-Hodgman clip of a polygon by u/v <= or >= val (axis 0=u, 1=v)."""
    out = []
    n = len(poly)
    inside = lambda p: (p[axis] <= val + 1e-9) if keep_below else (p[axis] >= val - 1e-9)
    for i in range(n):
        p, q = poly[i], poly[(i + 1) % n]
        if inside(p):
            out.append(p)
        if inside(p) != inside(q):
            t = (val - p[axis]) / (q[axis] - p[axis])
            out.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
    # remove near-duplicates
    clean = []
    for p in out:
        if not clean or math.dist(p, clean[-1]) > 1e-6:
            clean.append(p)
    if math.dist(clean[0], clean[-1]) < 1e-6:
        clean.pop()
    return clean

def section():
    return rounded_rect(-HW / 2, HW / 2, 0, HH, HR, 12)

def insert_after_edge(poly, pred, pts):
    for i in range(len(poly)):
        if pred(poly[i], poly[(i + 1) % len(poly)]):
            return poly[:i + 1] + pts + poly[i + 1:]
    raise RuntimeError('edge not found')

def convex_pieces(lower):
    """Shell cross-section as overlapping CONVEX pieces (robust triangulation)."""
    sec = section()
    if lower:
        half = clip_half(sec, 1, SPLIT, True)
        return [clip_half(half, 0, YI - 0.01, False), clip_half(half, 0, -YI + 0.01, True),
                clip_half(half, 1, FLOOR + 0.01, True)]
    half = clip_half(sec, 1, SPLIT, False)
    return [clip_half(half, 0, YI - 0.01, False), clip_half(half, 0, -YI + 0.01, True),
            clip_half(half, 1, ZI_TOP - 0.01, False)]

def base_U():
    p = as_ccw(clip_half(section(), 1, SPLIT, True))
    top = lambda a, b: abs(a[1] - SPLIT) < 1e-6 and abs(b[1] - SPLIT) < 1e-6 and a[0] > b[0]
    return insert_after_edge(p, top, [(YI, SPLIT), (YI, FLOOR), (-YI, FLOOR), (-YI, SPLIT)])

def lid_U():
    p = as_ccw(clip_half(section(), 1, SPLIT, False))
    bot = lambda a, b: abs(a[1] - SPLIT) < 1e-6 and abs(b[1] - SPLIT) < 1e-6 and a[0] < b[0]
    return insert_after_edge(p, bot, [(-YI, SPLIT), (-YI, ZI_TOP), (YI, ZI_TOP), (YI, SPLIT)])

def servo_window(cu, cv, along_u=True):
    """Window for the servo body (with buffer) + two slotted tab holes. along_u: long side along u."""
    hl, ht = SV_W / 2 + SV_CLR_L, SV_T / 2 + SV_CLR_T
    holes = []
    for sgn in (-1, 1):
        a = sgn * (SV_TAB_PITCH / 2 - TAB_SLOT_IN)
        b = sgn * (SV_TAB_PITCH / 2 + TAB_SLOT_OUT)
        lo, hi = min(a, b) - 0.85, max(a, b) + 0.85
        if along_u:
            holes.append(rounded_rect(cu + lo, cu + hi, cv - 0.85, cv + 0.85, 0.84, 6))
        else:
            holes.append(rounded_rect(cu - 0.85, cu + 0.85, cv + lo, cv + hi, 0.84, 6))
    win = rect(cu - hl, cu + hl, cv - ht, cv + ht) if along_u else rect(cu - ht, cu + ht, cv - hl, cv + hl)
    return [win] + holes

# ---------------------------------------------------------------- handle
def build_handle_base():
    P = Part()
    for i, pc in enumerate(convex_pieces(True)):
        P.add(f'shell{i}', extrude(pc, [], FRONT_T - 0.01, L - REAR_T + 0.01, 'yz'))
    below = clip_half(section(), 1, SPLIT, True)
    wire_in = circle(-8.0, 4.2, 1.6, 16)
    P.add('front', extrude(below, servo_window(0, SERVO_Z) + [wire_in], 0, FRONT_T, 'yz'))
    usb_zc = FLOOR + 1.5 + 1.2 + 1.6
    usb = rect(-6.25, 6.25, usb_zc - 3.75, usb_zc + 3.75)
    pwr = circle(11.0, 8.0, 2.5, 16)
    P.add('rear', extrude(below, [usb, pwr], L - REAR_T, L, 'yz'))
    # roll-servo saddle (supports the body, stops twisting)
    P.add('saddle', box(FRONT_T + 1.5, FRONT_T + 13.0, -9, 9, FLOOR - 0.5, SERVO_Z - SV_T / 2 - SV_CLR_T))
    # handle IMU pocket: low rim
    xc, rim, rz = 37.5, 1.2, FLOOR + 1.5
    hx, hy = IMU_L / 2, IMU_W / 2
    P.add('imu_f', box(xc - hx - rim, xc - hx, -hy - rim, hy + rim, FLOOR - 0.5, rz))
    P.add('imu_b', box(xc + hx, xc + hx + rim, -hy - rim, hy + rim, FLOOR - 0.5, rz))
    P.add('imu_l', box(xc - hx - rim, xc + hx + rim, hy, hy + rim, FLOOR - 0.5, rz))
    P.add('imu_r', box(xc - hx - rim, xc + hx + rim, -hy - rim, -hy, FLOOR - 0.5, rz))
    # XIAO: two lift strips + side rails, USB-C end against the rear wall
    x0 = L - REAR_T - XIAO_L
    for s in (-1, 1):
        P.add(f'xiao_strip{s}', box(x0, L - REAR_T + 0.01, s * 6 - 1, s * 6 + 1, FLOOR - 0.5, FLOOR + 1.5))
        yr = s * (XIAO_W / 2 + CLR)
        P.add(f'xiao_rail{s}', box(x0, L - REAR_T + 0.01, min(yr, yr + s * 1.2), max(yr, yr + s * 1.2), FLOOR - 0.5, FLOOR + 4.5))
    # lid screw bosses (centre line, between components)
    for sx in SCREW_X:
        P.add(f'boss{sx}', extrude(circle(sx, 0, 2.4, 24), [circle(sx, 0, 0.85, 12)], FLOOR - 0.5, SPLIT))
    return P

def build_handle_lid():
    """Modelled in handle coordinates (z from SPLIT to HH). Exported flipped for printing."""
    P = Part()
    pcs = convex_pieces(False)
    gaps = sorted((sx - 3, sx + 3) for sx in SCREW_X)
    segs, cur = [], FRONT_T - 0.01
    for g0, g1 in gaps:
        segs.append((cur, g0)); cur = g1
    segs.append((cur, L - REAR_T + 0.01))
    for i, (a, b) in enumerate(segs):
        for j, pc in enumerate(pcs):
            P.add(f'shell{i}_{j}', extrude(pc, [], a, b, 'yz'))
    roofL = clip_half(pcs[2], 0, -5.0, True)
    roofR = clip_half(pcs[2], 0, 5.0, False)
    for sx in SCREW_X:
        P.add(f'wallL{sx}', extrude(pcs[1], [], sx - 3.01, sx + 3.01, 'yz'))
        P.add(f'wallR{sx}', extrude(pcs[0], [], sx - 3.01, sx + 3.01, 'yz'))
        P.add(f'roofL{sx}', extrude(roofL, [], sx - 3.01, sx + 3.01, 'yz'))
        P.add(f'roofR{sx}', extrude(roofR, [], sx - 3.01, sx + 3.01, 'yz'))
        P.add(f'roof{sx}', extrude(rect(sx - 3.01, sx + 3.01, -5.5, 5.5), [circle(sx, 0, 1.15, 16)], ZI_TOP - 0.01, HH))
        P.add(f'pillar{sx}', extrude(circle(sx, 0, 2.4, 24), [circle(sx, 0, 1.15, 16)], SPLIT + 0.2, ZI_TOP + 0.3))
    above = clip_half(section(), 1, SPLIT, False)
    P.add('front', extrude(above, [], 0, FRONT_T, 'yz'))
    P.add('rear', extrude(above, [], L - REAR_T, L, 'yz'))
    # locating lips that drop inside the base walls
    ly0, ly1 = YI - CLR - 1.2, YI - CLR
    for s in (-1, 1):
        y0, y1 = (ly0, ly1) if s > 0 else (-ly1, -ly0)
        P.add(f'lip{s}', box(FRONT_T + 0.5, L - REAR_T - 0.5, y0, y1, SPLIT - 3.0, ZI_TOP + 0.5))
    return P

def flip_for_print(T):
    """Lid: turn upside down (rotate 180 deg about X) and put on z=0."""
    T = rotx(T, 180)
    (x0, x1), (y0, y1), (z0, z1) = bbox(T)
    return move(T, 0, 0, -z0)

# ---------------------------------------------------------------- gimbal bracket
# Bracket frame: origin on roll axis at the horn face; +X forward (away from handle), Z up.
BR_Z = 9.5
BR_SIDE_Y0 = SV_BELOW_TAB / 2 - 3.0          # side plate so the pitch servo body is centred on the roll axis
BR_SIDE_Y1 = BR_SIDE_Y0 + 3.0                # tab plane (y)
BR_XC2 = 4.0 + 17.0                          # pitch servo body centre (x)
PITCH_X = BR_XC2 + SV_SHAFT_OFF              # pitch axis x
HORN2_Y = BR_SIDE_Y1 + SV_TAB_TO_HORN        # pitch horn face (y)

def build_bracket():
    P = Part()
    hs = rect(-HORN_L / 2, HORN_L / 2, -HORN_W / 2, HORN_W / 2)   # horn arms along Y
    plate = rect(-19, 19, -BR_Z, BR_Z)
    P.add('back_slot', extrude(plate, [hs], 0, 1.6, 'yz'))
    P.add('back', extrude(plate, [circle(0, 0, 2.6, 16)], 1.59, 4.0, 'yz'))
    P.add('side', extrude(rect(3.9, BR_XC2 + 18.5, -BR_Z, BR_Z), servo_window(BR_XC2, 0), BR_SIDE_Y0, BR_SIDE_Y1, 'xz'))
    P.add('gusset', box(3.9, BR_XC2 + 18.5, -9.0, BR_SIDE_Y0 + 0.1, -BR_Z, -SV_T / 2 - SV_CLR_T))
    P.add('rib', box(3.9, 12.0, -9.0, BR_SIDE_Y0 + 0.1, -BR_Z, BR_Z * 0.2))
    return P

# ---------------------------------------------------------------- spoon clamp
# Clamp frame: origin on the pitch axis at the horn face; +Y away from the servo, +X forward.
SPOON_Y = -HORN2_Y                            # spoon line = roll axis

def build_clamp():
    P = Part()
    hs = rect(-HORN_L / 2, HORN_L / 2, -HORN_W / 2, HORN_W / 2)   # horn arms along X
    plate = rect(-19, 23, -BR_Z, BR_Z)
    P.add('plate_slot', extrude(plate, [hs], 0, 1.6, 'xz'))
    P.add('plate', extrude(plate, [circle(0, 0, 2.6, 16)], 1.59, 4.0, 'xz'))
    P.add('crossbar', box(19, 23, SPOON_Y - 7.5, 4.0, -6.0, 6.0))
    hx0, hx1 = 22.99, 50.0
    sw, st = SHANK_W / 2 + 0.2, SHANK_T / 2 + 0.15
    P.add('jaw_low', box(hx0, hx1, SPOON_Y - 7.5, SPOON_Y + 7.5, -6.0, -st + 0.01))
    P.add('wall_a', box(hx0, hx1, SPOON_Y - 7.5, SPOON_Y - sw, -st, st))
    P.add('wall_b', box(hx0, hx1, SPOON_Y + sw, SPOON_Y + 7.5, -st, st))
    P.add('jaw_top', extrude(rect(hx0, hx1, SPOON_Y - 7.5, SPOON_Y + 7.5),
                             [circle(30.0, SPOON_Y, 1.25, 16), circle(43.0, SPOON_Y, 1.25, 16)], st - 0.01, 6.0))
    # bowl-IMU platform underneath (IMU glued under it, chip facing DOWN is fine - firmware auto-detects sign)
    px1 = max(hx1, hx0 + IMU_L + 2.4)
    hw = IMU_W / 2
    P.add('imu_plate', box(hx0, px1, SPOON_Y - hw - 1.2, SPOON_Y + hw + 1.2, -7.5, -5.99))
    for s in (-1, 1):
        y0, y1 = (SPOON_Y + hw, SPOON_Y + hw + 1.2) if s > 0 else (SPOON_Y - hw - 1.2, SPOON_Y - hw)
        P.add(f'imu_rim{s}', box(hx0, px1, y0, y1, -9.0, -7.49))
    P.add('imu_stop', box(px1 - 1.2, px1, SPOON_Y - hw - 1.2, SPOON_Y + hw + 1.2, -9.0, -7.49))
    return P

# ---------------------------------------------------------------- test rig
def build_crank():
    P = Part()
    holes = [circle(e * math.cos(math.radians(120 * i + 30)), e * math.sin(math.radians(120 * i + 30)), 1.6, 16)
             for i, e in enumerate(CRANK_E)]
    r = MOTOR_SHAFT_D / 2 + 0.1
    d_shape = clip_half(circle(0, 0, r, 32), 0, MOTOR_SHAFT_FLAT - r + 0.1, True)
    # disc (holes) and hub (D-bore); separate solids
    P.add('disc', extrude(circle(0, 0, 19.0, 64), [d_shape] + holes, 0, 5.0))
    P.add('hub', extrude(circle(0, 0, 6.0, 32), [d_shape], 4.99, 12.0))
    return P

def build_rod():
    P = Part()
    c2c = round(RIG_PIVOT_H - (MOTOR_D / 2 + 0.3 + 4), 1)    # lever pin height - motor axis height
    P.add('rod', extrude(rounded_rect(-5, c2c + 5, -5, 5, 4.9, 8), [circle(0, 0, 1.65, 16), circle(c2c, 0, 1.65, 16)], 0, 4.0))
    return P

def build_cradle():
    """Holds the spoon handle (or the handle turned on its side for roll tests). Pivots on an M5 bolt."""
    P = Part()
    iw = HW + 0.8
    ln = 70.0
    P.add('floor', box(0, ln, -iw / 2 - 3, iw / 2 + 3, 0, 3))
    for s in (-1, 1):
        y0, y1 = (iw / 2, iw / 2 + 3) if s > 0 else (-iw / 2 - 3, -iw / 2)
        # side walls with 2 zip-tie windows each
        prof = rect(0, ln, 0, 20)
        wins = [rect(12, 18, 6, 14), rect(50, 56, 6, 14)]
        P.add(f'wall{s}', extrude(prof, wins, y0, y1, 'xz'))
        # pivot ear at the rear end (M5 hole); the +y ear continues into a horizontal lever arm
        reach = 7 + RIG_LEVER + 6 if s > 0 else 14
        ear = [(-reach, 4), (0, 4), (0, 20), (-reach, 20)]
        hs = [circle(-7, 12, 2.7, 20)] + ([circle(-7 - RIG_LEVER, 12, 1.65, 16)] if s > 0 else [])
        P.add(f'ear{s}', extrude(ear, hs, y0, y1, 'xz'))
    return P

def build_tower():
    P = Part()
    prof = [(-15, 0), (15, 0), (6, RIG_PIVOT_H + 8), (-6, RIG_PIVOT_H + 8)]
    P.add('tower', extrude(prof, [circle(0, RIG_PIVOT_H, 2.7, 20)], 0, 6, 'xz'))
    P.add('foot', extrude(rect(-15, 15, -12, 18), [circle(-10, 3, 2.2, 16), circle(10, 3, 2.2, 16)], 0, 4))
    return P

def build_motor_saddle():
    P = Part()
    r = MOTOR_D / 2 + 0.3
    w = MOTOR_D + 10
    prof = [(-w / 2, 0), (w / 2, 0), (w / 2, r + 4)] + \
           [(r * math.cos(math.radians(a)), r + 4 + r * math.sin(math.radians(a))) for a in range(0, -181, -10)] + \
           [(-w / 2, r + 4)]
    for i, x0 in enumerate((0, 22)):
        P.add(f'saddle{i}', extrude(prof, [], x0, x0 + 8, 'yz'))
    P.add('base', extrude(rect(-2, 32, -w / 2, w / 2), [circle(15, -w / 2 + 4, 2.2, 16), circle(15, w / 2 - 4, 2.2, 16)], 0, 4))
    return P

# ---------------------------------------------------------------- assembly preview
def to_handle_from_bracket(T, roll_deg=0):
    """Bracket frame -> handle frame. Roll axis at (y=+SHAFT_OFF, z=SERVO_Z); horn face in front of the handle."""
    T = rotx(T, roll_deg)
    T = rotz180(T)
    return move(T, -SV_TAB_TO_HORN, SV_SHAFT_OFF, SERVO_Z)

def to_bracket_from_clamp(T, pitch_deg=0):
    T = roty(T, pitch_deg)
    return move(T, PITCH_X, HORN2_Y, 0)

def comp_box(x0, x1, y0, y1, z0, z1):
    return box(x0, x1, y0, y1, z0, z1)

def assembly():
    base = build_handle_base().tris()
    lid = build_handle_lid().tris()
    bracket = to_handle_from_bracket(build_bracket().tris())
    clamp = to_handle_from_bracket(to_bracket_from_clamp(build_clamp().tris()))
    # components (handle frame)
    servo1 = comp_box(0, SV_BELOW_TAB, -SV_W / 2, SV_W / 2, SERVO_Z - SV_T / 2, SERVO_Z + SV_T / 2) + \
             comp_box(-SV_TAB_TO_HORN + 9, 0, SV_SHAFT_OFF - 6, SV_SHAFT_OFF + 6, SERVO_Z - SV_T / 2, SERVO_Z + SV_T / 2)
    s2 = comp_box(BR_XC2 - SV_W / 2, BR_XC2 + SV_W / 2, BR_SIDE_Y1 - SV_BELOW_TAB, BR_SIDE_Y1 + 7, -SV_T / 2, SV_T / 2)
    servo2 = to_handle_from_bracket(s2)
    bl, bw = IMU_BOARD
    imu_h = comp_box(37.5 - bl / 2, 37.5 + bl / 2, -bw / 2, bw / 2, FLOOR + 1.5, FLOOR + 3.0)
    xiao = comp_box(L - REAR_T - 21, L - REAR_T, -8.9, 8.9, FLOOR + 1.5, FLOOR + 5.5)
    cap = comp_box(66, 82, -5, 5, FLOOR, FLOOR + 10)
    imu_b = to_handle_from_bracket(to_bracket_from_clamp(comp_box(24.2, 24.2 + bl, SPOON_Y - bw / 2, SPOON_Y + bw / 2, -10.6, -9.0)))
    spoon = to_handle_from_bracket(to_bracket_from_clamp(
        comp_box(24, 95, SPOON_Y - 6, SPOON_Y + 6, -1.5, 1.5) +
        extrude(rounded_rect(95, 140, SPOON_Y - 16, SPOON_Y + 16, 15, 8), [], -1.5, 1.5)))
    return [
        (base, (90, 150, 205)), (lid, (150, 195, 230)), (bracket, (230, 150, 60)), (clamp, (240, 190, 70)),
        (servo1, (40, 90, 200)), (servo2, (40, 90, 200)), (imu_h, (200, 40, 160)), (imu_b, (200, 40, 160)),
        (xiao, (40, 150, 60)), (cap, (60, 60, 60)), (spoon, (185, 185, 190)),
    ]

# ---------------------------------------------------------------- main
if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    parts = {
        'handle_base': build_handle_base().tris(),
        'handle_lid': flip_for_print(build_handle_lid().tris()),
        'gimbal_bracket': build_bracket().tris(),
        'spoon_clamp': build_clamp().tris(),
        'rig_crank': build_crank().tris(),
        'rig_rod': build_rod().tris(),
        'rig_cradle': build_cradle().tris(),
        'rig_tower': build_tower().tris(),
        'rig_motor_saddle': build_motor_saddle().tris(),
    }
    for name, T in parts.items():
        (x0, x1), (y0, y1), (z0, z1) = bbox(T)
        T = move(T, 0, 0, -z0)                      # sit on the bed
        write_stl(os.path.join(OUT, name + '.stl'), T)
        print(f"{name:18s} {x1-x0:6.1f} x {y1-y0:6.1f} x {z1-z0:6.1f} mm  {len(T)} tris")
    asm = assembly()
    render([t for t, _ in asm], os.path.join(OUT, 'assembly_iso.png'), eye=(-1.0, -1.1, 0.8),
           size=(1200, 700), colors=[c for _, c in asm])
    # cutaway: no lid, from above
    render([t for t, _ in asm if _ != (150, 195, 230)], os.path.join(OUT, 'assembly_inside.png'),
           eye=(-0.35, -0.5, 1.0), size=(1200, 700), colors=[c for _, c in asm if c != (150, 195, 230)])
    print('wrote', os.path.abspath(OUT))


# ---------------------------------------------------------------- rig + parts-sheet previews
def rig_assembly():
    H = RIG_PIVOT_H
    board = box(-170, 60, -45, 45, -12, 0)
    towers = []
    for s in (-1, 1):
        t = build_tower().tris()
        towers.append(move(t, 0, s * 28 - 3, 0))
    cradle = move(build_cradle().tris(), 7, 0, H - 12)
    handle = move(build_handle_base().tris() + build_handle_lid().tris(), 7 + 2, -HW / 2 + HW / 2, H - 12 + 3)
    handle = move(rotz180(handle), 120 + 18, 0, 0)
    pin_x = -RIG_LEVER
    y_ear = (HW + 0.8) / 2 + 1.5
    saddle = move(rotz180(build_motor_saddle().tris()), 0, 0, 0)
    saddle = [tuple((p[1], p[0], p[2]) for p in t)[::-1] for t in saddle]      # motor axis along Y
    saddle = move(saddle, pin_x, y_ear + 30, 0)
    motor = move(extrude(circle(pin_x, MOTOR_D / 2 + 4.3, MOTOR_D / 2, 32), [], 0, 50, 'xz'), 0, y_ear + 10, 0)
    crank = rotx(build_crank().tris(), 90)
    crank = move(crank, pin_x, y_ear + 7, MOTOR_D / 2 + 4.3)
    rod = rotx(move(build_rod().tris(), 0, 0, -2), 90)
    rod = [tuple((p[0], p[1], p[2]) for p in t) for t in rod]
    rod = move(roty(rod, -90), pin_x + 2, y_ear + 4, MOTOR_D / 2 + 4.3 + 8.5)
    return [(board, (205, 175, 130)), (towers[0] + towers[1], (230, 150, 60)), (cradle, (240, 190, 70)),
            (handle, (90, 150, 205)), (saddle, (120, 120, 120)), (motor, (60, 60, 60)),
            (crank, (200, 40, 160)), (rod, (40, 150, 60))]

if __name__ == '__main__':
    rig = rig_assembly()
    render([t for t, _ in rig], os.path.join(OUT, 'rig_assembly.png'), eye=(-0.6, -1.2, 0.6),
           size=(1200, 700), colors=[c for _, c in rig])
    sheet = []
    xoff = 0
    for name, fn in [('bracket', build_bracket), ('clamp', build_clamp), ('crank', build_crank),
                     ('rod', build_rod), ('tower', build_tower), ('saddle', build_motor_saddle)]:
        T = fn().tris()
        (x0, x1), (y0, y1), (z0, z1) = bbox(T)
        sheet.append(move(T, xoff - x0, -y0, -z0))
        xoff += (x1 - x0) + 15
    render(sheet, os.path.join(OUT, 'small_parts.png'), eye=(-0.5, -1.0, 0.9), size=(1400, 600),
           colors=[(230, 150, 60), (240, 190, 70), (200, 40, 160), (40, 150, 60), (230, 150, 60), (120, 120, 120)])
    print('previews done')


# ---------------------------------------------------------------- fit-test coupon (print this FIRST)
def build_fit_test():
    """Flat ~20-minute print using the SAME numbers as the real parts:
    A servo window + tab holes | B horn recess | C MPU-6050 pocket | D spoon-shank slot."""
    P = Part()
    # A: servo window plate (same window/holes as handle front wall and bracket side plate)
    P.add('A_window', extrude(rect(-22, 22, -11, 11), servo_window(0, 0), 0, 3.0))
    # B: horn recess (1.6 deep) + centre screw hole, like bracket/clamp
    hs = rect(-HORN_L / 2, HORN_L / 2, -HORN_W / 2, HORN_W / 2)
    yB = 30
    P.add('B_slot', extrude(rect(-22, 22, yB - 8, yB + 8), [move_poly(hs, 0, yB)], 2.4, 4.0))
    P.add('B_floor', extrude(rect(-22, 22, yB - 8, yB + 8), [circle(0, yB, 2.6, 16)], 0, 2.41))
    # C: MPU-6050 pocket (same rim as the handle)
    yC = 66
    hx, hy, rim = IMU_L / 2, IMU_W / 2, 1.2
    P.add('C_floor', box(-hx - rim, hx + rim, yC - hy - rim, yC + hy + rim, 0, 1.6))
    P.add('C_f', box(-hx - rim, -hx, yC - hy - rim, yC + hy + rim, 1.59, 3.1))
    P.add('C_b', box(hx, hx + rim, yC - hy - rim, yC + hy + rim, 1.59, 3.1))
    P.add('C_l', box(-hx - rim, hx + rim, yC + hy, yC + hy + rim, 1.59, 3.1))
    P.add('C_r', box(-hx - rim, hx + rim, yC - hy - rim, yC - hy, 1.59, 3.1))
    # D: spoon-shank slot (same as the clamp), as a short tube lying flat
    sw, st = SHANK_W / 2 + 0.2, SHANK_T / 2 + 0.15
    yD = 92
    zD = st + 2.5
    P.add('D_slot', extrude(rect(-sw - 2.5, sw + 2.5, 0, 2 * zD), [rect(-sw, sw, zD - st, zD + st)], yD, yD + 12, 'xz'))
    return P

def move_poly(poly, dx, dy):
    return [(x + dx, y + dy) for x, y in poly]

if __name__ == '__main__':
    T = build_fit_test().tris()
    (x0, x1), (y0, y1), (z0, z1) = bbox(T)
    write_stl(os.path.join(OUT, 'fit_test.stl'), move(T, 0, 0, -z0))
    render([T], os.path.join(OUT, 'fit_test.png'), eye=(-0.4, -0.7, 1.0), size=(900, 700), colors=[(240, 190, 70)])
    print(f"fit_test {x1-x0:.1f} x {y1-y0:.1f} x {z1-z0:.1f} mm")


# ---------------------------------------------------------------- temporary servo holder (before the XIAO arrives)
def build_servo_holder():
    """Holds roll servo SG90 #1 firmly by its tabs (same window/holes as the handle front).
    Electronics stay on a breadboard; wires leave through the rear hole. Screw/clamp the flange to a table."""
    P = Part()
    zc = 12.0                                   # servo centre height
    iw = SV_W + 2 * SV_CLR_L + 2.0              # inner width
    wy = iw / 2 + 2.5
    P.add('front', extrude(rect(-20, 20, 0, 22), servo_window(0, zc), 0, 4.0, 'yz'))
    ln = 4.0 + SV_BELOW_TAB + 8.0
    P.add('floor', box(3.99, ln, -wy, wy, 0, 3.0))
    P.add('wallL', box(3.99, ln, -wy, -iw / 2, 0, 16.0))
    P.add('wallR', box(3.99, ln, iw / 2, wy, 0, 16.0))
    P.add('saddle', box(5.5, 4.0 + SV_BELOW_TAB - 1.5, -9, 9, 2.5, zc - SV_T / 2 - SV_CLR_T))
    P.add('rear', extrude(rect(-wy, wy, 0, 16.0), [circle(0, 9.0, 3.0, 16)], ln - 0.01, ln + 3.0, 'yz'))
    # mounting flange with 2 screw holes (wood screws or a C-clamp)
    P.add('flange', extrude(rect(3.99, ln + 3.0, -wy - 14, wy + 14),
                            [circle((ln + 7) / 2, -wy - 7, 2.3, 16), circle((ln + 7) / 2, wy + 7, 2.3, 16)], 0, 3.0))
    return P

if __name__ == '__main__':
    T = build_servo_holder().tris()
    (x0, x1), (y0, y1), (z0, z1) = bbox(T)
    write_stl(os.path.join(OUT, 'servo_holder_temp.stl'), move(T, 0, 0, -z0))
    render([T], os.path.join(OUT, 'servo_holder_temp.png'), eye=(-1.0, -0.8, 0.8), size=(900, 700), colors=[(90, 150, 205)])
    print(f"servo_holder_temp {x1-x0:.1f} x {y1-y0:.1f} x {z1-z0:.1f} mm")
