#!/usr/bin/env python3
"""
arm_lab.py - kinematics, trajectories and forces for the three-servo arm.

    pip install numpy matplotlib pyserial

No arm needed (plots and numbers):
    python arm_lab.py fk 0 -20 90          angles (deg) -> tip position
    python arm_lab.py ik 180 0 60          tip position (mm) -> both sets of angles
    python arm_lab.py jacobian 0 -20 90    speed and force limits in this pose
    python arm_lab.py plan 180 -60 60  180 60 60     straight line vs joint move
    python arm_lab.py torque --payload 100           shoulder torque over the reach
    python arm_lab.py square 190 0 60 --tool pen     an outline to draw (add --port to draw it)

    python arm_lab.py draw car.txt --tool pen        preview a drawing (add --port to draw it)
    python arm_lab.py draw circle 45 30 25 --tool pen      the same, without a file
    python arm_lab.py draw spiro 45 30 28 96 36 70 --tool pen     a spirograph
    python arm_lab.py demo --tool pen --slow         a show in the air, cap on

Add --tool pen whenever the pen holder is fitted. The table is z = 0, and the
pen should touch it lightly there. Without it, the tip is the pointer's.

With the arm (try 'plan' without --port first):
    python arm_lab.py read  --port COM5
    python arm_lab.py link  --port COM5              test the connection, nothing moves
    python arm_lab.py health --port COM5             what each servo says about itself, nothing moves
    python arm_lab.py stress --port COM5             motors on, standing still
    python arm_lab.py tune --tool pen --port COM5    measure and correct how far joints stop short
    python arm_lab.py watch --port COM5              move by hand, see FK live
    python arm_lab.py jog 1 5 --port COM5            joint 1 by +5 degrees
    python arm_lab.py plan 180 -60 60  180 60 60 --port COM5
    python arm_lab.py release --port COM5            hold the arm up first!

ZERO POSE: both links straight up, yaw arrow at 0.
Yaw is positive counter-clockwise from above. Shoulder and elbow are
positive leaning toward +X.
"""
import argparse, json, math, os, sys, time
import numpy as np

# ---- The arm -------------------------------------------------------------
L1, L2 = 140.0, 140.0          # mm, shoulder-elbow and elbow-tip
H = 100.0                      # mm, shoulder axis above the table
LIMITS = np.array([[-90, 90], [-105, 105], [-115, 115]], float)  # yaw +-110 with a 30 cm base cable
M_UPPER, C_UPPER = 0.134, 89.0 # kg, mm from shoulder (includes elbow servo)
M_FORE, C_FORE = 0.064, 46.0   # kg, mm from elbow (includes pointer)
G = 9.81
RATED = 0.981                  # N.m = 10 kg.cm, continuous
KT = 11 * 0.0980665            # N.m per amp, from the data sheet
PEN_SIDE = 35.0                # mm, the pen sits this far to the arm's front side
SIDE = 0.0                     # set by --tool
TABLE = 0.0                    # mm, set by --drop: where the paper really is
MAX_PAYLOAD = 200              # grams, arm stretched out

# ---- The servos ----------------------------------------------------------
IDS = [1, 2, 3]                # base, shoulder, elbow
# Check each sign with 'jog' before anything else. Flip it to -1 if that
# joint turns the wrong way.
SIGN = np.array([-1, 1, 1])
STEPS = 4096 / 360.0
MIDDLE = 2048


# ==== 1. KINEMATICS =======================================================
def on_table(p):
    """A point measured from the paper -> the same point for the arm."""
    return np.array(p, float) + [0, 0, TABLE]


def use_tool(name):
    """The pen hangs beside the forearm, so it changes the offset and the masses."""
    global SIDE, LUMPS
    if name == "pen":
        SIDE = PEN_SIDE
        LUMPS = [(M_UPPER, C_UPPER, 0.0, 0.0), (0.0554, L1, 38.0, 0.0), (0.0267, L1, 83.6, 24.1)]
    else:
        SIDE = 0.0
        LUMPS = [(M_UPPER, C_UPPER, 0.0, 0.0), (M_FORE, L1, C_FORE, 0.0)]


def fk(q, a=L1, b=L2, side=None):
    """Angles (rad) -> position (mm) of a point b along the forearm and
    'side' beside it. With no arguments, that's the tool's tip."""
    d = SIDE if side is None else side
    r = a * np.sin(q[1]) + b * np.sin(q[1] + q[2])
    z = H + a * np.cos(q[1]) + b * np.cos(q[1] + q[2])
    return np.array([r * np.cos(q[0]) + d * np.sin(q[0]),
                     r * np.sin(q[0]) - d * np.cos(q[0]), z])


def ik(p, elbow=+1):
    """Position (mm) -> angles (rad). elbow=+1 or -1 picks the solution."""
    x, y, z = p
    h = z - H
    # Seen from above, the arm's plane misses the tip by SIDE, so the reach r
    # is one leg of a right triangle, and the yaw turns a little further.
    if np.hypot(x, y) < SIDE:
        raise ValueError(f"({x:.0f}, {y:.0f}, {z:.0f}) is too close to the center")
    r = np.sqrt(x * x + y * y - SIDE**2)
    # Law of cosines gives the elbow; there are two answers, +q3 and -q3.
    c3 = (r * r + h * h - L1**2 - L2**2) / (2 * L1 * L2)
    if abs(c3) > 1 + 1e-9:
        raise ValueError(f"({x:.0f}, {y:.0f}, {z:.0f}) is out of reach")
    q3 = elbow * np.arccos(np.clip(c3, -1, 1))
    # Angle to the target, minus the part that the bent forearm adds.
    q2 = np.arctan2(r, h) - np.arctan2(L2 * np.sin(q3), L1 + L2 * np.cos(q3))
    yaw = np.arctan2(y, x) + np.arctan2(SIDE, r)
    return np.array([(yaw + np.pi) % (2 * np.pi) - np.pi, q2, q3])


def jacobian(q, a=L1, b=L2, side=None):
    """J in mm/rad: tip velocity = J @ joint velocity."""
    d = SIDE if side is None else side
    s1, c1 = np.sin(q[0]), np.cos(q[0])
    r = a * np.sin(q[1]) + b * np.sin(q[1] + q[2])
    dr2, dr3 = a * np.cos(q[1]) + b * np.cos(q[1] + q[2]), b * np.cos(q[1] + q[2])
    dz2, dz3 = -a * np.sin(q[1]) - b * np.sin(q[1] + q[2]), -b * np.sin(q[1] + q[2])
    return np.array([[-r * s1 + d * c1, dr2 * c1, dr3 * c1],
                     [r * c1 + d * s1, dr2 * s1, dr3 * s1],
                     [0, dz2, dz3]])


def problem(q):
    """Why this pose isn't allowed, or '' if it is. A rough check only."""
    d = np.degrees(q)
    for i, n in enumerate(("yaw", "shoulder", "elbow")):
        if not LIMITS[i, 0] - 1e-6 <= d[i] <= LIMITS[i, 1] + 1e-6:
            return f"{n} at {d[i]:.0f} deg is past its limit"
    low = -1.0 if SIDE else 1.0                 # the pen can slide up 3 mm
    if fk(q)[2] < low + TABLE:
        return "the tip would hit the table"
    for f in np.linspace(0, 1, 15):
        p = fk(q, L1, f * L2, 0)
        body = 22 * (1 - f)                     # half-thickness, tapering to 0
        if p[2] < body + low - 1 + TABLE:
            return "the forearm would hit the table"
        if np.hypot(p[0], p[1]) < 95 + body and p[2] < 66 + body:
            return "the forearm would hit the base"
        p = fk(q, L1, f * L2)
        if SIDE and np.hypot(p[0], p[1]) < 105 and p[2] < 72:
            return "the pen would hit the base"
    return ""


# ==== 2. TRAJECTORIES =====================================================
def quintic(n, T):
    """s goes 0 -> 1 in T seconds, with zero speed and acceleration at each end."""
    t = np.linspace(0, T, n)
    u = t / T
    return t, 10 * u**3 - 15 * u**4 + 6 * u**5


def joint_move(q0, q1, T, hz=50):
    t, s = quintic(max(int(T * hz) + 1, 5), T)
    return t, q0 + s[:, None] * (q1 - q0)


def line_move(p0, p1, T, elbow=+1, hz=50):
    t, s = quintic(max(int(T * hz) + 1, 5), T)
    return t, np.array([ik(p, elbow) for p in p0 + s[:, None] * (p1 - p0)])


def square_path(x, y, size, lift=20, speed=25):
    """Corners joined by straight lines, lifting the pen at the start and end."""
    h = size / 2
    c = [(x - h, y - h), (x + h, y - h), (x + h, y + h), (x - h, y + h), (x - h, y - h)]
    pts = [np.array([*c[0], lift])] + [np.array([*k, 0]) for k in c] + [np.array([*c[0], lift])]
    pts = [on_table(p) for p in pts]
    t, Q = [np.zeros(1)], [ik(pts[0])[None]]
    for a, b in zip(pts, pts[1:]):
        dt, dq = line_move(a, b, max(1.0, 1.875 * np.linalg.norm(b - a) / speed))
        t.append(t[-1][-1] + dt[1:])
        Q.append(dq[1:])
    return np.concatenate(t), np.concatenate(Q)


# ---- Drawings ------------------------------------------------------------
# A drawing is a text file with one shape a line, in mm. (0, 0) is the bottom
# left of the picture as seen by someone sitting OPPOSITE the arm.
SHEET_W, SHEET_H = 90.0, 60.0


def spiro(x, y, size, ring, wheel, hole):
    """A spirograph: a wheel rolls inside a ring, with the pen in a hole.
    size: outer radius in mm. ring, wheel: teeth. hole: 0 (middle) to 100 (edge).
    Returns points 0.1 mm apart along the curve."""
    if ring != int(ring) or wheel != int(wheel) or not 0 < wheel < ring:
        sys.exit("Spiro: ring and wheel are whole numbers of teeth, and the wheel is smaller")
    if size <= 0 or not 0 < hole <= 100:
        sys.exit("Spiro: the radius is more than 0, and the hole is from 1 to 100")
    turns = int(wheel) // math.gcd(int(ring), int(wheel))
    if turns > 40:
        sys.exit(f"Spiro: that needs {turns} turns to close. Pick teeth that share a factor, such as 96 and 36")
    a = np.linspace(0, 2 * np.pi * turns, 2000 * turns + 1)
    far, d = ring - wheel, wheel * hole / 100           # wheel's center, and pen from there
    p = np.c_[far * np.cos(a) + d * np.cos(far / wheel * a),
              far * np.sin(a) - d * np.sin(far / wheel * a)] * size / (far + d) + [x, y]
    return evenly(p)


def evenly(p):
    """The same line, with points 0.1 mm apart."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    even = np.linspace(0, s[-1], int(s[-1] / 0.1) + 2)
    return np.c_[np.interp(even, s, p[:, 0]), np.interp(even, s, p[:, 1])]


def letters(x, y, height, words):
    """Digits and capitals, with as few lifts as possible. x, y: bottom left corner."""
    W = 0.7                                             # width of a digit 1 high
    h = W / 2

    def arc(cx, cy, rx, ry, a, b):
        u = np.radians(np.linspace(a, b, 60))
        return [*np.c_[cx + rx * np.cos(u), cy + ry * np.sin(u)]]

    shapes = {
        "0": arc(h, 1 - h, h, h, 90, 180) + arc(h, h, h, h, 180, 360) + arc(h, 1 - h, h, h, 0, 90),
        "1": [(0.1, 0.75), (h, 1), (h, 0)],
        "2": arc(h, 1 - h, h, h, 170, -35) + [(0, 0), (W, 0)],
        "3": arc(h, 0.75, 0.3, 0.25, 150, -90) + arc(h, 0.25, h, 0.25, 90, -150),
        "4": [(0.5, 0), (0.5, 1), (0, 0.3), (W, 0.3)],
        "5": [(0.62, 1), (0.1, 1), (0.05, 0.55)] + arc(0.33, 0.32, 0.37, 0.32, 130, -150),
        "6": [(0.55, 1)] + arc(h, 0.32, h, 0.32, 160, 520),
        "7": [(0, 1), (W, 1), (0.25, 0)],
        "8": arc(h, 0.76, 0.28, 0.24, -90, 270) + arc(h, 0.26, h, 0.26, 90, -270),
        "9": arc(h, 0.68, h, 0.32, -20, 340) + [(0.15, 0)],
    }
    shapes.update({
        "A": [[(0, 0), (h, 1), (W, 0)], [(0.12, 0.35), (W - 0.12, 0.35)]],
        "B": [(0, 0), (0, 1), (0.35, 1)] + arc(0.35, 0.76, 0.27, 0.24, 90, -90) + [(0, 0.52), (0.38, 0.52)] + arc(0.38, 0.26, 0.32, 0.26, 90, -90) + [(0, 0)],
        "C": arc(0.4, 0.5, 0.4, 0.5, 50, 310),
        "D": [(0, 0), (0, 1), (0.2, 1)] + arc(0.2, 0.5, 0.5, 0.5, 90, -90) + [(0, 0)],
        "E": [[(0.62, 1), (0, 1), (0, 0), (0.62, 0)], [(0, 0.52), (0.52, 0.52)]],
        "F": [[(0.62, 1), (0, 1), (0, 0)], [(0, 0.52), (0.5, 0.52)]],
        "G": arc(0.4, 0.5, 0.4, 0.5, 50, 335) + [(W, 0.45), (0.42, 0.45)],
        "H": [[(0, 1), (0, 0)], [(W, 1), (W, 0)], [(0, 0.5), (W, 0.5)]],
        "I": [(h, 1), (h, 0)],
        "J": [(0.55, 1), (0.55, 0.28)] + arc(0.28, 0.28, 0.27, 0.28, 0, -160),
        "K": [[(0, 1), (0, 0)], [(W, 1), (0, 0.42)], [(0.22, 0.6), (W, 0)]],
        "L": [(0, 1), (0, 0), (0.6, 0)],
        "M": [(0, 0), (0, 1), (h, 0.35), (W, 1), (W, 0)],
        "N": [(0, 0), (0, 1), (W, 0), (W, 1)],
        "O": arc(h, 0.5, h, 0.5, 90, 450),
        "P": [(0, 0), (0, 1), (0.4, 1)] + arc(0.4, 0.73, 0.28, 0.27, 90, -90) + [(0, 0.46)],
        "Q": [arc(h, 0.5, h, 0.5, 90, 450), [(0.42, 0.28), (W, 0)]],
        "R": [(0, 0), (0, 1), (0.4, 1)] + arc(0.4, 0.73, 0.28, 0.27, 90, -90) + [(0, 0.46), (0.3, 0.46), (W, 0)],
        "S": arc(h, 0.75, 0.31, 0.25, 40, 270) + arc(h, 0.25, 0.33, 0.25, 90, -140),
        "T": [[(0, 1), (W, 1)], [(h, 1), (h, 0)]],
        "U": [(0, 1), (0, h)] + arc(h, h, h, h, 180, 360) + [(W, 1)],
        "V": [(0, 1), (h, 0), (W, 1)],
        "W": [(0, 1), (0.17, 0), (h, 0.65), (W - 0.17, 0), (W, 1)],
        "X": [[(0, 1), (W, 0)], [(W, 1), (0, 0)]],
        "Y": [[(0, 1), (h, 0.5), (W, 1)], [(h, 0.5), (h, 0)]],
        "Z": [(0, 1), (W, 1), (0, 0), (W, 0)],
        "-": [(0.1, 0.5), (W - 0.1, 0.5)],
        "!": [[(h, 1), (h, 0.3)], [(h, 0.08), (h, 0)]],
    })
    out = []
    for c in words:
        if c != " ":
            s = shapes[c]                               # one line, or a list of lines
            for line in (s if isinstance(s[0], list) else [s]):
                out.append(evenly(np.array(line) * height + [x, y]))
        x += (0.45 if c == " " else W + 0.25) * height
    if not out:
        raise ValueError
    return out


def along(p, speed, push=150.0, start=60.0):
    """When to be at each point of a curve: at 'speed' mm/s, slower in tight
    bends (push, mm/s^2 sideways) and easing in and out (start, mm/s^2)."""
    ds = np.linalg.norm(np.diff(p, axis=0), axis=1)
    s = np.r_[0, np.cumsum(ds)]
    step = 5                                            # look 0.5 mm either way for the bend
    a, b = p[step:-step] - p[:-2 * step], p[2 * step:] - p[step:-step]
    turn = np.abs(np.arctan2(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0], (a * b).sum(1)))
    bend = np.pad(turn / (step * ds.mean()), step, mode="edge")
    v = np.minimum(speed, np.sqrt(push / np.maximum(bend, 1e-9)))
    v[0] = v[-1] = 0
    for k in range(1, len(v)):                          # speed up gently ...
        v[k] = min(v[k], math.sqrt(v[k - 1] ** 2 + 2 * start * ds[k - 1]))
    for k in range(len(v) - 2, -1, -1):                 # ... and slow down in time
        v[k] = min(v[k], math.sqrt(v[k + 1] ** 2 + 2 * start * ds[k]))
    return np.r_[0, np.cumsum(2 * ds / (v[1:] + v[:-1]))], s


def read_drawing(words):
    """A file name, or shapes typed directly with + between them -> list of
    strokes, each a list of pieces to draw in one go."""
    strokes = []
    if words[0].lower() in ("line", "box", "circle", "arc", "spiro", "number", "text"):
        name, rows = "what you typed", " ".join(words).split("+")
    elif len(words) == 1:
        name = words[0]
        try:
            rows = open(name, encoding="utf-8-sig").readlines()
        except OSError:
            sys.exit(f"There's no file called {name} in this folder")
    else:
        sys.exit("Give a file name, or shapes such as: draw circle 45 30 25 + box 10 10 20 20, or spiro 45 30 28 96 36 70")
    for n, row in enumerate(rows, 1):
        words = row.split("#")[0].replace(",", " ").split()
        if not words:
            continue
        kind = words[0].lower()
        try:
            if kind == "text":
                x, y, height = [float(x) for x in words[1:4]]
                strokes += [[("spiro", p)] for p in letters(x, y, height, " ".join(words[4:]).upper())]
                continue
            v = [float(x) for x in words[1:]]
            if kind == "line" and len(v) >= 4 and len(v) % 2 == 0:
                strokes.append([("to", p) for p in zip(v[::2], v[1::2])])
            elif kind == "box" and len(v) == 4:
                x, y, w, h = v
                strokes.append([("to", p) for p in ((x, y), (x + w, y), (x + w, y + h), (x, y + h), (x, y))])
            elif kind == "circle" and len(v) == 3:
                strokes.append([("arc", (*v, 0.0, 360.0))])
            elif kind == "arc" and len(v) == 5:
                strokes.append([("arc", tuple(v))])
            elif kind == "spiro" and len(v) == 6:
                strokes.append([("spiro", spiro(*v))])
            elif kind == "number" and len(v) == 4 and words[4].isdigit() and v[2] > 0:
                strokes += [[("spiro", p)] for p in letters(*v[:3], words[4])]
            else:
                raise ValueError
        except (ValueError, KeyError):
            sys.exit(f"Shape or line {n} of {name} isn't clear: {row.strip()}\n"
                     "Use: line x y x y ...  |  box x y width height  |  circle x y radius  |  "
                     "arc x y radius from to  |  spiro x y radius ring wheel hole  |  number x y height digits  |  text x y height WORDS")
    if not strokes:
        sys.exit(f"{name} has no shapes in it")
    return strokes


def sheet(p, z=0.0):
    """Picture point -> point for the arm. Right for the viewer is +y, up is toward the base."""
    return on_table([220.0 - p[1], p[0] - SHEET_W / 2, z])


def draw_path(strokes, speed=30, lift=10):
    """Strokes -> times, angles, and the picture lines for the preview."""
    t, Q, ink = [np.zeros(1)], [], []

    def add(points, T):
        n = max(int(T * 50) + 1, 5)
        tt, u = quintic(n, T)
        q = np.array([ik(points(x)) for x in u])
        if not Q:
            Q.append(q[:1])
        t.append(t[-1][-1] + tt[1:])
        Q.append(q[1:])

    def straight(a, b, za=0.0, zb=0.0, v=None):
        a, b = np.array(a, float), np.array(b, float)
        A, B = sheet(a, za), sheet(b, zb)
        T = max(0.35, 1.875 * np.linalg.norm(B - A) / (v or speed))
        add(lambda x: A + x * (B - A), T)

    here = None
    for stroke in strokes:
        kind, v = stroke[0]
        if kind == "arc":
            x, y, r, a0, a1 = v
            on = lambda u: np.array([x + r * np.cos(np.radians(a0 + u * (a1 - a0))),
                                     y + r * np.sin(np.radians(a0 + u * (a1 - a0)))])
            first, last = on(0), on(1)
        elif kind == "spiro":
            first, last = v[0], v[-1]
        else:
            first, last = np.array(v), np.array(stroke[-1][1])
        if here is None:
            straight(first, first, lift, lift)
        else:
            straight(here, first, lift, lift, 60)
        straight(first, first, lift, 0, 25)
        if kind == "arc":
            T = max(0.8, 1.875 * r * abs(np.radians(a1 - a0)) / speed)
            add(lambda u: sheet(on(u)), T)
            ink.append(np.array([on(u) for u in np.linspace(0, 1, 60)]))
        elif kind == "spiro":
            tt, _ = along(v, speed)
            at = np.linspace(0, tt[-1], int(tt[-1] * 50) + 2)
            q = np.array([ik(sheet((np.interp(x, tt, v[:, 0]), np.interp(x, tt, v[:, 1])))) for x in at])
            t.append(t[-1][-1] + at[1:])
            Q.append(q[1:])
            ink.append(v)
        else:
            pts = [np.array(p) for _, p in stroke]
            for a, b in zip(pts, pts[1:]):
                straight(a, b)
            ink.append(np.array(pts))
        straight(last, last, 0, lift, 25)
        here = last
    return np.concatenate(t), np.concatenate(Q), ink


def demo_path(slow=False):
    """A short show: wake up, look around, wave, draw a circle in the air, bow."""
    k = 2.0 if slow else 1.0
    ready_pose = np.radians([0, -20, 90])
    t, Q = [np.zeros(1)], [ready_pose[None]]

    def add(dt, dq):
        t.append(t[-1][-1] + dt[1:])
        Q.append(dq[1:])

    def to(yaw, shoulder, elbow, T):
        add(*joint_move(Q[-1][-1], np.radians([yaw, shoulder, elbow]), T * k))

    def rest(T):
        add(*joint_move(Q[-1][-1], Q[-1][-1], T))

    to(60, -20, 70, 2.2)                        # look one way
    rest(0.3)
    to(-60, -20, 70, 3.2)                       # and the other
    rest(0.3)
    to(0, -12, 30, 2.2)                         # stretch up
    for e in (62, 25, 62, 25):                  # wave
        to(0, -12, e, 0.9)
    rest(0.3)
    # A circle that only the maths can draw: all three joints move at once.
    c, r = np.array([165.0, 0.0, 235.0]), 45.0
    to(*np.degrees(ik(c + [0, 0, r])), 2.2)
    tc, sc = quintic(int(6 * k * 50) + 1, 6 * k)
    add(tc, np.array([ik(c + r * np.array([0, np.sin(a), np.cos(a)])) for a in 4 * np.pi * sc]))
    rest(0.3)
    to(0, 25, 75, 2.0)                          # bow
    rest(0.6)
    to(0, -20, 90, 2.2)
    return np.concatenate(t), np.concatenate(Q)


def lowest(Q, cap=45):
    """Lowest point (mm) of the forearm and tool, with 'cap' mm past the tip."""
    return min(fk(q, L1, b)[2] for q in Q for b in np.linspace(0, L2 + cap, 8))


def check_path(Q):
    for q in Q:
        why = problem(q)
        if why:
            raise ValueError(f"Path refused: {why}")


# ==== 3. FORCES ===========================================================
def masses(payload_g):
    """(mass, along the upper arm, along the forearm, beside it) for each lump."""
    return LUMPS + [(payload_g / 1000, L1, L2, SIDE)]


def gravity_torque(q, payload_g=0):
    """Torque (N.m) each servo must supply to hold still: sum of J^T (m g)."""
    up = np.array([0, 0, G])
    return sum(m * jacobian(q, a, b, d).T @ up for m, a, b, d in masses(payload_g)) / 1000


def motion_torque(t, Q, payload_g=0):
    """Same idea while moving: tau = sum J^T m (a + g). Lumps are points."""
    tau = np.zeros_like(Q)
    for m, a, b, d in masses(payload_g):
        P = np.array([fk(q, a, b, d) for q in Q]) / 1000
        acc = np.gradient(np.gradient(P, t, axis=0), t, axis=0) + [0, 0, G]
        tau += np.array([jacobian(q, a, b, d).T @ (m * f) for q, f in zip(Q, acc)]) / 1000
    return tau


# ---- Correcting how far the joints stop short ------------------------------
TUNE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "arm_tune.json")
# short: rad each joint stops before its target, whichever way it comes from.
# bias:  rad it is always off the same way, from gravity for example.
SMOOTH = False                              # set by --smooth
TUNE = {"short": [0.0, 0.0, 0.0], "bias": [0.0, 0.0, 0.0]}


def load_tune(use=True):
    TUNE["short"], TUNE["bias"] = [0.0] * 3, [0.0] * 3
    if use and os.path.exists(TUNE_FILE):
        try:
            d = json.load(open(TUNE_FILE))
            TUNE["short"] = [float(np.clip(x, 0, np.radians(1))) for x in d["short"]]
            TUNE["bias"] = [float(np.clip(x, -np.radians(1.5), np.radians(1.5))) for x in d["bias"]]
            print("Correction on (deg):", np.round(np.degrees(TUNE["short"]), 2))
        except (ValueError, KeyError, TypeError):
            print("arm_tune.json can't be read, so no correction is used")


class Aim:
    """Aims a little past the target, in the direction each joint is moving."""

    def __init__(self):
        self.way = np.zeros(3)                  # -1 .. 1, eased so nothing jumps
        self.sign = np.zeros(3)

    def __call__(self, goal, speed, dt):
        moving = np.abs(speed) > np.radians(0.25)       # standing still keeps the last way
        self.sign = np.where(moving, np.sign(speed), self.sign)
        self.way += (self.sign - self.way) * min(1.0, dt / 0.05)
        return goal + self.way * TUNE["short"] - np.array(TUNE["bias"])


# ==== 4. SERVO BUS ========================================================
class Stuck(Exception):
    """A servo that still answers, but doesn't go where it's told."""


class Bus:
    """Just enough of the ST servo protocol, over the driver board's USB."""
    TORQUE, ACC, GOAL, LIMIT, POS = 40, 41, 42, 48, 56

    def __init__(self, port):
        import serial
        self.s = serial.Serial()
        self.s.port, self.s.timeout = port, 0.02
        # Both lines off before opening, so the board doesn't restart and
        # drop out of forwarding mode.
        self.s.dtr = self.s.rts = False
        self.s.open()
        time.sleep(0.5)
        for turn in range(2):
            for baud in (115200, 1000000):
                self.s.baudrate = baud
                time.sleep(0.1)
                self.s.reset_input_buffer()
                found = [i for i in IDS if self._try(i)]
                if found == IDS:
                    print(f"Found servos {IDS} at {baud} baud")
                    return
                if found:
                    sys.exit(f"Only servos {found} answered. Check the others' cables.")
            if turn == 0:
                input("No answer yet. With 12 V on, press 'Start Serial Forwarding' "
                      "on the board's web page now, then press Enter here: ")
        self.s.close()
        sys.exit("Still no answer. Check the 12 V plug, the COM port and the USB cable.")

    def _try(self, i):
        for _ in range(3):
            try:
                self.read(i, self.POS, 2)
                return True
            except IOError:
                pass
        return False

    @staticmethod
    def packet(i, cmd, data):
        body = [i, len(data) + 2, cmd, *data]
        return bytes([255, 255, *body, ~sum(body) & 255])

    def read(self, i, addr, n):
        """Ask servo i for n bytes. Skips anything on the line that isn't its answer."""
        self.s.reset_input_buffer()
        self.s.write(self.packet(i, 2, [addr, n]))
        buf, end = b"", time.perf_counter() + 0.06
        while time.perf_counter() < end:
            buf += self.s.read(max(1, 6 + n - len(buf)))
            k = buf.find(bytes([255, 255, i, n + 2]))
            if k >= 0 and len(buf) >= k + 6 + n:
                r = buf[k:k + 6 + n]
                if ~sum(r[2:-1]) & 255 == r[-1]:
                    return r[5:-1]
                break
            if k > 0:
                buf = buf[k:]
        raise IOError(f"servo {i} did not answer")

    def write(self, i, addr, data):
        self.s.write(self.packet(i, 3, [addr, *data]))
        self.s.read(6)                          # its acknowledgement

    def state(self, tries=8):
        """Angles (rad), current (A), voltage, temperature."""
        q, amp, volt, temp = [], [], [], []
        for i in IDS:
            d = None
            for _ in range(tries):
                try:
                    d = self.read(i, self.POS, 15)
                    break
                except IOError:
                    time.sleep(0.005)
            if d is None:
                raise IOError(f"servo {i} stopped answering")
            w = lambda k: d[k] | d[k + 1] << 8
            sg = lambda v: -(v & 0x7FFF) if v & 0x8000 else v
            q.append((sg(w(0)) - MIDDLE) / STEPS)
            amp.append(sg(w(13)) * 0.0065)
            volt.append(d[6] / 10)
            temp.append(d[7])
        return np.radians(np.array(q) * SIGN), np.array(amp) * SIGN, volt, temp

    def send(self, q, rate=None, least=60):
        """Goal angles (rad), and how fast to go there (rad/s, one per joint)."""
        steps = np.rint(MIDDLE + np.degrees(q) * SIGN * STEPS).astype(int)
        rates = [1500] * 3 if rate is None else np.degrees(np.abs(rate)) * STEPS
        data = [self.GOAL, 6]
        for i, p, v in zip(IDS, steps, rates):
            p, v = int(np.clip(p, 0, 4095)), int(np.clip(v, least, 1500))
            data += [i, p & 255, p >> 8, 0, 0, v & 255, v >> 8]
        self.s.write(self.packet(254, 0x83, data))

    def one(self, k):
        """Angle (rad) and current (A) of a single joint. Quicker than state()."""
        d = self.read(IDS[k], self.POS, 15)
        w = lambda n: d[n] | d[n + 1] << 8
        sg = lambda v: -(v & 0x7FFF) if v & 0x8000 else v
        return np.radians((sg(w(0)) - MIDDLE) / STEPS) * SIGN[k], sg(w(13)) * 0.0065 * SIGN[k]

    def hold(self):
        """Hold where it is now, so nothing jumps, at half torque."""
        q = self.state()[0]
        self.send(q)
        for i in IDS:
            self.write(i, self.LIMIT, [500 & 255, 500 >> 8])
            self.write(i, self.ACC, [0])
        self.send(q)
        for i in IDS:
            self.write(i, self.TORQUE, [1])
        return q

    def release(self):
        for i in IDS:
            self.write(i, self.TORQUE, [0])

    def health(self):
        """What each servo says about itself. Only reads, so nothing moves."""
        flags = {1: "voltage", 2: "position sensor", 4: "temperature", 8: "current", 32: "overload"}
        for i in IDS:
            for _ in range(8):
                try:
                    on = self.read(i, self.TORQUE, 1)[0]
                    cap = self.read(i, self.LIMIT, 2)
                    d = self.read(i, self.POS, 15)
                    break
                except IOError:
                    time.sleep(0.005)
            else:
                print(f"  Servo {i}: doesn't answer")
                continue
            load = (d[4] | d[5] << 8) & 0x3FF
            amp = ((d[13] | d[14] << 8) & 0x7FFF) * 0.0065
            fault = [name for bit, name in flags.items() if d[9] & bit]
            print(f"  Servo {i}: motor {'ON' if on else 'OFF'}, {d[6] / 10:.1f} V, {d[7]} C, "
                  f"load {load / 10:.0f}%, {amp:.2f} A, torque limit {(cap[0] | cap[1] << 8) / 10:.0f}%, "
                  f"fault: {', '.join(fault) or 'none'}")

    def explain(self):
        """After a silence: who answers now, and did anything switch itself off?"""
        print("\nThe arm stopped answering. Looking for the reason...")
        seen, end, start = {}, time.perf_counter() + 4, time.perf_counter()
        while time.perf_counter() < end and len(seen) < len(IDS):
            for i in IDS:
                if i in seen:
                    continue
                try:
                    on = self.read(i, self.TORQUE, 1)[0]
                    d = self.read(i, 62, 2)
                    seen[i] = (time.perf_counter() - start, on, d[0] / 10, d[1])
                except IOError:
                    pass
        for i in IDS:
            if i in seen:
                w, on, v, c = seen[i]
                print(f"  Servo {i}: back after {w:.1f} s, motor {'ON' if on else 'OFF'}, {v:.1f} V, {c} C")
            else:
                print(f"  Servo {i}: still silent")
        if not seen:
            print("  => Nothing answers. The board has probably restarted or left forwarding mode.")
        elif any(not on for _, on, _, _ in seen.values()):
            print("  => A motor is OFF that should be on: that servo lost power for a moment.")
        elif len(seen) < len(IDS):
            print("  => Look at the cable just before the first silent servo.")
        else:
            print("  => All servos kept their power, so only the messages got lost.")

    def stress(self, seconds=6):
        """Motors on, standing still, with the same messages as a real move."""
        q = self.hold()
        ok = bad = 0
        low = 99.0
        start = due = time.perf_counter()
        while time.perf_counter() - start < seconds:
            self.send(q)
            if time.perf_counter() >= due:
                due += 0.1
                time.sleep(0.004)
                try:
                    low = min(low, *self.state(tries=1)[2])
                    ok += 1
                except IOError:
                    bad += 1
            time.sleep(0.02)
        print(f"Standing still with the motors on: {ok} readings came back, {bad} were lost. Lowest voltage {low:.1f} V")
        if ok == 0:
            self.explain()

    def tune(self, q0, step=4, rounds=3):
        """Come to the same angles from both sides, and see where each joint stops."""
        short, bias = [], []
        for k, name in enumerate(("base", "shoulder", "elbow")):
            off = {1: [], -1: []}
            for _ in range(rounds):
                for way in (1, -1):
                    for back in (-way * np.radians(step), 0.0):
                        q = np.array(q0, float)
                        q[k] += back
                        self.send(q, [np.radians(12)] * 3)
                        time.sleep(0.9)
                    got = []
                    for _ in range(6):
                        try:
                            got.append(self.one(k)[0])
                        except IOError:
                            pass
                        time.sleep(0.02)
                    if got:
                        off[way].append(np.median(got) - q0[k])
            if min(len(off[1]), len(off[-1])) < 2:
                raise IOError(f"too few answers from the {name}")
            up, down = np.median(off[1]), np.median(off[-1])
            short.append(max(0.0, (down - up) / 2))
            bias.append((up + down) / 2)
            print(f"  {name:9s} stops {np.degrees(short[-1]):.2f} deg short, and is always off by {np.degrees(bias[-1]):+.2f} deg")
        return short, bias

    def glide(self, t, Q):
        """Like run(), but in place of "go to the next point" each order says
        "keep going at this speed", with a goal the servo should never reach.
        A late order then doesn't make a joint stop and start again."""
        x = np.arange(0, t[-1] + 0.02, 0.01)
        X = np.array([np.interp(x, t, Q[:, k]) for k in range(3)]).T
        aim, V = Aim(), np.gradient(X, x, axis=0)
        Y = np.array([aim(q, v, 0.01) for q, v in zip(X, V)])       # what to ask for
        for _ in range(2):                                          # take the edges off
            Y[1:-1] = (Y[:-2] + 2 * Y[1:-1] + Y[2:]) / 4
        U = np.gradient(Y, x, axis=0)
        see = lambda A, at: np.array([np.interp(at, x, A[:, k]) for k in range(3)])
        REACH, LEAST = 0.15, np.radians(0.9)
        got, far = [[], [], []], [0, 0, 0]
        p, goal, rate = Y[0].copy(), Y[0].copy(), np.zeros(3)       # where the servos should be by now
        start = heard = time.perf_counter()
        before, due, k, asked, missed = 0.0, 0.3, 0, 0, 0

        def model(now):
            nonlocal p, before
            p = p + np.clip(goal - p, -rate * (now - before), rate * (now - before))
            before = now

        try:
            while True:
                now = time.perf_counter() - start
                if now >= t[-1]:
                    break
                model(now)
                goal = see(Y, now) + see(U, now) * REACH
                rate = np.maximum(np.abs(goal - p) / REACH, LEAST)
                self.send(goal, rate, 10)
                time.sleep(0.012)
                if now >= due:
                    due, asked = now + 0.15, asked + 1
                    try:
                        q, amp = self.one(k)
                        heard = time.perf_counter()
                        now = heard - start
                        model(now)
                        got[k].append((now, q, amp))
                        want = see(X, now)[k]
                        # nudge the model toward what the servo says
                        p[k] += 0.25 * (q + see(Y, now)[k] - want - p[k])
                        far[k] = far[k] + 1 if abs(np.degrees(q - want)) > 3 + 0.1 * np.degrees(rate[k]) else 0
                        if far[k] >= 3:
                            raise Stuck(f"servo {IDS[k]} is {abs(np.degrees(q - want)):.0f} deg behind")
                    except IOError as e:
                        missed += 1
                        if time.perf_counter() - heard > 2.5:
                            raise IOError(f"no answers for a while, last: {e}")
                    k = (k + 1) % 3
        except (KeyboardInterrupt, IOError, Stuck) as e:
            if isinstance(e, Stuck):
                print("\nA joint isn't following. Its state right now:")
                self.health()
            elif isinstance(e, IOError):
                self.explain()
            try:
                self.send(self.state()[0])
            except IOError:
                pass
            sys.exit(f"\nStopped ({e or 'Ctrl+C'}). The arm is still powered. Hold it, then run 'release'.")
        self.send(Y[-1], [0.5] * 3)
        time.sleep(0.1)
        if missed:
            print(f"({missed} of {asked} readings were lost, the move wasn't affected)")
        if min(len(g) for g in got) < 2:
            return np.empty((0, 7))
        G = [np.array(g) for g in got]
        x = np.arange(max(g[0, 0] for g in G), min(g[-1, 0] for g in G), 0.1)
        return np.column_stack([x] + [np.interp(x, g[:, 0], g[:, 1]) for g in G]
                               + [np.interp(x, g[:, 0], g[:, 2]) for g in G])

    def run(self, t, Q):
        """Follow a path and log what really happened. Ctrl+C stops and holds.

        Each order is worked out for the present moment, so a slow computer
        skips points instead of sending late ones in a burst."""
        t, Q = np.asarray(t, float), np.asarray(Q, float)
        at = lambda x: np.array([np.interp(x, t, Q[:, k]) for k in range(3)])
        if SMOOTH:
            return self.glide(t, Q)
        AHEAD = 0.08                            # s, orders reach this far ahead
        got = [[], [], []]                      # (time, angle, current) per joint
        asked = missed = 0
        start = heard = time.perf_counter()
        due, k = 0.0, 0
        aim, before = Aim(), 0.0
        far = [0, 0, 0]                         # readings in a row far off the path
        try:
            while True:
                now = time.perf_counter() - start
                goal, here = at(now + AHEAD), at(now)
                speed = (goal - here) / AHEAD
                self.send(aim(goal, speed, now - before), 1.2 * np.abs(speed) + np.radians(3))
                before = now
                if now >= t[-1] + 0.15:
                    break
                time.sleep(0.012)               # let the order get through
                if now >= due:                  # ask one joint at a time
                    due, asked = now + 0.07, asked + 1
                    try:
                        q, amp = self.one(k)
                        heard = time.perf_counter()
                        got[k].append((heard - start, q, amp))
                        off = abs(np.degrees(q - at(heard - start)[k]))
                        slack = 3 + 0.1 * abs(np.degrees(speed[k]))   # deg, more when it's fast
                        far[k] = far[k] + 1 if off > slack else 0
                        if far[k] >= 3:
                            raise Stuck(f"servo {IDS[k]} is {off:.0f} deg behind")
                    except IOError as e:
                        missed += 1
                        if time.perf_counter() - heard > 1.5:
                            raise IOError(f"no answers for a while, last: {e}")
                    k = (k + 1) % 3
        except (KeyboardInterrupt, IOError, Stuck) as e:
            if isinstance(e, Stuck):
                print("\nA joint isn't following. Its state right now:")
                self.health()
            elif isinstance(e, IOError):
                self.explain()
            try:
                self.send(self.state()[0])
            except IOError:
                pass
            sys.exit(f"\nStopped ({e or 'Ctrl+C'}). The arm is still powered. Hold it, then run 'release'.")
        self.send(aim(Q[-1], np.zeros(3), 0.02), [0.5] * 3)
        if missed:
            print(f"({missed} of {asked} readings were lost, the move wasn't affected)")
        if min(len(g) for g in got) < 2:
            return np.empty((0, 7))
        G = [np.array(g) for g in got]
        x = np.arange(max(g[0, 0] for g in G), min(g[-1, 0] for g in G), 0.1)
        return np.column_stack([x] + [np.interp(x, g[:, 0], g[:, 1]) for g in G]
                               + [np.interp(x, g[:, 0], g[:, 2]) for g in G])


# ==== COMMANDS ============================================================
def deg(q):
    return "yaw {:.1f}, shoulder {:.1f}, elbow {:.1f} deg".format(*np.degrees(q))


def xyz(p):
    return "x {:.1f}, y {:.1f}, z {:.1f} mm".format(*p)


def slow_to(bus, q1):
    q0 = bus.hold()
    T = max(1.5, 1.875 * np.abs(np.degrees(q1 - q0)).max() / 30)    # 30 deg/s peak
    t, Q = joint_move(q0, q1, T)
    check_path(Q)
    print(f"Moving to the start in {T:.1f} s")
    bus.run(t, Q)


def ready(text):
    print(text)
    if input("Base clamped, hands and face clear? Type yes: ").strip().lower() != "yes":
        sys.exit("Not moving.")


def show(a, plt):
    if a.save:
        plt.savefig(a.save, dpi=140, bbox_inches="tight")
        print("Saved", a.save)
    else:
        plt.show()


def main():
    P = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    S = P.add_subparsers(dest="cmd", required=True)
    for name, args in dict(fk="yaw shoulder elbow", ik="x y z", jacobian="yaw shoulder elbow",
                           plan="x0 y0 z0 x1 y1 z1", torque="", square="x y size", demo="", draw="file", link="", tune="", stress="", health="", read="", watch="",
                           jog="joint degrees", release="").items():
        p = S.add_parser(name)
        for x in args.split():
            if x == "file":
                p.add_argument(x, nargs="+", help="a file, or shapes like: circle 45 30 25 + box 10 10 20 20, or spiro 45 30 28 96 36 70")
            else:
                p.add_argument(x, type=int if x == "joint" else float)
        p.add_argument("--payload", type=float, default=0, help="grams at the tip")
        p.add_argument("--time", type=float, default=3, help="seconds for the move")
        p.add_argument("--elbow", type=int, choices=(1, -1), default=1)
        p.add_argument("--save", help="write the plot to this file")
        p.add_argument("--tool", choices=("pointer", "pen"), default="pointer")
        p.add_argument("--drop", type=float, default=0, help="mm the pen must go lower to meet the paper")
        p.add_argument("--raw", action="store_true", help="without the correction from 'tune'")
        p.add_argument("--smooth", action="store_true", help="steady speeds in place of steps (new, being tested)")
        p.add_argument("--speed", type=float, default=30, help="drawing speed, mm/s")
        p.add_argument("--slow", action="store_true", help="demo at half speed")
        p.add_argument("--port", help="COM5, /dev/ttyUSB0 ...")
    a = P.parse_args([x if not (x[:1] == "-" and x[1:2].isdigit()) else " " + x for x in sys.argv[1:]])

    use_tool(a.tool)
    global TABLE
    if not -10 <= a.drop <= 20:
        sys.exit("Keep --drop between -10 and 20 mm")
    TABLE = -a.drop
    if a.port and a.cmd in ("draw", "square", "plan"):
        load_tune(not a.raw)
        global SMOOTH
        SMOOTH = a.smooth
    if a.cmd in ("link", "health", "tune", "stress", "read", "watch", "jog", "release") and not a.port:
        sys.exit("This one needs the arm: add --port")
    if a.tool == "pen" and a.payload:
        sys.exit("The pen's own weight is already counted, so leave out --payload")
    if not 0 <= a.payload <= MAX_PAYLOAD:
        sys.exit(f"Keep the payload between 0 and {MAX_PAYLOAD} g")
    if a.time < 1:
        sys.exit("Use at least 1 second")

    if a.cmd == "fk":
        q = np.radians([a.yaw, a.shoulder, a.elbow])
        print("Tip:", xyz(fk(q)))
        print("Allowed:", problem(q) or "yes")

    elif a.cmd == "ik":
        for e in (1, -1):
            q = ik(np.array([a.x, a.y, a.z]), e)
            print(f"elbow {e:+d}: {deg(q)}   ({problem(q) or 'allowed'})")

    elif a.cmd == "jacobian":
        q = np.radians([a.yaw, a.shoulder, a.elbow])
        J = jacobian(q)
        print("J (mm/rad):\n", np.round(J, 1))
        sv = np.linalg.svd(J, compute_uv=False)
        print("Tip speed at 1 rad/s joint speed, best to worst direction (mm/s):", np.round(sv, 1))
        if sv[-1] < 15:
            print("Nearly SINGULAR: one direction is almost lost, so a line move through here needs huge joint speeds.")
        print("Holding torque (N.m):", np.round(gravity_torque(q, a.payload), 3))
        print("Extra torque for 1 N pushed up at the tip, J^T F (N.m):",
              np.round(J.T @ [0, 0, 1] / 1000, 3))

    elif a.cmd == "torque":
        import matplotlib.pyplot as plt
        th = np.radians(np.linspace(-90, 90, 181))
        fig, ax = plt.subplots(figsize=(7, 4.2))
        for g, c in ((0, "#9a9a9a"), (100, "#f2a03d"), (200, "#d9480f")):
            y = [abs(gravity_torque(np.array([0, x, 0]), g)[1]) for x in th]
            ax.plot(np.degrees(th), y, color=c, lw=2, label=f"{g} g")
        if a.payload not in (0, 100, 200):
            ax.plot(np.degrees(th), [abs(gravity_torque(np.array([0, x, 0]), a.payload)[1]) for x in th],
                    "k", lw=2, label=f"{a.payload:g} g")
        ax.axhline(RATED, color="#444", ls="--", lw=1)
        ax.text(-88, RATED, "servo's rated load", va="bottom", fontsize=9)
        ax.set(xlabel="Shoulder angle, arm straight (deg)", ylabel="Shoulder torque (N·m)", ylim=(0, 1.1),
               title="Holding torque is the horizontal distance times the weight")
        ax.legend(frameon=False, title="Payload")
        ax.spines[["top", "right"]].set_visible(False)
        show(a, plt)

    elif a.cmd == "square":
        if a.tool != "pen":
            sys.exit("Fit the pen holder and add --tool pen. The pointer doesn't slide, so it could dig in.")
        t, Q = square_path(a.x, a.y, a.size)
        check_path(Q)
        v = np.degrees(np.abs(np.gradient(Q, t, axis=0)).max(0))
        lean = 180 - np.degrees(Q[:, 1] + Q[:, 2])
        print(f"{t[-1]:.0f} s, peak joint speed (deg/s): {np.round(v, 1)}")
        print(f"The pen leans {lean.min():.0f} to {lean.max():.0f} deg from vertical")
        if v.max() > 90:
            sys.exit("Too fast somewhere. Use a smaller square, or move it.")
        X = [np.array([fk(q) for q in Q])]
        if a.port:
            bus = Bus(a.port)
            ready("Paper taped down, and the pen's cap off? The arm will draw the square.")
            slow_to(bus, Q[0])
            log = bus.run(t, Q)
            X.append(np.array([fk(q) for q in log[:, 1:4]]))
            print("Done. The arm is still powered and holding.")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(5, 5))
        ax.plot(X[0][:, 0], X[0][:, 1], color="#d9480f", lw=2, label="planned")
        if len(X) > 1:
            ax.plot(X[1][:, 0], X[1][:, 1], "k.", label="measured")
        ax.set(title="From above", xlabel="x (mm)", ylabel="y (mm)", aspect="equal")
        ax.legend(frameon=False)
        ax.spines[["top", "right"]].set_visible(False)
        show(a, plt)

    elif a.cmd == "draw":
        if a.tool != "pen":
            sys.exit("Fit the pen and add --tool pen")
        if not 5 <= a.speed <= 60:
            sys.exit("Keep --speed between 5 and 60")
        strokes = read_drawing(a.file)
        t, Q, ink = draw_path(strokes, a.speed)
        all_ink = np.concatenate(ink)
        if all_ink.min() < -0.01 or all_ink[:, 0].max() > SHEET_W + .01 or all_ink[:, 1].max() > SHEET_H + .01:
            sys.exit(f"Something is outside the sheet. Stay within 0 to {SHEET_W:.0f} across and 0 to {SHEET_H:.0f} up.")
        check_path(Q)
        v = np.degrees(np.abs(np.gradient(Q, t, axis=0)).max(0))
        print(f"{len(ink)} strokes, about {t[-1]:.0f} s, peak joint speed (deg/s): {np.round(v, 1)}")
        if v.max() > 90:
            sys.exit("Too fast somewhere. Use a lower --speed.")
        import matplotlib.pyplot as plt
        if a.port:
            bus = Bus(a.port)
            ready("Paper taped down, and the pen's cap off? The arm will draw.")
            slow_to(bus, Q[0])
            bus.run(t, Q)
            print("Done. The arm is still powered and holding.")
        else:
            fig, ax = plt.subplots(figsize=(7.5, 5.4))
            for n, k in enumerate(ink, 1):
                ax.plot(k[:, 0], k[:, 1], color="#1d7a46", lw=3, solid_capstyle="round")
                ax.annotate(str(n), k[0], color="#d9480f", fontsize=11, weight="bold",
                            xytext=(3, 4), textcoords="offset points")
            ax.set(xlim=(0, SHEET_W), ylim=(0, SHEET_H), aspect="equal", xlabel="across (mm)", ylabel="up (mm)",
                   title="As you see it, sitting opposite the arm")
            ax.set_xticks(range(0, 91, 10)); ax.set_yticks(range(0, 61, 10))
            ax.grid(alpha=0.3)
            show(a, plt)

    elif a.cmd == "demo":
        t, Q = demo_path(a.slow)
        check_path(Q)
        v = np.degrees(np.abs(np.gradient(Q, t, axis=0)).max(0))
        print(f"{t[-1]:.0f} s, peak joint speed (deg/s): {np.round(v, 1)}")
        print(f"Lowest point, with 45 mm for the pen's cap: {lowest(Q):.0f} mm above the table")
        if a.port:
            bus = Bus(a.port)
            q0 = bus.state()[0]
            _, first = joint_move(q0, Q[0], 2)
            if lowest(first) < 45:
                sys.exit("The arm starts too low. Lift it by hand (after 'release') and try again.")
            ready("The arm will go to its ready pose, wait, then do the demo.")
            slow_to(bus, Q[0])
            input("In the ready pose. Start the camera, then press Enter: ")
            for n in (3, 2, 1):
                print(n, end=" ", flush=True)
                time.sleep(1)
            print("go")
            bus.run(t, Q)
            print("Done. The arm is still powered and holding.")

    elif a.cmd == "plan":
        p0, p1 = on_table([a.x0, a.y0, a.z0]), on_table([a.x1, a.y1, a.z1])
        q0, q1 = ik(p0, a.elbow), ik(p1, a.elbow)
        tj, QJ = joint_move(q0, q1, a.time)
        tl, QL = line_move(p0, p1, a.time, a.elbow)
        check_path(QL)
        v = np.degrees(np.abs(np.gradient(QL, tl, axis=0)).max(0))
        tau = motion_torque(tl, QL, a.payload)
        off = max(np.linalg.norm(np.cross(fk(q) - p0, p1 - p0)) for q in QJ) / max(np.linalg.norm(p1 - p0), 1e-9)
        print("Start:", deg(q0), "\nEnd:  ", deg(q1))
        print(f"A joint move would leave the straight line by {off:.1f} mm")
        print("Line move, peak joint speed (deg/s):", np.round(v, 1))
        print("Line move, peak torque (N.m):       ", np.round(np.abs(tau).max(0), 3), f"of {RATED} rated")
        log = None
        if v.max() > 90:
            print("Over 90 deg/s, so it won't run on the arm. Use a longer --time.")
            if a.port:
                sys.exit(1)
        if np.abs(tau).max() > RATED:
            sys.exit("Over the servo's rated torque. Use less payload or a longer --time.")
        if a.port:
            bus = Bus(a.port)
            ready("The arm will go to the start, then draw the line.")
            slow_to(bus, q0)
            time.sleep(0.5)
            log = bus.run(tl, QL)
            print("Done. The arm is still powered and holding.")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 3, figsize=(13, 3.9))
        for Q, c, n in ((QJ, "#9a9a9a", "joint move"), (QL, "#d9480f", "line move")):
            X = np.array([fk(q) for q in Q])
            ax[0].plot(X[:, 0], X[:, 1], color=c, lw=2, label=n)
        col = ("#7a7a7a", "#d9480f", "#2b6cb0")
        for i, n in enumerate(("yaw", "shoulder", "elbow")):
            ax[1].plot(tl, np.degrees(QL[:, i]), color=col[i], lw=2, label=n)
            ax[2].plot(tl, tau[:, i], color=col[i], lw=2, label=n)
            if log is not None and len(log):
                ax[1].plot(log[:, 0], np.degrees(log[:, 1 + i]), ".", color=col[i])
                ax[2].plot(log[:, 0], log[:, 4 + i] * KT, ".", color=col[i])
        if log is not None and len(log):
            X = np.array([fk(q) for q in log[:, 1:4]])
            ax[0].plot(X[:, 0], X[:, 1], "k.", label="measured")
        ax[0].set(title="Path from above", xlabel="x (mm)", ylabel="y (mm)")
        ax[0].axis("equal")
        ax[1].set(title="Joint angles, line move", xlabel="time (s)", ylabel="deg")
        ax[2].set(title="Joint torques, line move", xlabel="time (s)", ylabel="N·m")
        for x in ax:
            x.legend(frameon=False)
            x.spines[["top", "right"]].set_visible(False)
        fig.tight_layout()
        show(a, plt)

    else:
        bus = Bus(a.port)
        if a.cmd == "link":
            print("Asking each servo 200 times. Nothing moves. Wiggle the cables gently meanwhile.")
            good = {i: 0 for i in IDS}
            for _ in range(200):
                for i in IDS:
                    try:
                        bus.read(i, bus.POS, 15)
                        good[i] += 1
                    except IOError:
                        pass
            for i in IDS:
                print(f"Servo {i}: {good[i]} of 200 answers")
        elif a.cmd == "tune":
            if a.tool != "pen":
                sys.exit("Fit the pen and add --tool pen")
            q0 = ik(on_table([190, 0, 60]))
            if lowest([q0], 10) < 40:
                sys.exit("Too close to the table for this test")
            ready("The arm goes 6 cm above the paper and wiggles each joint by 4 deg, for about a minute.")
            slow_to(bus, q0)
            time.sleep(0.5)
            short, bias = bus.tune(q0)
            if max(short) > np.radians(1) or max(map(abs, bias)) > np.radians(1.5):
                sys.exit("That's more than I trust. Something may be loose, so nothing was saved.")
            json.dump({"short": short, "bias": bias}, open(TUNE_FILE, "w"))
            print("Saved. Drawings now use this. Add --raw to see one without it.")
        elif a.cmd == "stress":
            ready("The motors switch on and hold still for 6 seconds.")
            bus.stress()
        elif a.cmd == "health":
            bus.health()
        elif a.cmd == "read":
            q, amp, volt, temp = bus.state()
            print(deg(q), "\nTip:", xyz(fk(q)))
            print("Current (A):", np.round(amp, 3), " Torque estimate (N.m):", np.round(amp * KT, 3))
            print("Gravity model (N.m):", np.round(gravity_torque(q, a.payload), 3))
            print("Volts:", volt, " Temperature (C):", temp)
        elif a.cmd == "watch":
            if input("The joints will go limp. Are you holding the arm up? Type yes: ").strip().lower() != "yes":
                sys.exit("Left as it was.")
            bus.release()
            try:
                while True:
                    q = bus.state()[0]
                    print(f"\r{deg(q)}  ->  {xyz(fk(q))}      ", end="", flush=True)
                    time.sleep(0.1)
            except KeyboardInterrupt:
                print()
        elif a.cmd == "jog":
            if a.joint not in (1, 2, 3) or abs(a.degrees) > 20:
                sys.exit("Use joint 1, 2 or 3, and at most 20 degrees")
            ready(f"Joint {a.joint} will turn by {a.degrees:+g} deg.")
            q1 = bus.state()[0].copy()
            q1[a.joint - 1] += np.radians(a.degrees)
            slow_to(bus, q1)
            print("Now at", deg(bus.state()[0]))
        elif a.cmd == "release":
            if input("The arm will DROP. Are you holding it up? Type yes: ").strip().lower() == "yes":
                bus.release()


use_tool("pointer")

if __name__ == "__main__":
    try:
        main()
    except (ValueError, IOError) as e:
        sys.exit(str(e))
