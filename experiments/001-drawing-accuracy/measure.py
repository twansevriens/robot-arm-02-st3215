"""Straightens the photo with the 5 mm squares, then measures the cars.

    pip install numpy scipy opencv-python
    python measure.py

"across" and "up" are in mm on each sheet, from a corner of its grid.
"""
import csv, os
import cv2
import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates
from scipy.optimize import least_squares, minimize

HERE = os.path.dirname(os.path.abspath(__file__))
DOT = 12                                    # pixels per mm once straightened
TOP = 72                                    # mm, upper edge of the straightened picture

# For each car: crop in the photo, four grid crossings (up, across in mm, and
# their pixels in the crop at double size), and rough places on the drawing.
CARS = {
    1: dict(crop=(810, 390, 1580, 1190), left=-2, right=92,
            grid=[(0, 0), (80, 0), (0, 90), (80, 90)],
            at=[(88, 37), (1452, 52), (62, 1570), (1440, 1588)],
            wheels=[(23.3, 26.6, 28.4), (67, 26.8, 27.5)],
            slopes=[((20, 46), (28.5, 56.5)), ((60, 54.5), (69, 44.3)), ((7, 41.2), (17.5, 44)), ((71, 43.2), (83, 41))]),
    2: dict(crop=(880, 1260, 1600, 2060), left=-2, right=92,
            grid=[(0, 0), (75, 0), (0, 90), (75, 90)],
            at=[(63, 38), (1343, 76), (18, 1562), (1290, 1592)],
            wheels=[(24.4, 17, 18.8), (68.4, 17, 18.3)],
            slopes=[((20, 36), (29, 48)), ((60, 47), (69, 35.2)), ((7, 32), (19, 35.2)), ((71, 33.8), (85, 31))]),
    3: dict(crop=(0, 340, 770, 1220), left=-10, right=84,
            grid=[(0, 0), (80, 0), (0, 85), (80, 85)],
            at=[(70, 213), (1449, 205), (91, 1676), (1460, 1664)],
            wheels=[(11.9, 20.7, 22), (56.5, 21.4, 22.8)],
            slopes=[((10, 40.7), (17, 52)), ((48, 52), (57.5, 40)), ((-5, 35.5), (7, 39)), ((60, 38.6), (74, 36.2))]),
}


def straighten(photo, c):
    x0, y0, x1, y1 = c["crop"]
    im = cv2.resize(photo[y0:y1, x0:x1], None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
    b, g, r = [im[..., k].astype(float) for k in range(3)]
    blue = np.clip((b - r) - gaussian_filter(b - r, 15), 0, 25)
    blue[g - r > 25] = 0                    # leave out the green ink
    grid, at = np.float32(c["grid"]), np.float32(c["at"])
    s = np.linspace(0, 1, 250)
    U, A = grid[:, 0].max(), grid[:, 1].max()
    lines = [np.c_[np.full(250, u), s * A] for u in np.arange(0, U + 1, 5)]
    lines += [np.c_[s * U, np.full(250, a)] for a in np.arange(0, A + 1, 5)]
    P = np.c_[np.concatenate(lines), np.ones(250 * len(lines))]
    matrix = lambda d: cv2.getPerspectiveTransform(grid, np.float32(at + d.reshape(4, 2)))
    d = np.zeros(8)
    for blur in (8, 4, 2, 1.2):             # shift the corners until the grid lines fit
        B = gaussian_filter(blue, blur)
        def miss(d):
            q = P @ matrix(d).T
            return -map_coordinates(B, [q[:, 1] / q[:, 2], q[:, 0] / q[:, 2]], order=1).mean()
        d = minimize(miss, d, method="Powell", options=dict(maxiter=40, xtol=0.05)).x
    M = np.array([[1 / DOT, 0, -2], [0, 1 / DOT, c["left"]], [0, 0, 1]])
    size = ((TOP + 2) * DOT, (c["right"] - c["left"]) * DOT)
    flat = cv2.warpPerspective(im, matrix(d) @ M, size, flags=cv2.INTER_AREA | cv2.WARP_INVERSE_MAP)
    return cv2.rotate(flat, cv2.ROTATE_90_COUNTERCLOCKWISE)


def ink_at(ink, c, across, up):
    x, y = (across - c["left"]) * DOT, (TOP - up) * DOT
    m = cv2.remap(ink, np.atleast_2d(x).astype(np.float32), np.atleast_2d(y).astype(np.float32), cv2.INTER_LINEAR)
    return np.where(m > 18, m, 0)


def wheel(ink, c, x, y, floor):
    """The middle of the line in every direction, then the best circle."""
    pts, r = [], np.arange(5.4, 10.4, 0.04)
    for a in np.radians(np.arange(0, 360, 2)):
        m = ink_at(ink, c, x + r * np.cos(a), y + r * np.sin(a))[0]
        # skip where the car's bottom line crosses the wheel
        if m.sum() > 60 and abs(y + 7.7 * np.sin(a) - floor) > 1.1:
            R = (m * r).sum() / m.sum()
            pts.append((x + R * np.cos(a), y + R * np.sin(a)))
    p = np.array(pts)
    e = least_squares(lambda q: np.hypot(p[:, 0] - q[0], p[:, 1] - q[1]) - q[2], (x, y, 8)).fun
    return (*np.ptp(p, axis=0), e.std(), abs(e).max())


def wave(ink, c, a, b):
    """How far a sloping line strays from a smooth curve through it."""
    a, b = np.array(a, float), np.array(b, float)
    n = np.linalg.norm(b - a)
    d = (b - a) / n
    s, o = np.arange(0, n, 0.05), np.arange(-1.6, 1.61, 0.05)
    P = a + s[:, None, None] * d + o[None, :, None] * np.array([-d[1], d[0]])
    m = ink_at(ink, c, P[..., 0], P[..., 1])
    ok = m.sum(1) > 60
    mid, s = (m * o).sum(1)[ok] / m.sum(1)[ok], s[ok]
    return (mid - np.polyval(np.polyfit(s, mid, 3), s)).std()


if __name__ == "__main__":
    photo = cv2.imread(os.path.join(HERE, "photo.jpg"))
    rows = []
    for n, c in CARS.items():
        flat = straighten(photo, c).astype(float)
        ink = np.clip(np.minimum(flat[..., 1] - flat[..., 2], 60), 0, None).astype(np.float32)
        w = [wheel(ink, c, *q) for q in c["wheels"]]
        rows.append([n] + [round(float(v), 2) for q in w for v in q]
                    + [round(float(np.mean([wave(ink, c, *s) for s in c["slopes"]])), 2)])
    head = ["car"] + [f"{s}_wheel_{k}_mm" for s in ("left", "right") for k in ("width", "height", "rms", "worst")] + ["slope_waviness_rms_mm"]
    with open(os.path.join(HERE, "results.csv"), "w", newline="") as f:
        csv.writer(f, lineterminator="\n").writerows([head] + rows)
    for r in [head] + rows:
        print(*r, sep="  ")
