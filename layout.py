"""Every size, place and tolerance of the cell. Assets, config, service and tests all read this file.

Metres. World: z up, the trough runs along x, the bins stand on its +y side. Part: its axis is x, head end at x = -0.225."""
import numpy as np

# --- camshaft
KINDS = {"I": "intake", "E": "exhaust"}
LEN, R_SHAFT, DENSITY = .450, .014, 7200.                              # grey iron
R_BASE, R_NOSE, NOSE = .020, .008, .022                                # lobe: base circle, and a nose circle 22 mm out
LOBE_W, PAIR, CYL, FIRST = .015, .037, .097, .066                      # lobe width, spacing in a pair, cylinder spacing, first lobe
PHASE = (0., 90., 270., 180.)                                          # where the lobes of each cylinder point, degrees
FRICTION, CONTACT_OFFSET, REST_OFFSET, ANGULAR_DAMPING = (.45, .351), .002, 0., .5
# --- trough with fixtures
PITCH, N_FIX, V_Z = .070, 16, .88                                      # fixture spacing, count, height of the V bottoms
SEAT_Z = V_Z + R_SHAFT * 2 ** .5                                       # height of the axis of a seated part
PLATES, PLATE_T, V_HALF, PLATE_HALF = (.1405, .2375, .425), .008, .017, .028   # stations of the plates from the head end; thickness; half widths
SLAT_Z, TROUGH_X, TROUGH_Y, WALL_Y, WALL_TOP = V_Z - .093, .875, .31, .36, .95
LOADED = (0, 1, 2, 3)                                                  # fixtures that are full at the start
# --- bins, reject tray
BIN_W, BIN_D, BIN_H, BIN_Z, BIN_WALL = .55, .80, .30, .70, .05         # inside; BIN_Z is the top of the raised floor plate
BINS = {"I": (-.36, 1.60), "E": (.36, 1.60)}
TRAY = (1.20, 1.60)
ROOM = dict(x=7., y=5., z=4.2)
# --- scoring
SEAT_TOL, ALONG_TOL, STACKED = .002, .010, .030                        # axis ends off the seat; lengthways; higher than this it lies on something
FLOOR_Z, ABOVE_TROUGH, BIN_PLAY = .10, .30, .005                        # lower end below this is on the floor; how far up the trough reaches; play at the bin walls


def fixture_x(i):
    return (i - (N_FIX - 1) / 2) * PITCH


def fixture_kind(i):
    return "IE"[i % 2]


def stock():
    """All 44 parts: 20 of each kind in the bins, 4 on the line."""
    return [dict(name=f"{n}_{i:02d}", kind=k) for k, n in KINDS.items() for i in range(20)] + [dict(name=f"{KINDS[fixture_kind(f)]}_{20 + f // 2}", kind=fixture_kind(f), fixture=f) for f in LOADED]


def rx(d):
    c, s = np.cos(np.radians(d)), np.sin(np.radians(d)); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rz(d):
    c, s = np.cos(np.radians(d)), np.sin(np.radians(d)); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def quat(R):
    K = np.array([[R[0, 0] - R[1, 1] - R[2, 2], 0, 0, 0], [R[0, 1] + R[1, 0], R[1, 1] - R[0, 0] - R[2, 2], 0, 0], [R[0, 2] + R[2, 0], R[1, 2] + R[2, 1], R[2, 2] - R[0, 0] - R[1, 1], 0], [R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1], np.trace(R)]]) / 3
    v = np.linalg.eigh(K, UPLO="L")[1][:, -1]; q = np.array([v[3], v[0], v[1], v[2]]); return q if q[0] >= 0 else -q


def rot(q):
    w, x, y, z = np.array(q, float) / np.linalg.norm(q); return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def seat(i, roll=0., up=0.):
    """Pose of a part seated in fixture i, head on the bin side."""
    return np.array([fixture_x(i), 0., SEAT_Z + up]), rz(-90) @ rx(roll)


def ends(p, R):
    """Middle of the head end and of the nose end."""
    return p - R[:, 0] * LEN / 2, p + R[:, 0] * LEN / 2


# --- collision shape: a capsule for the shaft, and these convex pieces
def ring(x, r, n=16, cy=0., cz=0., phase=0.):
    a = np.arange(n) * 2 * np.pi / n + phase; return np.c_[np.full(n, x), cy + r * np.cos(a), cz + r * np.sin(a)]


def lobes():
    """Start from the head end, and direction in degrees, of the 8 lobes."""
    return [(FIRST + k * CYL + o, p) for k, p in enumerate(PHASE) for o in (0., PAIR)]


def hulls(kind):
    """Corner points of the convex pieces next to the shaft, in the part's frame."""
    out = []; cyl = lambda x0, x1, r0, r1=None: np.concatenate([ring(x0, r0), ring(x1, r0 if r1 is None else r1)])
    for s, d in lobes():
        a = np.radians(d); out.append(np.concatenate([q for x in (s, s + LOBE_W) for q in (ring(x, R_BASE), ring(x, R_NOSE, 8, NOSE * np.cos(a), NOSE * np.sin(a), a))]))
    out += [cyl(0, .044, .022), cyl(.050, .060, .020)] if kind == "I" else [cyl(0, .036, .028), cyl(.036, .060, .028, .019)]
    return [h - [LEN / 2, 0, 0] for h in [*out, cyl(.441, .450, .017)]]


def radius(kind, s):
    """Radius of the round sections (head, collars, shaft) at station s from the head end."""
    head = (.022 if s < .044 else .020 if .050 <= s < .060 else 0.) if kind == "I" else (.028 if s < .036 else .028 - .009 * (s - .036) / .024 if s < .060 else 0.); return max(R_SHAFT, head, .017 if s >= .441 else 0.)


def mass_props(kind):
    """Mass, centre and moments of inertia of the solid part."""
    n = 1800; dx = LEN / n; g = np.linspace(-.031, .031, 125); Y, Z = np.meshgrid(g, g); da = (g[1] - g[0]) ** 2; M, I = np.zeros(4), np.zeros(3)
    for i in range(n):
        s = (i + .5) * dx; m = Y ** 2 + Z ** 2 < radius(kind, s) ** 2
        for a, d in lobes():
            if a <= s < a + LOBE_W:
                c, e = np.cos(np.radians(d)), np.sin(np.radians(d)); u, v = Y * c + Z * e, -Y * e + Z * c; m = m | (u ** 2 + v ** 2 < R_BASE ** 2) | ((u > 0) & (u < NOSE) & (abs(v) < R_BASE + (R_NOSE - R_BASE) * u / NOSE)) | ((u - NOSE) ** 2 + v ** 2 < R_NOSE ** 2)
        w = m * da * dx * DENSITY; x = s - LEN / 2; M += [w.sum(), x * w.sum(), (Y * w).sum(), (Z * w).sum()]; I += [(w * (Y ** 2 + Z ** 2)).sum(), (w * (x * x + Z ** 2)).sum(), (w * (x * x + Y ** 2)).sum()]
    c = M[1:] / M[0]; return float(M[0]), c, I - M[0] * np.array([c[1] ** 2 + c[2] ** 2, c[0] ** 2 + c[2] ** 2, c[0] ** 2 + c[1] ** 2])
