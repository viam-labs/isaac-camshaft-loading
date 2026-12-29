"""Builds the scene into dist/scene: stage.usdc (trough, bins, tray, shop, lights), one camshaft of each kind, textures.
usage: build_assets.py [--out DIR]"""
import argparse
import json
import shutil
import sys
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

sys.path.insert(0, str(Path(__file__).resolve().parent))
import textures  # noqa: E402
import usd as D  # noqa: E402
from usd import L, Shape  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


# --- camshaft -----------------------------------------------------------------------------------------------------
def circle(r, n):
    a = np.arange(n) * 2 * np.pi / n; q = np.column_stack([np.cos(a), np.sin(a)]); return r * q, q


def lobe(deg, off, n):
    """Outline of a lobe, moved inward by off: base circle and nose circle with straight flanks."""
    t = np.arccos((L.R_BASE - L.R_NOSE) / L.NOSE); a = np.sort(np.concatenate([np.linspace(-t, t, n // 2), np.linspace(t, 2 * np.pi - t, n // 2 + 2)[1:-1]])); nose = np.abs(a) <= t + 1e-9; a = np.concatenate([[-t], a[nose][1:], [t], a[~nose], [2 * np.pi - t]]); on = np.concatenate([[0], np.ones(nose.sum() - 1), [0], np.zeros((~nose).sum()), [0]]).astype(bool)
    b = a + np.radians(deg); q = np.column_stack([np.cos(b), np.sin(b)]); c = L.NOSE * np.array([np.cos(np.radians(deg)), np.sin(np.radians(deg))]); return np.where(on[:, None], c + (L.R_NOSE - off) * q, (L.R_BASE - off) * q), q


def camshaft(kind, n=48):
    """A raw casting: shaft, lobes in pairs, head end of its kind, collar at the nose end."""
    s, h = Shape(), L.LEN / 2; disc = lambda r, x: (x - h, *circle(r, n))
    def body(look, steps, caps=(True, True)):
        s.loft(look, [disc(r, x) for x, r in steps], caps)
    body("cast", [(.040, .0137), (.443, .0137)], (False, False))
    for a, b in ((.118, .163), (.215, .260), (.312, .357), (.409, .441)):                    # journals
        body("cast_light", [(a, .0137), (a + .001, L.R_SHAFT), (b - .001, L.R_SHAFT), (b, .0137)], (False, False))
    for x, d in L.lobes():
        e = x + L.LOBE_W; c = .0011; s.loft("cast_light", [(x - h, *lobe(d, c, n)), (x + c - h, *lobe(d, 0, n)), (e - c - h, *lobe(d, 0, n)), (e - h, *lobe(d, c, n))])
    if kind == "I":
        body("cast", [(0, .0200), (.002, .022), (.042, .022), (.044, .0205)]); body("cast", [(.050, .0188), (.0512, .020), (.0588, .020), (.060, .0188)])
    else:
        body("cast", [(0, .0252), (.003, .028), (.036, .028), (.056, .0205), (.060, .0178)])
    body("cast", [(.441, .0158), (.4424, .017), (.4484, .017), (.450, .0156)])
    for x, r, d in ((0., .0045, -1), (L.LEN, .0035, 1)):                                    # centre holes
        s.loft("bore", [(x + d * .0002 - h, *circle(r, 16)), (x + d * .0003 - h, *circle(r, 16))][::d], (d < 0, d > 0))
    for q in (-1, 1):                                                                        # parting line of the mould
        for x0, x1, r in ((.0435, .441, .0137), (.002, .0425, .022) if kind == "I" else (.003, .036, .028)):
            y = sorted((q * (r - .001), q * (r + .0007))); s.box("cast", (x0 - h, y[0], -.0007), (x1 - h, y[1], .0007))
    s.box("cast_light", (.170 - h - .0, -.005, .0130), (.176 - h, .005, .0147)); return s   # stub of the gate


def part(path, kind):
    st = D.new(path, "/camshaft"); root = st.GetDefaultPrim(); mat = D.grip(st, "/camshaft/iron"); m, c, I = L.mass_props(kind); Usd.ModelAPI(root).SetKind("component")   # measured in its own frame: else a part lying at an angle gets too large a bounding box
    UsdPhysics.RigidBodyAPI.Apply(root); a = UsdPhysics.MassAPI.Apply(root); a.CreateMassAttr(m); a.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, c))); a.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, I))); a.CreatePrincipalAxesAttr(Gf.Quatf(1)); B = "PhysxRigidBodyAPI"; D.physx(root, B, "physxRigidBody:enableCCD", D.T.Bool, True)
    for k, v in (("maxDepenetrationVelocity", .5), ("angularDamping", L.ANGULAR_DAMPING), ("sleepThreshold", 0.), ("stabilizationThreshold", 0.)):      # sleep 0: a part never sleeps, or it can hang in the air when it is let go
        D.physx(root, B, f"physxRigidBody:{k}", D.T.Float, v)
    s = UsdGeom.Capsule.Define(st, "/camshaft/shaft"); s.CreateAxisAttr("X"); s.CreateRadiusAttr(L.R_SHAFT); s.CreateHeightAttr(L.LEN - 2 * L.R_SHAFT); s.CreateExtentAttr([Gf.Vec3f(-L.LEN / 2, -L.R_SHAFT, -L.R_SHAFT), Gf.Vec3f(L.LEN / 2, L.R_SHAFT, L.R_SHAFT)]); D.collide(s, mat)
    for i, p in enumerate(L.hulls(kind)):
        D.hull(st, f"/camshaft/piece_{i:02d}", p, mat)
    D.draw(st, "/camshaft", camshaft(kind)); st.GetRootLayer().Save()


# --- furniture ----------------------------------------------------------------------------------------------------
V_SIDE = ((0, -.093), (L.PLATE_HALF, -.093), (L.PLATE_HALF, L.V_HALF), (L.V_HALF, L.V_HALF), (0, 0))      # right half of a V-plate, seen along the part


def facing(x0, x1, y, z0, z1, d):
    """Corners of an upright picture on a face that looks along d * y."""
    a, b = (x0, x1) if d < 0 else (x1, x0); return [(a, y, z0), (b, y, z0), (b, y, z1), (a, y, z1)]


def trough():
    s, solids, pieces = Shape(), [], []; X, Y, W, z0, z1 = L.TROUGH_X, L.TROUGH_Y, L.WALL_Y, L.SLAT_Z, L.WALL_TOP; E = X + .05
    solids += [((-X, -W, z0 - .1), (X, W, z0)), ((-X, Y, z0), (X, W, z1)), ((-X, -W, z0), (X, -Y, z1)), ((-E, -W, z0 - .1), (-X, W, z1)), ((X, -W, z0 - .1), (E, W, z1)), ((-E, -W, 0), (E, W, z0 - .1))]
    s.box("slat", (-X, -Y, z0 - .01), (X, Y, z0)); [s.box("bar", (-X + k * .125 - .003, -Y, z0), (-X + k * .125 + .003, Y, z0 + .0015)) for k in range(1, 14)]
    for lo, hi in (((-E, Y, .10), (E, W, z1)), ((-E, -W, .10), (E, -Y, z1)), ((-E, -Y, .10), (-X, Y, z1)), ((X, -Y, .10), (E, Y, z1))):
        s.box("cream", lo, hi)
    for q in (-1, 1):
        y = sorted((q * W, q * (W + .002))); s.box("accent", (-E, y[0], .60), (E, y[1], .655)); [s.box("panel", (-E + .02 + k * .4625, y[0], .16), (-E + .4425 + k * .4625, y[1], .56)) for k in range(4)]
        for k in range(4):
            s.box("chrome", (-E + .20 + k * .4625, *sorted((q * W, q * (W + .012)))[:1], .52), (-E + .26 + k * .4625, sorted((q * W, q * (W + .012)))[1], .535))
    s.box("steel_dark", (-E + .03, -W + .03, 0), (E - .03, W - .03, .10))
    for t in L.PLATES:
        y = L.LEN / 2 - t; s.box("bar", (-X + .01, y - .024, z0 + .0015), (X - .01, y + .024, z0 + .006))
        for i in range(L.N_FIX):
            x = L.fixture_x(i); s.box("fixture", (x - .026, y - .021, z0 + .006), (x + .026, y + .021, z0 + .014))
            for d in (-1, 1):
                for e in (-1, 1):
                    s.rod("bolt", (x + e * .017, y + d * .0135, z0 + .014), (x + e * .017, y + d * .0135, z0 + .019), .0045, 6)
            for e in (-1, 1):
                P = np.array([(x + e * a, L.V_Z + b) for a, b in V_SIDE]); n = len(P); f, b = (np.column_stack([P[:, 0], np.full(n, y + d * L.PLATE_T / 2), P[:, 1]]) for d in (-1, 1)); o = 1 if e > 0 else -1; pieces.append(np.concatenate([f, b]))
                for q, d in ((f, -1), (b, 1)):
                    s._add("fixture", q, np.repeat([[0., d, 0.]], n, 0), q[:, [0, 2]] / D.LOOKS["fixture"][4], [list(range(n))[::-d * o]])
                for k in (1, 2, 3):
                    c = (k + 1) % n; s.quad("fixture", [f[k], f[c], b[c], b[k]][::o])
                s.quad("fixture", [f[3], f[4], b[4], b[3]][::o])
    w = L.N_FIX * L.PITCH / 2; z = z1 + .0008; m = (Y + W) / 2; h = .023
    return s, solids, pieces, [("rows_bins", [(w, m + h, z), (-w, m + h, z), (-w, m - h, z), (w, m - h, z)], "rows_bins.png"), ("rows_far", [(-w, -m - h, z), (w, -m - h, z), (w, -m + h, z), (-w, -m + h, z)], "rows_far.png")]


def caster(s, x, y, top, lock=False):
    s.rod("rubber", (x - .018, y, .06), (x + .018, y, .06), .06, 20); s.rod("zinc", (x - .024, y, .06), (x + .024, y, .06), .018, 12)
    for d in (-.024, .021):
        s.box("zinc", (x + d, y - .02, .05), (x + d + .003, y + .02, top - .01))
    s.box("zinc", (x - .04, y - .045, top - .012), (x + .04, y + .045, top))
    if lock:
        s.box("accent", (x - .02, y - .10, .085), (x + .02, y - .055, .10))


def tub(sheet, cart, signs):
    """A steel bin on a cart, in its own frame: middle of its floor at x = y = 0. The walls are as thick as their ribs."""
    s = Shape(); a, b, W, z0, z1 = L.BIN_W / 2, L.BIN_D / 2, L.BIN_WALL, .36, L.BIN_Z + L.BIN_H; A, B = a + W, b + W; t = .004
    s.box("floor_plate", (-a, -b, L.BIN_Z - .006), (a, b, L.BIN_Z)); [s.box("bar", (x - .02, -b, L.BIN_Z), (x + .02, b, L.BIN_Z + .0008)) for x in ()]
    for q in (-1, 1):                                                                        # sheets, ribs, rim
        x, y = sorted((q * a, q * (a + t))), sorted((q * b, q * (b + t))); s.box(sheet, (x[0], -b - t, z0), (x[1], b + t, z1)); s.box(sheet, (-a, y[0], z0), (a, y[1], z1)); X, Y = sorted((q * a, q * (A - .012))), sorted((q * b, q * (B - .012)))
        for k in range(6):
            c = -b + .09 + k * (2 * b - .18) / 5; s.box(sheet, (X[0], c - .028, z0 + .05), (X[1], c + .028, z1 - .05))
        for k in range(4):
            c = -a + .085 + k * (2 * a - .17) / 3; s.box(sheet, (c - .028, Y[0], z0 + .05), (c + .028, Y[1], z1 - .05))
        X, Y = sorted((q * a, q * A)), sorted((q * b, q * B))
        for lo, hi in ((z0, z0 + .05), (z1 - .05, z1)):
            s.box(sheet, (X[0], -B, lo), (X[1], B, hi)); s.box(sheet, (-a, Y[0], lo), (a, Y[1], hi))
        for p in (-1, 1):                                                                    # corner posts with stacking pins
            cx, cy = q * (A - .022), p * (B - .022); s.box(sheet, (cx - .026, cy - .026, z0 - .03), (cx + .026, cy + .026, z1 + .015)); s.rod("chrome", (cx, cy, z1 + .015), (cx, cy, z1 + .050), .011, 16); s.rod("chrome", (cx, cy, z1 + .050), (cx, cy, z1 + .058), .007, 16)
    s.box(sheet, (-A, -B, z0 - .004), (A, B, z0))
    s.box(cart, (-A - .01, -B - .01, .24), (A + .01, B + .01, .30)); [s.box(cart, (q * (A - .03) - .03, p * (B - .03) - .03, .30), (q * (A - .03) + .03, p * (B - .03) + .03, .335)) for q in (-1, 1) for p in (-1, 1)]; s.box("steel_dark", (-A + .02, -B + .02, .18), (A - .02, B - .02, .24)); [caster(s, x, y, .18, y < 0) for x in (-A + .08, A - .08) for y in (-B + .09, B - .09)]
    pics = []
    for d in signs:                                                                          # plates on the short sides
        y = sorted((d * (B - .012), d * (B + .003))); s.box("sign_back", (-.21, y[0], .775), (.21, y[1], .925)); pics.append(facing(-.21, .21, d * (B + .0036), .775, .925, d))
    return s, [((-A, -B, z), (A, B, L.BIN_Z)) for z in (0.,)] + [((-A, -B, L.BIN_Z), (-a, B, z1)), ((a, -B, L.BIN_Z), (A, B, z1)), ((-a, -B, L.BIN_Z), (a, -b, z1)), ((-a, b, L.BIN_Z), (a, B, z1))], pics


def machine(s, solids, x0, x1, y0, y1, front, top=2.25):
    """A closed machining cell. front: the side with door and window, -1 or 1 along y."""
    solids.append(((x0, y0, 0), (x1, y1, top))); s.box("cream", (x0, y0, .12), (x1, y1, top)); s.box("steel_dark", (x0 + .03, y0 + .03, 0), (x1 - .03, y1 - .03, .12)); y = y0 if front < 0 else y1; f = lambda a, b, lo, hi, look, d=.004: s.box(look, (a, *sorted((y, y + front * d))[:1], lo), (b, sorted((y, y + front * d))[1], hi)); w = x1 - x0
    f(x0, x1, top - .33, top - .22, "accent"); m = x0 + .62 * w; f(x0 + .08 * w, m, .75, top - .42, "steel_dark", .012); f(x0 + .10 * w, m - .02 * w, .80, top - .47, "window", .014); f(m - .06, m - .035, 1.05, 1.45, "chrome", .05)
    f(x0 + .70 * w, x0 + .92 * w, 1.10, 1.60, "panel", .09); f(x0 + .72 * w, x0 + .90 * w, 1.33, 1.56, "window", .092); [f(x0 + (.735 + .045 * k) * w, x0 + (.755 + .045 * k) * w, 1.18, 1.22, k and "bolt" or "tray_red", .098) for k in range(4)]; f(x0 + .05, x1 - .05, .16, .62, "panel", .006)
    s.box("cream", (x0 + .3 * w, y0 + .15, top), (x0 + .7 * w, y1 - .15, top + .35)); c = (x0 + .85 * w, (y0 + y1) / 2); s.rod("pipe", (*c, top), (*c, L.ROOM["z"] - .1), .09, 20); s.rod("zinc", (x0 + .1 * w, (y0 + y1) / 2, top), (x0 + .1 * w, (y0 + y1) / 2, top + .30), .018, 10)
    for k, look in enumerate(("fixture", "yellow", "tray_red")):
        s.rod(look, (x0 + .1 * w, (y0 + y1) / 2, top + .30 + k * .055), (x0 + .1 * w, (y0 + y1) / 2, top + .35 + k * .055), .032, 16)


def room():
    s, solids = Shape(), []; X, Y, Z = L.ROOM["x"], L.ROOM["y"], L.ROOM["z"]; r = np.random.default_rng(5)
    solids += [((-X - .5, -Y - .5, -.5), (X + .5, Y + .5, 0))] + [((-X - .3, q * Y + min(q, 0) * .3, 0), (X + .3, q * Y + max(q, 0) * .3, Z)) for q in (-1, 1)] + [((q * X + min(q, 0) * .3, -Y, 0), (q * X + max(q, 0) * .3, Y, Z)) for q in (-1, 1)]
    s.box("wall", (-X - .3, -Y - .3, -.02), (X + .3, -Y - .1, Z)); s.box("wall", (-X - .3, Y + .1, -.02), (X + .3, Y + .3, Z)); s.box("wall", (-X - .3, -Y, -.02), (-X - .1, Y, Z)); s.box("wall", (X + .1, -Y, -.02), (X + .3, Y, Z))
    for a, b, at in ((X, Y, lambda t, z, d: (t, d, z)), (Y, X, lambda t, z, d: (d, t, z))):          # wall panels over a darker plinth
        for q in (-1, 1):
            n = int(round(2 * a / 1.1)); g = 2 * a / n
            for i in range(n):
                t0, t1 = -a + i * g + .004, -a + (i + 1) * g - .004
                for z0, z1, look, d in ((0, 1.1, "wall_low", .012), (1.11, Z, "wall", 0)):
                    p, m = at(t0, z0, q * (b - d)), at(t1, z1, q * (b + .1)); s.box(look, np.minimum(p, m), np.maximum(p, m))
            p, m = at(-a, 1.095, q * (b - .016)), at(a, 1.115, q * (b + .05)); s.box("joint", np.minimum(p, m), np.maximum(p, m))
    s.box("deck", (-X - .3, -Y - .3, Z + .30), (X + .3, Y + .3, Z + .34)); [s.box("deck", (x, -Y, Z + .24), (x + .2, Y, Z + .30)) for x in np.arange(-X, X, .4)]
    for x in (-X + .1, -2.6, 2.6, X - .1):         # portal frames, guarded columns
        for z0, z1, h in ((Z - .30, Z - .285, .09), (Z - .285, Z + .225, .006), (Z + .225, Z + .24, .09)):
            s.box("beam", (x - h, -Y, z0), (x + h, Y, z1))
        for q in (-1, 1):
            y0, y1 = sorted((q * (Y - .02), q * (Y - .28))); s.box("beam", (x - .10, y0, 0), (x + .10, y0 + .014, Z - .3)); s.box("beam", (x - .10, y1 - .014, 0), (x + .10, y1, Z - .3)); s.box("beam", (x - .006, y0, 0), (x + .006, y1, Z - .3)); s.box("yellow", (x - .115, y0 - .015, 0), (x + .115, y1 + .015, 1.2)); solids.append(((x - .115, y0 - .015, 0), (x + .115, y1 + .015, Z)))
    for y in np.arange(-Y + 1.25, Y, 1.25):
        s.box("beam", (-X, y - .03, Z + .16), (X, y + .03, Z + .24))
    for y, z, rr, look in ((2.95, 3.55, .055, "pipe"), (3.10, 3.55, .035, "pipe_blue"), (3.20, 3.55, .03, "yellow"), (-3.6, 3.6, .08, "pipe")):       # pipes under the roof
        s.rod(look, (-X, y, z), (X, y, z), rr, 16); [s.box("zinc", (x - .015, y - rr - .01, z - rr - .01), (x + .015, y + rr + .01, z - rr + .004)) for x in np.arange(-6, 6.1, 2.)]; [s.rod("zinc", (x, y, z), (x, y, Z + .2), .004, 6) for x in np.arange(-6, 6.1, 2.)]
    machine(s, solids, -1.05 - 1.9, -1.05, -1.05, 1.05, -1); x = -1.05; s.box("steel_dark", (x, -.42, .70), (x + .006, .42, 1.25)); s.box("rubber", (x + .006, -.38, .74), (x + .010, .38, 1.21)); [s.box("steel_dark", (x + .010, y - .002, .74), (x + .012, y + .002, 1.21)) for y in np.arange(-.30, .31, .1)]      # the trough leads into this one
    for x0, w in ((-5.9, 2.5), (-3.15, 2.5), (-.40, 2.5), (2.9, 2.5)):
        machine(s, solids, x0, x0 + w, 3.55, 4.65, -1)
    for x0 in (-6.75, 5.6):                        # shelves with crates at both ends
        for y0 in (-1.4, .2, 1.8):
            solids.append(((x0, y0, 0), (x0 + 1.15, y0 + 1.5, 2.4)))
            for z in (.15, .75, 1.35, 1.95):
                s.box("steel_dark", (x0, y0, z - .03), (x0 + 1.15, y0 + 1.5, z))
                for a in range(2):
                    for b in range(3):
                        if r.random() < .15:
                            continue
                        lo = np.array([x0 + .04 + a * .55, y0 + .05 + b * .48, z]); hi = lo + [.52, .44, r.choice([.28, .36])]; look = ("crate", "crate_grey")[int(r.integers(2))]; s.box(look, lo, hi - [0, 0, .03]); s.box(look, (*(lo[:2] - .008), hi[2] - .03), (*(hi[:2] + .008), hi[2]))
            for x in (x0, x0 + 1.11):
                for y in (y0, y0 + 1.46):
                    s.box("cart_blue", (x, y, 0), (x + .04, y + .04, 2.4))
    for x in np.arange(-5.4, 5.5, 1.8):            # posts and rail along the walkway
        s.box("yellow", (x - .04, -3.24, 0), (x + .04, -3.16, 1.05)); solids.append(((x - .04, -3.24, 0), (x + .04, -3.16, 1.05)))
        if x < 5.3:
            [s.box("yellow", (x + .04, -3.22, z), (x + 1.76, -3.18, z + .09)) for z in (.45, .90)]
    solids.append(((-5.4, -3.22, .45), (5.4, -3.18, .99))); lamps = [(x, y) for x in (-4.8, -1.6, 1.6, 4.8) for y in (-2.9, .75, 2.75)]
    for x, y in lamps:
        s.box("sign_back", (x - .72, y - .17, Z - .52), (x + .72, y + .17, Z - .46)); s.box("lamp", (x - .69, y - .14, Z - .524), (x + .69, y + .14, Z - .52)); [s.rod("zinc", (x + q, y, Z - .46), (x + q, y, Z + .2), .004, 6) for q in (-.6, .6)]
    return s, solids, lamps


def stage(path):
    st = D.new(path, "/World"); mat = D.grip(st, "/World/iron")

    def put(name, at, shape, solids, pictures, pieces=()):
        g = UsdGeom.Xform.Define(st, f"/World/{name}"); g.AddTranslateOp().Set(Gf.Vec3d(*map(float, at), 0)); D.draw(st, f"/World/{name}", shape); [D.solid(st, f"/World/{name}/solid_{i:02d}", lo, hi, mat) for i, (lo, hi) in enumerate(solids)]; [D.hull(st, f"/World/{name}/plate_{i:02d}", p, mat) for i, p in enumerate(pieces)]
        for tag, q, image in pictures:
            D.picture(st, f"/World/{name}/{tag}", q, image, f"/World/{name}/looks", .5)
    s, solids, pieces, pics = trough(); put("trough", (0, 0), s, solids, pics, pieces); piles = json.loads((ROOT / "loads.json").read_text())["loads"]; some = {k: camshaft(k, 20) for k in L.KINDS}
    for k, at in L.BINS.items():
        s, solids, pics = tub("bin_blue", "cart_blue", (-1, 1)); put(f"bin_{L.KINDS[k]}", at, s, solids, [(f"sign_{i}", q, f"bin_{k}.png") for i, q in enumerate(pics)])
    s, solids, pics = tub("tray_red", "steel_dark", (-1, 1)); put("reject_tray", L.TRAY, s, solids, [(f"sign_{i}", q, "rejects.png") for i, q in enumerate(pics)])
    for j, (k, x) in enumerate((("E", -1.08), ("I", -.36), ("E", .36), ("I", 1.08))):       # full bins that wait behind; their camshafts are part of the scenery
        s, solids, pics = tub("bin_blue", "cart_blue", (-1,)); turn = L.rz(180 * (j % 2))
        for n, (p, q) in piles[str(sorted(piles)[j % len(piles)])].items():
            if n.startswith(L.KINDS[k]):
                s.merge(some[k].placed(turn @ (np.array(p) - [*L.BINS[k], 0]), turn @ L.rot(q)))
        A, B = L.BIN_W / 2 + L.BIN_WALL, L.BIN_D / 2 + L.BIN_WALL; put(f"waiting_{j}", (x, 2.80), s, [((-A, -B, 0), (A, B, L.BIN_Z + L.BIN_H))], [(f"sign_{i}", q, f"bin_{k}.png") for i, q in enumerate(pics)])
    s, solids, lamps = room(); put("shop", (0, 0), s, solids, []); X, Y = L.ROOM["x"], L.ROOM["y"]; D.picture(st, "/World/shop/floor", [(-X, -Y, .0005), (X, -Y, .0005), (X, Y, .0005), (-X, Y, .0005)], "floor_c.jpg", "/World/shop/looks", .45, rough_map="floor_r.jpg")

    def light(name, x, y, z, w, h, power, turn=(0, 0, 0)):
        q = UsdLux.RectLight.Define(st, f"/World/lights/{name}"); q.CreateWidthAttr(w); q.CreateHeightAttr(h); q.CreateIntensityAttr(power); q.CreateColorAttr(Gf.Vec3f(1, .98, .95)); q.AddTranslateOp().Set(Gf.Vec3d(x, y, z)); q.AddRotateXYZOp().Set(Gf.Vec3f(*turn)); q.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool, True).Set(name.startswith("lamp"))   # hidden with "visibility" a light is off
    for i, (x, y) in enumerate(lamps):
        light(f"lamp_{i:02d}", x, y, L.ROOM["z"] - .53, 1.38, .28, 23000.)
    light("fill_top", 0, 0, L.ROOM["z"] - .6, 13., 9., 500.); light("fill_roof", 0, 0, 3.4, 13., 9., 120., (180, 0, 0))
    for name, x, y, w, turn in (("west", -5.4, 0, 8., (0, -90, 0)), ("east", 5.4, 0, 8., (0, 90, 0)), ("south", 0, -4.6, 13., (90, 0, 0)), ("north", 0, 3.45, 13., (-90, 0, 0))):
        light(f"fill_{name}", x, y, 2.2, *((2.6, w) if x else (w, 2.6)), 480., turn)
    st.GetRootLayer().Save()


def build(out):
    shutil.rmtree(out, ignore_errors=True); textures.build(out / "tex"); [part(out / f"{n}.usdc", k) for k, n in L.KINDS.items()]; stage(out / "stage.usdc")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", type=Path, default=ROOT / "dist" / "scene"); a = ap.parse_args(); build(a.out)
    for f in ("LICENSE", "NOTICE.md", "assets/DEJAVU-LICENSE.txt"):
        shutil.copy(ROOT / f, a.out)
    files = [p for p in a.out.rglob("*") if p.is_file()]; print(len(files), "files,", round(sum(p.stat().st_size for p in files) / 1e6, 1), "MB in", a.out)
