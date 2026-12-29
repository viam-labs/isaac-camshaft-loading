"""All textures of the cell, drawn by this script. Surfaces repeat; the floor and the signs do not.

Every surface has a colour map (a multiplier around 1, kept as mean 0.8 so it can go up), a normal map and a roughness map."""
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import layout as L  # noqa: E402

MEAN = .8                                                              # mean of every colour map; materials divide by it


def noise(n, lo, hi, seed, stretch=1.):
    """Repeating noise with waves between lo and hi per tile, mean 0, deviation 1. stretch > 1 draws it out along x."""
    r = np.random.default_rng(seed); f = np.fft.fft2(r.standard_normal((n, n))); k = np.hypot(np.fft.fftfreq(n)[:, None] * n, np.fft.fftfreq(n)[None] * n * stretch)
    a = np.fft.ifft2(f * ((k >= lo) & (k <= hi)) / np.maximum(k, 1)).real; return (a - a.mean()) / a.std()


def save(a, path, q=90):
    a = np.asarray(a); Image.fromarray((np.clip(a, 0, 1) * 255 + .5).astype(np.uint8)).save(path, **({"quality": q, "subsampling": 0} if str(path).endswith("jpg") else {}))


def normal(h, depth):
    """OpenGL normal map of a repeating height map; depth is the slope scale."""
    dx = (np.roll(h, -1, 1) - np.roll(h, 1, 1)) * depth; dy = (np.roll(h, 1, 0) - np.roll(h, -1, 0)) * depth; n = np.dstack([-dx, -dy, np.ones_like(h)]); return n / np.linalg.norm(n, axis=2, keepdims=True) * .5 + .5


def surfaces(out):
    n = 512; N = lambda lo, hi, seed, stretch=1.: noise(n, lo, hi, seed, stretch); grain = np.clip(N(30, 110, 1), -1.5, 1.5) + .4 * N(110, 220, 2); pits = np.clip(N(8, 40, 3) - 1.6, 0, 1); a = (np.arange(n) % 128 - 63.5) / 128 * .025; hole = np.hypot(a[:, None], a[None]) < .0055; edge = np.hypot(a[:, None], a[None]) < .0063
    rust, chip = np.clip((N(2, 9, 30) + .55 * N(9, 60, 31) - 1.15) * 1.6, 0, 1), np.clip((N(20, 90, 32) - 2.2) * 2, 0, 1); worn = np.maximum(rust, chip)[..., None]; oil = np.clip((N(1, 6, 33) + .3 * N(10, 50, 34) - .6) * .9, 0, 1)
    brown = np.array([.20, .085, .035]) * (1 + .30 * N(15, 160, 35))[..., None]; blue = np.array([.035, .115, .33]) * (1 + .10 * N(2, 20, 36))[..., None]; steel = np.array([.27, .27, .265]) * (1 + .08 * N(10, 200, 37, .06))[..., None] * (1 - .55 * oil)[..., None]
    sets = {"cast": (grain - 1.5 * pits, .10, .06 * grain + .05 * N(2, 12, 4) - .2 * pits, .05 * grain), "paint": (N(40, 120, 5), .03, .025 * N(2, 10, 6), .05 * N(2, 20, 7)), "metal": (N(20, 240, 10, .06), .05, .05 * N(10, 200, 11, .06), .08 * N(4, 60, 12, .1)), "wall": (N(8, 120, 16), .04, .03 * N(1, 8, 17), .04 * N(2, 20, 18)),
            "bluerust": (.5 * N(20, 160, 38) * rust - 1.5 * np.maximum(rust, chip), .10, blue * (1 - worn) + brown * worn, .30 * worn[..., 0]), "dirty": (N(20, 240, 39, .1), .05, steel * (1 - .5 * rust[..., None]) + brown * .5 * rust[..., None], .15 * rust - .22 * oil),
            "slat": (np.where(edge, -2., 0.) + .1 * N(20, 200, 40), .25, np.where(hole[..., None], .006, steel), np.where(hole, .3, -.12 * oil))}
    for k, (h, depth, colour, rough) in sets.items():
        colour = np.clip(colour, 0, 1) if colour.ndim == 3 else np.repeat(np.clip(MEAN + colour - colour.mean(), 0, 1)[..., None], 3, 2); save(colour, out / f"{k}_c.jpg"); save(normal(h, depth), out / f"{k}_n.jpg"); save(np.repeat((.5 + np.broadcast_to(rough, (n, n)))[..., None], 3, 2), out / f"{k}_r.jpg")


def font(px, bold=True):
    return ImageFont.truetype("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf", px)


def srgb(c):
    c = np.asarray(c, float); return tuple(int(v) for v in np.round(255 * np.where(c <= .0031308, 12.92 * c, 1.055 * np.maximum(c, 1e-9) ** (1 / 2.4) - .055)))


def text(d, xy, s, px, fill, anchor="mm", bold=True):
    d.text(xy, s, font=font(px, bold), fill=fill, anchor=anchor)


def floor(out):
    """Sealed concrete, 5 mm a pixel, with joints, scuffs, oil and painted lines. Image right is +x, image top is +y."""
    s = 200; X, Y = L.ROOM["x"], L.ROOM["y"]; w, h = int(2 * X * s), int(2 * Y * s); n = 3072
    def big(lo, hi, seed): return noise(n, lo, hi, seed).astype(np.float32)[:h, :w]
    g = .40 + .015 * big(2, 12, 20) + .012 * big(12, 60, 21) + .012 * big(100, 900, 22); stain = np.clip(big(3, 16, 23) - 1.2, 0, 1); g -= .07 * stain; rough = .42 + .05 * big(2, 20, 24) - .10 * stain
    im = Image.fromarray((np.clip(np.dstack([g, g * 1.005, g * 1.0]), 0, 1) * 255).astype(np.uint8)); ro = Image.fromarray((np.clip(rough, 0, 1) * 255).astype(np.uint8)); d, dr = ImageDraw.Draw(im, "RGBA"), ImageDraw.Draw(ro); r = np.random.default_rng(25); px = lambda x, y: ((x + X) * s, (Y - y) * s)
    for x in np.arange(-X + 3, X, 4):
        d.line([px(x, -Y), px(x, Y)], fill=(42, 42, 41, 255), width=2)
    for y in (-3., 3.):
        d.line([px(-X, y), px(X, y)], fill=(42, 42, 41, 255), width=2)
    for _ in range(300):
        x, y = r.uniform(-X, X), r.uniform(-Y, Y); a, l = r.normal(0, .5), r.uniform(.05, .6); d.line([px(x, y), px(x + l * np.cos(a), y + l * np.sin(a))], fill=(26, 26, 26, int(r.uniform(8, 32))), width=int(r.integers(2, 9)))
    def line(x0, y0, x1, y1, c):
        q = [px(x0, y1), px(x1, y0)]; d.rectangle(q, fill=c); dr.rectangle(q, fill=90)
    def frame(x0, y0, x1, y1, c, t=.05):
        for q in ((x0, y0, x1, y0 + t), (x0, y1 - t, x1, y1), (x0, y0, x0 + t, y1), (x1 - t, y0, x1, y1)):
            line(*q, c)
    blue, white, red = (40, 92, 150, 235), (208, 208, 202, 230), (176, 40, 30, 235)
    for y in (-1.75, -3.0):
        line(-X, y, X, y + .07, white); line(-X, y + .07, X, y + .10, blue)
    for x, y in L.BINS.values():
        frame(x - .345, y - .52, x + .345, y + .52, blue)
    frame(L.TRAY[0] - .345, L.TRAY[1] - .52, L.TRAY[0] + .345, L.TRAY[1] + .52, red)
    wear = big(40, 900, 26); a = np.asarray(im).astype(np.float32); base = np.dstack([g] * 3) * 255; k = np.clip((wear - 1.15) * 2, 0, .75)[..., None]; a = a * (1 - k) + base * k; save(a / 255, out / "floor_c.jpg", 88); ro.save(out / "floor_r.jpg", quality=85)


COLOUR = {"I": (34, 104, 84), "E": (196, 104, 22)}


def head(d, x, y, s, kind, fill):
    """Side view of a head end with the first lobes. s: pixels a millimetre."""
    def r(a, b, h):
        d.rectangle([x + a * s, y - h * s, x + b * s, y + h * s], fill=fill)
    if kind == "I":
        r(0, 44, 22); r(44, 66, 11); r(50, 60, 20)
    else:
        r(0, 36, 28); d.polygon([(x + a * s, y + h * s) for a, h in ((36, -28), (60, -19), (60, 19), (36, 28))], fill=fill); r(60, 66, 11)
    r(66, 81, 27); r(81, 103, 11); r(103, 118, 27); r(118, 135, 11)


def signs(out):
    w, h = 210, 138                                                    # row signs: 70 x 46 mm a fixture, one strip per wall
    for side in ("bins", "far"):
        im = Image.new("RGB", (w * L.N_FIX, h), (238, 238, 234)); d = ImageDraw.Draw(im)
        for k in range(L.N_FIX):
            i = L.N_FIX - 1 - k if side == "bins" else k; q = L.fixture_kind(i); x = k * w; d.rectangle([x + 3, 4, x + w - 4, h - 5], fill=COLOUR[q]); text(d, (x + 62, h / 2), str(i + 1), 74, "white")
            if side == "bins":                                         # the head end belongs on this side
                text(d, (x + 160, 32), q, 46, "white"); head(d, x + 118, 96, .60, q, (250, 250, 246))
            else:
                text(d, (x + 156, h / 2), q, 84, "white")
        im.save(out / f"rows_{side}.png")
    for q, name in L.KINDS.items():                                    # sign on a bin, 420 x 150 mm
        im = Image.new("RGB", (1260, 450), COLOUR[q]); d = ImageDraw.Draw(im); d.rectangle([14, 14, 1245, 435], outline="white", width=7); text(d, (60, 130), name.upper(), 150, "white", "lm"); text(d, (64, 320), "camshaft, casting", 62, "white", "lm", False); text(d, (1170, 130), q, 170, "white"); head(d, 760, 325, 2.6, q, (250, 250, 246)); im.save(out / f"bin_{q}.png")
    im = Image.new("RGB", (1260, 450), (176, 40, 30)); d = ImageDraw.Draw(im); text(d, (630, 165), "REJECTS", 210, "white"); text(d, (630, 350), "parts that were on the floor", 72, "white", bold=False); im.save(out / "rejects.png")


def build(out):
    out.mkdir(parents=True, exist_ok=True); surfaces(out); floor(out); signs(out)
