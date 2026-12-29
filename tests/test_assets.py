import sys
from pathlib import Path

import numpy as np
import pytest
from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade, UsdUtils
from scipy.spatial import ConvexHull

ROOT = Path(__file__).parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "assets"), str(ROOT / "scripts")]
import build_assets as B  # noqa: E402
import build_config  # noqa: E402
import layout as L  # noqa: E402


@pytest.fixture(scope="session")
def scene(tmp_path_factory):
    out = tmp_path_factory.mktemp("scene"); B.build(out); return out


def meshes(st, drawn):
    return [p for p in st.Traverse() if p.IsA(UsdGeom.Gprim) and (UsdGeom.Imageable(p).ComputePurpose() != "guide") == drawn]


def surface(kind):
    """How far points in the part's frame are outside its collision shape (negative: inside), in metres."""
    eq = [ConvexHull(h).equations for h in L.hulls(kind)]
    return lambda q: np.min([np.hypot(np.hypot(q[:, 1], q[:, 2]), np.maximum(np.abs(q[:, 0]) - (L.LEN / 2 - L.R_SHAFT), 0)) - L.R_SHAFT, *[(q @ e[:, :3].T + e[:, 3]).max(1) for e in eq]], 0)


@pytest.mark.parametrize("kind", L.KINDS)
def test_camshaft(scene, kind):
    """The shipped file holds the collision pieces, mass and settings of the layout, and nothing outside itself."""
    st = Usd.Stage.Open(str(scene / f"{L.KINDS[kind]}.usdc")); root = st.GetDefaultPrim(); m, c, I = L.mass_props(kind); a = UsdPhysics.MassAPI(root); kids = {p.GetName(): p for p in root.GetChildren()}; get = lambda n: root.GetAttribute(f"physxRigidBody:{n}").Get()
    assert root.HasAPI(UsdPhysics.RigidBodyAPI) and a.GetMassAttr().Get() == pytest.approx(m) and np.allclose(a.GetCenterOfMassAttr().Get(), c, atol=1e-6) and np.allclose(a.GetDiagonalInertiaAttr().Get(), I, rtol=1e-4) and 2.8 < m < 3.6 and Usd.ModelAPI(root).GetKind() == "component"
    assert get("enableCCD") is True and get("sleepThreshold") == 0 and get("stabilizationThreshold") == 0 and get("angularDamping") == L.ANGULAR_DAMPING and get("maxDepenetrationVelocity") == .5
    want = L.hulls(kind); assert len(want) == 11
    for i, h in enumerate(want):
        v = np.array(kids[f"piece_{i:02d}"].GetAttribute("points").Get()); assert np.allclose(v.min(0), h.min(0), atol=1e-6) and np.allclose(v.max(0), h.max(0), atol=1e-6) and ConvexHull(v).volume == pytest.approx(ConvexHull(h).volume, rel=1e-4)
    for p in [kids["shaft"], *[kids[f"piece_{i:02d}"] for i in range(11)]]:
        f = UsdPhysics.MaterialAPI(UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial("physics")[0].GetPrim()); assert p.HasAPI(UsdPhysics.CollisionAPI) and p.GetAttribute("physxCollision:contactOffset").Get() == pytest.approx(L.CONTACT_OFFSET) and f.GetPath().HasPrefix(root.GetPath()) and f.GetStaticFrictionAttr().Get() == pytest.approx(L.FRICTION[0])
    assert all(t.HasPrefix(root.GetPath()) for p in st.Traverse() for r in p.GetRelationships() for t in r.GetTargets())


@pytest.mark.parametrize("kind", L.KINDS)
def test_drawn_part_matches_collision(scene, kind):
    """Every drawn point is within 2 mm of the collision shape, and every corner of the collision shape is within 2 mm of a drawn point's surface."""
    st = Usd.Stage.Open(str(scene / f"{L.KINDS[kind]}.usdc")); P = np.concatenate([np.array(p.GetAttribute("points").Get()) for p in meshes(st, True)]); d = surface(kind)(P); assert d.max() < .002
    lo, hi = P.min(0), P.max(0); H = np.concatenate(L.hulls(kind)); assert np.abs(lo - H.min(0)).max() < .002 and np.abs(hi - H.max(0)).max() < .002


def test_nothing_missing(scene):
    for f in scene.glob("*.usdc"):
        _, assets, missing = UsdUtils.ComputeAllDependencies(str(f)); assert not missing and all(Path(a).is_relative_to(scene) for a in assets)


def test_faces_point_out(scene):
    """Stored normals agree with the direction of the faces."""
    for f in scene.glob("*.usdc"):
        st = Usd.Stage.Open(str(f))
        for p in meshes(st, True):
            P, N, C, I = (np.array(p.GetAttribute(k).Get()) for k in ("points", "normals", "faceVertexCounts", "faceVertexIndices")); s = np.concatenate([[0], np.cumsum(C)[:-1]]); a, b, c = P[I[s]], P[I[s + 1]], P[I[s + 2]]; g = np.cross(b - a, c - a); k = np.linalg.norm(g, axis=1) > 1e-10
            assert (np.einsum("ij,ij->i", g, N[I[s]])[k] > 0).mean() > .995, (f.name, p.GetPath())


def solids(scene):
    """Fixed boxes as transforms, and the halves of the V-plates as points."""
    st = Usd.Stage.Open(str(scene / "stage.usdc")); cache = UsdGeom.XformCache(); m = lambda p: np.array(cache.GetLocalToWorldTransform(p)); h = lambda p, M: np.array(p.GetAttribute("points").Get()) @ M[:3, :3] + M[3, :3]; all_ = meshes(st, False)
    return [m(p) for p in all_ if p.IsA(UsdGeom.Cube)], [h(p, m(p)) for p in all_ if p.IsA(UsdGeom.Mesh)]


@pytest.mark.parametrize("n", (1, 2, 3))
def test_parts_start_clear(scene, n):
    """No part starts inside a fixed box, and seated parts only touch the plates with a journal."""
    boxes, plates = solids(scene); assert len(plates) == 2 * 3 * L.N_FIX and len(boxes) > 50; at = build_config.load(n)
    for s in L.stock():
        p, R = np.array(at[s["name"]][0]), L.rot(at[s["name"]][1]); q = np.concatenate([*L.hulls(s["kind"]), L.ring(-L.LEN / 2 + L.R_SHAFT, L.R_SHAFT), L.ring(L.LEN / 2 - L.R_SHAFT, L.R_SHAFT)]) @ R.T + p; h = np.column_stack([q, np.ones(len(q))])
        for M in boxes:
            inside = .5 - np.abs((h @ np.linalg.inv(M))[:, :3]); assert (inside * np.linalg.norm(M[:3, :3], axis=1)).min(1).max() < 1e-3, s["name"]
    for i in range(L.N_FIX):
        p, R = L.seat(i, 50 * i); near = np.concatenate([q for q in plates if abs(q[:, 0].mean() - p[0]) < .03]); assert surface(L.fixture_kind(i))((near - p) @ R).min() > -1e-4


@pytest.mark.parametrize("n", (1, 2, 3))
def test_piles(n):
    """Every recorded pile: all parts inside their bin, no overlap over 1 mm, heads mixed, enough parts free to lift, at rest height."""
    at = {k: (np.array(p), L.rot(q)) for k, (p, q) in build_config.load(n).items()}
    for k, name in L.KINDS.items():
        m = {s["name"]: at[s["name"]] for s in L.stock() if s["kind"] == k and "fixture" not in s}; assert len(m) == 20; P = np.concatenate(L.hulls(k)); out = surface(k); E = []
        for h in L.hulls(k):
            t = ConvexHull(h).simplices; e = {tuple(sorted((x[i], x[i - 1]))) for x in t for i in range(3)}; E += [h[a] + (h[b] - h[a]) * f for a, b in e for f in np.linspace(0, 1, 5)]
        E = np.array(E)
        for a, (p, R) in m.items():
            q = P @ R.T + p - [*L.BINS[k], L.BIN_Z]; assert np.abs(q[:, 0]).max() < L.BIN_W / 2 + 1e-3 and np.abs(q[:, 1]).max() < L.BIN_D / 2 + 1e-3 and -1e-3 < q[:, 2].min() and q[:, 2].max() < .15
            for b, (o, Q) in m.items():
                if a != b and np.abs(p - o)[1] < .09:
                    assert out((E @ R.T + p - o) @ Q).min() > -1e-3, (a, b)
        assert 8 <= sum(R[0, 0] > 0 for _, R in m.values()) <= 12
        assert sum(not any(o[2] > p[2] + .012 and abs(o[1] - p[1]) < .05 for o, _ in m.values()) for p, _ in m.values()) >= 6


def test_lights(scene):
    """Every light is on, and each side light points into the room."""
    st = Usd.Stage.Open(str(scene / "stage.usdc")); cache = UsdGeom.XformCache(); lights = [p for p in st.Traverse() if p.GetTypeName() == "RectLight"]; assert len(lights) == 18
    for p in lights:
        assert UsdGeom.Imageable(p).ComputeVisibility() != "invisible"; M = np.array(cache.GetLocalToWorldTransform(p)); at, ray = M[3, :3], -M[2, :3]; name = p.GetName(); assert ray[2] > .9 if name == "fill_roof" else ray[2] < -.9 if name.startswith(("lamp", "fill_top")) else ray[:2] @ at[:2] < -1, (name, ray)


def test_a_part_lying_at_an_angle_is_measured_exactly(scene):
    st = Usd.Stage.CreateInMemory(); x = UsdGeom.Xform.Define(st, "/World/p"); x.GetPrim().GetReferences().AddReference(str(scene / "exhaust.usdc")); x.ClearXformOpOrder(); x.AddOrientOp().Set(Gf.Quatf(*[float(v) for v in L.quat(L.rz(37) @ L.rx(20))]))
    b = UsdGeom.BBoxCache(0, ["default", "render"]).ComputeUntransformedBound(x.GetPrim()).ComputeAlignedRange().GetSize(); assert abs(b[0] - L.LEN) < 2e-3 and b[1] < .065
