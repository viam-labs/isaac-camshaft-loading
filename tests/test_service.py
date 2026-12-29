import asyncio
import importlib.util
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "module"), str(ROOT / "scripts")]
import build_config  # noqa: E402
import inline_source  # noqa: E402
import layout as L  # noqa: E402
import loading as S  # noqa: E402

FLAT = np.eye(3)


class World:
    """Stands in for the sim: holds poses, answers the three commands the service uses."""

    def __init__(self):
        self.home = {n: (np.array(p, float), L.rot(q)) for n, (p, q) in build_config.load(1).items()}; self.at = dict(self.home); self.calls = []

    async def do_command(self, c, **_):
        self.calls.append(c["command"])
        if c["command"] == "get_prop_pose":
            p, R = self.at[c["prop"]]; return {"pose": {"position": list(p), "orientation_wxyz": list(L.quat(R))}}
        if c["command"] == "set_prop_pose":
            self.at[c["prop"]] = (np.array(c["position"]), L.rot(c["orientation_wxyz"])); return {}
        if c["command"] == "park_props":
            self.at.update({n: self.home[n] for n in c["props"]}); return {"poses": {}}
        raise AssertionError(c)


@pytest.fixture(params=["file", "bundle"])
def job(request, monkeypatch, tmp_path):
    """The service on a made-up world and clock, once as it is in the repo and once as the joined file."""
    if request.param == "file":
        cls = S.Loading
    else:
        f = tmp_path / "joined.py"; f.write_text(inline_source.bundle('class Joined(Generic, EasyResource):\n    MODEL: ClassVar[Model] = Model(ModelFamily("a", "b"), "c%s")\n' % tmp_path.name.replace("_", "-"))); spec = importlib.util.spec_from_file_location("joined", f); m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); cls = m.Joined
    clock = [0.]; j = cls.__new__(cls); j.setup(World()); j.now = lambda: clock[0]

    async def nap(s):
        clock[0] += s
    monkeypatch.setattr(asyncio, "sleep", nap); j.clock = clock; return j


def do(j, what, **kw):
    return asyncio.run(j.do_command({"command": what, **kw}))


def pick(j, kind, k=0):
    return [p for p in j.parts if p.kind == kind][k]


def result(j, part, p, R):
    """Outcome and reasons of one part after it was put somewhere."""
    j.world.at[part.name] = (np.array(p, float), R); r = do(j, "score"); assert not r["done"]
    return next((o, bad) for q, o, bad in j.verdicts() if q is part)


def test_start(job):
    r = do(job, "score"); assert r["counts"]["in_bin"] == 40 and r["counts"]["seated"] == 4 and not r["done"] and not r["blocking"] and r["fixtures_done"] == 4 and sum(r["counts"].values()) == 44


def test_plan(job):
    do(job, "score"); f = do(job, "plan")["fixtures"]; assert [x["kind"] for x in f] == ["intake", "exhaust"] * 8 and [x["loaded"] for x in f] == [True] * 4 + [False] * 12


def test_fill_is_done_and_can_be_repeated(job):
    assert len(do(job, "test_fill")["moved"]) == 12; assert do(job, "test_fill")["moved"] == []; r = do(job, "score"); assert r["done"] and r["fixtures_done"] == 16 and r["counts"]["in_bin"] == 28
    do(job, "reset"); r = do(job, "score"); assert not r["done"] and r["fixtures_done"] == 4 and r["counts"]["in_bin"] == 40


def test_fill_goes_round_a_taken_fixture(job):
    a = pick(job, "I"); job.world.at[a.name] = L.seat(5); do(job, "test_fill"); r = do(job, "score"); assert r["fixtures_done"] == 15 and [b["outcome"] for b in r["blocking"]] == ["wrong_kind"]


def test_fill_rows(job):
    assert len(do(job, "test_fill", rows=11)["moved"]) == 11; r = do(job, "score"); assert not r["done"] and r["fixtures_done"] == 15 and not r["blocking"]


def test_seated_tolerances(job):
    a = pick(job, "I"); p, R = L.seat(4, 33); ok = lambda d, Q=R: result(job, a, p + d, Q)
    assert ok([0, 0, 0]) == ("seated", []) and ok([.0019, 0, 0]) == ("seated", []) and ok([0, .0095, 0]) == ("seated", []) and ok([0, 0, .0019]) == ("seated", [])
    assert ok([.003, 0, 0]) == ("not_seated", ["not down in all three notches"]) and ok([0, 0, .003])[0] == "not_seated" and ok([0, -.0105, 0]) == ("not_seated", ["too far lengthways"]) and ok([0, .048, 0]) == ("not_seated", ["too far lengthways"])
    t = np.radians(2); assert ok([0, 0, 0], np.array([[1, 0, 0], [0, np.cos(t), -np.sin(t)], [0, np.sin(t), np.cos(t)]]) @ R)[0] == "not_seated"


def test_wrong_kind_and_reversed(job):
    a, b = pick(job, "I"), pick(job, "E"); assert result(job, b, *L.seat(4)) == ("wrong_kind", ["wrong kind"]); do(job, "reset")
    p, R = L.seat(4); assert result(job, a, p + [0, 0, .015], L.rz(180) @ R) == ("reversed", ["head on the wrong side", "not down in all three notches"])


def test_not_seated(job):
    a, b = pick(job, "I"), pick(job, "I", 1); p, R = L.seat(4)
    assert result(job, a, p + [.035, 0, .05], L.rz(14) @ R) == ("not_seated", ["lies across the fixtures"]); assert result(job, a, p + [0, 0, .045], R) == ("not_seated", ["lies on top of other parts"])
    result(job, a, *L.seat(4)); assert result(job, b, p + [0, 0, .028], R) == ("not_seated", ["more than one part in the fixture"]) and next(o for q, o, _ in job.verdicts() if q is a) == "not_seated"


def test_dropped(job):
    a = pick(job, "I"); assert result(job, a, [0, .8, .03], FLAT)[0] == "on_floor"; assert result(job, a, *L.seat(4)) == ("not_seated", ["was on the floor"]); assert result(job, a, *job.world.home[a.name]) == ("wrong_bin", ["was on the floor"])
    T = [*L.TRAY, .73]; assert result(job, a, T, FLAT) == ("rejected_ok", []); do(job, "test_fill"); assert do(job, "score")["done"] and a.name not in [p.name for p in job.parts if p.place == "trough"]
    do(job, "reset"); assert not a.dropped


def test_wrong_places(job):
    a = pick(job, "I"); assert result(job, a, [*L.BINS["E"], .85], FLAT) == ("wrong_bin", ["bin of the other kind"]); assert result(job, a, [*L.TRAY, .73], FLAT) == ("rejected_wrong", ["was not on the floor"])
    assert result(job, a, [0, .8, 1.2], FLAT)[0] == "loose" and result(job, a, [0, -.335, .97], FLAT)[0] == "loose"
    assert result(job, a, [0, 0, .82], FLAT)[0] == "not_seated"


@pytest.mark.parametrize("bad", [([*L.BINS["E"], .85]), ([*L.TRAY, .73]), ([0, .8, .03]), ([0, .8, 1.2])])
def test_one_wrong_part_blocks_done(job, bad):
    do(job, "test_fill"); do(job, "score"); a = next(p for p in job.parts if p.kind == "I" and p.place != "moving" and p.info.get("kind") == "I"); result(job, a, bad, FLAT); assert do(job, "score")["blocking"][0]["part"] == a.name


def test_places_do_not_overlap(job):
    """Random poses always have exactly one outcome."""
    r = np.random.default_rng(1)
    for _ in range(3000):
        p = r.uniform([-1.6, -.5, 0], [1.6, 2.1, 1.4]); R = L.rz(r.uniform(0, 360)) @ L.rx(r.uniform(0, 360)); a = job.parts[int(r.integers(44))]; a.see(p, R, 0.); a.see(p, R, 2.); assert a.verdict(False)[0] in S.OUTCOMES; a.clear()


def test_moving_is_not_done(job):
    do(job, "test_fill"); do(job, "score"); a, ask, n = pick(job, "I", 5), job.world.do_command, [0]

    async def shake(c, **k):
        if c.get("prop") == a.name:
            n[0] += 1; job.world.at[a.name] = (np.array([0, 0, 1 + .01 * n[0]]), FLAT)
        return await ask(c, **k)
    job.world.do_command = shake; r = do(job, "score"); assert not r["done"] and r["counts"]["in_transit"] == 1


def test_one_bad_answer(job):
    ask, n = job.world.do_command, [0]

    async def flaky(c, **k):
        n[0] += 1
        if n[0] == 5:
            raise RuntimeError("no answer")
        return await ask(c, **k)
    job.world.do_command = flaky; assert do(job, "score")["counts"]["in_bin"] == 40


def test_read_rate(job):
    t = job.clock[0]

    async def run():
        while job.clock[0] - t < 40:
            await job.step(); await asyncio.sleep(1 / S.ALL_RATE)
    asyncio.run(run()); assert job.world.calls.count("get_prop_pose") <= 40 * S.ALL_RATE + 1 and min(p.seen for p in job.parts) > t


def lying(mid, turn=0., tilt=0.):
    """Pose of a part whose axis has this midpoint, turn about z and tilt."""
    c, s = np.cos(np.radians(tilt)), np.sin(np.radians(tilt)); R = L.rz(turn) @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]); a = np.array(mid, float); h, n = L.ends(a, R); return a + a - (h + n) / 2, R


@pytest.mark.parametrize("turn, tilt, dx, dy, z", [(45, 0, .14, .265, 1.014), (0, 12, .115, 0, .95), (0, -12, -.115, 0, .95), (90, 0, .30, 0, 1.03), (0, 0, 0, 0, 1.02)])
def test_a_part_on_a_rim_is_not_in_the_bin(job, turn, tilt, dx, dy, z):
    do(job, "test_fill"); assert do(job, "score")["done"]; part = next(p for p in job.parts if p.kind == "I" and p.place == "bin")
    for c, dropped in ((L.BINS["I"], False), (L.TRAY, True)):
        if dropped:
            assert result(job, part, *lying((0, -1.5, .03)))[0] == "on_floor"
        assert result(job, part, *lying((c[0] + dx, c[1] + dy, z), turn, tilt))[0] == "loose"


def test_every_recorded_part_is_in_its_bin():
    for n in (1, 2, 3):
        for name, (p, q) in build_config.load(n).items():
            if int(name[-2:]) < 20:
                assert S.where(np.array(p, float), L.rot(q)) == ("bin", dict(kind="IE"[name.startswith("e")])), (n, name)


@pytest.mark.parametrize("rows", [-1, 0, "x", None, float("nan")])
def test_fill_ignores_nonsense(job, rows):
    assert do(job, "test_fill", rows=rows)["moved"] == []


def test_fill_keeps_clear_of_a_part_across_the_fixtures(job):
    part = pick(job, "I"); job.world.at[part.name] = lying((L.fixture_x(9), 0, L.SEAT_Z + .03)); do(job, "test_fill")
    assert {round((job.world.at[p.name][0][0]) / L.PITCH + 7.5) for p in job.parts if p.name != part.name and abs(job.world.at[p.name][0][1]) < .5} & set(range(6, 13)) == set()
