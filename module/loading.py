"""The loading service: knows which camshaft goes where, watches all of them and scores the job.

It only reads part poses and puts parts back. scripts/inline_source.py joins this file and layout.py into the one file an inline module needs."""
import asyncio
import time
from collections import Counter
from typing import ClassVar, Mapping, Sequence, Tuple

import numpy as np
from typing_extensions import Self
from viam.components.generic import Generic as GenericComponent
from viam.proto.app.robot import ComponentConfig
from viam.proto.common import ResourceName
from viam.resource.base import ResourceBase
from viam.resource.easy_resource import EasyResource
from viam.resource.types import Model, ModelFamily
from viam.services.generic import Generic
from viam.utils import ValueTypes, struct_to_dict

import layout as L

SAME_MM, SAME_DEG, REST_S, ALL_RATE, HOT_RATE, HOT, SCORE_RATE = 1., .5, 1., 6., 2., 2, 12.   # what counts as not moving; reads a second (the world answers about 15)
CALL_S = 10.                                                           # longest wait for one answer of the world
OUTCOMES = ("seated", "wrong_kind", "reversed", "not_seated", "in_bin", "wrong_bin", "rejected_ok", "rejected_wrong", "on_floor", "loose", "in_transit")
FINE = ("seated", "in_bin", "rejected_ok")


def where(p, R):
    """The place a part is in: (place, details). The first that fits counts, so there is always exactly one."""
    head, nose = L.ends(p, R); x, y, z = (head + nose) / 2
    if min(head[2], nose[2]) - L.R_SHAFT < L.FLOOR_Z:
        return "floor", {}
    if abs(x) < L.TROUGH_X and abs(y) < L.TROUGH_Y and L.SLAT_Z < z < L.SEAT_Z + L.ABOVE_TROUGH:
        i = int(np.clip(round(x / L.PITCH + (L.N_FIX - 1) / 2), 0, L.N_FIX - 1)); side = [float(e[0] - L.fixture_x(i)) for e in (head, nose)]; up = [float(e[2] - L.SEAT_Z) for e in (head, nose)]
        return "trough", dict(fixture=i, in_line=max(map(abs, side)) < L.PITCH / 2, down=max(map(abs, side + up)) < L.SEAT_TOL, stacked=max(up) > L.STACKED, along=float(y), head_ok=bool(head[1] > nose[1]))
    box = lambda c: all(abs(e[0] - c[0]) < L.BIN_W / 2 + L.BIN_PLAY and abs(e[1] - c[1]) < L.BIN_D / 2 + L.BIN_PLAY and L.BIN_Z < e[2] < L.BIN_Z + L.BIN_H for e in (head, nose))   # both ends inside and below the rim
    if box(L.TRAY):
        return "tray", {}
    return next((("bin", dict(kind=k)) for k, c in L.BINS.items() if box(c)), ("loose", {}))


class Part:
    """What is known about one camshaft."""

    def __init__(self, spec):
        self.name, self.kind = spec["name"], spec["kind"]; self.clear()

    def clear(self):
        self.pose, self.anchor, self.since, self.seen, self.dropped, self.place, self.info = None, None, 0., 0., False, "moving", {}

    def see(self, p, R, now):
        """Take in one reading. A part rests when it keeps its pose, within 1 mm and 0.5 degrees, for a second."""
        turn = lambda A, B: np.degrees(np.arccos(np.clip((np.trace(A.T @ B) - 1) / 2, -1, 1))); self.pose, self.seen = (p, R), now
        if self.anchor is None or np.linalg.norm(p - self.anchor[0]) * 1e3 > SAME_MM or turn(self.anchor[1], R) > SAME_DEG:
            self.anchor, self.since = (p, R), now
        place, self.info = where(p, R); self.place = place if now - self.since >= REST_S else "moving"; self.dropped |= self.place == "floor"

    def verdict(self, mates):
        """Outcome and reasons. mates: other parts in the same fixture."""
        i = self.info
        if self.place == "trough":
            level = [] if i["down"] else ["not down in all three notches"]; far = ["too far lengthways"] if abs(i["along"]) > L.ALONG_TOL else []; kind = ["wrong kind"] if self.kind != L.fixture_kind(i["fixture"]) else []; head = [] if i["head_ok"] else ["head on the wrong side"]
            for bad, no in ((["was on the floor"], self.dropped), (["lies across the fixtures"], not i["in_line"]), (["lies on top of other parts"], i["stacked"]), (["more than one part in the fixture"], mates)):
                if no:
                    return "not_seated", bad
            bad = [*head, *kind, *level, *far]; return ("reversed" if head else "wrong_kind" if kind else "not_seated" if bad else "seated"), bad
        if self.place == "bin":
            bad = (["was on the floor"] if self.dropped else []) + (["bin of the other kind"] if i["kind"] != self.kind else []); return ("wrong_bin" if bad else "in_bin"), bad
        if self.place == "tray":
            return ("rejected_ok", []) if self.dropped else ("rejected_wrong", ["was not on the floor"])
        return {"floor": "on_floor", "moving": "in_transit"}.get(self.place, "loose"), []


class Loading(Generic, EasyResource):
    """Commands: plan | status | score | reset | test_fill {"rows"}"""
    MODEL: ClassVar[Model] = Model(ModelFamily("example", "loading"), "loading")

    @classmethod
    def validate_config(cls, config: ComponentConfig) -> Tuple[Sequence[str], Sequence[str]]:
        a = struct_to_dict(config.attributes); return [str(a.get("world", "sim-world"))], []

    @classmethod
    def new(cls, config: ComponentConfig, dependencies: Mapping[ResourceName, ResourceBase]) -> Self:
        self = super().new(config, dependencies); a = struct_to_dict(config.attributes); self.setup(dependencies[GenericComponent.get_resource_name(str(a.get("world", "sim-world")))]); self.task = asyncio.ensure_future(self.watch()); return self

    def setup(self, world):
        self.world, self.parts, self.lock, self.task, self.error, self.turn, self.now = world, [Part(s) for s in L.stock()], asyncio.Lock(), None, None, 0, time.monotonic

    async def close(self):
        if self.task:
            self.task.cancel()

    # --- talking to the world
    async def ask(self, command):
        """One command, with a time limit and a second try."""
        try:
            return await asyncio.wait_for(self.world.do_command(command), CALL_S)
        except Exception:  # noqa: BLE001
            await asyncio.sleep(.2); return await asyncio.wait_for(self.world.do_command(command), CALL_S)

    async def read(self, part):
        r = (await self.ask({"command": "get_prop_pose", "prop": part.name}))["pose"]; part.see(np.array(r["position"], float), L.rot(r["orientation_wxyz"]), self.now())

    async def round(self, rate):
        for p in self.parts:
            t = self.now(); await self.read(p); await asyncio.sleep(max(0., 1 / rate - (self.now() - t)))

    async def step(self):
        """One reading: a part that was moving if one is due, otherwise the next part in turn."""
        hot, now = [p for p in self.parts if p.place == "moving" and p.pose is not None], self.now(); due = min(hot, key=lambda p: p.seen, default=None)
        if due and now - due.seen >= max(1 / HOT_RATE, len(hot) / (HOT * HOT_RATE)):
            await self.read(due)
        else:
            self.turn = (self.turn + 1) % len(self.parts); await self.read(self.parts[self.turn])

    async def watch(self):
        while True:
            try:
                async with self.lock:
                    await self.step()
                self.error = None; await asyncio.sleep(1 / ALL_RATE)
            except asyncio.CancelledError:
                raise
            except Exception as x:  # noqa: BLE001   the world may still be starting; keep trying
                self.error = f"{type(x).__name__}: {x}"[:200]; await asyncio.sleep(2)

    # --- the job
    def occupied(self):
        """How many parts lie in line with each fixture, right or wrong."""
        return Counter(p.info["fixture"] for p in self.parts if p.place == "trough" and p.info["in_line"])

    def verdicts(self):
        n = self.occupied(); return [(p, *p.verdict(p.place == "trough" and n[p.info["fixture"]] > 1)) for p in self.parts]

    def filled(self):
        return {p.info["fixture"] for p, k, _ in self.verdicts() if k == "seated"}

    def report(self):
        v = self.verdicts(); n = Counter(k for _, k, _ in v); full = self.filled(); block = [dict(part=p.name, outcome=k, **({"fixture": p.info["fixture"] + 1} if p.place == "trough" else {}), **({"reasons": bad} if bad else {})) for p, k, bad in v if k not in FINE]
        return dict(done=len(full) == L.N_FIX and not block, fixtures_done=len(full), fixtures_total=L.N_FIX, counts={k: n[k] for k in OUTCOMES}, blocking=block)

    async def do_command(self, command, *, timeout=None, **kwargs) -> Mapping[str, ValueTypes]:
        c = dict(command); what = c.get("command")
        if what == "plan":
            f = self.filled(); return dict(fixtures=[dict(fixture=i + 1, kind=L.KINDS[L.fixture_kind(i)], head="bin side", loaded=i in f) for i in range(L.N_FIX)])
        if what == "status":
            r = self.report(); r.pop("done"); return dict(**r, error=self.error, note="from the last readings; score reads every part again")
        async with self.lock:
            if what == "score":
                t = self.now(); await self.round(SCORE_RATE); await asyncio.sleep(max(0., REST_S + .1 - (self.now() - t))); await self.round(SCORE_RATE); return self.report()
            if what == "reset":
                await self.ask({"command": "park_props", "props": [p.name for p in self.parts]}); [p.clear() for p in self.parts]; return dict(ok=True)
            if what == "test_fill":
                rows = c.get("rows", L.N_FIX); rows = int(rows) if isinstance(rows, (int, float)) and rows == rows else 0
                await self.round(SCORE_RATE); at, done = {p: where(*p.pose) for p in self.parts}, []; span = [[e[0] for e in L.ends(*p.pose)] for p in self.parts if at[p][0] == "trough"]; taken = {i for i in range(L.N_FIX) for s in span if min(s) - L.PITCH / 2 < L.fixture_x(i) < max(s) + L.PITCH / 2}; spare = sorted((p for p in self.parts if at[p] == ("bin", dict(kind=p.kind)) and not p.dropped), key=lambda p: -p.pose[0][2])   # at rest or not; top parts first
                for i in [i for i in range(L.N_FIX) if i not in taken][:max(0, rows)]:
                    p = next((p for p in spare if p.kind == L.fixture_kind(i) and p.name not in done), None)
                    if p:
                        a, R = L.seat(i, up=.001); await self.ask({"command": "set_prop_pose", "prop": p.name, "position": [round(float(v), 5) for v in a], "orientation_wxyz": [round(float(v), 7) for v in L.quat(R)]}); p.anchor, p.place = None, "moving"; done.append(p.name)
                return dict(ok=True, moved=done)
        return dict(ok=False, reason="unknown command", commands=["plan", "status", "score", "reset", "test_fill"])
