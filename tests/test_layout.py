import json
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "scripts")]
import build_config  # noqa: E402
import layout as L  # noqa: E402


def profile(kind, s):
    """Largest radius of the part at station s from the head end."""
    return max([L.radius(kind, s)] + [L.NOSE + L.R_NOSE for a, _ in L.lobes() if a <= s <= a + L.LOBE_W])


@pytest.mark.parametrize("kind", L.KINDS)
def test_only_journals_reach_the_plates(kind):
    """Over the whole scored play lengthways, and 1.9 mm more, the plates meet nothing but the shaft."""
    for along in np.linspace(-L.ALONG_TOL - .0019, L.ALONG_TOL + .0019, 49):
        for t in L.PLATES:
            assert all(profile(kind, t + along + e) == L.R_SHAFT for e in np.linspace(-L.PLATE_T / 2, L.PLATE_T / 2, 9)), (kind, along, t)


@pytest.mark.parametrize("kind", L.KINDS)
def test_a_reversed_part_cannot_lie_level(kind):
    """Within 50 mm lengthways a part with its head on the wrong side has something thicker than the shaft on a plate."""
    for along in np.linspace(-.050, .050, 201):
        assert any(profile(kind, L.LEN - t + along + e) > L.R_SHAFT for t in L.PLATES for e in np.linspace(-L.PLATE_T / 2, L.PLATE_T / 2, 9))


def test_neighbours_never_touch():
    assert 2 * (L.NOSE + L.R_NOSE) < L.PITCH - .005


def test_stock():
    s = L.stock(); assert len({p["name"] for p in s}) == 44 and sum("fixture" in p for p in s) == 4 and [p["kind"] for p in s if "fixture" in p] == ["I", "E", "I", "E"] and sum(p["kind"] == "I" for p in s) == 22


def test_seat():
    p, R = L.seat(5, 77); head, nose = L.ends(p, R); assert head[1] > nose[1] and np.allclose([head[0], nose[0]], L.fixture_x(5)) and np.allclose([head[2], nose[2]], L.SEAT_Z); assert np.allclose(L.rot(L.quat(R)), R)


def test_loads_differ():
    a = [json.dumps(build_config.load(n)) for n in (1, 2, 3)]; assert len(set(a)) == 3


def test_machine_json_is_generated():
    assert (ROOT / "machine.json").read_text() == subprocess.run([sys.executable, str(ROOT / "scripts" / "build_config.py")], capture_output=True, text=True, check=True).stdout
