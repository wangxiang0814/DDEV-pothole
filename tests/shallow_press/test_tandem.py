import io
import numpy as np
import pytest
from ddevsim.strategies.shallow_press.lip_preview import forecast
from ddevsim.vehicle_profiles.tandem.interface import (
    TandemRoad,
    PROBE,
    WHEELS,
    STEP,
)
from ddevsim.vehicle_profiles.tandem.road import Road
from ddevsim.strategies.shallow_press.tandem.profile import tuning, recipe


def fixture():
    scene = dict(
        start_station_m=10.0,
        length_m=1.0,
        center_y_m=0.6,
        width_m=0.8,
        depth_m=0.08,
        edge_transition_m=0.01,
        stop_s=STEP,
    )
    a = np.zeros((7, 7))
    a[0, 1:] = [-5, 0.2, 0.21, 0.99, 1, 5]
    a[1:, 0] = [0, 10, 10.01, 10.99, 11, 40]
    a[3:5, 3:5] = -0.08
    out = io.StringIO()
    np.savetxt(out, a, delimiter=",")
    return scene, "ROAD_DZ_CARPET 2D_LINEAR\n" + out.getvalue() + "ENDTABLE\n"


def test_scene_is_physical_table():
    scene, text = fixture()
    road = Road(scene, text)
    np.testing.assert_allclose(
        road.raw_height([9.0, 10.005, 10.5, 11.0], 0.6), [0, -0.04, -0.08, 0]
    )
    with pytest.raises(ValueError):
        Road(dict(scene, depth_m=0.04), text)
    with pytest.raises(ValueError):
        Road(scene, text + text)


def adapter():
    scene, text = fixture()
    exports = [k + "_" + w for k in ("X", "Y", "Z", "Roll", "Yaw") for w in WHEELS]
    road = TandemRoad(exports, scene, None, None, text)
    road.installed = True
    road.original = lambda y, x, i, z, dy, dx, mu: mu.__setitem__(0, 0.85)
    road.update(STEP, [10.5] * 4 + [0.6, -0.6] * 2 + [0.175] * 4 + [0] * 8)
    return road


def test_probe_order_and_friction(tmp_path):
    r = adapter()
    for i in range(4):
        for x, y in [(1, 1), (1, -1), (-1, 1), (-1, -1)]:
            z, dy, dx, my, mx = ([None] for _ in range(5))
            r.query(
                r.points[i, 1] + PROBE * y,
                10.5 + PROBE * x,
                2 * i + 1,
                z,
                dy,
                dx,
                my,
                mx,
            )
            assert not r.error, r.error
            assert z[0] == pytest.approx(0.0 if i % 2 else -0.08, abs=1e-6)
            assert my[0] == mx[0] == 0.85
    assert r.write(tmp_path)["interface_valid"]


def test_bad_probe_cannot_pass(tmp_path):
    r = adapter()
    for k in range(2):
        r.query(0.6 + PROBE, 10.5 + PROBE, 1, *([0.0] for _ in range(5)))
    assert r.error
    assert not r.write(tmp_path)["interface_valid"]
    with pytest.raises(RuntimeError):
        r.update(2 * STEP, [])


def test_lip_limits_and_mirror():
    scene, _ = fixture()
    p = tuning("left_track", 0.08)
    assert p == tuning("right_track", 0.08)

    def torque(y, speed, position):
        return forecast(
            p,
            dict(scene, center_y_m=y),
            np.full(4, position),
            np.array([0.6, -0.6, 0.6, -0.6]),
            np.full(4, 0.263),
            np.full(4, 8000),
            np.full(4, 8000),
            speed,
            0.5,
        )

    t = torque(0.6, 0.5, 10.82)
    assert 0 < t.sum() <= p.ceiling_nm + 1e-9 and t[1] == t[3] == 0
    np.testing.assert_allclose(t[::-1], torque(-0.6, 0.5, 10.82))
    assert not torque(0.6, 1.0, 10.82).any()
    assert not torque(0.6, 0.5, 11.1).any()
    assert (
        tuning("wide", 0.04).lead_s
        < tuning("wide", 0.05).lead_s
        < tuning("wide", 0.06).lead_s
    )
    assert recipe()["operating_mode"] == 3114


@pytest.mark.parametrize(
    "mode,flags,expected",
    [
        ("auto", [], "tandem"),
        ("shallow_press", ["--adaptive-speed"], "tandem"),
        ("shallow_press", ["--adaptive-speed", "--shallow-model", "native"], "none"),
    ],
)
def test_dry_route(mode, flags, expected):
    import json, subprocess, sys
    from pathlib import Path

    root = Path(__file__).resolve().parents[2]
    result = subprocess.run(
        [
            sys.executable,
            "scripts/run_strategy.py",
            "--strategy",
            mode,
            "--case",
            "right_track",
            "--depth-m",
            ".04",
            "--dry-run",
            *flags,
        ],
        cwd=root,
        check=True,
        capture_output=True,
    )
    meta = json.loads(result.stdout)
    assert meta["road_callback"] == expected
    if expected == "tandem":
        assert (
            meta["contact_recipe"]["contact_revision"] == recipe()["contact_revision"]
        )
        assert meta["engineering_profile"] == "e1"


def test_wide_lip_assist_continuous_and_local():
    assert tuning("wide", 0.04).gain == pytest.approx(0.9)
    assert tuning("wide", 0.03).gain == pytest.approx(1.1)
    assert tuning("wide", 0.05).gain == pytest.approx(1.095)
    assert tuning("wide", 0.06).gain == pytest.approx(1.09)
    for depth in (0.03, 0.04, 0.05):
        lo, hi = (tuning("wide", depth + dx).gain for dx in (-1e-9, 1e-9))
        assert abs(hi - lo) < 1e-6
        assert (
            tuning("left_track", depth).gain == tuning("right_track", depth).gain == 1.1
        )
