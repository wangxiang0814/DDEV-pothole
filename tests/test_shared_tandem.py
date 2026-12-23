"""Shared STI adapter and provenance gates, independent of solver licensing."""

import json
import pytest

from ddevsim.vehicle_profiles.tandem.identity import recipe, verify_contact
from ddevsim.vehicle_profiles.tandem.binding import prepare
from ddevsim.vehicle_profiles.mf52 import TIRE_SHA256


def episode():
    r = json.loads(json.dumps(recipe()))
    cb = dict(
        mode="tandem",
        interface_valid=True,
        installed=True,
        unsupported_queries=0,
        active_wheel_steps=12,
        steps=40,
        query_count=640,
        physical_road_unchanged=True,
    )
    result = dict(
        native=dict(final_time_s=0.02),
        engineering=dict(
            profile="e1",
            plant=dict(
                echo_verified=True, mode=3114, pressure_mpa=0, tire_sha256=TIRE_SHA256
            ),
        ),
        contact_callback=cb,
    )
    return r, cb, result


def test_contact_revision_and_echo_are_both_required():
    r, c, b = episode()
    verify_contact(r, c, b)
    with pytest.raises(ValueError):
        verify_contact(dict(r, geometry={}), c, b)
    with pytest.raises(ValueError):
        verify_contact(dict(r, contact_revision="native"), c, b)
    with pytest.raises(ValueError):
        verify_contact(r, None, b)
    c["query_count"] -= 1
    with pytest.raises(ValueError):
        verify_contact(r, c, b)
    r, c, b = episode()
    b["engineering"]["plant"]["echo_verified"] = False
    with pytest.raises(ValueError):
        verify_contact(r, c, b)


@pytest.mark.parametrize("has_angles", [False, True])
def test_append_pose_once_preserving_export_prefix(tmp_path, monkeypatch, has_angles):
    from ddevsim.vehicle_profiles.tandem import binding

    monkeypatch.setattr(binding, "parse_simfile", lambda p: dict(DLLFILE="stub"))
    corners = ("L1", "R1", "L2", "R2")
    all_names = tuple(
        k + "_" + w for k in ("X", "Y", "Z", "Yaw", "Roll") for w in corners
    )
    names = all_names if has_angles else all_names[:12]
    par = tmp_path / "run_all.par"
    sim = tmp_path / "simfile.sim"
    par.write_text(
        """EXTERNAL_TIRE_MODULE_DLL wrapper
ROAD_DZ_CARPET 2D_LINEAR
0,-10,-1,-.95,-.35,-.3,10
-20,0,0,0,0,0,0
10,0,0,0,0,0,0
10.05,0,0,-.4,-.4,0,0
10.95,0,0,-.4,-.4,0,0
11,0,0,0,0,0,0
65,0,0,0,0,0,0
ENDTABLE
"""
        + "".join(f"EXPORT {n}\n" for n in names)
        + "END\n",
        encoding="utf8",
    )
    sim.write_text(f"PORTS_EXP {len(names)}\n", encoding="utf8")
    scene = dict(
        start_station_m=10.0,
        length_m=1.0,
        width_m=0.7,
        center_y_m=-0.65,
        edge_transition_m=0.05,
        depth_m=0.4,
    )
    ports, road = prepare(tmp_path, names, scene)
    assert ports == all_names and ports[: len(names)] == names
    assert sim.read_text().strip() == "PORTS_EXP 20"
    assert par.read_text().count("EXPORT ") == 20
    assert road.road.raw_height(10.5, -0.65) == pytest.approx(-0.4)
    assert road.road.raw_height(10.5, 0.65) == 0
