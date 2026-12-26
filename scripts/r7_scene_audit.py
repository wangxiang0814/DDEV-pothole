"""Verify actual road geometry rather than legacy descriptive strings in PAR files."""

import re
import json
from pathlib import Path
import numpy as np
from ddevsim.pothole_case import _procedure_block, corner_module_scenario
from ddevsim.scenarios.approach import place_pit_from_origin
from ddevsim.scenarios.pit import load_case
from ddevsim.vehicle_profiles.tuned_ii import DEFAULT_PROFILE

ROOT = Path(__file__).resolve().parents[1]


def expected_grid(row):
    length, width, depth, offset, x = row["geometry"]
    side = row["side"]
    y = (
        offset / 100
        if side == "both"
        else (1 if side == "left" else -1) * (0.63 + offset / 100)
    )
    lo, hi = y - width / 200, y + width / 200
    for name, cy in [("left", 0.63), ("right", -0.63)]:
        half = DEFAULT_PROFILE.tyre_half_width_m
        if side in (name, "both"):
            if not lo + 0.05 <= cy - half + 1e-9 or not hi - 0.05 >= cy + half - 1e-9:
                raise ValueError("target tire outside pit")
        elif lo <= cy + half and hi >= cy - half:
            raise ValueError("opposite tire overlaps pit")
    end = x + length / 100
    grid = np.zeros((7, 7))
    grid[0] = [0, -10, lo, lo + 0.05, hi - 0.05, hi, 10]
    grid[1:, 0] = [-20, x, x + 0.05, end - 0.05, end, 65]
    grid[3:5, 3:5] = -depth / 100
    return grid


def verify_grid(text, row):
    found = re.findall(
        r"(?m)^ROAD_DZ_CARPET(?:\(1\))?[ \t]+2D_LINEAR\s*\n((?:[ \t,0-9.+eE-]+\n)+)ENDTABLE",
        text,
    )
    if len(found) != 1:
        raise ValueError("missing or ambiguous road table")
    grid = np.array(
        [[float(v) for v in line.split(",")] for line in found[0].splitlines()]
    )
    if grid.shape != (7, 7) or not np.allclose(
        grid, expected_grid(row), rtol=0, atol=1e-7
    ):
        raise ValueError("road table does not match the scheduled pit")


def check_plan_scene(row, cmd, scene=None):
    """Rebuild the scene with the same physical arguments passed to each solver."""
    x = int(cmd[cmd.index("--approach-distance-m") + 1])
    if scene is None:
        case = cmd[cmd.index("--case") + 1]
        dims = {
            k: float(cmd[cmd.index("--" + k.replace("_", "-")) + 1])
            for k in ("length_m", "width_m", "depth_m", "center_y_m")
        }
        pit = load_case(
            ROOT / "scenarios" / "shallow_press" / (case + ".json"),
            **dims,
            approach_distance_m=x,
            fixed_origin=True,
        )
        if dict(pit.initial_state) != dict(speed_mps=0.0, vehicle_start_station_m=0.0):
            raise ValueError("not a stationary origin")
        geo = pit.geometry
    else:
        geo = place_pit_from_origin(corner_module_scenario(**scene.geometry()), x)
    if geo.friction != 0.7 or abs(geo.leading_edge_m - geo.approach_distance_m) > 1e-9:
        raise ValueError("road or station mismatch")
    verify_grid(_procedure_block(geo), row)


def check_native_scene(folder, row):
    meta = json.loads((folder / "training.json").read_text(encoding="utf8"))
    names = meta["channels"]["export_names"]
    with np.load(folder / "training.npz", allow_pickle=False) as arrays:
        first = arrays["state_before_native"][0]
        if (
            abs(float(arrays["t0_s"][0])) > 1e-7
            or not np.allclose(
                [
                    first[names.index(k)]
                    for k in ("Xo", "Yo", "Yaw", "Vx_SM", "Vy_SM", "Vz_SM")
                ],
                0.0,
                rtol=0,
                atol=1e-6,
            )
            or not np.allclose(
                [first[names.index("Y_" + k)] for k in ("L1", "R1", "L2", "R2")],
                [0.63, -0.63, 0.63, -0.63],
                rtol=0,
                atol=1e-4,
            )
        ):
            raise ValueError("bad initial reference pose, velocity or wheel tracks")
    model = folder / "model"
    (echo,) = (model / "output").glob("*_echo.par")
    for p in (model / "run_all.par", echo):
        text = p.read_text(encoding="latin1")
        verify_grid(text, row)
        starts = re.findall(r"(?m)^SSTART[ \t]+([-+0-9.Ee]+)", text)
        if not starts or any(float(s) != 0 for s in starts):
            raise ValueError("nonzero vehicle station")
        if p == echo:
            for k, want in (
                ("ROAD_DZ_GAIN", 1),
                ("ROAD_DZ_OFFSET", 0),
                ("SSTART_ROAD_DZ", 0),
                ("SSCALE_ROAD_DZ", 1),
                ("L_START_ROAD_DZ", 0),
                ("L_SCALE_ROAD_DZ", 1),
            ):
                item = re.search(r"(?m)^" + k + r"\(1\)\s+([-+0-9.Ee]+)", text)
                if not item or float(item[1]) != want:
                    raise ValueError("road transformed: " + k)
    vertices = []
    pit = set()
    selected = False
    with (model / "visual_assets/DDEV_pothole_scene.obj").open(encoding="utf8") as f:
        for line in f:
            if line.startswith("v "):
                vertices.append(list(map(float, line.split()[1:])))
            elif line.startswith("usemtl "):
                selected = line.strip() == "usemtl DDEV_Pit"
            elif selected and line.startswith("f "):
                pit.update(int(i.split("/")[0]) - 1 for i in line.split()[1:])
    mesh = np.array([vertices[i] for i in pit])
    grid = expected_grid(row)
    bounds = [*mesh.min(axis=0)[:2], *mesh.max(axis=0)[:2], np.ptp(mesh[:, 2])]
    if not np.allclose(
        bounds,
        [grid[2, 0], grid[0, 2], grid[5, 0], grid[0, 5], -grid[3, 3]],
        atol=1e-6,
        rtol=0,
    ):
        raise ValueError("visual and physical pit differ")
