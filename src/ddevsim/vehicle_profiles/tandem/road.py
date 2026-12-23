"""Bind the straight-road envelope to the actual generated TruckSim table."""

import re
import numpy as np


class Road:
    key = "pit"

    def __init__(self, scene, par_text):
        self.scene = dict(scene)
        grids = re.findall(
            r"(?ms)^ROAD_DZ_CARPET 2D_LINEAR\s*\n(.*?)^ENDTABLE", par_text
        )
        if len(grids) != 1:
            raise ValueError("expected one longitudinal-transverse road map")
        values = np.loadtxt(grids[0].splitlines(), delimiter=",")
        if values.shape != (7, 7) or not np.isfinite(values).all():
            raise ValueError("expected the finite 6x6 pit map")
        self.x, self.y, self.z = values[1:, 0], values[0, 1:], values[1:, 1:]
        x = scene["start_station_m"]
        end = x + scene["length_m"]
        left = scene["center_y_m"] - scene["width_m"] / 2
        right = left + scene["width_m"]
        e = scene["edge_transition_m"]
        expected = np.zeros((6, 6))
        expected[2:4, 2:4] = -scene["depth_m"]
        if (
            not np.all(np.diff(self.x) > 0)
            or not np.all(np.diff(self.y) > 0)
            or not np.allclose(
                self.x[1:-1], [x, x + e, end - e, end], atol=1e-7, rtol=0
            )
            or not np.allclose(
                self.y[1:-1], [left, left + e, right - e, right], atol=1e-7, rtol=0
            )
            or not np.allclose(self.z, expected, atol=1e-7, rtol=0)
        ):
            raise ValueError("scene and physical pit grid differ")

    def raw_height(self, X, Y):
        x, y = np.broadcast_arrays(np.asarray(X, float), np.asarray(Y, float))
        if not (
            np.isfinite(x).all()
            and np.isfinite(y).all()
            and x.min() >= self.x[0]
            and x.max() <= self.x[-1]
            and y.min() >= self.y[0]
            and y.max() <= self.y[-1]
        ):
            raise ValueError("outside mapped road")
        return (
            self.z[2, 2]
            * np.interp(x, self.x, [0, 0, 1, 1, 0, 0])
            * np.interp(y, self.y, [0, 0, 1, 1, 0, 0])
        )
