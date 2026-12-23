"""VS/STI 2019.0 four-probe adapter. The tire solver owns all contact forces."""

import csv
import hashlib
import json
import math
from pathlib import Path
import numpy as np
from .sti import STIRoad, WHEELS
from .cam import Params
from .footprint import evaluate
from .road import Road

PROBE = 0.06575  # observed half-spacing [m] for this specific 3114 tire
STEP = 0.0005


class TandemRoad(STIRoad):
    def __init__(self, exports, scene, solver, wrapper, par_text, params=Params()):
        super().__init__(exports, scene, solver, wrapper, "passthrough")
        self.mode = "tandem"
        self.road = Road(scene, par_text)
        self.params = params
        self.steps = 0
        self.previous = None
        self.expected = round(scene["stop_s"] / STEP) if scene.get("stop_s") else None
        self.channels = [
            [self.index[k + "_" + w] for w in WHEELS] for k in ("Z", "Yaw", "Roll")
        ]
        self.peak_fit = 0.0
        self.partial = 0
        self.evaluations = 0

    def update(self, t, exports):
        # Advance once per command. Repeated tire queries share the same plane.
        if (
            self.error
            or self.query_count != 16 * self.steps
            or abs(t - STEP * (1 + self.steps)) > 1e-7
        ):
            raise RuntimeError(self.error or "invalid STI probe count or timestamp")
        super().update(t, exports)
        z, yaw, roll = ([exports[j] for j in channel] for channel in self.channels)
        if not all(map(math.isfinite, z + yaw + roll)):
            raise ValueError("nonfinite hub pose")
        self.height = (
            z
            if self.previous is None
            else [2 * a - b for a, b in zip(z, self.previous)]
        )
        self.previous = z
        self.yaw = yaw
        self.roll = roll
        self.centres = [None] * 4
        self.planes = [None] * 4
        self.counts = [0] * 4
        self.steps += 1

    def plane(self, i, x, y):
        g, p = self.road, self.params
        reach = p.a + p.L / 2 + p.width / 2
        if not (
            g.x[1] - reach < x < g.x[4] + reach and g.y[1] - reach < y < g.y[4] + reach
        ):
            return (0.0, 0.0, 0.0)
        cam, plane, diagnostics, _ = evaluate(
            g,
            x,
            y,
            self.height[i],
            p,
            math.radians(self.yaw[i]),
            math.radians(self.roll[i]),
        )
        if not all(map(math.isfinite, plane[:3])):
            raise ValueError("invalid contact plane")
        if cam is not None:
            self.evaluations += 1
            self.peak_fit = max(self.peak_fit, float(cam["fit"]))
            if diagnostics is not None:
                self.partial += 1
            if self.steps % 40 == 1:
                self.rows.append(
                    (
                        self.steps * STEP,
                        WHEELS[i],
                        x,
                        y,
                        *plane[:3],
                        cam["fit"],
                        diagnostics is not None,
                    )
                )
        return plane[:3]

    def query(self, y, x, instance, z, dy, dx, muy, mux):
        try:
            self.original(y, x, instance, z, dy, dx, mux)
            muy[0] = mux[0]
            if self.error:
                return
            if instance not in (1, 3, 5, 7) or not math.isfinite(mux[0]):
                raise ValueError("unrecognised tire instance or friction")
            i = (instance - 1) // 2
            k = self.counts[i]
            if k == 0:
                self.wheel_by_instance[instance] = i
                if abs(x - self.points[i, 0]) + abs(y - self.points[i, 1]) > 0.3:
                    raise ValueError("probe outside wheel")
                self.centres[i] = (x - PROBE, y - PROBE)
                self.planes[i] = self.plane(i, *self.centres[i])
            X, Y = self.centres[i]
            if (
                k >= 4
                or abs(x - X - PROBE * (1 - 2 * (k // 2)))
                + abs(y - Y - PROBE * (1 - 2 * (k % 2)))
                > 1.0e-9
            ):
                raise ValueError("unexpected STI probe sequence")
            h, u, v = self.planes[i]
            z[0] = h + u * (x - X) + v * (y - Y)
            dx[0] = u
            dy[0] = v
            self.counts[i] += 1
            self.query_count += 1
        except Exception as exc:
            # ctypes cannot raise into C. Fail the next update or final check.
            self.unsupported_queries += 1
            self.error = repr(exc)

    def write(self, run, *, final_time_s=None):
        expected = self.expected if final_time_s is None else round(final_time_s / STEP)
        run = Path(run)
        path = run / "contact_callback.csv"
        with path.open("x", encoding="utf8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(
                (
                    "end_s",
                    "wheel",
                    "x_m",
                    "y_m",
                    "plane_z_m",
                    "slope_x",
                    "slope_y",
                    "fit_rms_m",
                    "partial",
                )
            )
            writer.writerows(self.rows)
        ok = (
            self.installed
            and self.steps == expected
            and self.query_count == 16 * self.steps
            and self.evaluations > 0
            and not self.error
            and not self.unsupported_queries
        )
        result = dict(
            mode=self.mode,
            interface_valid=bool(ok),
            installed=self.installed,
            query_count=self.query_count,
            error=self.error,
            steps=self.steps,
            unsupported_queries=self.unsupported_queries,
            wheel_by_instance=self.wheel_by_instance,
            active_wheel_steps=self.evaluations,
            partial_wheel_steps=self.partial,
            peak_fit_rms_m=self.peak_fit,
            csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            physical_road_unchanged=True,
        )
        (run / "contact_callback.json").write_text(
            json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf8"
        )
        return result
