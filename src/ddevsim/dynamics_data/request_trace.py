"""Passive tap at the physical E1 input. Leave the pinned E1 source untouched."""

from array import array
from pathlib import Path
import numpy as np

from ddevsim.vehicle_profiles.engineering import Engineering


class RecordingEngineering(Engineering):
    def __init__(self, controller, names, model, profile):
        self.requests = array("d")

        def observe(t, state):
            values = tuple(map(float, controller(t, state)))
            self.requests.extend(values)
            return values

        super().__init__(observe, names, model, profile)

    def finish(self):
        report = super().finish()
        path = Path(self.model).parent / "actuator.npz"
        requests = np.frombuffer(self.requests, dtype=np.float64).reshape(self.steps, 9)
        complete = 40 * (self.steps // 40)
        with np.load(path, allow_pickle=False) as src:
            arrays = dict(src)
        if not np.array_equal(requests[::40], arrays["request_native"]):
            raise ValueError("request tap disagrees with E1")
        # Only complete 20 ms windows have training targets. Preserve the extra
        # native steps separately, including the possible last legacy row.
        tmp = path.with_suffix(".tmp.npz")
        np.savez_compressed(
            tmp,
            **arrays,
            request_substeps_native=requests[:complete].reshape(-1, 40, 9),
            request_tail_native=requests[complete:],
        )
        tmp.replace(path)
        return report


def validate_requests(trace, n, tail):
    requests = trace["request_substeps_native"]
    partial = trace["request_tail_native"]
    if (
        not 0 <= tail < 40
        or requests.shape != (n, 40, 9)
        or partial.shape != (tail, 9)
        or not np.isfinite(requests).all()
        or not np.isfinite(partial).all()
        or not np.array_equal(
            trace["request_native"], np.vstack((requests[:, 0], partial[:1]))
        )
    ):
        raise ValueError("inconsistent pre-E1 requests or tail")
