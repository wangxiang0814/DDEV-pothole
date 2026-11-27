"""Bounded in-memory transition collector attached to run_stepwise."""
import numpy as np

from .schema import action_to_si


class EpisodeBuffer:
    def __init__(self, n_exports, max_samples=20000):
        self.n_exports = n_exports
        self.max_samples = max_samples
        self.rows = []

    def append(self, t0, t1, before, action, after):
        if len(self.rows) >= self.max_samples:
            raise BufferError("episode RAM sample limit exceeded; collection stopped")
        if len(before) != self.n_exports or len(after) != self.n_exports:
            raise ValueError("export width changed")
        if not t1 > t0 or (self.rows and t0 < self.rows[-1][1]):
            raise ValueError("nonmonotonic transition time")
        row = (float(t0), float(t1), np.asarray(before, dtype=np.float64),
               action_to_si(action), np.asarray(after, dtype=np.float64))
        if not all(np.isfinite(v).all() for v in row[2:]):
            raise ValueError("nonfinite transition")
        self.rows.append(row)

    def arrays(self):
        if not self.rows:
            raise ValueError("empty episode")
        return {
            "t0_s": np.asarray([r[0] for r in self.rows]),
            "t1_s": np.asarray([r[1] for r in self.rows]),
            "state_before_native": np.stack([r[2] for r in self.rows]),
            "actions_commanded_si": np.stack([r[3] for r in self.rows]),
            "state_after_native": np.stack([r[4] for r in self.rows]),
        }
