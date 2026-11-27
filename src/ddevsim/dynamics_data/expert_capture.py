"""Optional bounded RAM capture for unchanged expert controller execution."""
import hashlib
import json
import os
from pathlib import Path

import numpy as np

from .collector import EpisodeBuffer
from .schema import channel_schema
from .streamer import send_episode


def prune_native_output(run_dir):
    """Remove only this completed capture run's native temporary files after ACK."""
    run = Path(run_dir).resolve()
    output = (run / "model" / "output").resolve()
    if os.path.commonpath((str(run), str(output))) != str(run) or output == run:
        raise ValueError("native output escaped capture run")
    removed = 0
    for item in output.iterdir():
        if not item.is_file() or item.is_symlink():
            raise ValueError("unexpected native output entry")
        item.unlink()
        removed += 1
    return removed


class ExpertCapture:
    def __init__(self, import_names, export_names, *, native_log_period_s,
                 max_duration_s, keep_assessment_log=False):
        self.import_names = tuple(import_names)
        self.export_names = tuple(export_names)
        self.schema = channel_schema(self.import_names, self.export_names)
        self.buffer = EpisodeBuffer(len(export_names), max_samples=20000)
        self.stride = round(.01 / native_log_period_s)
        if self.stride < 1 or abs(self.stride * native_log_period_s - .01) > 1e-8:
            raise ValueError("native log period must divide 10 ms")
        self.calls = 0
        self.log_count = 0
        self.log_matrix = (np.empty((int(max_duration_s / native_log_period_s) + 4,
                                     1 + len(import_names) + len(export_names)), dtype=np.float64)
                           if keep_assessment_log else None)

    def on_transition(self, t0, t1, before, action, after):
        self.calls += 1
        if (self.calls - 1) % self.stride == 0:
            self.buffer.append(t0, t1, before, action, after)

    def on_log(self, time_s, action, after):
        if self.log_matrix is None:
            return
        if self.log_count >= len(self.log_matrix):
            raise BufferError("expert assessment RAM log limit exceeded")
        row = self.log_matrix[self.log_count]
        row[0] = time_s
        row[1:1+len(action)] = action
        row[1+len(action):] = after
        self.log_count += 1

    def structured_log(self):
        if self.log_matrix is None or self.log_count == 0:
            raise ValueError("assessment log unavailable")
        names = ["time_s"] + ["imp_" + n for n in self.import_names] + ["exp_" + n for n in self.export_names]
        out = np.empty(self.log_count, dtype=[(name, np.float64) for name in names])
        for index, name in enumerate(names):
            out[name] = self.log_matrix[:self.log_count, index]
        return out

    def send(self, episode_id, *, scenario_id, scenario_parameters,
             vehicle_model, expert_strategy, native_result, strategy_result,
             random_seed=None, phase_events=None):
        model_path = Path(vehicle_model)
        meta = dict(episode_id=episode_id, scenario_id=scenario_id,
                    scenario_parameters=scenario_parameters,
                    vehicle_parameters={"model_sha256": hashlib.sha256(model_path.read_bytes()).hexdigest()},
                    random_seed=random_seed, expert_strategy=expert_strategy,
                    channels=self.schema, native_solver_result=native_result,
                    native_completed=native_result["status"] == "COMPLETED",
                    success=strategy_result.get("simulation_pass", strategy_result.get("status") == "PASS"),
                    failure_reason=None if strategy_result.get("simulation_pass", strategy_result.get("status") == "PASS") else strategy_result.get("status"),
                    expert_result=strategy_result, phase_events=phase_events or [],
                    phase_labels_available=bool(phase_events),
                    sample_period_s=.01)
        return send_episode(self.buffer.arrays(), meta)
