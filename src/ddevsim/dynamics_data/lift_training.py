"""Causal 50 Hz wheel-lift training records built from native solver steps."""
from pathlib import Path
import re

import numpy as np

from ddevsim.units import WHEEL_CHANNEL_SUFFIX, si_factor, si_name, unit_of

NATIVE_DT = .0005
STEPS = 40
PERIOD = NATIVE_DT * STEPS
EXTRA_UNITS = {
    "Vx_SM": ("km/h", "m/s", 1 / 3.6),
    "Vy_SM": ("km/h", "m/s", 1 / 3.6),
    "Vz_SM": ("km/h", "m/s", 1 / 3.6),
    "Zcg_SM": ("m", "m", 1.),
    "Steer_L1": ("deg", "rad", np.pi / 180),
    "Steer_R1": ("deg", "rad", np.pi / 180),
    "Steer_SW": ("deg", "rad", np.pi / 180),
}
ACTION_NAMES = tuple(prefix + corner for prefix in ("T_", "F_")
                     for corner in WHEEL_CHANNEL_SUFFIX) + ("steering_wheel",)
ACTION_UNITS = ("N*m",) * 4 + ("N",) * 4 + ("rad",)
PIT_FIELDS = ("length_m", "width_m", "depth_m", "dx_ego_m", "dy_ego_m",
              "heading_ego_rad", "distance_m", "bearing_ego_rad")


def _corners(prefix):
    return tuple(prefix + suffix for suffix in WHEEL_CHANNEL_SUFFIX.values())


BODY = ("Vx_SM", "Vy_SM", "Vz_SM", "AVx", "AVy", "AVz")
STATE = BODY + ("Roll_E", "Pitch", "Zcg_SM") + _corners("AVy_") + _corners("Jnc_") + _corners("JncR_") + ("Steer_L1", "Steer_R1")
TARGET = BODY + _corners("AVy_") + _corners("Fz_") + _corners("Jnc_")


def add_exports(model: Path, base_names):
    """Append output-only probes to this run's generated model."""
    par, sim = model / "run_all.par", model / "simfile.sim"
    source, interface = par.read_text(encoding="utf-8"), sim.read_text(encoding="utf-8")
    declared = re.search(r"(?m)^PORTS_EXP[ \t]+(\d+)[ \t]*$", interface)
    names = tuple(re.findall(r"(?m)^EXPORT[ \t]+(\S+)[ \t]*$", source))
    end = re.search(r"(?m)^END[ \t]*\n?\Z", source)
    if declared is None or end is None or int(declared[1]) != len(names) or names != tuple(base_names):
        raise ValueError("unexpected generated TruckSim export contract")
    new_names = names + tuple(EXTRA_UNITS)
    par.write_text(source[:end.start()] + "".join("EXPORT " + name + "\n" for name in EXTRA_UNITS)
                   + source[end.start():], encoding="utf-8")
    sim.write_text(interface[:declared.start(1)] + str(len(new_names)) +
                   interface[declared.end(1):], encoding="utf-8")
    return new_names


def phase_label(side, stage, mode):
    wheels = {"left": {"front": "FL", "rear": "RL"},
              "right": {"front": "FR", "rear": "RR"}}
    if stage == "rear" and mode.startswith("RR_"):
        mode = mode[3:]
    return stage, mode, wheels[side].get(stage, "")


def relative_pit(scene, pose):
    """Transform world pit centre into the yaw-aligned X-forward, Y-left frame."""
    length, width, depth = (float(scene[key]) for key in ("length_m", "width_m", "depth_m"))
    x, y, yaw = pose.T
    yaw = np.deg2rad(yaw)
    dx_world = float(scene["start_station_m"]) + length / 2 - x
    dy_world = float(scene["center_y_m"]) - y
    dx = np.cos(yaw) * dx_world + np.sin(yaw) * dy_world
    dy = -np.sin(yaw) * dx_world + np.cos(yaw) * dy_world
    return np.column_stack((np.broadcast_to((length, width, depth), (len(pose), 3)),
                            dx, dy, (-yaw + np.pi) % (2 * np.pi) - np.pi,
                            np.hypot(dx, dy), np.arctan2(dy, dx)))


def pit_vertices(scene):
    x0 = float(scene["start_station_m"])
    x1 = x0 + float(scene["length_m"])
    y = float(scene["center_y_m"])
    half = float(scene["width_m"]) / 2
    return np.array(((x0, y - half), (x0, y + half),
                     (x1, y + half), (x1, y - half)))


def channel_contract(name):
    if name in EXTRA_UNITS:
        return EXTRA_UNITS[name]
    try:
        return unit_of(name), si_name(name), si_factor(name)
    except (ValueError, KeyError):
        return "UNVERIFIED", None, None


class WindowRecorder:
    def __init__(self):
        self.windows = []
        self.events = []
        self.pending = []
        self.last_t = None
        self.last_label = None
        self.partial_tail_s = 0.

    @property
    def tail_steps(self):
        return len(self.pending) + int(self.partial_tail_s > 0)

    def append(self, t0, t1, before, action, after, label):
        if self.last_t is not None and abs(t0 - self.last_t) > 1e-8:
            raise ValueError("non-contiguous native steps")
        self.last_t = t1
        if abs(t1 - t0 - NATIVE_DT) > 1e-8:
            if 0 < t1 - t0 < NATIVE_DT and self.partial_tail_s == 0:
                self.partial_tail_s = t1 - t0
                return
            raise ValueError("unexpected TruckSim solver step")
        if self.partial_tail_s:
            raise ValueError("a partial step appeared before episode end")
        if label != self.last_label:
            self.events.append(dict(time_s=t0, command_timestamp_s=t1,
                                    stage=label[0], phase=label[1], target_wheel=label[2]))
            self.last_label = label
        if not self.pending:
            self.first = (t0, before, label)
        self.pending.append(action)
        if len(self.pending) == STEPS:
            self.windows.append((self.first[0], t1, self.first[1], after,
                                 self.pending, self.first[2]))
            self.pending = []

    def arrays(self):
        if not self.windows:
            raise ValueError("no complete 50 Hz transitions")
        t0, t1, before, after, native_actions, labels = zip(*self.windows)
        actions = np.asarray(native_actions, dtype=np.float64)
        actions[:, :, 8] *= np.pi / 180
        result = dict(t0_s=np.asarray(t0), t1_s=np.asarray(t1),
                      state_before_native=np.asarray(before), state_after_native=np.asarray(after),
                      actions_native_si=actions, actions_commanded_si=actions[:, 0, :].copy(),
                      actions_mean_si=actions.mean(axis=1))
        for name, entries in zip(("stage", "phase", "target_wheel"), zip(*labels)):
            result[name] = np.asarray(entries, dtype="S32")
        if not all(np.isfinite(result[k]).all() for k in (
                "t0_s", "t1_s", "state_before_native", "state_after_native", "actions_native_si")):
            raise ValueError("nonfinite native training sample")
        if not np.array_equal(result["state_after_native"][:-1], result["state_before_native"][1:]):
            raise ValueError("state discontinuity between consecutive 50 Hz windows")
        return result


def training_arrays(recorder, exports, scene):
    arrays = recorder.arrays()
    indices = {name: index for index, name in enumerate(exports)}

    def convert(values, names):
        factors = [channel_contract(name)[2] for name in names]
        if any(factor is None for factor in factors):
            raise ValueError("training projection contains an unverified native unit")
        return values[:, [indices[name] for name in names]] * factors

    before, after = arrays["state_before_native"], arrays["state_after_native"]
    pose = before[:, [indices[key] for key in ("Xo", "Yo", "Yaw")]]
    yaw = np.deg2rad(pose[:, 2:3])
    delta = pit_vertices(scene)[None, :, :] - pose[:, None, :2]
    vertices = np.stack((np.cos(yaw) * delta[:, :, 0] + np.sin(yaw) * delta[:, :, 1],
                         -np.sin(yaw) * delta[:, :, 0] + np.cos(yaw) * delta[:, :, 1]), axis=-1)
    arrays.update(
        pit_vertices_ego_m=vertices,
        pit_edge_center_x_ego_m=np.column_stack((vertices[:, :2, 0].mean(axis=1),
                                                vertices[:, 2:, 0].mean(axis=1))),
        state_si=convert(before, STATE),
        target_next_si=convert(after, TARGET),
        pit_ego=relative_pit(scene, pose),
    )
    return arrays


def schema(exports, imports):
    return dict(schema_version=2, export_names=list(exports), import_names=list(imports),
                export_units_native=[channel_contract(name)[0] for name in exports],
                export_units_si=[channel_contract(name)[1] for name in exports],
                export_si_scale=[channel_contract(name)[2] for name in exports],
                state_names=list(STATE), state_units=[channel_contract(name)[1] for name in STATE],
                target_names=list(TARGET), target_units=[channel_contract(name)[1] for name in TARGET],
                action_names=list(ACTION_NAMES), action_units=list(ACTION_UNITS), pit_names=list(PIT_FIELDS),
                pit_units=["m", "m", "m", "m", "m", "rad", "m", "rad"],
                pit_vertex_order=["near_right", "near_left", "far_left", "far_right"],
                pit_edge_order=["near", "far"],
                axes={"ego": "X forward, Y left, yaw positive toward left; origin Xo/Yo",
                      "body_velocity": "Vx_SM/Vy_SM sprung CG body X/Y; Vz_SM sprung CG native nz vertical",
                      "wheel_order": list(WHEEL_CHANNEL_SUFFIX)})
