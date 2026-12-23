"""Wheel-lift-compatible 50 Hz schema compatibility on the shared centered vehicle base."""
import hashlib
import json
import math
import re
from dataclasses import replace

import numpy as np

from ddevsim.dynamics_data.lift_training import WindowRecorder, add_exports, pit_vertices, schema, training_arrays

from .config import ShallowPressConfig
from .fixed_speed import run_up_distance


VEHICLE_SHA256 = 'caa4083c83da56b801d60fe4d3fe51bd2e398832c5481489b8925def0732e379'
CHANNELS_SHA256 = 'c83374476e4ae59bc1638f9209715afce5b9c3daf522732876d4f2311a22d563'


def approach_speed_cap(config, distance, cap=25.):
    """Apply the frozen speed planner's run-up rule to the supplied distance."""
    candidate = ShallowPressConfig(**config)
    lo, hi = 600, math.floor(cap * 1000)
    while lo < hi:
        speed = (lo + hi + 1) // 2
        trial = replace(candidate, cruise_kph=speed / 1000., crossing_kph=speed / 1000.)
        if run_up_distance(trial) <= distance:
            lo = speed
        else:
            hi = speed - 1
    return lo / 1000.


def dynamics_digest(text):
    """Ignore scene procedures, display pose, start/stop and output probes."""
    text = re.sub(r'ENTER_PARSFILE Procedures\\[^\n]+\n.*?EXIT_PARSFILE Procedures\\[^\n]+',
                  '', text, flags=re.S)
    nonphysical = re.compile(r'(?:SSTART|TSTOP|EXPORT)\s|SET_(?:AZIMUTH|ELEVATION|DISTANCE|FIELD_OF_VIEW|LOOKPOINT_[XYZ])\s')
    lines = [line for line in map(str.strip, text.splitlines()) if line and not nonphysical.match(line)]
    return hashlib.sha256('\n'.join(lines).encode()).hexdigest()


def channels_digest(channels):
    return hashlib.sha256(json.dumps(channels, sort_keys=True, separators=(',', ':')).encode()).hexdigest()


class AlignedCapture:
    def __init__(self, model, manifest, case):
        text = (model / 'run_all.par').read_text(encoding='utf-8')
        if dynamics_digest(text) != VEHICLE_SHA256:
            raise ValueError('generated dynamics differ from the wheel-lift sampling vehicle')
        if re.findall(r'(?m)^SSTART[ \t]+([^\n]+)', text) != ['0', '0']:
            raise ValueError('aligned sampling requires the shared zero start station')
        names = add_exports(model, manifest['export_names'])
        self.channels = schema(names, manifest['import_names'])
        if channels_digest(self.channels) != CHANNELS_SHA256:
            raise ValueError('native channel layout differs from the server wheel-lift schema')
        manifest['export_names'] = list(names)
        wheels = [wheel for axle in case.wheel_sequence for wheel in axle]
        g = case.geometry
        self.scenario = dict(start_station_m=g.start_station_m, length_m=g.length_m, width_m=g.width_m,
                             depth_m=g.depth_m, friction=g.friction, vehicle_start_offset_m=.3,
                             approach_distance_m=g.approach_distance_m, center_y_m=g.center_y_m,
                             vehicle_start_station_m=0., pre_lift_stop_station_m=None,
                             side='both' if len(wheels) == 4 else case.case_id.split('_')[0],
                             wheel_sequence=wheels)
        self.recorder = WindowRecorder()
        self.label = ('approach', 'INIT', '')

    def update_label(self, strategy):
        state = strategy.wheel_state
        if not state:
            self.label = ('approach', str(strategy.phase), '')
            return
        pending = [i for i, wheel in enumerate(state['expected']) if wheel and not state['crossed'][i]]
        if not pending:
            self.label = ('rear', str(strategy.phase), '')
            return
        first = pending[0]
        axle = [i for i in pending if i // 2 == first // 2]
        phase = '+'.join(dict.fromkeys(state['phases'][i] for i in axle))
        stage = 'front' if first < 2 else 'rear'
        if stage == 'front' and phase == 'APPROACH':
            stage = 'approach'
        wheel = ('FL', 'FR', 'RL', 'RR')[first] if self.scenario['side'] != 'both' and stage != 'approach' else ''
        self.label = (stage, phase, wheel)

    def on_transition(self, t0, t1, before, action, after):
        width = len(self.channels['export_names'])
        self.recorder.append(t0, t1, before[:width], action, after[:width], self.label)

    def write(self, run, result):
        arrays = training_arrays(self.recorder, self.channels['export_names'], self.scenario)
        with (run / 'training.npz.part').open('wb') as stream:
            np.savez_compressed(stream, **arrays)
        (run / 'training.npz.part').replace(run / 'training.npz')
        metrics = result['criteria']
        mission = all(metrics.get(k) is True for k in ('crossing_observed', 'rear_and_stop', 'phase_completion'))
        quality = result['expert_training']['eligible']
        metadata = dict(channels=self.channels, scenario=self.scenario, side=self.scenario['side'],
                        pit_vertices_world_m=pit_vertices(self.scenario).tolist(),
                        scene_source='TruckSim configured road geometry and native ego pose',
                        sample_period_s=.02, native_step_s=.0005, samples=len(arrays['t0_s']),
                        excluded_tail_steps=self.recorder.tail_steps, phase_events=self.recorder.events,
                        expert_strategy='shallow_press', task_status=result['status'], mission_pass=mission,
                        full_quality_pass=quality, dynamics_candidate=True, imitation_trainable=mission and quality,
                        dynamics_default_trainable=mission and quality,
                        initial_state_native=arrays['state_before_native'][0].tolist())
        speed = result.get('speed_selection') or {}
        if speed.get('constant_speed'):
            # Condition for future policy datasets. The 50 Hz arrays retain their schema.
            if speed.get('passive_reference'):
                metadata.update(passive_reference=True, dynamics_candidate=False,
                                dynamics_default_trainable=False, imitation_trainable=False,
                                full_quality_pass=False)
            metadata['speed_command'] = dict(mode='hold', target_kph=speed['requested_kph'],
                revision=speed['controller_revision'], damper_fraction=speed['damper_fraction'])
        if 'aligned_training' in result:
            metadata['aligned_training'] = result['aligned_training']
        tmp = run / 'training.json.part'
        tmp.write_text(json.dumps(metadata, indent=2, allow_nan=False) + '\n', encoding='utf-8')
        tmp.replace(run / 'training.json')
        return {'samples': metadata['samples'], 'schema_version': 2}
