"""Common MF52 actuator interface, physical wheel order FL FR RL RR."""
from dataclasses import dataclass, asdict
import hashlib
import json
import math
import re
from pathlib import Path

import numpy as np

from .mf52 import NativeActuation, TIRE_SHA256, verify_dynamic_plant


@dataclass(frozen=True)
class Spec:
    # SI except steering, which is native degrees. Equivalent bidirectional
    # elastic linkage, not a free compression coil. Wheel-side motors assumed
    # sprung; rated moments and power are referred to the wheel.
    spring: str = "bilateral"
    motor_tau: float = .005
    force_tau: float = .030
    motor_w: float = 6000.
    torque_cont: float = 300.
    force_cont: float = 12000.
    force_burst: float = 18000.
    burst_s: float = 20.
    corner_w: float = 5000.
    total_w: float = 12000.
    stroke_m: float = .25
    velocity_m_s: float = 2.5
    area_m2: float = .001210
    pressure_pa: float = 20e6
    efficiency: float = .9
    limits: tuple = NativeActuation.caps
    slew: tuple = NativeActuation.rates


PROFILES = {"e1": Spec(), "compression": Spec(spring="compression"),
            "slow": Spec(force_tau=.050, motor_tau=.020),
            "fast": Spec(force_tau=.015)}


def configure_springs(model, spec):
    if spec.spring == "bilateral":
        return
    path = model / 'run_all.par'
    # TruckSim inverts the tables. Zero plateaus are illegal; retain <0.11 N.
    def clip(m):
        points = [row.split(',') for row in m[2].strip().splitlines()]
        return m[1] + ''.join(x + ', ' + (y.strip() if float(y) >= 0 else str(float(y)*1.e-5)) + '\n'
                              for x, y in points)
    text, n = re.subn(r'(?m)^(FS_(?:COMP|EXT)_TABLE LINEAR\n)([^A-Z]+?)(?=^ENDTABLE)',
                      clip, path.read_text(encoding='utf8'))
    if n != 4:
        raise ValueError("expected both rear spring envelopes")
    path.write_text(text, encoding='utf8')


def fingerprint(model, spec):
    text = (model/'run_all.par').read_text(encoding='utf8')
    text = re.sub(r'ENTER_PARSFILE Procedures\\[^\n]*\n.*?EXIT_PARSFILE Procedures\\[^\n]*',
                  '', text, flags=re.S)
    lines = [line for line in text.splitlines()
             if line and not line.startswith(('!', '#', 'EXPORT ', 'SET_', 'LOG_ENTRY', 'TSTOP ', 'DELFT_TYRE_DATA '))]
    # Freeze the installed vehicle, including steering, suspension tables,
    # payloads and DLL locations. Road/procedure differences are checked
    # separately by the launcher and native brake/driver echo.
    digest = hashlib.sha256('\n'.join(lines).encode()).hexdigest()
    if spec.spring == 'bilateral' and digest != '1126a86934f1ef602558f80cb6e333e9fcfa0544ba4c0b40be0e22eb10a13fdb':
        raise ValueError('different vehicle or DLL paths; review the shared MF52 baseline')
    return hashlib.sha256(json.dumps([lines, TIRE_SHA256, asdict(spec)], sort_keys=True).encode()).hexdigest()


class Engineering:
    """One instance per run. Log interval-start request plus applied work at 50 Hz."""
    def __init__(self, controller, names, model, profile):
        self.spec = spec = PROFILES[profile]
        self.controller = controller
        self.profile = profile
        self.model = model
        configure_springs(model, spec)
        self.key = fingerprint(model, spec)
        self.indices = [[names.index(prefix+w) for w in ('L1','R1','L2','R2')]
                        for prefix in ('AVy_', 'Jnc_', 'JncR_', 'CmpS_')]
        self.alpha = tuple(-math.expm1(-.0005/tau) for tau in
                           (spec.motor_tau,)*4 + (spec.force_tau,)*4) + (1.,)
        self.prev = (0.,)*9
        self.time = None
        self.steps = 0
        self.rows = []
        self.rebound_load_n = self.compression_load_n = 0.
        self.rear = [names.index('Fs_'+w) for w in ('L2','R2')]
        self.energy = [0.]*8
        self.sq = [0.]*8
        self.peak = [0.]*8
        self.low = [math.inf]*4
        self.high = [-math.inf]*4
        self.velocity = self.total = self.flow = 0.
        self.burst = [0]*4
        self.derated = [False]*4
        self.sensor_indices = tuple(i for group in self.indices for i in group) + tuple(self.rear)
        self.longest = self.limited = self.conflicts = 0

    def __call__(self, t, state):
        if not math.isfinite(t) or not all(math.isfinite(state[i]) for i in self.sensor_indices):
            raise ValueError('nonfinite actuator measurement')
        req = tuple(map(float, self.controller(t, state)))
        if (len(req) != 9 or not all(map(math.isfinite, req)) or
                self.time is not None and abs(t-self.time-.0005) > 1e-8):
            raise ValueError("engineering profile requires nine finite inputs at 2 kHz")
        self.time = t
        spec = self.spec
        ix, jx, rx, sx = self.indices
        # Bilateral passive reaction split into opposing, unilateral branches.
        for channel in self.rear:
            self.rebound_load_n = max(self.rebound_load_n, -state[channel])
            self.compression_load_n = max(self.compression_load_n, state[channel])
        speeds = [state[i]*math.pi/30 for i in ix]
        flow = 0.
        for i in range(4):
            # d(CmpS)/d(Jnc) from CMP_SPR_SEAT_TABLE, linear end segments.
            j = state[jx[i]]
            ratio = (0.65144, .716584, .781746) if i < 2 else (.797, .8767, .9564)
            v = -state[rx[i]]*.001*ratio[0 if j < 10 else 1 if j < 20 else 2]
            speeds.append(v)
            flow += abs(v)*spec.area_m2
            self.velocity = max(self.velocity, abs(v))
            pos = state[sx[i]]*.001
            self.low[i] = min(self.low[i], pos)
            self.high[i] = max(self.high[i], pos)
        self.flow = max(self.flow, flow)
        out = []
        limited = False
        for i in range(9):
            old = self.prev[i]
            cap = spec.limits[i]
            if i < 8:
                power = spec.motor_w if i < 4 else spec.corner_w
                cap = min(cap, power/max(abs(speeds[i]), 1e-9))
                if i >= 4:
                    cap = min(cap, spec.force_burst, spec.area_m2*spec.pressure_pa*spec.efficiency)
                    # Reserve ramp-down time before the continuous-duty
                    # deadline. Latch until demand actually leaves overload.
                    n = i-4
                    if abs(req[i]) <= spec.force_cont and abs(old) <= spec.force_cont:
                        self.derated[n] = False
                    remaining = spec.burst_s - self.burst[n]*.0005
                    if remaining <= .0005 + 1e-9:
                        self.derated[n] = True
                    reserve = 0. if self.derated[n] else max(0., remaining-.0005)
                    cap = min(cap, spec.force_cont + spec.slew[i]*reserve)
            target = min(cap, max(-cap, req[i]))
            limited |= bool(target != req[i])
            delta = spec.slew[i]*.0005
            value = old + min(delta, max(-delta, (target-old)*self.alpha[i]))
            out.append(max(-cap, min(cap, value)))
        total = sum(abs(out[i]*speeds[i]) for i in range(4,8))
        if total > spec.total_w:
            limited = True
            for i in range(4,8):
                out[i] *= spec.total_w/total
        self.limited += limited
        self.total = max(self.total, min(total, spec.total_w))
        for i in range(8):
            if abs(out[i]-self.prev[i]) > spec.slew[i]*.0005+1e-6:
                self.conflicts += 1
            if i >= 4:
                n = i-4
                self.burst[n] = self.burst[n]+1 if abs(out[i]) > spec.force_cont else 0
                self.longest = max(self.longest, self.burst[n])
            self.sq[i] += out[i]**2
            self.energy[i] += out[i]*speeds[i]*.0005
            self.peak[i] = max(self.peak[i], abs(out[i]*speeds[i]))
        self.prev = tuple(out)
        if self.steps % 40 == 0:
            self.rows.append([t-.0005, *req, *out, *self.energy,
                              *(out[i]*speeds[i] for i in range(8)), limited, self.conflicts])
        self.steps += 1
        return self.prev

    def finish(self):
        model = self.model
        tire = re.findall(r'(?m)^DELFT_TYRE_DATA (.+)$', (model/'run_all.par').read_text(encoding='utf8'))
        if len(tire)!=4 or len(set(tire))!=1:
            raise ValueError('inconsistent tire configuration')
        plant = verify_dynamic_plant(model, dict(tire_path=tire[0], tire_sha256=TIRE_SHA256,
                                                 mode=3114, pressure_mpa=0.))
        rows = np.asarray(self.rows)
        np.savez_compressed(model.parent/'actuator.npz', t0_s=rows[:,0], request_native=rows[:,1:10],
                            applied_native=rows[:,10:19], net_work_j_end_first_step=rows[:,19:27], power_w=rows[:,27:35],
                            limited=rows[:,35].astype(bool), cumulative_rate_conflicts=rows[:,36])
        rms = [math.sqrt(s/self.steps) for s in self.sq]
        spec = self.spec
        strokes = [h-l for h,l in zip(self.high, self.low)]
        # Fixed mounting windows, in the spring coordinate, common to all episodes.
        lower = (-.005, -.005, -.095, -.095)
        fits = all(self.low[i]>=lo and self.high[i]<=lo+spec.stroke_m for i,lo in enumerate(lower))
        checks = dict(stroke=fits, velocity=self.velocity<=spec.velocity_m_s,
                      force_rms=max(rms[4:])<=spec.force_cont, torque_rms=max(rms[:4])<=spec.torque_cont,
                      burst=self.longest*.0005<=spec.burst_s, slew=self.conflicts==0)
        if self.key != fingerprint(model, spec):
            raise ValueError('vehicle changed during run')
        return dict(implementation_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                    profile=self.profile, specification=asdict(spec), vehicle_key=self.key,
                    passive_rebound_n=self.rebound_load_n, passive_compression_n=self.compression_load_n,
                    seat_min_m=self.low, seat_max_m=self.high,
                    plant=plant, rms=rms, burst_s=self.longest*.0005, peak_abs_power_w=self.peak,
                    peak_total_suspension_w=self.total, peak_flow_lpm=self.flow*60000,
                    stroke_m=strokes, max_speed_m_s=self.velocity, limit_steps=self.limited,
                    rate_conflicts=self.conflicts, net_work_j=self.energy, checks=checks,
                    passed=all(checks.values()) and spec.spring=='bilateral')
