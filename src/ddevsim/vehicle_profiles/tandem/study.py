"""Local one-factor diagnostics. These variants never qualify as the E1 release."""

from dataclasses import replace
from hashlib import sha256
from .cam import Params
from ..mf52 import TIRE_SHA256

VARIANTS = {
    "reference": {},
    "k180": {"VERTICAL_STIFFNESS": 180000},
    "k260": {"VERTICAL_STIFFNESS": 260000},
    "d500": {"VERTICAL_DAMPING": 500},
    "width100": {"width": 0.1},
    "width150": {"width": 0.15},
    "bands3": {"strips": 3},
    "bands7": {"strips": 7},
    "edge30": {"edge_transition_m": 0.03},
    "edge70": {"edge_transition_m": 0.07},
}


def geometry(name):
    return replace(
        Params(),
        **{k: v for k, v in VARIANTS[name].items() if k in ("width", "strips")},
    )


def tir_variant(text, name):
    # The validated Windows release is ASCII with CRLF line endings.
    def encoded(s):
        return s.replace("\r\n", "\n").replace("\n", "\r\n").encode("ascii")

    if sha256(encoded(text)).hexdigest() != TIRE_SHA256:
        raise ValueError("unexpected parent TIR")
    for k, old in (("VERTICAL_STIFFNESS", 220000), ("VERTICAL_DAMPING", 0)):
        if k in VARIANTS[name]:
            field = f"{k} = {old}\n"
            if text.count(field) != 1:
                raise ValueError("invalid parent tire coefficient")
            text = text.replace(field, f"{k} = {VARIANTS[name][k]}\n")
    return text, sha256(encoded(text)).hexdigest()


def diagnostic_report(engine, name, tire_path, expected_sha):
    """Summarize the live actuator instance without issuing production credentials."""
    from ..engineering import fingerprint
    from ..mf52 import _verify_tire_echo
    from math import sqrt

    spec = engine.spec
    if (
        fingerprint(engine.model, spec) != engine.key
        or sha256((engine.model / "tire_comparison.tir").read_bytes()).hexdigest()
        != expected_sha
    ):
        raise ValueError("diagnostic input changed")
    record = dict(
        mode=3114, tire_path=str(tire_path), tire_sha256=expected_sha, pressure_mpa=0.0
    )
    plant = _verify_tire_echo(engine.model, record, expected_sha)
    rms = [sqrt(x / engine.steps) for x in engine.sq]
    checks = dict(
        stroke=all(
            engine.low[i] >= lo and engine.high[i] <= lo + spec.stroke_m
            for i, lo in enumerate((-0.005, -0.005, -0.095, -0.095))
        ),
        velocity=engine.velocity <= spec.velocity_m_s,
        torque_rms=max(rms[:4]) <= spec.torque_cont,
        force_rms=max(rms[4:]) <= spec.force_cont,
        burst=engine.longest * 0.0005 <= spec.burst_s,
        slew=engine.conflicts == 0,
    )
    return dict(
        profile="sensitivity_only",
        variant=name,
        plant=plant,
        checks=checks,
        rms=rms,
        passed=all(checks.values()),
        parent_vehicle_key=engine.key,
    )
