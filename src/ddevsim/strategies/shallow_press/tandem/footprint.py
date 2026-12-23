"""Finite-width extension for low-yaw, straight, separable road profiles only."""

import math
import numpy as np
from .projection import project
from .spatial import bands, tandem_3d
from functools import lru_cache
from dataclasses import replace


@lru_cache(32)
def uniform_area(p):
    if p.strips < 3:
        raise ValueError("lateral support requires at least 3 strips")
    if p.weights:
        return p
    return replace(p, weights=(0.5,) + (1.0,) * (p.strips - 2) + (0.5,))


def normal_in_disc(dx, dy, yaw, roll):
    """Norm of the unnormalised road normal projected into the wheel plane."""
    spin_component = (dx * math.sin(yaw) - dy * math.cos(yaw)) * math.cos(
        roll
    ) + math.sin(roll)
    norm2 = 1 + dx * dx + dy * dy - spin_component**2
    if not norm2 > 1e-6:
        raise ValueError("degenerate wheel-plane normal")
    return math.sqrt(norm2)


def section(g, X, Y, Z, p, cam, yaw, roll):
    """Uniform stiffness per width. Each road-aligned slice has its own contact.
    A transverse gradient is fitted to supported deflection, not raw pit depth.
    """
    if abs(yaw) > 0.12 or g.key == "ramp" or g.scene["depth_m"] <= 0:
        raise ValueError("unsupported partial footprint")
    ys, area = bands(p)
    # road-aligned quadrature, including heading of the transverse line;
    # ignore lateral drift over one longitudinal patch (reported separately).
    C, S = math.cos(yaw), math.sin(yaw)
    u = X - S * ys
    v = Y + C * ys
    frac = np.interp(v, g.y, [0.0, 0.0, 1.0, 1.0, 0.0, 0.0])
    data = cam["points"][:, 0].reshape(2, -1)
    w = data.mean(axis=0)
    gx = (data[0] - data[1]) / p.L
    values = []
    for x, y, k, h, dx in zip(u, v, frac, w, gx):
        values.append(
            project(
                g,
                x,
                y,
                Z,
                p,
                h,
                C * dx - S * cam["gy"],
                S * dx + C * cam["gy"],
                section_fraction=k,
            )
        )
    rows = np.asarray(values)
    d = rows[:, 3]
    defl = np.maximum(0.0, p.R - d)
    mean = float(area @ defl)
    if mean > 0.0:
        weights = area * defl / mean
        distance = p.R - mean
    else:
        weights = area
        distance = float(min(d))
    slope = float(weights @ rows[:, 1])
    side = float((ys * area) @ defl / (area @ (ys * ys)))
    lateral = (side + S * slope) / C
    # The native smooth road interface measures distance in the rotating disc.
    # Leave the centreline longitudinal path unchanged where side gradient is zero.
    norm = math.sqrt(1 + slope * slope + lateral * lateral)
    projected = normal_in_disc(slope, lateral, yaw, roll)
    transition = min(1.0, abs(lateral) / 0.01)
    z = Z - distance * (norm + transition * (projected - norm))
    residual = math.sqrt(area @ ((defl - mean - ys * side) ** 2))
    diagnostics = [
        mean,
        min(d),
        max(d),
        float(area @ (defl > 0)),
        residual,
        cam["fit"],
        S * p.R,
    ]
    # Mixed contact has no unique material point. Do not synthesize coordinates.
    return (
        (z, slope, lateral, distance, int(rows[:, 4].sum()), None, None),
        diagnostics,
        rows,
    )


def evaluate(g, X, Y, Z, p, yaw, roll=0.0):
    inside = min(Y - g.y[2], g.y[3] - Y)
    outside = max(g.y[1] - Y, Y - g.y[4])
    reach = p.width / 2 + abs(math.sin(yaw)) * (p.a + p.L / 2)
    if g.key == "ramp" or inside >= reach:
        cam = tandem_3d(g, (X, Y, yaw), p)
        plane = project(
            g, X, Y, Z, p, cam["w"], cam["dx"], cam["dy"], section_fraction=1.0
        )
        return cam, plane, None, None
    if outside >= reach:
        return None, (0.0, 0.0, 0.0, Z, 1, X, 0.0), None, None
    p = uniform_area(p)
    cam = tandem_3d(g, (X, Y, yaw), p)
    return (cam, *section(g, X, Y, Z, p, cam, yaw, roll))
