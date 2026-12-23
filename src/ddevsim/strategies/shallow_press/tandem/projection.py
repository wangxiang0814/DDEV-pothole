"""Constrain a tandem plane to geometrically reachable contact patches.
Full-width longitudinal profiles only. No access to the MF solver internal states.
"""

import math


def project(g, X, Y, Z, p, w, dx, dy, blend=True, section_fraction=None):
    if not all(map(math.isfinite, (X, Y, Z, w, dx, dy))):
        raise ValueError("pose")
    R = p.R
    margin = (
        min(Y - g.y[0], g.y[-1] - Y) if g.key == "ramp" else min(Y - g.y[2], g.y[3] - Y)
    )
    if section_fraction is None and (
        margin < p.width / 2
        or (margin < R and math.hypot(margin, max(0.0, Z - g.z.max())) < R)
    ):
        raise ValueError("transverse plateau not wide enough for sphere check")
    if not (g.x[0] + R < X < g.x[-1] - R):
        raise ValueError("outside road")
    # Orthogonal closest points of the true finite segments. Keep corners once.
    c = []
    h = g.z[:, 2]
    if section_fraction is not None:
        if not 0 <= section_fraction <= 1:
            raise ValueError("bad lateral profile")
        if section_fraction == 0 or (
            g.key != "ramp" and g.scene["depth_m"] > 0 and (X <= g.x[1] or X >= g.x[4])
        ):
            # The upper flat directly below the hub dominates the recessed face.
            # A duplicate boundary on the neighboring segment is not a second patch.
            return (0.0, 0.0, 0.0, Z, 1, X, 0.0)
        if section_fraction != 1:
            h = h * section_fraction
    for j in range(5):
        a, b = g.x[j : j + 2]
        if a > X + R or b < X - R:
            continue
        m = (h[j + 1] - h[j]) / (b - a)
        u = min(b, max(a, (X + m * (Z - h[j] + m * a)) / (1 + m * m)))
        z = h[j] + m * (u - a)
        if c and abs(u - c[-1][0]) < 1.0e-10:
            continue
        c.append((u, z, math.hypot(u - X, Z - z)))
    q, z0, d = min(c, key=lambda r: r[2])
    if d < 0.01:
        raise ValueError("invalid center")
    # A single tilted tangent plane represents only the resultant direction.
    # The original cam plane selects the more compatible contacts in a multi-patch case.
    active = [r for r in c if r[2] < R and Z > r[1]]
    if not active or not blend:
        active = [(q, z0, d)]
    nx = nz = weights = 0.0
    for u, z, l in active:
        if Z <= z:
            raise ValueError("hub below surface")
        x1 = (u - X) / l
        z1 = (Z - z) / l
        alignment = max(0.0, (dx * x1 + z1) / math.sqrt(1 + dx * dx + dy * dy))
        # Soft footprint bandwidth from the fixed half spacing, not an applied force.
        deviation = ((z - w - dx * (u - X)) / p.b) ** 2 + (
            (u - X - R * dx / math.sqrt(1 + dx * dx + dy * dy)) / (p.L / 2)
        ) ** 2
        weight = (max(1.0e-12, R - l) ** 1.5) * (1 + alignment) / (1 + deviation)
        nx += weight * x1
        nz += weight * z1
        weights += weight
    slope = nx / nz
    # Approximate true gap with the single nearest surface distance. No added stiffness.
    return (Z - d * math.hypot(1.0, slope), slope, 0.0, d, len(active), q, z0)
