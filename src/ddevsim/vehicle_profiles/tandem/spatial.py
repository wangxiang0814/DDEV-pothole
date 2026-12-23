"""Local plane fit. Optimized support for the piecewise-bilinear Road class only."""

import math
import numpy as np
from functools import lru_cache
from .cam import grid, contour
from .road import Road


@lru_cache(128)
def bands(p):
    n = p.strips
    y = np.linspace(-p.width / 2, p.width / 2, n) if n > 1 else np.zeros(1)
    weight = np.array(p.weights or (1.0,) * n)
    return y, weight / weight.sum()


def slope_arg(m, p):
    r = (abs(m) * p.a / p.b) ** (1 / (p.c - 1))
    return np.sign(m) * p.a * r / (1 + r**p.c) ** (1 / p.c)


def support_batch(g, X, Y, C, S, p, L):
    y, _ = bands(p)
    s = np.repeat([L / 2, -L / 2], len(y))
    v = np.tile(y, 2)
    x = X + C * s - S * v
    z = Y + S * s + C * v
    # Crossings of all table lines, projected into cam coordinates.
    br = []
    for axis, inter, rate in [(g.x, x, C), (g.y, z, S)]:
        if abs(rate) > 1e-14:
            br.append((axis[None, :] - inter[:, None]) / rate)
    edges = np.concatenate(br, axis=1)
    if (
        g.key != "ramp"
        and abs(S) > 1e-14
        and np.any((z - abs(S) * p.a < g.y[2]) | (z + abs(S) * p.a > g.y[3]))
    ):
        if (
            p.c == 2
            and g.key != "ramp"
            and X - p.a - L / 2 - p.width / 2 >= g.x[0]
            and X + p.a + L / 2 + p.width / 2 <= g.x[-1]
            and abs(Y) + p.a + L / 2 + p.width / 2 < g.y[-1]
        ):
            # On a table cell the road along a strip is quadratic. Split additionally
            # at inflections of quadratic + elliptic contour, then bisect derivative.
            return oblique(g, x, z, C, S, p, edges)
        raise ValueError("outside supported ellipse or road")
    u, e = grid(p)
    m = (g.z[2, 2] / (g.x[2] - g.x[1])) * C
    if g.key != "ramp":
        m = m * np.interp(z, g.y, [0, 0, 1, 1, 0, 0])
    a = np.broadcast_to(slope_arg(m, p), x.shape)
    knots = np.column_stack([np.clip(edges, -p.a, p.a), a, -a])
    U = np.column_stack([np.broadcast_to(u, (len(s), len(u))), knots])
    H = g.raw_height(x[:, None] + C * U, z[:, None] + S * U)
    val = (
        H
        + np.column_stack([np.broadcast_to(e, (len(s), len(e))), contour(p, knots)])
        - p.b
    )
    k = np.arange(len(s)), val.argmax(axis=1)
    tie = np.any(
        (abs(val - val[k][:, None]) < 1e-12) & (abs(U - U[k][:, None]) > 1e-6), axis=1
    )
    return np.column_stack([val[k], U[k], H[k], 1 + tie])


def tandem_3d(g, pose, p, L=None):
    if p.c != 2 or not isinstance(g, Road):
        raise TypeError("raw Road required")
    L = p.L if L is None else L
    if not np.isfinite(L) or L <= 0:
        raise ValueError("L")
    X, Y, yaw = pose
    C, S = math.cos(yaw), math.sin(yaw)
    y, wt = bands(p)
    data = support_batch(g, X, Y, C, S, p, L)
    h = data[:, 0].reshape(2, -1)
    f, r = h @ wt
    w = (f + r) / 2
    gx = (f - r) / L
    yy = wt @ (y * y)
    gy = (h.mean(axis=0) @ (y * wt)) / yy if yy > 0 else None
    k = 0 if gy is None else gy
    res = h - np.array([[f], [r]]) - k * y
    dx = C * gx - S * k
    dy = S * gx + C * k
    return dict(
        w=w,
        gx=gx,
        gy=gy,
        theta=math.atan(gx),
        dx=dx,
        dy=dy,
        n=np.array([-dx, -dy, 1]) / math.sqrt(1 + dx * dx + dy * dy),
        fit=math.sqrt((res**2 @ wt).mean()),
        Hf=f,
        Hr=r,
        points=data,
    )


def oblique(g, x, z, C, S, p, edges):
    u = np.sort(
        np.clip(
            np.column_stack([edges, np.full_like(x, -p.a), np.full_like(x, p.a)]),
            -p.a,
            p.a,
        )
    )
    i, j = np.nonzero(np.diff(u) > 1e-12)
    lo = u[i, j]
    hi = u[i, j + 1]
    mid = (lo + hi) * 0.5

    def axis(q, knots):
        k = np.searchsorted(knots, q, side="right")
        return np.interp(q, knots, [0, 0, 1, 1, 0, 0]), (
            (k == 2) * 1.0 - (k == 4) * 1.0
        ) / (knots[2] - knots[1])

    A, B = axis(x[i] + C * mid, g.x)
    D, E = axis(z[i] + S * mid, g.y)
    depth = -g.scene["depth_m"]
    grad = depth * (C * B * D + S * E * A)
    curve = 2 * depth * C * S * B * E
    # Ellipse second derivative = -b/a^2 (1-u^2/a^2)^(-3/2)
    cut = p.a * np.sqrt(
        np.maximum(0.0, 1.0 - (p.b / np.maximum(p.b, curve * p.a**2)) ** (2 / 3))
    )

    # Need both inflections when interval straddles zero.
    knots = np.array([lo, np.clip(-cut, lo, hi), np.clip(cut, lo, hi), hi])
    k, h = np.nonzero(np.diff(knots, axis=0) > 1e-12)
    left = knots[k, h]
    right = knots[k + 1, h]

    def der(q):
        return (grad[h] + curve[h] * (q - mid[h])) * np.sqrt(
            np.maximum(0.0, p.a * p.a - q * q)
        ) - p.b * q / p.a

    good = (der(left) > 0) & (der(right) < 0)
    L = left[good]
    R = right[good]
    h = h[good]
    for _ in range(28):
        M = (L + R) * 0.5
        positive = der(M) > 0
        L = np.where(positive, M, L)
        R = np.where(positive, R, M)
    U = np.r_[knots.flatten(), (L + R) * 0.5]
    idx = np.r_[np.tile(i, 4), i[h]]
    H = g.raw_height(x[idx] + C * U, z[idx] + S * U)
    V = H + contour(p, U) - p.b
    best = np.full(len(x), -np.inf)
    np.maximum.at(best, idx, V)
    win = np.where(V >= best[idx] - 1e-13)[0]
    rows, first = np.unique(idx[win], return_index=True)
    take = win[first]
    assert len(rows) == len(x)
    tie = np.zeros(len(x))
    np.maximum.at(tie, idx[win], abs(U[win] - U[take[idx[win]]]) > 1e-6)
    return np.column_stack([V[take], U[take], H[take], 1 + tie])
