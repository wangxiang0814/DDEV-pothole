"""Pure geometry. SI units. This is not a tyre force model."""

import math
from functools import lru_cache
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Params:
    a: float = 0.21
    b: float = 0.21**2 / 0.263
    c: float = 2.0
    du: float = 0.005
    L: float = 0.178
    width: float = 0.125
    strips: int = 5
    weights: tuple = ()
    R: float = 0.263

    def __post_init__(self):
        vals = (self.a, self.b, self.c - 1, self.du, self.L, self.width, self.R)
        if (
            not all(math.isfinite(v) and v > 0 for v in vals)
            or self.strips < 1
            or not isinstance(self.strips, int)
        ):
            raise ValueError("bad geometry")
        if self.weights:
            v = np.array(self.weights)
            if (
                len(v) != self.strips
                or np.any(v < 0)
                or not np.isfinite(v).all()
                or not v.sum()
                or not np.allclose(v, v[::-1])
            ):
                raise ValueError("symmetric nonnegative weights required")


def contour(p, u):
    u = np.asarray(u)
    if np.any(abs(u) > p.a):
        raise ValueError("cam domain")
    return p.b * np.maximum(0.0, 1 - (abs(u) / p.a) ** p.c) ** (1 / p.c)


@lru_cache(128)
def grid(p):
    u = np.linspace(-p.a, p.a, 2 * math.ceil(p.a / p.du) + 1)
    u[len(u) // 2] = 0.0
    z = contour(p, u)
    u.flags.writeable = z.flags.writeable = False
    return u, z
