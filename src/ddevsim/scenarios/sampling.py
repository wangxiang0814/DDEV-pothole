"""Integer study envelope. Depth is physical, before any speed/geometry correction."""

REVISION = "r7_fixed_9_10"
SINGLE_MAX_CM = 9
LIFT_MIN_CM = SINGLE_MAX_CM + 1
SPEED_BANDS = {
    1: (4.0, 8.0),
    2: (3.0, 6.5),
    3: (2.0, 3.2),
    4: (1.6, 2.3),
    5: (1.15, 1.55),
    6: (0.9, 1.15),
    7: (0.8, 1.0),
    8: (0.75, 0.9),
    9: (0.75, 0.85),
}


def offset_limit(width, wide=False):
    return min(20, width // 2 - (83 if wide else 20))


def expert_for(case, geometry):
    if case not in ("left_track", "right_track", "wide"):
        raise ValueError("unknown track")
    l, w, d, y, x = geometry
    wide = case == "wide"
    if (
        any(type(i) is not int for i in geometry)
        or not 50 <= l <= 100
        or not (170 <= w <= 210 if wide else 50 <= w <= 100)
        or abs(y) > offset_limit(w, wide)
        or not 10 <= x <= 15
        or not 1 <= d <= 40
    ):
        raise ValueError("outside integer sampling geometry")
    if wide:
        # Both tires meet the lip. Single-wheel support cannot cover this case.
        severity = max(1.0, 80 / l) ** 0.35 * max(1.0, w / 180) ** 0.5
        if d * severity > 6 + 1e-9:
            raise ValueError("unsupported wide pit: no single-track lift fallback")
    return "shallow_press" if d <= SINGLE_MAX_CM else "wheel_lift"
