"""Print a small deterministic holdout design; never dispatch, upload or train."""

import json
import numpy as np

from plan_shallow_press_batch import case_args, inspect_case, lhs, limits

SEED = 672103
# Tentative research speeds by depth in cm, bounded by run-up distance below.
SPEED_BANDS = {
    1: (4.0, 8.0),
    2: (3.0, 6.5),
    3: (2.0, 3.2),
    4: (1.6, 2.3),
    5: (1.15, 1.55),
    6: (0.9, 1.15),
    7: (0.8, 1.0),
    8: (0.75, 0.9),
}


def design(seed=SEED):
    rng = np.random.default_rng(seed)
    result = {}
    n = 5
    for wide in (False, True):
        maximum = limits()["wide_max_depth_cm" if wide else "single_max_depth_cm"]
        rows = lhs(n, rng, [], wide=wide, maximum=maximum)
        fractions = (rng.permutation(n) + rng.random(n)) / n
        for i, (row, u) in enumerate(zip(rows, fractions)):
            key = ("W" if wide else "T") + str(i + 1)
            case = "wide" if wide else ("left_track", "right_track")[i % 2]
            low, high = SPEED_BANDS[row[2]]
            args = case_args(case, row)
            cap = inspect_case(case, key, args)["speed_selection"][
                "approach_speed_cap_kph"
            ]
            if low > cap:
                raise ValueError("unreachable speed band")
            speed = round(low + (min(high, cap) - low) * u, 2)
            command = inspect_case(case, key, args + ["--hold-speed-kph", str(speed)])
            if command["config"]["edge_speed_kph"] != speed:
                raise ValueError("requested speed silently changed")
            result[key] = [case, row, speed]
    return result


if __name__ == "__main__":
    print(json.dumps(design(), indent=2))
