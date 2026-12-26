"""Quota-constrained, two-slice integer Latin hypercubes for the approved R7 study."""

from collections import Counter, defaultdict
from itertools import product
import math
import numpy as np

from plan_shallow_press_batch import inspect_case, case_args
from ddevsim.scenarios.sampling import SPEED_BANDS, expert_for, offset_limit

QUOTAS = {
    "single": dict(enumerate([32] * 3 + [40] * 4 + [48] * 2, 1)),
    "wide": dict(enumerate([40, 48, 56, 80, 64, 32], 1)),
    "lift": dict(
        enumerate(
            [48, 24] + [12] * 14 + [32] * 2 + [16] * 3 + [20] * 4 + [12] * 5 + [20], 10
        )
    ),
}
SPLITS = ("train", "validation", "test")
CANDIDATES = 16


def partition(quotas):
    """Exact approved counts per depth and exactly 75/12.5/12.5 in each wave."""
    totals = {}
    alternate = 0
    for d, n in quotas.items():
        v = n // 8
        if n % 8:
            v += alternate % 2
            alternate += 1
        totals[d] = (3 * n // 4, v, n // 4 - v)
    target = sum(quotas.values()) // 16
    paths = {(0, 0): {}}
    for d, t in totals.items():
        next_paths = {}
        for first in product(*(range(a // 2, (a + 1) // 2 + 1) for a in t)):
            if sum(first) != sum(t) // 2:
                continue
            for (v, u), path in paths.items():
                k = (v + first[1], u + first[2])
                if max(k) <= target:
                    next_paths[k] = {
                        **path,
                        d: (first, tuple(a - b for a, b in zip(t, first))),
                    }
        paths = next_paths
    return paths[target, target]


def length_ranges(kind, d):
    if kind == "lift":
        return [(50, 66), (67, 83), (84, 100)]
    if kind == "wide" and d == 6:
        return [(80, 89), (90, 100)]
    return [(50, 74), (75, 100)]


def sliced(n, rng):
    # Adjacent strata go to opposite waves. Each half remains a Latin sample.
    i = np.arange(0, n, 2)
    bit = rng.integers(2, size=n // 2)
    return np.vstack((i + bit, i + 1 - bit)) + rng.random((2, n // 2))


def quantize(u, lo, hi):
    return lo + int(u * (hi - lo + 1))


def order_column(a, groups, rng):
    """Permute within slices to balance speed quartiles or approach halves by length."""
    ordered = np.empty_like(a)
    for wave, row in enumerate(a):
        q = len(groups[wave])
        for j, indices in enumerate(groups[wave]):
            values = row[(row >= j / q) & (row < (j + 1) / q)]
            if len(values) != len(indices):
                raise ValueError("unbalanced strata")
            ordered[wave, indices] = rng.permutation(values)
    return ordered


def crossed(ranks, blocks, q, rng):
    # Balance each length x speed (or run-up) cell. Odd counts alternate by wave.
    groups = []
    for wave in (0, 1):
        indices = [[] for _ in range(q)]
        for b in range(blocks):
            ix = rng.permutation(np.array_split(np.arange(ranks.shape[1]), blocks)[b])
            offset = (b + wave) * (q // 2) if q == 4 else (int(min(ix)) + wave)
            for j, i in enumerate(ix):
                indices[(j + offset) % q].append(i)
        groups.append(indices)
    return order_column(ranks, groups, rng)


def candidate(kind, d, n, rng):
    wide = kind == "wide"
    lift = kind == "lift"
    lengths = length_ranges(kind, d)
    u = [sliced(n, rng) / n for _ in range(4 if lift else 5)]
    # The 9 cm design is also the geometry for 10 cm. Balance three lift length
    # bins as well as two shallow length bins, each within both approach halves.
    if d == 9:
        lengths = length_ranges("lift", 10)
    if lift or d == 9:
        u[3] = crossed(u[3], 3, 2, rng)
    if not lift:
        u[4] = crossed(u[4], 2, 4, rng)
    for col in [1, 2] + ([] if lift or d == 9 else [3]):
        for wave in u[col]:
            rng.shuffle(wave)
    out = []
    for wave in range(2):
        half = n // 2
        widths = u[1][wave]
        sampled_lengths = []
        for b, rr in enumerate(np.array_split(np.arange(half), len(lengths))):
            for i in rr:
                sampled_lengths.append(
                    quantize((u[0][wave, i] * half - rr[0]) / len(rr), *lengths[b])
                )
        if d == 9:
            # Equal quantized counts on the two sides of the shallow split.
            sampled_lengths = [
                min(74, length) if i < half // 2 else max(75, length)
                for i, length in enumerate(sampled_lengths)
            ]
        if wide and d == 5:
            # Preserve width strata while respecting the conditional depth bound.
            for i, length in enumerate(sampled_lengths):
                feasible = [
                    j
                    for j in range(i, half)
                    if 5
                    * max(1, 80 / length) ** 0.35
                    * max(1, quantize(widths[j], 170, 210) / 180) ** 0.5
                    <= 6 + 1e-9
                ]
                if not feasible:
                    return None
                if i not in feasible:
                    j = rng.choice(feasible)
                    widths[i], widths[j] = widths[j], widths[i]
        for i, length in enumerate(sampled_lengths):
            w = quantize(
                widths[i],
                170 if wide else 50,
                (180 if d == 6 else 210) if wide else 100,
            )
            lim = offset_limit(w, wide)
            y = quantize(u[2][wave, i], -lim, lim)
            x = quantize(u[3][wave, i], 10, 15)
            v = None if lift else float(u[4][wave, i])
            out.append((wave + 1, (length, w, d, y, x), v))
    return out


def score(rows):
    pts = np.array(
        [
            [length / 50, w / 50, o / 40, x / 5, v or 0]
            for _, (length, w, _, o, x), v in rows
        ]
    )
    distance = np.sum((pts[:, None, :] - pts[None, :, :]) ** 2, axis=-1)
    np.fill_diagonal(distance, np.inf)
    return distance.min()


def key(g):
    length, w, d, y, x = g
    return (length, w, d, abs(y) if w >= 170 else y, x)


def cap(case, g):
    # The controller's dry-run is authoritative, including distance and speed caps.
    args = case_args(case, g) + [
        "--hold-speed-kph",
        str(SPEED_BANDS[g[2]][0]),
        "--sampling-r7",
    ]
    return inspect_case(case, "speed_preflight", args)["speed_selection"][
        "approach_speed_cap_kph"
    ]


def speed_bin(g, speed, limit):
    lo, hi = SPEED_BANDS[g[2]]
    bottom = round(lo * 100)
    top = min(round(hi * 100), math.floor(limit * 100 + 1e-8))
    val = round(speed * 100)
    if not bottom <= val <= top or top <= bottom or abs(val - speed * 100) > 1e-7:
        raise ValueError("speed bounds")
    return min(3, 4 * (val - bottom) // (top - bottom))


def assign_speed(case, g, u):
    maximum = cap(case, g)
    lo, hi = SPEED_BANDS[g[2]]
    a = round(lo * 100)
    b = min(round(hi * 100), math.floor(maximum * 100 + 1e-8))
    q = int(4 * u)
    low = a + math.ceil(q * (b - a) / 4)
    high = b if q == 3 else a + math.ceil((q + 1) * (b - a) / 4) - 1
    v = min(high, max(low, round(a + u * (b - a)))) / 100
    if speed_bin(g, v, maximum) != q:
        raise ValueError("infeasible speed quartile")
    return v, maximum


def lift_gain(d):
    return 11 if d <= 11 else 30 if 27 <= d <= 30 else min(d, 34)


def design(seed, excluded=(), prior_motion=()):
    rng = np.random.default_rng(seed)
    blocked = set(map(tuple, excluded))
    families = set()
    rows = []
    used_lift = {tuple(r) for r in prior_motion if len(r) == 3}
    used_press = {tuple(r) for r in prior_motion if len(r) == 5}
    for kind, counts in QUOTAS.items():
        split = partition(counts)
        for d, n in counts.items():
            if d == 10:
                for r in list(rows):
                    if r["geometry"][2] == 9:
                        g = list(r["geometry"])
                        g[2] = 10
                        rows.append(
                            dict(r, kind="lift", geometry=g, target_kph=None, cap=None)
                        )
                        used_lift.add((11, g[0], g[4]))
                continue
            best = None
            value = -1
            valid = 0
            for _ in range(400):
                proposal = candidate(kind, d, n, rng)
                if not proposal:
                    continue
                gs = [g for wave, g, v in proposal]
                if any(
                    key(g) in blocked
                    or (d == 9 and key((*g[:2], 10, *g[3:])) in blocked)
                    for g in gs
                ):
                    continue
                # Do not put repeats of a geometry into different folds.
                shapes = {(length, w, o, x) for length, w, _, o, x in gs}
                if len(shapes) != n or shapes & families:
                    continue
                # The lift gain schedule has plateaus at 10-11, 27-30 and 34-40.
                # Prefer different length/run-up pairs even if width or offset differs.
                motion = set()
                if d == 9:
                    shared = {(11, length, x) for length, w, _, o, x in gs}
                    if len(shared) != n or shared & used_lift:
                        continue
                if kind == "lift":
                    gain = lift_gain(d)
                    if any((gain, length, x) in used_lift for length, w, _, o, x in gs):
                        # Reassign distances within each slice, keeping the same
                        # near/far class and the full LHS distance multiset.
                        for i, (length, w, dep, o, x) in enumerate(gs):
                            if (gain, length, x) not in used_lift:
                                continue
                            choices = [
                                j
                                for j, (ll, _, _, _, xx) in enumerate(gs)
                                if i // (n // 2) == j // (n // 2)
                                and (xx < 13) == (x < 13)
                                and (gain, ll, x) not in used_lift
                                and (gain, length, xx) not in used_lift
                            ]
                            if not choices:
                                break
                            j = rng.choice(choices)
                            gs[i] = (*gs[i][:-1], gs[j][-1])
                            gs[j] = (*gs[j][:-1], x)
                        proposal = [
                            (wave, g, None) for (wave, _, _), g in zip(proposal, gs)
                        ]
                        shapes = {(length, w, o, x) for length, w, _, o, x in gs}
                        if shapes & families or any(key(g) in blocked for g in gs):
                            continue
                    motion = {(gain, length, x) for length, w, _, o, x in gs}
                    if len(motion) != n or used_lift & motion:
                        continue
                s = score(proposal)
                if s > value:
                    best = (proposal, shapes, motion)
                    value = s
                valid += 1
                if valid >= CANDIDATES:
                    break
            if best is None:
                raise ValueError(f"no feasible design for {kind} {d} cm")
            chosen, shapes, motion = best
            families.update(shapes)
            used_lift.update(motion)
            tags = [list(rng.permutation(np.repeat(SPLITS, t))) for t in split[d]]
            for i, (wave, g, u) in enumerate(chosen):
                case = "wide" if kind == "wide" else "right_track"
                v, limit = (None, None) if u is None else assign_speed(case, g, u)
                if v is not None:
                    length, _, _, _, x = g
                    q = speed_bin(g, v, limit)
                    if (kind, length, d, x, v) in used_press:
                        lo, hi = SPEED_BANDS[d]
                        options = [
                            j / 100
                            for j in range(
                                round(lo * 100),
                                math.floor(min(hi, limit) * 100 + 1e-8) + 1,
                            )
                            if speed_bin(g, j / 100, limit) == q
                            and (kind, length, d, x, j / 100) not in used_press
                        ]
                        if not options:
                            raise ValueError("no unique speed in cell; change seed")
                        v = min(options, key=lambda z: abs(v - z))
                    used_press.add((kind, length, d, x, v))
                rows.append(
                    dict(
                        kind=kind,
                        geometry=list(g),
                        wave=wave,
                        split=str(tags[wave - 1].pop()),
                        group=f"{kind}_{d:02d}_{i:03d}",
                        target_kph=v,
                        cap=limit,
                    )
                )
    rng.shuffle(rows)
    validate(rows, excluded)
    return rows


def validate(rows, excluded=()):
    blocked = set(map(tuple, excluded))
    levels = defaultdict(list)
    families = defaultdict(list)
    seen = set()
    for r in rows:
        g = r["geometry"]
        kind = r["kind"]
        case = "wide" if kind == "wide" else "right_track"
        if expert_for(case, g) != ("wheel_lift" if kind == "lift" else "shallow_press"):
            raise ValueError("expert mismatch")
        if key(g) in blocked or tuple(g) in seen:
            raise ValueError("historical or duplicate geometry")
        seen.add(tuple(g))
        families[r["group"]].append(r)
        levels[kind, g[2]].append(r)
    if len(families) != 1136 or len(rows) != 1184:
        raise ValueError("campaign size")
    for family in families.values():
        a = family[0]
        if a["geometry"][2] in (9, 10):
            if {r["geometry"][2] for r in family} != {9, 10} or len(family) != 2:
                raise ValueError("missing handoff")
            b = family[1]
            if (
                a["geometry"][:2] + a["geometry"][3:]
                != b["geometry"][:2] + b["geometry"][3:]
                or a["wave"] != b["wave"]
                or a["split"] != b["split"]
            ):
                raise ValueError("handoff leakage")
        elif len(family) != 1:
            raise ValueError("bad family")
    for kind, counts in QUOTAS.items():
        folds = partition(counts)
        for d, n in counts.items():
            group = levels[kind, d]
            bins = length_ranges(kind, d)
            for wave in [1, 2]:
                part = [r for r in group if r["wave"] == wave]
                if Counter(r["split"] for r in part) != +Counter(
                    dict(zip(SPLITS, folds[d][wave - 1]))
                ):
                    raise ValueError("incorrect split")
            cells = Counter()
            for row in group:
                length, w, _, o, x = row["geometry"]
                i = next(i for i, (lo, hi) in enumerate(bins) if lo <= length <= hi)
                q = (
                    int(x >= 13)
                    if kind == "lift"
                    else speed_bin(row["geometry"], row["target_kph"], row["cap"])
                )
                cells[i, q] += 1
            expected = 6 if kind == "lift" else 8
            if (
                len(group) != n
                or len(cells) != expected
                or min(cells.values()) < n // expected
            ):
                raise ValueError(f"quota mismatch {kind} {d}: {cells}")
