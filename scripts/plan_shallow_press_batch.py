"""Build an integer LHS plan for the aligned 50 Hz shallow-pit expert."""
import argparse
from collections import Counter
from contextlib import redirect_stdout
import io
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from ddevsim.scenarios.sampling import REVISION, SINGLE_MAX_CM, SPEED_BANDS, expert_for
from ddevsim.runtime.run_workspace import sha256_file, validate_identifier
from ddevsim.strategies.shallow_press.adaptive_speed import REFERENCE_WIDTH_M, depth_factor
from run_shallow_preview import main as inspect_worker

CONFIG = ROOT / "configs/shallow_press/adaptive_traction_priority.json"
SCOPE = ROOT / "configs/shallow_press/mf52_sampling_limits_tandem_v1.json"
COLS = ("length_cm", "width_cm", "depth_cm", "offset_cm", "distance_m")
SINGLE_BOUNDARIES = (
    (80, 90, 0, 0, 10), (80, 90, 0, 0, 12), (80, 90, 0, 0, 15),
    (85, 90, 1, 0, 10), (85, 90, 1, 0, 15), (50, 50, 1, -5, 10),
    (50, 50, 0, 5, 15), (100, 100, 1, -20, 15), (100, 100, 0, 20, 10),
    (100, 50, 0, 5, 10), (50, 100, 0, -20, 15), (60, 90, 0, 0, 12),
)
WIDE_BOUNDARIES = (
    (80, 180, 1, 0, 10), (80, 180, 1, 0, 15), (80, 180, 0, 0, 12),
    (60, 180, 0, 0, 12), (50, 170, 1, -2, 10), (100, 210, 1, 20, 15),
    (100, 170, 0, 2, 15), (50, 210, 0, -20, 10),
)


def limits():
    return json.loads(SCOPE.read_text(encoding="utf-8"))


def geometry_depth_limit(length, width, max_depth_cm, *, wide):
    key = "wide" if wide else "right_track"
    severity = depth_factor(length / 100., width / 100., .05, REFERENCE_WIDTH_M[key])
    # Keep integer centimetres. The 1 cm floor retains the shallowest grid.
    return max(1, math.floor(max_depth_cm / severity + 1e-9))


def boundary_cases(rows, maximum, *, wide):
    return [(length, width, depth or geometry_depth_limit(length, width, maximum, wide=wide),
             offset, distance) for length, width, depth, offset, distance in rows]


def lhs(count, rng, boundaries, *, wide, maximum, fixed_single=False):
    width_min = 170 if wide else 50
    width_levels = 41 if wide else 51
    offset_margin = 83 if wide else 20
    for _ in range(100):
        strata = np.column_stack([rng.permutation(count) for _ in COLS])
        points = (strata + rng.random((count, len(COLS)))) / count
        cases = []
        for length, width, depth, offset, distance in points:
            length_cm = 50 + int(length * 51)
            width_cm = width_min + int(width * width_levels)
            depth_max = maximum if fixed_single and not wide else geometry_depth_limit(length_cm, width_cm, maximum, wide=wide)
            limit = min(20, width_cm // 2 - offset_margin)
            cases.append((length_cm, width_cm, 1 + int(depth * depth_max),
                          -limit + int(offset * (2 * limit + 1)), 10 + int(distance * 6)))
        if len(set(cases)) == count and not set(cases).intersection(boundaries):
            return cases
    raise ValueError("could not generate unique integer Latin hypercube cases")


def case_args(case, geometry, scope=None):
    length, width, depth, offset, distance = geometry
    if case == "wide":
        center = offset
    else:
        center = (63 + offset) * (1 if case == "left_track" else -1)
    args = ["--adaptive-speed", "--aligned-training-capture", "--tire-model", "mf52_research",
            "--depth-m", str(depth / 100), "--length-m", str(length / 100),
            "--width-m", str(width / 100), "--center-y-m", str(center / 100),
            "--approach-distance-m", str(distance), "--config", str(CONFIG.relative_to(ROOT).as_posix())]
    scope = limits() if scope is None else scope
    if scope.get("contact_revision") == "shallow_tandem_3114_v1":
        args.extend(["--shallow-model", "tandem"])
    kind = "wide" if case == "wide" else "single"
    cap = scope.get("speed_caps_kph", {}).get(kind, {}).get(str(depth))
    if cap is not None:
        args.extend(["--aligned-speed-cap-kph", str(cap)])
    return args


def inspect_case(case, run_id, args):
    with redirect_stdout(io.StringIO()) as output:
        code = inspect_worker(["--case", case, "--run-id", run_id, *args, "--dry-run"])
    if code:
        raise ValueError("preflight failed for " + run_id)
    return json.loads(output.getvalue())


def make_plan(plan_id, seed):
    validate_identifier(plan_id)
    rng = np.random.default_rng(seed)
    scope = limits()
    single_max = scope["single_max_depth_cm"]
    wide_max = scope["wide_max_depth_cm"]
    single_edges = boundary_cases(SINGLE_BOUNDARIES, single_max, wide=False)
    wide_edges = boundary_cases(WIDE_BOUNDARIES, wide_max, wide=True)
    singles = lhs(160, rng, single_edges, wide=False, maximum=single_max)
    wides = lhs(160, rng, wide_edges, wide=True, maximum=wide_max)
    runs, design = [], []
    for partition, single, wide in (("boundary", single_edges, wide_edges),
                                     ("lhs", singles, wides)):
        for rows, cases in ((single, ("right_track", "left_track")), (wide, ("wide",))):
            for row in rows:
                for case in cases:
                    run_id = f"{plan_id}_{len(runs)+1:03d}_{case}"
                    validate_identifier(run_id)
                    args = case_args(case, row, scope)
                    dry = inspect_case(case, run_id, args)
                    runs.append(dict(strategy="shallow_press", case=case, run_id=run_id, args=args))
                    design.append(dict(run_id=run_id, case=case, sampling=partition, geometry=list(row),
                                       target_kph=dry["speed_selection"]["target_kph"],
                                       approach_speed_cap_kph=dry["speed_selection"]["approach_speed_cap_kph"],
                                       eligible_depth_study=dry["speed_selection"]["inside_depth_study"],
                                       stop_s=dry["scene"]["stop_s"]))
    return dict(version=1, runs=runs), design


def r7_scope():
    return dict(limits(), revision=REVISION, single_max_depth_cm=SINGLE_MAX_CM,
                speed_bands={str(k):list(v) for k,v in SPEED_BANDS.items()})


def hold_job(case, run_id, row, speed):
    if expert_for(case,row) != 'shallow_press':
        raise ValueError("expected a shallow case")
    low,high = SPEED_BANDS[row[2]]
    if not low <= speed <= high:
        raise ValueError("hold speed outside the study")
    args=case_args(case,row)+["--hold-speed-kph",str(float(speed)),"--sampling-r7"]
    dry=inspect_case(case,run_id,args)
    selected=dry["speed_selection"]
    if (not selected["constant_speed"] or selected["study_scope"]!=REVISION or
        not selected["inside_depth_study"] or dry["config"]["crossing_kph"]!=speed or
        dry["config"]["edge_speed_kph"]!=speed):
        raise ValueError("setpoint or study mismatch")
    return args,dict(target_kph=speed,controller_revision=selected["controller_revision"],
                     approach_speed_cap_kph=selected["approach_speed_cap_kph"],
                     stop_s=dry["scene"]["stop_s"])


def hold_plan(plan_id,seed,*,pairs=172,wide_count=168):
    """Integer LHS and mirrored speed strata, with deterministic boundary anchors."""
    validate_identifier(plan_id)
    if min(pairs,wide_count)<0 or not pairs+wide_count:
        raise ValueError("nonnegative counts and a nonempty plan required")
    rng=np.random.default_rng(seed)
    runs,rows=[],[]
    for wide,n in ((False,pairs),(True,wide_count)):
        if not n:continue
        maximum=limits()["wide_max_depth_cm"] if wide else SINGLE_MAX_CM
        anchors=boundary_cases(WIDE_BOUNDARIES,maximum,wide=True) if wide else [
            (l,w,d or maximum,y,x) for l,w,d,y,x in SINGLE_BOUNDARIES]
        anchors=anchors[:n] if n>=len(anchors) else []
        points=anchors+lhs(n-len(anchors),rng,anchors,wide=wide,maximum=maximum,fixed_single=True)
        fractions=(rng.permutation(n)+rng.random(n))/n
        for i,row in enumerate(points):
            low,high=SPEED_BANDS[row[2]]
            cases=("wide",) if wide else ("right_track","left_track")
            cap=inspect_case(cases[0],"speed_cap",case_args(cases[0],row)+["--hold-speed-kph",str(low),"--sampling-r7"])["speed_selection"]["approach_speed_cap_kph"]
            top=min(high,math.floor(cap*100)/100.)
            if top<low:raise ValueError("insufficient approach distance")
            speed=round(low+(top-low)*fractions[i],2)
            for case in cases:
                rid=f"{plan_id}_{len(runs)+1:03d}_{case}"
                validate_identifier(rid)
                args,settings=hold_job(case,rid,row,speed)
                runs.append(dict(strategy="shallow_press",case=case,run_id=rid,args=args))
                rows.append(dict(run_id=rid,case=case,geometry=list(row),**settings,
                                 sampling="boundary" if i<len(anchors) else "lhs"))
    if len({(r["case"],tuple(r["geometry"])) for r in rows})!=len(rows):
        raise ValueError("duplicate geometry")
    return dict(version=2,runs=runs),rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan-id", required=True)
    parser.add_argument("--seed", type=int, default=20261127)
    parser.add_argument("--legacy-adaptive",action="store_true",help="reproduce the old fixed-size plan")
    parser.add_argument("--pairs",type=int,default=172)
    parser.add_argument("--wide-count",type=int,default=168)
    args = parser.parse_args()
    if args.legacy_adaptive:
        plan,rows=make_plan(args.plan_id,args.seed)
    else:
        plan,rows=hold_plan(args.plan_id,args.seed,pairs=args.pairs,wide_count=args.wide_count)
    out = ROOT / "runs" / "_plans" / args.plan_id
    out.mkdir(parents=True, exist_ok=False)
    plan_path = out / "plan.json"
    plan_path.write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")
    design = dict(seed=args.seed, method="integer Latin hypercube and boundary anchors",
                  plan_sha256=sha256_file(plan_path), controller_sha256=sha256_file(CONFIG),
                  scope_sha256=sha256_file(SCOPE), scope=limits() if args.legacy_adaptive else r7_scope(), columns=COLS, cases=rows)
    (out / "design.json").write_text(json.dumps(design, indent=2) + "\n", encoding="utf-8")
    print(plan_path)
    print(dict(Counter(row["case"] for row in rows)))


if __name__ == "__main__":
    main()
