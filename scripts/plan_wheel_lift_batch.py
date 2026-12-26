"""Prepare paired centered-payload scenarios without running TruckSim."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from ddevsim.scenarios.sampling import LIFT_MIN_CM, expert_for
from ddevsim.runtime.run_workspace import validate_identifier
from ddevsim.strategies.wheel_lift.lift_scene import LiftScene, max_offset_cm

MANIFEST = ROOT / "configs/wheel_lift/centered_payload_release.json"
BOUNDARIES = (
    (80, 90, 20, 0, 12),
    (50, 50, 10, 5, 10),
    (50, 50, 40, -5, 15),
    (100, 100, 10, -20, 10),
    (100, 100, 40, 20, 15),
    (80, 90, 40, 0, 12),
)


def sample_cases(count, seed, excluded=()):
    """Stratify five coordinates, then quantize inside each width's offset range."""
    blocked = set(BOUNDARIES).union(excluded)
    rng = np.random.default_rng(seed)
    for _ in range(100):
        strata = np.column_stack([rng.permutation(count) for _ in range(5)])
        points = (strata + rng.random((count, 5))) / count
        cases = []
        for length, width, depth, offset, distance in points:
            width_cm = 50 + int(width * 51)
            limit = max_offset_cm(width_cm)
            cases.append((50 + int(length * 51), width_cm, LIFT_MIN_CM + int(depth * (41-LIFT_MIN_CM)),
                          -limit + int(offset * (2 * limit + 1)), 10 + int(distance * 6)))
        if len(set(cases)) == count and not set(cases).intersection(blocked):
            return cases
    raise ValueError("could not generate a unique integer design; choose fewer pairs or another seed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plan-id", required=True)
    parser.add_argument("--pairs", type=int, default=128)
    parser.add_argument("--seed", type=int, default=20261113)
    parser.add_argument("--manifest", type=Path, default=MANIFEST,
                        help="controller manifest used by every run in the plan")
    parser.add_argument("--exclude-design", type=Path, action="append", default=[],
                        help="exclude scene tuples from an existing design.json")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--boundaries-only", action="store_true")
    mode.add_argument("--regression", action="store_true",
                      help="reproduce the 18 paired release checks including the second noise seed")
    args = parser.parse_args()
    validate_identifier(args.plan_id)
    if args.pairs < 1 or args.seed < 0:
        parser.error("--pairs must be positive and --seed nonnegative")
    manifest = args.manifest.resolve()
    if not manifest.is_file():
        parser.error(f"manifest does not exist: {manifest}")
    validate_identifier(f"{args.plan_id}_{max(args.pairs, len(BOUNDARIES)):03d}_right")
    excluded = {tuple(case) for path in args.exclude_design
                for case in json.loads(path.read_text(encoding="utf-8"))["cases"]}
    cases = BOUNDARIES if args.boundaries_only or args.regression else sample_cases(args.pairs, args.seed, excluded)
    if args.regression:
        if manifest != MANIFEST.resolve() or excluded:
            parser.error("--regression uses fixed manifests and scenes")
        second = manifest.with_name("centered_payload_release_seed17.json")
        if not second.is_file():
            parser.error("second noise manifest missing")
        cases += tuple(BOUNDARIES[i - 1] for i in (2, 4, 5))
    output = (ROOT / "runs" / "_plans" / args.plan_id).resolve()
    expected = ROOT.resolve() / "runs" / "_plans" / args.plan_id
    if output != expected:
        raise ValueError("unexpected plan directory")
    output.mkdir(parents=True, exist_ok=False)
    plan = {"version": 1, "runs": []}
    for index, (length, width, depth, offset, distance) in enumerate(cases, start=1):
        for side in ("right", "left"):
            if expert_for(side+"_track",(length,width,depth,offset,distance))!="wheel_lift":
                raise ValueError("not a lift geometry")
            scene = LiftScene(side, length, width, depth, offset)
            run_id = f"{args.plan_id}_{index:03d}_{side}"
            validate_identifier(run_id)
            path = output / (run_id + ".json")
            path.write_text(json.dumps(vars(scene)) + "\n", encoding="utf-8")
            plan["runs"].append({
                "strategy": "wheel_lift", "case": "seed_repeat", "run_id": run_id,
                "args": ["--lift-scene", str(path), "--approach-distance-m", str(distance),
                         "--manifest", str(second if args.regression and index > len(BOUNDARIES) else manifest)],
            })
    (output / "plan.json").write_text(json.dumps(plan, indent=2) + "\n", encoding="utf-8")
    (output / "design.json").write_text(json.dumps({
        "method": ("paired two-seed regression" if args.regression else
                   "paired boundaries" if args.boundaries_only else "integer Latin hypercube"),
        "manifest": str(manifest),
        "excluded_designs": [str(path.resolve()) for path in args.exclude_design],
        "seed": args.seed, "pairs": len(cases), "runs": len(plan["runs"]),
        "columns": ["length_cm", "width_cm", "depth_cm", "offset_cm", "distance_m"],
        "cases": cases,
    }, indent=2) + "\n", encoding="utf-8")
    print(output / "plan.json")


if __name__ == "__main__":
    main()
