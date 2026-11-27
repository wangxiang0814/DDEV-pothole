"""Summarise mission-level wheel-lift results for one batch of runs.

Mission definition (additive to the legacy expert acceptance):
  * both target-track wheels are lifted and stay clear of the pit surface
    while their contact point travels over the pit rectangle;
  * no wheel's tyre ever drops below the road reference while over the pit
    (i.e. no wheel falls into the pit);
  * the run reaches its recorded completion state.
"""
import argparse
import json
from pathlib import Path

from assess_lift_mission import assess

ROOT = Path(__file__).resolve().parents[1]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path, help="batch directory or summary.json")
    parser.add_argument("--json-out", type=Path)
    args = parser.parse_args(argv)
    summary = args.batch / "summary.json" if args.batch.is_dir() else args.batch
    data = json.loads(summary.read_text(encoding="utf-8"))
    rows = []
    for entry in data["runs"]:
        run = Path(entry["output"])
        report = assess(run)
        front = next(iter(report["lifted_over_pit"].items()))[1]
        rear = list(report["lifted_over_pit"].items())[-1][1]
        rows.append({
            "run": run.name,
            "mission_pass": report["mission_pass"],
            "no_wheel_entered_pit": report["no_wheel_entered_pit"],
            "front_clearance_m": front["min_clearance_over_pit_m"],
            "rear_clearance_m": rear["min_clearance_over_pit_m"],
            "legacy_task_status": report["legacy_task_status"],
        })
    out = {"batch": str(summary), "runs": rows,
           "mission_pass_count": sum(r["mission_pass"] for r in rows),
           "run_count": len(rows)}
    text = json.dumps(out, indent=2, ensure_ascii=False)
    if args.json_out:
        args.json_out.write_text(text + "\n", encoding="utf-8")
    for row in rows:
        print(f"{row['run']:40s} mission={'PASS' if row['mission_pass'] else 'FAIL'} "
              f"front={row['front_clearance_m']} rear={row['rear_clearance_m']} "
              f"legacy={row['legacy_task_status']}")
    print(f"mission pass {out['mission_pass_count']}/{out['run_count']}")


if __name__ == "__main__":
    main()
