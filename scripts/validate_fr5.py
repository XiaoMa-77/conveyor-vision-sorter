"""Reproduce a bounded multi-seed/speed FR5 integration acceptance matrix."""

import argparse
import json
from pathlib import Path

from sorting.fr5_sorting import SortingSimulation, run


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(".runtime/fr5/validation.json"))
    parser.add_argument("--summary", type=Path, help="Optional compact public acceptance evidence")
    args = parser.parse_args()
    cases = [(seed, count, speed, False) for seed in (3, 7, 12)
             for count in (2, 5) for speed in (0.015, 0.045)]
    cases += [(7, 5, 0.025, False), (7, 6, 0.025, False),
              (12, 6, 0.05, False), (7, 2, 0.025, True)]
    reports = []
    for seed, count, speed, static in cases:
        sim = SortingSimulation(seed=seed, count=count, speed=speed, static=static, grasp_mode="assisted")
        error = None
        try:
            report = run(sim, 120)
        except RuntimeError as exc:
            report = sim.report()
            error = str(exc)
        passed = (report["complete"] and report["warnings"] == 0
                  and report["max_robot_penetration_mm"] < 0.5 and report["missed_picks"] == 0
                  and report["ik_failures"] == 0)
        report["passed"] = passed
        if error:
            report["error"] = error
        reports.append(report)
        print(f"{'PASS' if passed else 'FAIL'} seed={seed} count={count} speed={speed} static={static} t={report['simulation_seconds']}", flush=True)
    result = {"scope": "Synthetic observations + kinematic conveyor + assisted weld grasp; not real-robot performance",
              "criteria": "complete, no numerical warnings, no missed grasps, no IK failures, robot penetration <0.5mm",
              "total": len(reports), "passed": sum(r["passed"] for r in reports), "scenarios": reports}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    if args.summary:
        summary = {k: v for k, v in result.items() if k != "scenarios"}
        summary["scenarios"] = [{k: r[k] for k in (
            "seed", "count", "speed_m_s", "static", "passed", "simulation_seconds", "sorted",
            "moving_pick_count", "cancelled_picks", "approach_replans", "missed_picks", "ik_failures",
            "max_robot_penetration_mm", "warnings")} | {"reversals": r["belt"]["reversals"],
            "max_grasp_error_mm": max((p["error_mm"] for p in r["picks"]), default=0)} for r in reports]
        args.summary.parent.mkdir(parents=True, exist_ok=True)
        args.summary.write_text(json.dumps(summary, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    if result["passed"] != result["total"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
