#!/usr/bin/env python3
"""Validate and summarize all 50 Day3-v5 fixed-grid formal trials."""
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
import csv
import json
import math
from pathlib import Path
import statistics

from visual_grasp_v5 import FAILURE_REASONS, rebuild_tables, sha256


def finite_values(rows: list[dict], key: str) -> list[float]:
    return [float(row[key]) for row in rows
            if isinstance(row.get(key), (int, float)) and math.isfinite(float(row[key]))]


def mean_or_none(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def wilson(successes: int, total: int) -> list[float]:
    if total <= 0:
        return [0.0, 1.0]
    z = 1.959963984540054
    p = successes / total
    denominator = 1.0 + z * z / total
    center = (p + z * z / (2.0 * total)) / denominator
    half = z * math.sqrt(p * (1.0 - p) / total + z * z / (4.0 * total * total)) / denominator
    return [max(0.0, center - half), min(1.0, center + half)]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--results", type=Path, default=Path(__file__).resolve().parent / "results")
    parser.add_argument("--planned-trials", type=int, default=50)
    parser.add_argument("--allow-incomplete", action="store_true")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    results = args.results.expanduser().resolve()
    rebuild_tables(results)
    cases = json.loads((root / "test_cases.json").read_text(encoding="utf-8"))["cases"]
    paths = sorted(results.glob("trial_[0-9][0-9][0-9].json"))
    rows = [json.loads(path.read_text(encoding="utf-8")) for path in paths]
    ids = [int(row["trial_id"]) for row in rows]
    if ids != list(range(1, len(ids) + 1)):
        raise RuntimeError(f"trial IDs are not continuous: {ids}")
    if not args.allow_incomplete and len(rows) != args.planned_trials:
        raise RuntimeError(f"expected {args.planned_trials} formal trials, found {len(rows)}")
    for row in rows:
        case = cases[int(row["trial_id"]) - 1]
        if row.get("case_id") != case["case_id"] or row.get("planned_world_xyz") != case["planned_world_xyz"]:
            raise RuntimeError(f"trial {row['trial_id']} does not match frozen test case")
        reason = str(row.get("failure_reason") or "")
        if not row.get("success") and reason not in FAILURE_REASONS:
            raise RuntimeError(f"trial {row['trial_id']} has noncanonical failure reason {reason!r}")
    hashes = {str(row["config_sha256"]) for row in rows}
    frozen = root / "frozen_config.yaml"
    if len(hashes) > 1 or (hashes and sha256(frozen) not in hashes):
        raise RuntimeError("formal trials do not share the frozen configuration hash")

    successes = sum(bool(row.get("success")) for row in rows)
    completed = len(rows)
    reason_counter = Counter(str(row.get("failure_reason")) for row in rows if not row.get("success"))
    reason_counts = {reason: reason_counter.get(reason, 0) for reason in FAILURE_REASONS}
    interval = wilson(successes, completed)
    summary = {
        "planned_trials": args.planned_trials, "completed_trials": completed,
        "successes": successes, "failures": completed - successes,
        "success_rate": successes / completed if completed else 0.0,
        "wilson_95_interval": interval, "failure_reason_counts": reason_counts,
        "mean_visual_confidence": mean_or_none(finite_values(rows, "visual_confidence")),
        "mean_lift_m": mean_or_none(finite_values(rows, "lift_m")),
        "minimum_successful_lift_m": min(finite_values([row for row in rows if row.get("success")], "lift_m"), default=None),
        "mean_hold_sim_sec": mean_or_none(finite_values(rows, "hold_sim_sec")),
        "mean_hold_wall_sec": mean_or_none(finite_values(rows, "hold_wall_sec")),
        "mean_cycle_wall_sec": mean_or_none(finite_values(rows, "cycle_wall_sec")),
        "frozen_config_sha256": next(iter(hashes), sha256(frozen) if frozen.is_file() else ""),
    }
    (results / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    grouped: dict[tuple[int, int], list[dict]] = defaultdict(list)
    for row in rows:
        grouped[(int(row["grid_row"]), int(row["grid_col"]))].append(row)
    grid_fields = ["grid_row", "grid_col", "base_x_m", "base_y_m", "successes", "failures", "total"] + FAILURE_REASONS
    with (results / "grid_success.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=grid_fields)
        writer.writeheader()
        for row_id in range(1, 6):
            for col_id in range(1, 6):
                group = grouped[(row_id, col_id)]
                base = next(case["planned_base_xyz"] for case in cases
                            if int(case["grid_row"]) == row_id and int(case["grid_col"]) == col_id)
                reasons = Counter(str(item.get("failure_reason")) for item in group if not item.get("success"))
                record = {"grid_row": row_id, "grid_col": col_id, "base_x_m": base[0], "base_y_m": base[1],
                          "successes": sum(bool(item.get("success")) for item in group),
                          "failures": sum(not bool(item.get("success")) for item in group), "total": len(group)}
                record.update({reason: reasons.get(reason, 0) for reason in FAILURE_REASONS})
                writer.writerow(record)

    lines = [
        "DAY3-V5 VISUAL GRASP SUMMARY", f"planned_trials={args.planned_trials}",
        f"completed_trials={completed}", f"successes={successes}", f"failures={completed - successes}",
        f"success_rate={summary['success_rate']:.6f}",
        f"wilson_95_interval=[{interval[0]:.6f}, {interval[1]:.6f}]",
        f"failure_reason_counts={json.dumps(reason_counts, ensure_ascii=False, sort_keys=True)}",
        f"mean_visual_confidence={summary['mean_visual_confidence']}", f"mean_lift_m={summary['mean_lift_m']}",
        f"minimum_successful_lift_m={summary['minimum_successful_lift_m']}",
        f"mean_hold_sim_sec={summary['mean_hold_sim_sec']}", f"mean_hold_wall_sec={summary['mean_hold_wall_sec']}",
        f"mean_cycle_wall_sec={summary['mean_cycle_wall_sec']}",
        f"frozen_config_sha256={summary['frozen_config_sha256']}",
    ]
    (results / "summary.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"DAY3_V5_FORMAL_50_COMPLETE={'PASS' if completed == 50 else 'INCOMPLETE'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
