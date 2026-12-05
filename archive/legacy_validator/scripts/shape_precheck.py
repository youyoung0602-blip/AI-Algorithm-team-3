"""Check every deposited interval before running the full collision simulation."""
from __future__ import annotations

import argparse
import csv
from dataclasses import asdict
from datetime import datetime, timezone
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from shapely import LineString
from waam_validator.config.loader import load_config
from waam_validator.constants import MODE_D
from waam_validator.provenance import input_signature
from waam_validator.shape.deposition import build_deposited_layers
from waam_validator.shape.layer_index import determine_layer_index
from waam_validator.shape.metrics import compute_shape_metrics
from waam_validator.shape.polygon_utils import empty_polygon, normalize_polygon
from waam_validator.shape.target import (
    determine_evaluation_layers, load_target_mesh, slice_target_layers,
    validate_coordinate_consistency,
)
from waam_validator.trajectory.loader import load_trajectory_csv
from waam_validator.trajectory.validator import validate_trajectory_set


def interval_diagnostics(trajectories, targets, config):
    """Yield every D interval; overlap areas are diagnostic, never summed as volume."""
    settings = config.shape_validation
    for robot in trajectories.robots:
        for index, mode in enumerate(robot.mode[:-1]):
            if int(mode) != int(MODE_D):
                continue
            start = robot.xyz_mm[index].astype(float)
            end = robot.xyz_mm[index + 1].astype(float)
            layer = determine_layer_index(float((start[2] + end[2]) / 2), config)
            target = targets.get(layer, empty_polygon())
            bead = normalize_polygon(
                LineString([start[:2], end[:2]]).buffer(
                    config.process.bead_width_mm / 2,
                    quad_segs=settings.polygon_buffer_resolution,
                    cap_style="round", join_style="round",
                ), settings.polygon_snap_tolerance_mm, settings.area_epsilon_mm2,
            )
            outside = float(bead.difference(target).area)
            yield {
                "robot_id": robot.robot_id,
                "interval_index": index,
                "start_s": float(robot.time_s[index]),
                "end_s": float(robot.time_s[index + 1]),
                "layer_index": layer,
                **{f"start_{axis}_mm": float(start[i]) for i, axis in enumerate("xyz")},
                **{f"end_{axis}_mm": float(end[i]) for i, axis in enumerate("xyz")},
                "bead_area_mm2": float(bead.area),
                "outside_target_area_mm2": outside,
                "outside_bead_ratio": outside / bead.area if bead.area else 0.0,
                "has_overfill": outside > settings.area_epsilon_mm2,
            }


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = None
        for row in rows:
            if writer is None:
                writer = csv.DictWriter(handle, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)


def write_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                    encoding="utf-8")


def run_precheck(input_dir: Path, output_dir: Path):
    """Create a fresh report directory. PASS covers shape and input/process checks only."""
    input_dir = input_dir.resolve()
    output_dir = output_dir.resolve()
    # A fresh directory prevents stale PASS reports and preserves previous artifacts.
    output_dir.mkdir(parents=True, exist_ok=False)
    try:
        signature = input_signature(input_dir)
        config = load_config(input_dir / "config.yaml")
        trajectories = load_trajectory_csv(input_dir / "trajectory.csv", config)
        messages = validate_trajectory_set(trajectories, config)
        mesh = load_target_mesh(input_dir / "target.stl", config, messages)
        validate_coordinate_consistency(trajectories, mesh, config)
        print("Building geometry from all deposition intervals...", flush=True)
        deposited = build_deposited_layers(trajectories, config)
        targets = slice_target_layers(
            mesh, determine_evaluation_layers(mesh, deposited, config), config, messages,
        )
        shape, layers = compute_shape_metrics(
            deposited, targets, config, target_mesh_volume_mm3=float(abs(mesh.volume)),
        )
        write_csv(output_dir / "layer_metrics.csv", (asdict(layer) for layer in layers))
        print("Checking bead boundaries for every deposition interval...", flush=True)
        counts = {"deposition_intervals": 0, "intervals_with_overfill": 0}

        def counted_intervals():
            for row in interval_diagnostics(trajectories, targets, config):
                counts["deposition_intervals"] += 1
                counts["intervals_with_overfill"] += int(row["has_overfill"])
                yield row

        write_csv(output_dir / "interval_metrics.csv", counted_intervals())
        if signature != input_signature(input_dir):
            raise RuntimeError("Input files changed during precheck; run again.")
        reasons = [issue.display() for issue in messages.violations]
        limits = config.shape_validation
        for name, value, limit, failed in (
            ("coverage", shape.coverage, limits.minimum_overall_coverage,
             shape.coverage < limits.minimum_overall_coverage),
            ("overfill_ratio", shape.overfill_ratio, limits.maximum_overall_overfill_ratio,
             shape.overfill_ratio > limits.maximum_overall_overfill_ratio),
            ("iou", shape.iou, limits.minimum_overall_iou,
             shape.iou < limits.minimum_overall_iou),
            ("failed_layer_ratio", shape.failed_layer_ratio, limits.maximum_failed_layer_ratio,
             shape.failed_layer_ratio > limits.maximum_failed_layer_ratio),
        ):
            if failed:
                reasons.append(f"{name}={value:.6f}, threshold={limit:.6f}")
        result = {
            "status": "PASS" if shape.passed and not messages.violations else "FAIL",
            "scope": "all deposition intervals; nominal shape and input/process validation",
            "collision_checked": False,
            "reach_checked": False,
            "input_directory": str(input_dir), "inputs": signature,
            "config": config.model_dump(mode="json"),
            "shape": asdict(shape), **counts,
            "failure_reasons": reasons,
            "issues": [asdict(issue) for issue in messages.violations + messages.warnings],
        }
        write_json(output_dir / "summary.json", result)
        return result
    except Exception as exc:
        write_json(output_dir / "summary.json", {
            "status": "ERROR", "error_type": type(exc).__name__, "message": str(exc),
            "collision_checked": False, "reach_checked": False,
        })
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True,
                        help="Directory containing config.yaml, trajectory.csv and target.stl")
    parser.add_argument("--output", type=Path, help="New output directory (must not exist)")
    args = parser.parse_args()
    output = args.output or args.input / (
        "shape_precheck_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    )
    try:
        result = run_precheck(args.input, output)
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    print(f"{result['status']}: {output.resolve()}")
    for reason in result["failure_reasons"]:
        print(reason)
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
