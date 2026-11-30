#!/usr/bin/env python3
"""Run reproducible A*, RRT, and PRM comparisons and summarize CSV results."""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import math
import platform
import random
import shlex
import statistics
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from scripts.generate_maps import MAP_KINDS, SUPPORTED_DENSITIES, generate_map, write_map

ASTAR_RESOLUTIONS = (50, 100, 200, 400)
DEFAULT_RRT_STEP_SIZE = 25.0
DEFAULT_RRT_MAX_ITERATIONS = 20_000
DEFAULT_PRM_SAMPLES = 400
DEFAULT_PRM_NEIGHBORS = 12
DEFAULT_RANDOM_SEEDS = 10
DEFAULT_MAP_COUNT = 30
DEFAULT_TIME_LIMIT_MS = 5000.0
PARAMETER_RATIONALE = {
    "rrt": {
        "step_size": (
            "25 map units (2.5 generator cells) balances progress with "
            "collision-checked passage through narrow corridors."
        ),
        "max_iterations": (
            "20,000 sample attempts provides a reproducible work ceiling; "
            "the independent 5-second limit remains authoritative."
        ),
    },
    "prm": {
        "samples": (
            "400 free-space samples provide roadmap coverage while keeping "
            "the exhaustive neighbor and collision work practical under 5 seconds."
        ),
        "neighbors": (
            "12 nearest neighbors gives a moderately connected roadmap without "
            "making each node's collision-check cost excessive."
        ),
    },
}

CSV_FIELDS = (
    "experiment_id", "map_id", "map_file", "map_kind",
    "target_density_percent", "actual_density_percent", "width", "height",
    "start_x", "start_y", "goal_x", "goal_y", "algorithm", "parameters",
    "resolution", "random_seed", "status", "execution_time_ms",
    "roadmap_build_ms", "query_ms", "path_length", "explored_nodes",
    "roadmap_nodes", "query_nodes", "collision_checks",
    "additional_memory_bytes", "roadmap_memory_bytes", "query_memory_bytes",
    "path_validation", "json_file", "compiler", "compile_flags",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("small", "full"), default="small")
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--binary", type=Path, default=ROOT / "src" / "benchmark.out")
    parser.add_argument("--compiler", default="gcc")
    parser.add_argument("--compile-flags", default="-std=c17 -Wall -Wextra -O2")
    parser.add_argument("--time-limit-ms", type=float, default=DEFAULT_TIME_LIMIT_MS)
    parser.add_argument("--map-seed", type=int, default=1)
    parser.add_argument("--algorithm-seed", type=int, default=1)
    parser.add_argument("--rrt-step-size", type=float, default=DEFAULT_RRT_STEP_SIZE)
    parser.add_argument(
        "--rrt-max-iterations", type=int, default=DEFAULT_RRT_MAX_ITERATIONS
    )
    parser.add_argument("--prm-samples", type=int, default=DEFAULT_PRM_SAMPLES)
    parser.add_argument("--prm-neighbors", type=int, default=DEFAULT_PRM_NEIGHBORS)
    args = parser.parse_args()
    if not math.isfinite(args.time_limit_ms) or not 0 < args.time_limit_ms <= 5000:
        parser.error("--time-limit-ms must be in (0, 5000]")
    if args.map_seed < 0 or args.map_seed + 29 > (1 << 64) - 1:
        parser.error("--map-seed must leave room for the requested map seeds")
    if args.algorithm_seed < 0 or args.algorithm_seed + 9 > (1 << 64) - 1:
        parser.error("--algorithm-seed must leave room for ten random seeds")
    if (
        not math.isfinite(args.rrt_step_size)
        or args.rrt_step_size <= 0
        or args.rrt_max_iterations <= 0
    ):
        parser.error("RRT parameters must be positive")
    if args.prm_samples <= 0 or not 1 <= args.prm_neighbors <= args.prm_samples:
        parser.error("PRM requires samples > 0 and neighbors in [1, samples]")
    return args


def point_collides(point: list[float], obstacles: list[list[float]]) -> bool:
    x, y = point
    return any(
        min_x <= x <= max_x and min_y <= y <= max_y
        for min_x, min_y, max_x, max_y in obstacles
    )


def segment_collides(
    start: list[float], end: list[float], obstacles: list[list[float]]
) -> bool:
    """Independently check closed segment/AABB intersections by clipping."""
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    for min_x, min_y, max_x, max_y in obstacles:
        lower = 0.0
        upper = 1.0
        for p, q in (
            (-dx, start[0] - min_x),
            (dx, max_x - start[0]),
            (-dy, start[1] - min_y),
            (dy, max_y - start[1]),
        ):
            if p == 0:
                if q < 0:
                    break
                continue
            ratio = q / p
            if p < 0:
                if ratio > upper:
                    break
                lower = max(lower, ratio)
            else:
                if ratio < lower:
                    break
                upper = min(upper, ratio)
        else:
            return True
    return False


def validate_visualization(document: dict[str, Any], algorithm: str) -> bool:
    map_data = document["map"]
    result = next(
        run for run in document["runs"] if run["algorithm"] == algorithm
    )
    path = result["path"]
    start = map_data["start"]
    goal = map_data["goal"]
    obstacles = map_data["obstacles"]
    width = map_data["width"]
    height = map_data["height"]
    if len(path) < 2 or path[0] != start or path[-1] != goal:
        return False
    for point in path:
        if not (0 <= point[0] <= width and 0 <= point[1] <= height):
            return False
        if point_collides(point, obstacles):
            return False
    return all(
        not segment_collides(first, second, obstacles)
        for first, second in zip(path, path[1:])
    )


def mean_std(values: list[float]) -> tuple[str | float, str | float]:
    if not values:
        return "", ""
    average: str | float = statistics.fmean(values)
    deviation: str | float = statistics.stdev(values) if len(values) > 1 else ""
    return average, deviation


def write_summary(raw_csv: Path, summary_csv: Path, time_limit_ms: float) -> None:
    with raw_csv.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    grouping_fields = (
        "algorithm", "map_kind", "target_density_percent", "resolution", "parameters"
    )
    groups: dict[tuple[str, ...], list[dict[str, str]]] = {}
    for row in rows:
        groups.setdefault(tuple(row[field] for field in grouping_fields), []).append(row)

    metrics = (
        ("execution_time_ms", "execution_time_ms"),
        ("additional_memory_bytes", "additional_memory_bytes"),
        ("explored_nodes", "explored_nodes"),
        ("collision_checks", "collision_checks"),
        ("path_length", "path_length"),
        ("roadmap_build_ms", "roadmap_build_ms"),
        ("query_ms", "query_ms"),
        ("roadmap_nodes", "roadmap_nodes"),
        ("query_nodes", "query_nodes"),
    )
    fieldnames = [
        *grouping_fields, "runs", "successes", "success_rate",
        "timeout_limited_time_mean_ms", "timeout_limited_time_stddev_ms",
    ]
    for _, label in metrics:
        fieldnames.extend((f"{label}_mean", f"{label}_stddev", f"{label}_count"))

    with summary_csv.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=fieldnames)
        writer.writeheader()
        for group_key, group_rows in sorted(groups.items()):
            successes = [row for row in group_rows if row["status"] == "success"]
            limited_times = []
            for row in group_rows:
                value = row["execution_time_ms"]
                if value:
                    observed = float(value)
                    limited_times.append(
                        time_limit_ms if row["status"] == "timeout"
                        else observed
                    )
            limited_mean, limited_std = mean_std(limited_times)
            summary: dict[str, Any] = dict(zip(grouping_fields, group_key))
            summary.update({
                "runs": len(group_rows),
                "successes": len(successes),
                "success_rate": len(successes) / len(group_rows),
                "timeout_limited_time_mean_ms": limited_mean,
                "timeout_limited_time_stddev_ms": limited_std,
            })
            for source_field, label in metrics:
                selected_rows = (
                    successes if source_field == "path_length" else group_rows
                )
                values = [
                    float(row[source_field]) for row in selected_rows
                    if row[source_field] != ""
                ]
                average, deviation = mean_std(values)
                summary[f"{label}_mean"] = average
                summary[f"{label}_stddev"] = deviation
                summary[f"{label}_count"] = len(values)
            writer.writerow(summary)


def build_if_needed(binary: Path, compiler: str, flags: str) -> None:
    relative_binary = binary.resolve().relative_to(ROOT)
    subprocess.run(
        [
            "make", "-B", f"CC={compiler}", f"CFLAGS={flags}",
            relative_binary.as_posix(),
        ],
        cwd=ROOT,
        check=True,
    )


def append_runner_error(
    raw_csv: Path,
    *,
    experiment_id: str,
    map_id: str,
    map_file: Path,
    map_data: Any,
    algorithm: str,
    parameters: str,
    resolution: str,
    seed: str,
    json_file: Path,
    compiler: str,
    compile_flags: str,
) -> None:
    row: dict[str, Any] = {field: "" for field in CSV_FIELDS}
    row.update({
        "experiment_id": experiment_id,
        "map_id": map_id,
        "map_file": str(map_file),
        "map_kind": map_data.kind,
        "target_density_percent": map_data.target_density_percent,
        "actual_density_percent": map_data.actual_density_percent,
        "width": map_data.width,
        "height": map_data.height,
        "start_x": map_data.start[0],
        "start_y": map_data.start[1],
        "goal_x": map_data.goal[0],
        "goal_y": map_data.goal[1],
        "algorithm": algorithm,
        "parameters": parameters,
        "resolution": resolution,
        "random_seed": seed,
        "status": "execution_error",
        "path_validation": "not_applicable",
        "json_file": str(json_file),
        "compiler": compiler,
        "compile_flags": compile_flags,
    })
    with raw_csv.open("a", newline="", encoding="utf-8") as output:
        csv.DictWriter(output, fieldnames=CSV_FIELDS).writerow(row)


def run_benchmark(args: argparse.Namespace) -> Path:
    timestamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    output_dir = (
        args.output_dir.resolve()
        if args.output_dir is not None
        else ROOT / "benchmark-results" / f"{args.mode}-{timestamp}"
    )
    maps_dir = output_dir / "maps"
    visualizations_dir = output_dir / "visualizations"
    maps_dir.mkdir(parents=True, exist_ok=True)
    visualizations_dir.mkdir(parents=True, exist_ok=True)
    raw_csv = output_dir / "results.csv"
    summary_csv = output_dir / "summary.csv"
    config_json = output_dir / "experiment.json"
    raw_csv.write_text("", encoding="utf-8")

    if args.mode == "small":
        kinds = MAP_KINDS
        densities = (20,)
        map_count = 1
        resolutions = (100,)
        random_seed_count = 3
    else:
        kinds = MAP_KINDS
        densities = SUPPORTED_DENSITIES
        map_count = DEFAULT_MAP_COUNT
        resolutions = ASTAR_RESOLUTIONS
        random_seed_count = DEFAULT_RANDOM_SEEDS

    build_if_needed(args.binary, args.compiler, args.compile_flags)
    compiler_info = subprocess.run(
        [*shlex.split(args.compiler), "--version"],
        check=True, capture_output=True, text=True,
    ).stdout.splitlines()[0]
    experiment_id = f"{args.mode}-{timestamp}"
    rng = random.Random(args.map_seed ^ 0xB3C4_5D6E)
    planned_runs = 0
    successful_runs = 0
    invalid_paths = 0
    timeout_runs = 0
    map_files: list[str] = []

    config = {
        "format_version": 1,
        "experiment_id": experiment_id,
        "mode": args.mode,
        "created_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "map_size": [1000, 1000],
        "map_kinds": list(kinds),
        "densities_percent": list(densities),
        "maps_per_condition": map_count,
        "astar_resolutions": list(resolutions),
        "random_seeds_per_map": random_seed_count,
        "random_seed_first": args.algorithm_seed,
        "time_limit_ms": args.time_limit_ms,
        "rrt": {
            "step_size": args.rrt_step_size,
            "max_iterations": args.rrt_max_iterations,
            "rationale": PARAMETER_RATIONALE["rrt"],
        },
        "prm": {
            "samples": args.prm_samples,
            "neighbors": args.prm_neighbors,
            "rationale": PARAMETER_RATIONALE["prm"],
        },
        "compiler": compiler_info,
        "compile_command": [
            "make", "-B", f"CC={args.compiler}",
            f"CFLAGS={args.compile_flags}", "src/benchmark.out",
        ],
        "compile_flags": args.compile_flags,
        "python": sys.version,
        "platform": platform.platform(),
        "outputs": {
            "raw_csv": str(raw_csv),
            "summary_csv": str(summary_csv),
        },
    }

    for kind in kinds:
        for density in densities:
            for map_index in range(map_count):
                map_seed = args.map_seed + map_index
                map_data = generate_map(kind, density, map_seed)
                map_id = f"{kind}_{density:02d}_{map_index + 1:03d}"
                map_file = maps_dir / f"{map_id}_seed_{map_seed}.map"
                write_map(map_data, map_file)
                map_files.append(str(map_file))
                jobs: list[tuple[str, int | None, int | None]] = []
                jobs.extend(("astar", resolution, None) for resolution in resolutions)
                for seed_offset in range(random_seed_count):
                    seed = args.algorithm_seed + seed_offset
                    jobs.append(("rrt", None, seed))
                    jobs.append(("prm", None, seed))
                rng.shuffle(jobs)

                for job_index, (algorithm, resolution, seed) in enumerate(jobs):
                    planned_runs += 1
                    run_seed = args.algorithm_seed if seed is None else seed
                    suffix = "na" if seed is None else str(seed)
                    json_file = visualizations_dir / (
                        f"{map_id}_{algorithm}_seed_{suffix}.json"
                    )
                    parameters = (
                        f"resolution={resolution}" if algorithm == "astar"
                        else (
                            f"step_size={args.rrt_step_size};"
                            f"max_iterations={args.rrt_max_iterations}"
                            if algorithm == "rrt" else
                            f"samples={args.prm_samples};"
                            f"neighbors={args.prm_neighbors}"
                        )
                    )
                    command = [
                        str(args.binary.resolve()),
                        "--map", str(map_file.resolve()),
                        "--map-id", map_id,
                        "--experiment-id", experiment_id,
                        "--algorithm", algorithm,
                        "--csv", str(raw_csv.resolve()),
                        "--json", str(json_file.resolve()),
                        "--time-limit-ms", str(args.time_limit_ms),
                        "--seed", str(run_seed),
                        "--step-size", str(args.rrt_step_size),
                        "--max-iterations", str(args.rrt_max_iterations),
                        "--samples", str(args.prm_samples),
                        "--neighbors", str(args.prm_neighbors),
                        "--compiler", compiler_info,
                        "--compile-flags", args.compile_flags,
                    ]
                    if resolution is not None:
                        command.extend(("--resolution", str(resolution)))
                    process = subprocess.run(
                        command, cwd=ROOT, capture_output=True, text=True
                    )
                    if process.stdout:
                        print(process.stdout, end="")
                    if process.returncode != 0:
                        print(
                            f"Runner failed for {map_id}/{algorithm}: "
                            f"{process.stderr.strip()}",
                            file=sys.stderr,
                        )
                        append_runner_error(
                            raw_csv,
                            experiment_id=experiment_id,
                            map_id=map_id,
                            map_file=map_file,
                            map_data=map_data,
                            algorithm=algorithm,
                            parameters=parameters,
                            resolution="" if resolution is None else str(resolution),
                            seed="" if algorithm == "astar" else str(run_seed),
                            json_file=json_file,
                            compiler=compiler_info,
                            compile_flags=args.compile_flags,
                        )
                        continue

    # Validate each reported success in Python using its serialized geometry.
    with raw_csv.open(newline="", encoding="utf-8") as source:
        raw_rows = list(csv.DictReader(source))
    for row in raw_rows:
        if row["status"] == "success":
            json_path = Path(row["json_file"])
            try:
                document = json.loads(json_path.read_text(encoding="utf-8"))
                valid_path = validate_visualization(document, row["algorithm"])
            except (OSError, ValueError, KeyError, StopIteration, TypeError):
                valid_path = False
            if valid_path:
                row["path_validation"] = "valid"
                successful_runs += 1
            else:
                row["status"] = "invalid_path"
                row["path_validation"] = "invalid"
                row["path_length"] = ""
                invalid_paths += 1
        if row["status"] == "timeout":
            timeout_runs += 1
    with raw_csv.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(raw_rows)

    config["map_files"] = map_files
    config["planned_runs"] = planned_runs
    config["recorded_rows"] = len(raw_rows)
    config["successful_runs"] = successful_runs
    config["timeout_runs"] = timeout_runs
    config["invalid_paths"] = invalid_paths
    config_json.write_text(
        json.dumps(config, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    write_summary(raw_csv, summary_csv, args.time_limit_ms)
    print(f"Raw results: {raw_csv}")
    print(f"Summary: {summary_csv}")
    print(f"Experiment metadata: {config_json}")
    print(
        f"Recorded {len(raw_rows)}/{planned_runs} runs: "
        f"{successful_runs} valid successes, {timeout_runs} timeouts, "
        f"{invalid_paths} invalid paths."
    )
    print("Default parameter rationale:")
    print(
        f"  RRT step_size={args.rrt_step_size}, "
        f"max_iterations={args.rrt_max_iterations}: "
        f"{PARAMETER_RATIONALE['rrt']['step_size']} "
        f"{PARAMETER_RATIONALE['rrt']['max_iterations']}"
    )
    print(
        f"  PRM samples={args.prm_samples}, neighbors={args.prm_neighbors}: "
        f"{PARAMETER_RATIONALE['prm']['samples']} "
        f"{PARAMETER_RATIONALE['prm']['neighbors']}"
    )
    return output_dir


def main() -> int:
    args = parse_args()
    run_benchmark(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
