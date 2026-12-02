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
TUNING_RANDOM_SEEDS = 3
PRM_SAMPLE_SWEEP = (200, 500, 1000)
PRM_NEIGHBOR_SWEEP = (10, 20, 30)
RRT_STEP_SWEEP = (10.0, 25.0, 50.0)
RRT_ITERATION_SWEEP = (5_000, 20_000, 50_000)
PRM_REUSE_SAMPLES = 500
PRM_REUSE_NEIGHBORS = 20
PRM_REUSE_QUERIES = 5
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
    "resolution", "random_seed", "query_index", "roadmap_reused",
    "status", "execution_time_ms",
    "roadmap_build_ms", "query_ms", "path_length", "explored_nodes",
    "roadmap_nodes", "query_nodes", "collision_checks",
    "additional_memory_bytes", "roadmap_memory_bytes", "query_memory_bytes",
    "path_validation", "json_file", "compiler", "compile_flags",
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mode", choices=("small", "full", "tune"), default="small",
        help="small validation, parameter tuning, or full evaluation",
    )
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--binary", type=Path, default=ROOT / "src" / "benchmark.out")
    parser.add_argument("--compiler", default="gcc")
    parser.add_argument("--compile-flags", default="-std=c17 -Wall -Wextra -O2")
    parser.add_argument("--time-limit-ms", type=float, default=DEFAULT_TIME_LIMIT_MS)
    parser.add_argument("--map-seed", type=int)
    parser.add_argument("--algorithm-seed", type=int)
    parser.add_argument("--resume", action="store_true")
    parser.add_argument("--reuse-queries", type=int, default=PRM_REUSE_QUERIES)
    parser.add_argument("--rrt-step-size", type=float, default=DEFAULT_RRT_STEP_SIZE)
    parser.add_argument(
        "--rrt-max-iterations", type=int, default=DEFAULT_RRT_MAX_ITERATIONS
    )
    parser.add_argument("--prm-samples", type=int, default=DEFAULT_PRM_SAMPLES)
    parser.add_argument("--prm-neighbors", type=int, default=DEFAULT_PRM_NEIGHBORS)
    args = parser.parse_args()
    if args.map_seed is None:
        args.map_seed = 1001 if args.mode == "tune" else 1
    if args.algorithm_seed is None:
        args.algorithm_seed = 10001 if args.mode == "tune" else 1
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
    if args.reuse_queries <= 0:
        parser.error("--reuse-queries must be positive")
    if args.resume and args.output_dir is None:
        parser.error("--resume requires --output-dir")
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


def validate_visualization(
    document: dict[str, Any],
    algorithm: str,
    query_index: int | None = None,
) -> bool:
    map_data = document["map"]
    result = next(
        run for run in document["runs"]
        if run["algorithm"] == algorithm
        and run.get("query_index") == query_index
    )
    path = result["path"]
    start = result.get("start", map_data["start"])
    goal = result.get("goal", map_data["goal"])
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
        "algorithm", "map_kind", "target_density_percent", "resolution",
        "parameters", "roadmap_reused",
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
        writer = csv.DictWriter(
            output, fieldnames=fieldnames, lineterminator="\n"
        )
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
        csv.DictWriter(
            output, fieldnames=CSV_FIELDS, lineterminator="\n"
        ).writerow(row)


def job_parameters(job: dict[str, Any]) -> str:
    if job["algorithm"] == "astar":
        return f"resolution={job['resolution']}"
    if job["algorithm"] == "rrt":
        return (
            f"step_size={job['step_size']:g};"
            f"max_iterations={job['max_iterations']}"
        )
    if job["algorithm"] == "prm":
        return f"samples={job['samples']};neighbors={job['neighbors']}"
    return (
        f"samples={job['samples']};neighbors={job['neighbors']};"
        f"reuse_queries={job['reuse_queries']}"
    )


def plan_for_map(args: argparse.Namespace, mode: str) -> tuple[
    tuple[int, ...], tuple[int, ...], int, tuple[int, ...], int
]:
    if mode == "small":
        return MAP_KINDS, (20,), 1, (100,), 3
    if mode == "tune":
        return MAP_KINDS, (20,), 1, ASTAR_RESOLUTIONS, TUNING_RANDOM_SEEDS
    return MAP_KINDS, SUPPORTED_DENSITIES, DEFAULT_MAP_COUNT, ASTAR_RESOLUTIONS, DEFAULT_RANDOM_SEEDS


def make_jobs(args: argparse.Namespace, mode: str) -> list[dict[str, Any]]:
    jobs: list[dict[str, Any]] = []
    if mode == "tune":
        jobs.extend({"algorithm": "astar", "resolution": resolution}
                    for resolution in ASTAR_RESOLUTIONS)
        for offset in range(TUNING_RANDOM_SEEDS):
            seed = args.algorithm_seed + offset
            for samples in PRM_SAMPLE_SWEEP:
                for neighbors in PRM_NEIGHBOR_SWEEP:
                    jobs.append({
                        "algorithm": "prm", "samples": samples,
                        "neighbors": neighbors, "seed": seed,
                    })
            for step_size in RRT_STEP_SWEEP:
                for max_iterations in RRT_ITERATION_SWEEP:
                    jobs.append({
                        "algorithm": "rrt", "step_size": step_size,
                        "max_iterations": max_iterations, "seed": seed,
                    })
            jobs.append({
                "algorithm": "prm_reuse", "samples": PRM_REUSE_SAMPLES,
                "neighbors": PRM_REUSE_NEIGHBORS, "reuse_queries": args.reuse_queries,
                "seed": seed,
            })
        return jobs

    _, _, _, resolutions, random_seed_count = plan_for_map(args, mode)
    jobs.extend({"algorithm": "astar", "resolution": resolution}
                for resolution in resolutions)
    for offset in range(random_seed_count):
        seed = args.algorithm_seed + offset
        jobs.extend((
            {
                "algorithm": "rrt", "step_size": args.rrt_step_size,
                "max_iterations": args.rrt_max_iterations, "seed": seed,
            },
            {
                "algorithm": "prm", "samples": args.prm_samples,
                "neighbors": args.prm_neighbors, "seed": seed,
            },
        ))
    return jobs


def rows_for_job(
    rows: list[dict[str, str]], map_id: str, job: dict[str, Any]
) -> list[dict[str, str]]:
    parameters = job_parameters(job)
    seed = "" if job["algorithm"] == "astar" else str(job["seed"])
    resolution = "" if job["algorithm"] != "astar" else str(job["resolution"])
    return [
        row for row in rows
        if row["map_id"] == map_id
        and row["algorithm"] == job["algorithm"]
        and row["parameters"] == parameters
        and row["resolution"] == resolution
        and row["random_seed"] == seed
    ]


def read_csv_rows(raw_csv: Path) -> list[dict[str, str]]:
    if not raw_csv.exists():
        return []
    with raw_csv.open(newline="", encoding="utf-8") as source:
        return list(csv.DictReader(source))


def write_csv_rows(raw_csv: Path, rows: list[dict[str, str]]) -> None:
    with raw_csv.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(
            output, fieldnames=CSV_FIELDS, lineterminator="\n"
        )
        writer.writeheader()
        writer.writerows(rows)


def run_benchmark(args: argparse.Namespace) -> tuple[Path, bool]:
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
    kinds, densities, map_count, resolutions, random_seed_count = plan_for_map(
        args, args.mode
    )

    build_if_needed(args.binary, args.compiler, args.compile_flags)
    compiler_info = subprocess.run(
        [*shlex.split(args.compiler), "--version"],
        check=True, capture_output=True, text=True,
    ).stdout.splitlines()[0]
    run_signature = {
        "mode": args.mode,
        "map_seed": args.map_seed,
        "algorithm_seed": args.algorithm_seed,
        "time_limit_ms": args.time_limit_ms,
        "rrt_step_size": args.rrt_step_size,
        "rrt_max_iterations": args.rrt_max_iterations,
        "prm_samples": args.prm_samples,
        "prm_neighbors": args.prm_neighbors,
        "reuse_queries": args.reuse_queries,
        "parameter_sweep": (
            {
                "prm_samples": list(PRM_SAMPLE_SWEEP),
                "prm_neighbors": list(PRM_NEIGHBOR_SWEEP),
                "rrt_step_size": list(RRT_STEP_SWEEP),
                "rrt_max_iterations": list(RRT_ITERATION_SWEEP),
                "reuse_samples": PRM_REUSE_SAMPLES,
                "reuse_neighbors": PRM_REUSE_NEIGHBORS,
            } if args.mode == "tune" else None
        ),
        "compiler": args.compiler,
        "compile_flags": args.compile_flags,
    }
    if args.resume:
        if not config_json.exists() or not raw_csv.exists():
            raise FileNotFoundError("--resume requires existing experiment.json and results.csv")
        previous_config = json.loads(config_json.read_text(encoding="utf-8"))
        if previous_config.get("run_signature") != run_signature:
            raise ValueError("resume settings differ from the existing experiment")
        experiment_id = previous_config["experiment_id"]
        raw_rows = read_csv_rows(raw_csv)
    else:
        if raw_csv.exists():
            raise FileExistsError(
                f"{raw_csv} already exists; choose a new output directory or use --resume"
            )
        experiment_id = f"{args.mode}-{timestamp}"
        raw_csv.write_text("", encoding="utf-8")
        raw_rows = []

    rng = random.Random(args.map_seed ^ 0xB3C4_5D6E)
    jobs_per_map = make_jobs(args, args.mode)
    map_instances = len(kinds) * len(densities) * map_count
    planned_rows = map_instances * sum(
        job.get("reuse_queries", 1) if job["algorithm"] == "prm_reuse" else 1
        for job in jobs_per_map
    )
    planned_invocations = map_instances * len(jobs_per_map)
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
        "map_seed_first": args.map_seed,
        "algorithm_seed_first": args.algorithm_seed,
        "time_limit_ms": args.time_limit_ms,
        "run_signature": run_signature,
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
        "parameter_sweep": {
            "prm_samples": list(PRM_SAMPLE_SWEEP) if args.mode == "tune" else [],
            "prm_neighbors": list(PRM_NEIGHBOR_SWEEP) if args.mode == "tune" else [],
            "rrt_step_size": list(RRT_STEP_SWEEP) if args.mode == "tune" else [],
            "rrt_max_iterations": list(RRT_ITERATION_SWEEP)
            if args.mode == "tune" else [],
            "tuning_map_seed_range": (
                [args.map_seed, args.map_seed + len(kinds) - 1]
                if args.mode == "tune" else None
            ),
            "tuning_algorithm_seed_range": (
                [args.algorithm_seed,
                 args.algorithm_seed + TUNING_RANDOM_SEEDS - 1]
                if args.mode == "tune" else None
            ),
            "prm_reuse": {
                "samples": PRM_REUSE_SAMPLES,
                "neighbors": PRM_REUSE_NEIGHBORS,
                "queries_per_roadmap": args.reuse_queries,
            } if args.mode == "tune" else None,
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
    if not args.resume:
        config_json.write_text(
            json.dumps(config, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
    if args.resume:
        config["created_utc"] = previous_config["created_utc"]

    interrupted = False
    for kind_index, kind in enumerate(kinds):
        for density in densities:
            for map_index in range(map_count):
                map_seed = (
                    args.map_seed + kind_index + map_index
                    if args.mode == "tune" else args.map_seed + map_index
                )
                map_data = generate_map(kind, density, map_seed)
                map_id = f"{kind}_{density:02d}_{map_index + 1:03d}"
                map_file = maps_dir / f"{map_id}_seed_{map_seed}.map"
                write_map(map_data, map_file)
                map_files.append(str(map_file))
                jobs = list(jobs_per_map)
                rng.shuffle(jobs)

                for job in jobs:
                    algorithm = job["algorithm"]
                    parameters = job_parameters(job)
                    seed = job.get("seed")
                    resolution = job.get("resolution")
                    run_seed = args.algorithm_seed if seed is None else seed
                    suffix = "na" if seed is None else str(seed)
                    params_slug = parameters.replace(";", "_").replace("=", "")
                    json_file = visualizations_dir / (
                        f"{map_id}_{algorithm}_{params_slug}_seed_{suffix}.json"
                    )
                    expected_rows = (
                        job.get("reuse_queries", 1)
                        if algorithm == "prm_reuse" else 1
                    )
                    matching_rows = rows_for_job(raw_rows, map_id, job)
                    expected_query_indices = (
                        set(range(expected_rows))
                        if algorithm == "prm_reuse" else {None}
                    )
                    existing_indices = {
                        int(row["query_index"]) if row["query_index"] else None
                        for row in matching_rows
                    }
                    is_complete = (
                        expected_query_indices.issubset(existing_indices)
                        and json_file.is_file()
                    )
                    if is_complete:
                        continue
                    if matching_rows:
                        raw_rows = [
                            row for row in raw_rows if row not in matching_rows
                        ]
                        write_csv_rows(raw_csv, raw_rows)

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
                        "--step-size", str(job.get("step_size", args.rrt_step_size)),
                        "--max-iterations", str(job.get(
                            "max_iterations", args.rrt_max_iterations
                        )),
                        "--samples", str(job.get("samples", args.prm_samples)),
                        "--neighbors", str(job.get("neighbors", args.prm_neighbors)),
                        "--compiler", compiler_info,
                        "--compile-flags", args.compile_flags,
                    ]
                    if resolution is not None:
                        command.extend(("--resolution", str(resolution)))
                    if algorithm == "prm_reuse":
                        command.extend((
                            "--reuse-queries", str(job["reuse_queries"]),
                        ))
                        command[command.index("prm_reuse")] = "prm-reuse"
                    try:
                        process = subprocess.run(
                            command, cwd=ROOT, capture_output=True, text=True
                        )
                    except KeyboardInterrupt:
                        interrupted = True
                        break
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
                    raw_rows = read_csv_rows(raw_csv)
                if interrupted:
                    break
            if interrupted:
                break

    # Validate each reported success in Python using its serialized geometry.
    raw_rows = read_csv_rows(raw_csv)
    successful_runs = 0
    invalid_paths = 0
    timeout_runs = 0
    for row in raw_rows:
        if row["status"] == "success":
            json_path = Path(row["json_file"])
            query_index = (
                int(row["query_index"]) if row.get("query_index") else None
            )
            try:
                document = json.loads(json_path.read_text(encoding="utf-8"))
                valid_path = validate_visualization(
                    document, row["algorithm"], query_index
                )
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
    write_csv_rows(raw_csv, raw_rows)

    config["map_files"] = map_files
    config["planned_rows"] = planned_rows
    config["planned_invocations"] = planned_invocations
    config["recorded_rows"] = len(raw_rows)
    config["successful_runs"] = successful_runs
    config["timeout_runs"] = timeout_runs
    config["invalid_paths"] = invalid_paths
    config["last_updated_utc"] = dt.datetime.now(dt.timezone.utc).isoformat()
    config_json.write_text(
        json.dumps(config, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    write_summary(raw_csv, summary_csv, args.time_limit_ms)
    print(f"Raw results: {raw_csv}")
    print(f"Summary: {summary_csv}")
    print(f"Experiment metadata: {config_json}")
    print(
        f"Recorded {len(raw_rows)}/{planned_rows} rows "
        f"({planned_invocations} planned invocations): "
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
    return output_dir, not interrupted


def main() -> int:
    args = parse_args()
    _, completed = run_benchmark(args)
    return 0 if completed else 130


if __name__ == "__main__":
    raise SystemExit(main())
