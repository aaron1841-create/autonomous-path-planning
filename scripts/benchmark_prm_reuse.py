#!/usr/bin/env python3
"""Compare rebuilding a PRM roadmap with reusing it for repeated queries."""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import platform
import shlex
import subprocess
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from scripts.benchmark import CSV_FIELDS, validate_visualization

MAP_IDS = ("open_20_001", "narrow_20_001", "maze_20_001")
SEED_FIRST = 20_001
SEED_COUNT = 10
QUERY_COUNT = 5
SAMPLES = 1000
NEIGHBORS = 30


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--full-results",
        type=Path,
        default=ROOT / "benchmark-results/full-recommended-20261130-0502",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=ROOT / "benchmark-results/prm-reuse-20261130-0739",
    )
    parser.add_argument("--binary", type=Path, default=ROOT / "src/benchmark.out")
    parser.add_argument("--seed-first", type=int, default=SEED_FIRST)
    parser.add_argument("--seed-count", type=int, default=SEED_COUNT)
    parser.add_argument("--queries", type=int, default=QUERY_COUNT)
    args = parser.parse_args()
    if args.seed_first < 0 or args.seed_count <= 0 or args.queries <= 0:
        parser.error("seed and query counts must be positive (seed may be zero)")
    return args


def read_map_file(map_file: Path) -> tuple[str, int, float, list[float], list[float]]:
    lines = map_file.read_text(encoding="utf-8").splitlines()
    meta = lines[2].split()
    start = lines[-2].split()
    goal = lines[-1].split()
    return (
        meta[1],
        int(meta[2]),
        float(meta[3]),
        [float(start[1]), float(start[2])],
        [float(goal[1]), float(goal[2])],
    )


def run_command(
    *,
    binary: Path,
    map_file: Path,
    map_id: str,
    experiment_id: str,
    algorithm: str,
    seed: int,
    output_csv: Path,
    output_json: Path,
    queries: int,
) -> None:
    command = [
        str(binary),
        "--map", str(map_file),
        "--map-id", map_id,
        "--experiment-id", experiment_id,
        "--algorithm", algorithm,
        "--samples", str(SAMPLES),
        "--neighbors", str(NEIGHBORS),
        "--seed", str(seed),
        "--reuse-queries", str(queries),
        "--time-limit-ms", "5000",
        "--csv", str(output_csv),
        "--json", str(output_json),
    ]
    process = subprocess.run(
        command, cwd=ROOT, capture_output=True, text=True, check=False
    )
    if process.stdout:
        print(process.stdout, end="")
    if process.returncode:
        raise RuntimeError(
            f"Benchmark failed ({shlex.join(command)}): {process.stderr.strip()}"
        )


def read_single_result(csv_file: Path) -> dict[str, str]:
    with csv_file.open(newline="", encoding="utf-8") as source:
        rows = list(csv.DictReader(source))
    if len(rows) != 1:
        raise ValueError(f"Expected one fresh-roadmap row in {csv_file}")
    return rows[0]


def main() -> None:
    args = parse_args()
    full_results = args.full_results.resolve()
    output_dir = args.output_dir.resolve()
    binary = args.binary.resolve()
    if not binary.is_file():
        raise FileNotFoundError(f"Benchmark binary not found: {binary}")
    if output_dir.exists():
        raise FileExistsError(
            f"{output_dir} already exists; choose a new output directory"
        )
    if args.seed_first + args.seed_count - 1 > (1 << 64) - 1:
        raise ValueError("Seed range exceeds uint64")

    maps: dict[str, dict[str, Any]] = {}
    for map_id in MAP_IDS:
        candidates = sorted((full_results / "maps").glob(f"{map_id}_seed_*.map"))
        if len(candidates) != 1:
            raise FileNotFoundError(f"Expected one source map for {map_id}")
        map_file = candidates[0]
        kind, density, actual_density, start, goal = read_map_file(map_file)
        if density != 20:
            raise ValueError(f"{map_file} is not a 20% density map")
        maps[map_id] = {
            "path": map_file,
            "kind": kind,
            "target_density_percent": density,
            "actual_density_percent": actual_density,
            "start": start,
            "goal": goal,
        }

    output_dir.mkdir(parents=True)
    (output_dir / "visualizations").mkdir()
    experiment_id = "prm-reuse-comparison-" + dt.datetime.now(
        dt.timezone.utc
    ).strftime("%Y%m%dT%H%M%SZ")
    csv_path = output_dir / "results.csv"
    fieldnames = (
        "condition", "roadmap_seed", "comparison_query_index", *CSV_FIELDS
    )
    rows: list[dict[str, str]] = []

    for map_id, map_data in maps.items():
        map_file = map_data["path"]
        for seed in range(args.seed_first, args.seed_first + args.seed_count):
            reuse_csv = output_dir / "reuse-run.csv"
            reuse_json = (
                output_dir / "visualizations"
                / f"{map_id}_reuse_seed_{seed}.json"
            )
            run_command(
                binary=binary,
                map_file=map_file,
                map_id=map_id,
                experiment_id=experiment_id,
                algorithm="prm-reuse",
                seed=seed,
                output_csv=reuse_csv,
                output_json=reuse_json,
                queries=args.queries,
            )
            with reuse_csv.open(newline="", encoding="utf-8") as source:
                reuse_rows = list(csv.DictReader(source))
            reuse_csv.unlink()
            if len(reuse_rows) != args.queries:
                raise ValueError(
                    f"{map_id}, seed {seed}: expected {args.queries} reused rows"
                )
            reuse_document = json.loads(reuse_json.read_text(encoding="utf-8"))
            for row in reuse_rows:
                query_index = int(row["query_index"])
                if row["status"] == "success" and not validate_visualization(
                    reuse_document, "prm_reuse", query_index
                ):
                    row["status"] = "invalid_path"
                    row["path_validation"] = "invalid"
                    row["path_length"] = ""
                rows.append({
                    "condition": "reuse",
                    "roadmap_seed": str(seed),
                    "comparison_query_index": str(query_index),
                    **row,
                })

            for query_index in range(args.queries):
                fresh_csv = output_dir / "fresh-run.csv"
                fresh_json = (
                    output_dir / "visualizations"
                    / f"{map_id}_fresh_seed_{seed}_query_{query_index}.json"
                )
                run_command(
                    binary=binary,
                    map_file=map_file,
                    map_id=map_id,
                    experiment_id=experiment_id,
                    algorithm="prm",
                    seed=seed,
                    output_csv=fresh_csv,
                    output_json=fresh_json,
                    queries=1,
                )
                row = read_single_result(fresh_csv)
                fresh_csv.unlink()
                row["query_index"] = str(query_index)
                document = json.loads(fresh_json.read_text(encoding="utf-8"))
                if row["status"] == "success" and not validate_visualization(
                    document, "prm"
                ):
                    row["status"] = "invalid_path"
                    row["path_validation"] = "invalid"
                    row["path_length"] = ""
                rows.append({
                    "condition": "rebuild",
                    "roadmap_seed": str(seed),
                    "comparison_query_index": str(query_index),
                    **row,
                })

    with csv_path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    config = {
        "format_version": 1,
        "experiment_id": experiment_id,
        "created_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "algorithm": "PRM",
        "samples": SAMPLES,
        "neighbors": NEIGHBORS,
        "queries_per_roadmap": args.queries,
        "seed_first": args.seed_first,
        "seed_count": args.seed_count,
        "time_limit_ms": 5000,
        "paired_design": (
            "For each map and roadmap seed, both conditions use the same map, "
            "endpoints, sample count, neighbor count, and seed. Rebuild runs "
            "build a fresh roadmap for each query; reuse runs build once and "
            "query that roadmap repeatedly."
        ),
        "maps": {
            map_id: {
                "map_file": str(data["path"]),
                "kind": data["kind"],
                "target_density_percent": data["target_density_percent"],
                "actual_density_percent": data["actual_density_percent"],
                "start": data["start"],
                "goal": data["goal"],
            }
            for map_id, data in maps.items()
        },
        "rows": len(rows),
        "status_counts": {
            status: sum(row["status"] == status for row in rows)
            for status in sorted({row["status"] for row in rows})
        },
        "python": sys.version,
        "platform": platform.platform(),
        "benchmark_binary": str(binary),
        "raw_results": str(csv_path),
    }
    (output_dir / "experiment.json").write_text(
        json.dumps(config, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(f"Recorded {len(rows)} comparison queries in {csv_path}")


if __name__ == "__main__":
    main()
