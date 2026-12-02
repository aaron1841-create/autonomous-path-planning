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
from scripts.rectilinear_connectivity import (
    RectilinearConnectivity,
    deterministic_query_pairs,
    read_map,
)

SEED_FIRST = 20_001
SEED_COUNT = 10
QUERY_COUNT = 5
SAMPLES = 1000
NEIGHBORS = 30
MAPS_PER_KIND = 10
MAP_KINDS = ("open", "narrow", "maze")
LEGACY_MAP_IDS = ("open_20_001", "narrow_20_001", "maze_20_001")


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
    parser.add_argument("--maps-per-kind", type=int, default=MAPS_PER_KIND)
    parser.add_argument(
        "--legacy-same-endpoints",
        action="store_true",
        help="reproduce the earlier three-map experiment with repeated endpoints",
    )
    args = parser.parse_args()
    if (args.seed_first < 0 or args.seed_count <= 0 or args.queries <= 0 or
            args.maps_per_kind <= 0):
        parser.error("seed and query counts must be positive (seed may be zero)")
    return args


def write_query_pairs(path: Path, pairs: list[tuple[tuple[float, float],
                                                    tuple[float, float]]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(
        "".join(
            f"{start[0]:.17g} {start[1]:.17g} "
            f"{goal[0]:.17g} {goal[1]:.17g}\n"
            for start, goal in pairs
        ),
        encoding="ascii",
    )


def write_csv_file(
    path: Path, fieldnames: list[str], rows: list[dict[str, Any]]
) -> None:
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(
            output, fieldnames=fieldnames, lineterminator="\n"
        )
        writer.writeheader()
        writer.writerows(rows)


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
    query_pairs: Path,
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
        "--query-pairs", str(query_pairs),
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
    if args.legacy_same_endpoints:
        selected_maps = []
        for map_id in LEGACY_MAP_IDS:
            candidates = sorted(
                (full_results / "maps").glob(f"{map_id}_seed_*.map")
            )
            if len(candidates) != 1:
                raise FileNotFoundError(f"Expected one source map for {map_id}")
            selected_maps.append(candidates[0])
    else:
        selected_maps = []
        for kind in MAP_KINDS:
            candidates = sorted(
                (full_results / "maps").glob(f"{kind}_20_*_seed_*.map")
            )[:args.maps_per_kind]
            if len(candidates) != args.maps_per_kind:
                raise FileNotFoundError(
                    f"Expected {args.maps_per_kind} maps for {kind} at 20% density"
                )
            selected_maps.extend(candidates)
    for map_file in selected_maps:
        map_data = read_map(map_file)
        map_id = map_data.map_id
        if map_data.target_density_percent != 20:
            raise ValueError(f"{map_file} is not a 20% density map")
        connectivity = RectilinearConnectivity(map_data)
        original_pair = connectivity.classify(map_data.start, map_data.goal)
        if not original_pair.start_free or not original_pair.goal_free:
            raise ValueError(f"Invalid source endpoints in {map_file}")
        pair_seed = map_data.seed * 17 + map_data.target_density_percent
        pairs = (
            [(map_data.start, map_data.goal)] * args.queries
            if args.legacy_same_endpoints
            else deterministic_query_pairs(connectivity, args.queries, pair_seed)
        )
        for start, goal in pairs:
            result = connectivity.classify(start, goal)
            if not result.start_free or not result.goal_free or not result.path_exists:
                raise ValueError(
                    f"Generated query pair is not geometrically connected: "
                    f"{map_id}"
                )
        maps[map_id] = {
            "path": map_file,
            "kind": map_data.kind,
            "target_density_percent": map_data.target_density_percent,
            "actual_density_percent": map_data.actual_density_percent,
            "generation_seed": map_data.seed,
            "start": list(map_data.start),
            "goal": list(map_data.goal),
            "pairs": pairs,
            "connectivity": connectivity,
        }

    output_dir.mkdir(parents=True)
    (output_dir / "visualizations").mkdir()
    query_dir = output_dir / "query-pairs"
    query_dir.mkdir()
    experiment_id = "prm-reuse-comparison-" + dt.datetime.now(
        dt.timezone.utc
    ).strftime("%Y%m%dT%H%M%SZ")
    csv_path = output_dir / "results.csv"
    fieldnames = (
        "condition", "roadmap_seed", "comparison_query_index", *CSV_FIELDS
    )
    rows: list[dict[str, str]] = []
    query_records = []

    for map_id, map_data in maps.items():
        map_file = map_data["path"]
        pair_file = query_dir / f"{map_id}.txt"
        write_query_pairs(pair_file, map_data["pairs"])
        for query_index, (start, goal) in enumerate(map_data["pairs"]):
            query_records.append({
                "map_id": map_id,
                "query_index": query_index,
                "start_x": start[0],
                "start_y": start[1],
                "goal_x": goal[0],
                "goal_y": goal[1],
                "geometry_verified_connected": True,
            })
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
                query_pairs=pair_file,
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
                single_pair_file = query_dir / f"{map_id}_query_{query_index}.txt"
                write_query_pairs(
                    single_pair_file, [map_data["pairs"][query_index]]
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
                    query_pairs=single_pair_file,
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

    write_csv_file(csv_path, fieldnames, rows)
    write_csv_file(
        output_dir / "query_pairs.csv",
        list(query_records[0]),
        query_records,
    )

    config = {
        "format_version": 1,
        "experiment_id": experiment_id,
        "created_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "algorithm": "PRM",
        "samples": SAMPLES,
        "neighbors": NEIGHBORS,
        "queries_per_roadmap": args.queries,
        "maps_per_kind": (
            1 if args.legacy_same_endpoints else args.maps_per_kind
        ),
        "seed_first": args.seed_first,
        "seed_count": args.seed_count,
        "time_limit_ms": 5000,
        "paired_design": (
            "For each map, roadmap seed, and distinct endpoint pair, both "
            "conditions use the same map, endpoints, sample count, neighbor "
            "count, and seed. Rebuild runs build a fresh roadmap for each "
            f"query; reuse builds once per roadmap and queries {args.queries} "
            "distinct pairs. Every pair was verified to lie in the same "
            "geometric free-space component."
            if not args.legacy_same_endpoints else
            "Legacy design: three 20%-density maps use their stored endpoint "
            "pair for all queries, as in the original 300-row experiment."
        ),
        "maps": {
            map_id: {
                "map_file": str(data["path"]),
                "kind": data["kind"],
                "generation_seed": data["generation_seed"],
                "target_density_percent": data["target_density_percent"],
                "actual_density_percent": data["actual_density_percent"],
                "start": data["start"],
                "goal": data["goal"],
                "query_pairs": [
                    {"start": start, "goal": goal}
                    for start, goal in data["pairs"]
                ],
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
        "query_pairs_csv": str(output_dir / "query_pairs.csv"),
        "distinct_query_pairs": len({
            (
                record["map_id"], record["start_x"], record["start_y"],
                record["goal_x"], record["goal_y"],
            )
            for record in query_records
        }),
        "rebuild_calls": len(query_records) * args.seed_count,
        "reuse_roadmap_builds": len(maps) * args.seed_count,
        "time_limit_semantics": (
            "Each fresh PRM build+query has a 5000 ms total limit. Reuse "
            "roadmap construction has a separate 5000 ms limit and each "
            "query has a separate 5000 ms limit, matching SPEC.md."
        ),
    }
    (output_dir / "experiment.json").write_text(
        json.dumps(config, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(f"Recorded {len(rows)} comparison queries in {csv_path}")


if __name__ == "__main__":
    main()
