#!/usr/bin/env python3
"""Build compact, static-site data from the recorded benchmark CSV/JSON files."""

from __future__ import annotations

import argparse
import csv
import json
import shutil
import statistics
import sys
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
FULL_DIR = ROOT / "benchmark-results/full-recommended-20261130-0502"
REUSE_DIR = ROOT / "benchmark-results/prm-reuse-20261130-0739"
DEFAULT_OUTPUT = ROOT / "docs/data"
FIGURES_DIR = ROOT / "figures"
SITE_FIGURES_DIR = ROOT / "docs/assets/figures"
EXPECTED_MAPS = 360
EXPECTED_SEEDS = set(range(1, 11))
ALGORITHM_PARAMETERS = {
    "rrt": "step_size=50;max_iterations=20000",
    "prm": "samples=1000;neighbors=30",
}


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as source:
        return list(csv.DictReader(source))


def number(row: dict[str, str], field: str) -> float | None:
    value = row.get(field, "")
    return None if value == "" else float(value)


def integer(row: dict[str, str], field: str) -> int | None:
    value = number(row, field)
    return None if value is None else int(value)


def read_visualization(row: dict[str, str], full_dir: Path) -> dict[str, Any]:
    path = Path(row["json_file"])
    if not path.is_absolute():
        path = ROOT / path
    if not path.is_file():
        path = full_dir / "visualizations" / path.name
    if not path.is_file():
        raise FileNotFoundError(f"Missing visualization JSON: {path}")
    with path.open(encoding="utf-8") as source:
        return json.load(source)


def compile_run(
    row: dict[str, str], full_dir: Path
) -> tuple[dict[str, Any], dict[str, Any]]:
    document = read_visualization(row, full_dir)
    if document.get("map_id") != row["map_id"]:
        raise ValueError(f"Map ID mismatch in {row['json_file']}")
    runs = document.get("runs")
    if not isinstance(runs, list) or not runs:
        raise ValueError(f"Missing run record in {row['json_file']}")
    source_run = runs[0]
    if source_run.get("algorithm") != row["algorithm"]:
        raise ValueError(f"Algorithm mismatch in {row['json_file']}")
    if source_run.get("status") != row["status"]:
        raise ValueError(f"Status mismatch in {row['json_file']}")

    succeeded = row["status"] == "success"
    if succeeded and (
        row.get("path_validation") != "valid"
        or source_run.get("path_valid") is not True
        or not source_run.get("path")
    ):
        raise ValueError(f"Successful run has no validated route: {row['json_file']}")

    run = {
        "status": row["status"],
        "parameters": row["parameters"],
        "resolution": integer(row, "resolution"),
        "seed": integer(row, "random_seed"),
        "execution_time_ms": number(row, "execution_time_ms"),
        "path_length": number(row, "path_length"),
        "explored_nodes": integer(row, "explored_nodes"),
        "collision_checks": integer(row, "collision_checks"),
        "additional_memory_bytes": integer(row, "additional_memory_bytes"),
        "path": source_run["path"] if succeeded else [],
    }
    return run, document["map"]


def read_reuse_summary(reuse_dir: Path) -> dict[str, Any]:
    rows = read_csv(reuse_dir / "results.csv")
    if len(rows) != 300:
        raise ValueError(f"Expected 300 PRM reuse rows, found {len(rows)}")

    def mean(values: list[float]) -> float | None:
        return statistics.fmean(values) if values else None

    rebuild = [row for row in rows if row["condition"] == "rebuild"]
    reuse = [row for row in rows if row["condition"] == "reuse"]
    rebuild_times = [float(row["execution_time_ms"]) for row in rebuild]
    reuse_times = [float(row["execution_time_ms"]) for row in reuse]
    warm_times = [
        float(row["execution_time_ms"])
        for row in reuse
        if int(row["comparison_query_index"]) > 0
    ]

    by_kind: list[dict[str, Any]] = []
    for kind in ("open", "narrow", "maze"):
        kind_rows = [row for row in rows if row["map_kind"] == kind]
        kind_rebuild = [row for row in kind_rows if row["condition"] == "rebuild"]
        kind_reuse = [row for row in kind_rows if row["condition"] == "reuse"]
        by_kind.append(
            {
                "kind": kind,
                "rebuild_mean_ms": mean(
                    [float(row["execution_time_ms"]) for row in kind_rebuild]
                ),
                "reuse_amortized_mean_ms": mean(
                    [float(row["execution_time_ms"]) for row in kind_reuse]
                ),
                "rebuild_successes": sum(
                    row["status"] == "success" for row in kind_rebuild
                ),
                "reuse_successes": sum(
                    row["status"] == "success" for row in kind_reuse
                ),
                "runs_per_condition": len(kind_rebuild),
            }
        )

    reuse_mean = mean(reuse_times)
    rebuild_mean = mean(rebuild_times)
    return {
        "rows": len(rows),
        "samples": 1000,
        "neighbors": 30,
        "queries_per_roadmap": 5,
        "matched_map_seed_pairs": 30,
        "rebuild_mean_ms": rebuild_mean,
        "reuse_amortized_mean_ms": reuse_mean,
        "reuse_first_query_mean_ms": mean(
            [
                float(row["execution_time_ms"])
                for row in reuse
                if int(row["comparison_query_index"]) == 0
            ]
        ),
        "reuse_warm_query_mean_ms": mean(warm_times),
        "speedup": (
            rebuild_mean / reuse_mean
            if rebuild_mean is not None and reuse_mean
            else None
        ),
        "rebuild_successes": sum(row["status"] == "success" for row in rebuild),
        "reuse_successes": sum(row["status"] == "success" for row in reuse),
        "runs_per_condition": len(rebuild),
        "by_kind": by_kind,
    }


def build(full_dir: Path, reuse_dir: Path, output: Path) -> None:
    rows = read_csv(full_dir / "results.csv")
    selected: dict[str, dict[str, Any]] = {}
    map_geometry: dict[str, dict[str, Any]] = {}

    for row in rows:
        algorithm = row["algorithm"]
        if algorithm == "astar" and integer(row, "resolution") != 100:
            continue
        if algorithm in ALGORITHM_PARAMETERS and row["parameters"] != ALGORITHM_PARAMETERS[algorithm]:
            continue
        if algorithm not in {"astar", "rrt", "prm"}:
            continue

        map_id = row["map_id"]
        run, geometry = compile_run(row, full_dir)
        map_geometry.setdefault(map_id, geometry)
        if algorithm == "astar":
            key = "astar:100"
        else:
            seed = integer(row, "random_seed")
            if seed is None:
                raise ValueError(f"Missing stochastic seed for {map_id} {algorithm}")
            key = f"{algorithm}:{seed}"
        if map_id not in selected:
            selected[map_id] = {}
        if key in selected[map_id]:
            raise ValueError(f"Duplicate selected run: {map_id} {key}")
        selected[map_id][key] = run

    if len(selected) != EXPECTED_MAPS:
        raise ValueError(f"Expected {EXPECTED_MAPS} maps, found {len(selected)}")

    output.mkdir(parents=True, exist_ok=True)
    maps_dir = output / "maps"
    maps_dir.mkdir(parents=True, exist_ok=True)
    index: list[dict[str, Any]] = []
    for map_id in sorted(selected):
        run_keys = selected[map_id]
        expected_keys = {"astar:100"}
        expected_keys.update(f"rrt:{seed}" for seed in EXPECTED_SEEDS)
        expected_keys.update(f"prm:{seed}" for seed in EXPECTED_SEEDS)
        if set(run_keys) != expected_keys:
            missing = sorted(expected_keys - set(run_keys))
            extra = sorted(set(run_keys) - expected_keys)
            raise ValueError(f"Incorrect selected runs for {map_id}: missing={missing}, extra={extra}")

        geometry = map_geometry[map_id]
        map_payload = {
            "map": geometry,
            "runs": {
                "astar": {"100": run_keys["astar:100"]},
                "rrt": {
                    str(seed): run_keys[f"rrt:{seed}"]
                    for seed in sorted(EXPECTED_SEEDS)
                },
                "prm": {
                    str(seed): run_keys[f"prm:{seed}"]
                    for seed in sorted(EXPECTED_SEEDS)
                },
            },
        }
        relative_file = f"maps/{map_id}.json"
        with (output / relative_file).open("w", encoding="utf-8") as target:
            json.dump(map_payload, target, separators=(",", ":"), ensure_ascii=True)
        index.append(
            {
                "map_id": map_id,
                "kind": geometry["kind"],
                "target_density_percent": geometry["target_density_percent"],
                "actual_density_percent": geometry["actual_density_percent"],
                "number": int(map_id.rsplit("_", 1)[1]),
                "file": relative_file,
            }
        )

    index_payload = {
        "format_version": 1,
        "source": full_dir.name,
        "maps": index,
    }
    with (output / "index.json").open("w", encoding="utf-8") as target:
        json.dump(index_payload, target, separators=(",", ":"), ensure_ascii=True)

    summary = {
        "source": reuse_dir.name,
        **read_reuse_summary(reuse_dir),
    }
    with (output / "prm-reuse-summary.json").open("w", encoding="utf-8") as target:
        json.dump(summary, target, separators=(",", ":"), ensure_ascii=True)

    figures = sorted(FIGURES_DIR.glob("*.png"))
    if not figures:
        raise FileNotFoundError(f"No benchmark figure PNGs found in {FIGURES_DIR}")
    SITE_FIGURES_DIR.mkdir(parents=True, exist_ok=True)
    for figure in figures:
        shutil.copy2(figure, SITE_FIGURES_DIR / figure.name)

    print(
        f"Built {len(index)} maps with A* resolution 100 and "
        f"10 matched RRT/PRM seeds in {output}"
    )
    print(f"Copied {len(figures)} benchmark figures to {SITE_FIGURES_DIR}")
    print(
        f"PRM rebuild mean {summary['rebuild_mean_ms']:.2f} ms; "
        f"reuse amortized mean {summary['reuse_amortized_mean_ms']:.2f} ms"
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full-dir", type=Path, default=FULL_DIR)
    parser.add_argument("--reuse-dir", type=Path, default=REUSE_DIR)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT)
    return parser.parse_args()


if __name__ == "__main__":
    try:
        args = parse_args()
        build(args.full_dir, args.reuse_dir, args.output_dir)
    except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
        print(f"Error: {error}", file=sys.stderr)
        raise SystemExit(1) from error
