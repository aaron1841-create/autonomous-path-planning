#!/usr/bin/env python3
"""Validate benchmark CSVs and create publication-quality analysis figures."""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any, Callable

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

FULL_DIR = ROOT / "benchmark-results/full-recommended-20261130-0502"
TUNE_DIR = ROOT / "benchmark-results/tune-parameter-comparison-followup"
REUSE_DIR = ROOT / "benchmark-results/prm-reuse-20261130-0739"
ALGORITHMS = ("astar", "rrt", "prm")
ALGORITHM_LABELS = {"astar": "A*", "rrt": "RRT", "prm": "PRM"}
COLORS = {"astar": "#2563eb", "rrt": "#e76f51", "prm": "#2a9d8f"}
KIND_COLORS = {"open": "#457b9d", "narrow": "#f4a261", "maze": "#8e5ea2"}
DENSITIES = (10, 20, 30, 40)
RESOLUTIONS = (50, 100, 200, 400)
TIME_LIMIT_MS = 5000.0
EXPECTED_ROWS = 8640
EXPECTED_MAPS = 360
EXPECTED_PER_MAP = 24
EXPECTED_TUNE_ROWS = 219
EXPECTED_REUSE_ROWS = 300


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full-dir", type=Path, default=FULL_DIR)
    parser.add_argument("--tune-dir", type=Path, default=TUNE_DIR)
    parser.add_argument("--reuse-dir", type=Path, default=REUSE_DIR)
    parser.add_argument("--figures-dir", type=Path, default=ROOT / "figures")
    return parser.parse_args()


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as source:
        return list(csv.DictReader(source))


def number(row: dict[str, str], field: str) -> float | None:
    value = row.get(field, "")
    return None if value == "" else float(value)


def mean(values: list[float]) -> float | None:
    return statistics.fmean(values) if values else None


def sample_std(values: list[float]) -> float | None:
    return statistics.stdev(values) if len(values) > 1 else None


class RouteChecker:
    """Spatially indexed independent point/segment checks against map AABBs."""

    def __init__(self, obstacles: list[list[float]], width: float, height: float):
        self.obstacles = obstacles
        self.width = width
        self.height = height
        self.bin_size = 50.0
        self.bins: dict[tuple[int, int], list[int]] = defaultdict(list)
        for index, (min_x, min_y, max_x, max_y) in enumerate(obstacles):
            for x_bin in range(
                math.floor(min_x / self.bin_size),
                math.floor(max_x / self.bin_size) + 1,
            ):
                for y_bin in range(
                    math.floor(min_y / self.bin_size),
                    math.floor(max_y / self.bin_size) + 1,
                ):
                    self.bins[(x_bin, y_bin)].append(index)

    def _candidates(
        self, min_x: float, min_y: float, max_x: float, max_y: float
    ) -> list[list[float]]:
        indexes: set[int] = set()
        for x_bin in range(
            math.floor(min_x / self.bin_size),
            math.floor(max_x / self.bin_size) + 1,
        ):
            for y_bin in range(
                math.floor(min_y / self.bin_size),
                math.floor(max_y / self.bin_size) + 1,
            ):
                indexes.update(self.bins.get((x_bin, y_bin), ()))
        return [self.obstacles[index] for index in indexes]

    def point_collides(self, point: list[float]) -> bool:
        x, y = point
        return any(
            min_x <= x <= max_x and min_y <= y <= max_y
            for min_x, min_y, max_x, max_y in self._candidates(x, y, x, y)
        )

    def segment_collides(
        self, start: list[float], end: list[float]
    ) -> bool:
        min_x, max_x = sorted((start[0], end[0]))
        min_y, max_y = sorted((start[1], end[1]))
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        for rect in self._candidates(min_x, min_y, max_x, max_y):
            rect_min_x, rect_min_y, rect_max_x, rect_max_y = rect
            lower, upper = 0.0, 1.0
            for p, q in (
                (-dx, start[0] - rect_min_x),
                (dx, rect_max_x - start[0]),
                (-dy, start[1] - rect_min_y),
                (dy, rect_max_y - start[1]),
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

    def validate(
        self, document: dict[str, Any], algorithm: str,
        query_index: int | None = None,
    ) -> bool:
        map_data = document["map"]
        run = next(
            item for item in document["runs"]
            if item["algorithm"] == algorithm
            and item.get("query_index") == query_index
        )
        path = run["path"]
        start, goal = map_data["start"], map_data["goal"]
        if len(path) < 2 or path[0] != start or path[-1] != goal:
            return False
        for point in path:
            if not (0 <= point[0] <= self.width and 0 <= point[1] <= self.height):
                return False
            if self.point_collides(point):
                return False
        return all(
            not self.segment_collides(first, second)
            for first, second in zip(path, path[1:])
        )


def metric(
    rows: list[dict[str, str]],
    field: str,
    predicate: Callable[[dict[str, str]], bool] = lambda _: True,
) -> list[float]:
    return [
        value for row in rows if predicate(row)
        if (value := number(row, field)) is not None
    ]


def timed_mean(
    rows: list[dict[str, str]],
    predicate: Callable[[dict[str, str]], bool] = lambda _: True,
) -> float | None:
    values = []
    for row in rows:
        if not predicate(row):
            continue
        value = number(row, "execution_time_ms")
        if value is not None:
            values.append(TIME_LIMIT_MS if row["status"] == "timeout" else value)
    return mean(values)


def exact_sign_test(wins: int, losses: int) -> float | None:
    """Two-sided exact sign-test p-value, excluding paired ties."""
    n = wins + losses
    if n == 0:
        return None
    lower_tail = min(wins, losses)
    tail = sum(math.comb(n, k) for k in range(lower_tail + 1))
    return min(1.0, 2.0 * tail / (2**n))


def validate_full_dataset(
    rows: list[dict[str, str]], full_dir: Path
) -> dict[str, Any]:
    if len(rows) != EXPECTED_ROWS:
        raise ValueError(f"Expected {EXPECTED_ROWS} full rows, found {len(rows)}")
    metadata = json.loads((full_dir / "experiment.json").read_text(encoding="utf-8"))
    if metadata.get("planned_rows") != EXPECTED_ROWS:
        raise ValueError("Full-run metadata has an unexpected planned row count")
    if metadata.get("recorded_rows") != len(rows):
        raise ValueError("Full-run metadata and CSV row counts differ")

    kinds = ("open", "narrow", "maze")
    expected_maps = {
        f"{kind}_{density:02d}_{index:03d}"
        for kind in kinds for density in DENSITIES for index in range(1, 31)
    }
    map_ids = {row["map_id"] for row in rows}
    if map_ids != expected_maps:
        raise ValueError(
            f"Map coverage mismatch: {len(map_ids)} observed, "
            f"{len(expected_maps - map_ids)} missing, "
            f"{len(map_ids - expected_maps)} unexpected"
        )

    expected_counts = {"astar": 1440, "rrt": 3600, "prm": 3600}
    observed_counts = Counter(row["algorithm"] for row in rows)
    if observed_counts != expected_counts:
        raise ValueError(f"Unexpected algorithm row counts: {observed_counts}")

    keys: list[tuple[str, str, str, str, str, str]] = []
    map_files: dict[str, str] = {}
    json_files: set[str] = set()
    map_attributes: dict[str, tuple[str, ...]] = {}
    map_counts = Counter(row["map_id"] for row in rows)
    strata_counts = Counter(
        (row["map_kind"], int(row["target_density_percent"])) for row in rows
    )
    density_errors: list[str] = []
    missing_files: list[str] = []
    for row in rows:
        keys.append(tuple(
            row[field] for field in (
                "map_id", "algorithm", "resolution", "parameters",
                "random_seed", "query_index",
            )
        ))
        map_id = row["map_id"]
        map_files[map_id] = row["map_file"]
        json_files.add(row["json_file"])
        attributes = tuple(
            row[field] for field in (
                "map_kind", "target_density_percent", "actual_density_percent",
                "start_x", "start_y", "goal_x", "goal_y",
            )
        )
        if map_id in map_attributes and map_attributes[map_id] != attributes:
            raise ValueError(f"Inconsistent map metadata across rows: {map_id}")
        map_attributes[map_id] = attributes
        target = float(row["target_density_percent"])
        actual = float(row["actual_density_percent"])
        if abs(actual - target) > 0.5:
            density_errors.append(map_id)
        if not Path(row["map_file"]).is_file():
            missing_files.append(row["map_file"])
        if not Path(row["json_file"]).is_file():
            missing_files.append(row["json_file"])

    duplicate_count = len(keys) - len(set(keys))
    if duplicate_count:
        raise ValueError(f"Found {duplicate_count} duplicate run keys")
    if any(count != EXPECTED_PER_MAP for count in map_counts.values()):
        raise ValueError("One or more maps do not have exactly 24 executions")
    if any(count != 720 for count in strata_counts.values()):
        raise ValueError(f"Unexpected per-condition counts: {strata_counts}")
    if density_errors:
        raise ValueError(
            f"Map density exceeds the SPEC tolerance: {density_errors[:5]}"
        )
    if missing_files:
        raise FileNotFoundError(f"Missing map/visualization files: {missing_files[:5]}")
    if (
        len(map_files) != EXPECTED_MAPS
        or len(set(map_files.values())) != EXPECTED_MAPS
        or len(json_files) != EXPECTED_ROWS
    ):
        raise ValueError(
            f"Expected {EXPECTED_MAPS} map files and {EXPECTED_ROWS} unique "
            f"visualizations; found {len(map_files)} and {len(json_files)}"
        )

    expected_keys: set[tuple[str, str, str, str, str, str]] = set()
    for map_id in expected_maps:
        for resolution in RESOLUTIONS:
            expected_keys.add((
                map_id, "astar", str(resolution), f"resolution={resolution}", "", "",
            ))
        for seed in range(1, 11):
            expected_keys.add((
                map_id, "rrt", "",
                "step_size=50;max_iterations=20000", str(seed), "",
            ))
            expected_keys.add((
                map_id, "prm", "", "samples=1000;neighbors=30", str(seed), "",
            ))
    missing_runs = expected_keys - set(keys)
    unexpected_runs = set(keys) - expected_keys
    if missing_runs or unexpected_runs:
        raise ValueError(
            f"Execution coverage mismatch: {len(missing_runs)} missing, "
            f"{len(unexpected_runs)} unexpected combinations"
        )

    statuses = Counter(row["status"] for row in rows)
    allowed_statuses = {"success", "no_path", "timeout", "invalid_path", "execution_error"}
    if set(statuses) - allowed_statuses:
        raise ValueError(f"Unknown statuses: {set(statuses) - allowed_statuses}")
    if (
        metadata.get("successful_runs") != statuses["success"]
        or metadata.get("invalid_paths") != statuses["invalid_path"]
        or metadata.get("timeout_runs") != statuses["timeout"]
    ):
        raise ValueError("Full-run metadata status counts differ from results.csv")

    route_checkers: dict[str, RouteChecker] = {}
    invalid_paths: list[tuple[str, str, str]] = []
    successful = [row for row in rows if row["status"] == "success"]
    for row in successful:
        json_file = Path(row["json_file"])
        document = json.loads(json_file.read_text(encoding="utf-8"))
        route_checker = route_checkers.get(row["map_file"])
        if route_checker is None:
            map_data = document["map"]
            route_checker = RouteChecker(
                map_data["obstacles"], map_data["width"], map_data["height"]
            )
            route_checkers[row["map_file"]] = route_checker
        query_index = int(row["query_index"]) if row["query_index"] else None
        if (
            row["path_validation"] != "valid"
            or not route_checker.validate(document, row["algorithm"], query_index)
        ):
            invalid_paths.append((
                row["map_id"], row["algorithm"], row["random_seed"]
            ))
    if invalid_paths:
        raise ValueError(
            f"Independent route validation failed for {len(invalid_paths)} "
            f"successful rows: {invalid_paths[:5]}"
        )

    return {
        "metadata": metadata,
        "map_count": len(map_ids),
        "map_counts": map_counts,
        "strata_counts": strata_counts,
        "statuses": statuses,
        "duplicate_count": duplicate_count,
        "invalid_paths": len(invalid_paths),
        "validated_successes": len(successful),
        "loaded_visualizations": len(json_files),
    }


def validate_auxiliary(
    tune_rows: list[dict[str, str]],
    reuse_rows: list[dict[str, str]],
    tune_dir: Path,
    reuse_dir: Path,
) -> dict[str, Any]:
    if len(tune_rows) != EXPECTED_TUNE_ROWS:
        raise ValueError(f"Expected {EXPECTED_TUNE_ROWS} tune rows, got {len(tune_rows)}")
    tune_meta = json.loads((tune_dir / "experiment.json").read_text(encoding="utf-8"))
    if tune_meta.get("recorded_rows") != len(tune_rows):
        raise ValueError("Tune metadata and CSV row counts differ")
    if len(reuse_rows) != EXPECTED_REUSE_ROWS:
        raise ValueError(
            f"Expected {EXPECTED_REUSE_ROWS} PRM reuse rows, got {len(reuse_rows)}"
        )
    reuse_meta = json.loads(
        (reuse_dir / "experiment.json").read_text(encoding="utf-8")
    )
    if reuse_meta.get("rows") != len(reuse_rows):
        raise ValueError("PRM reuse metadata and CSV row counts differ")
    if Counter(row["condition"] for row in reuse_rows) != {
        "rebuild": 150, "reuse": 150,
    }:
        raise ValueError("PRM reuse comparison has an unexpected group balance")

    identities = [
        (
            row["condition"], row["map_id"], row["roadmap_seed"],
            row["comparison_query_index"],
        )
        for row in reuse_rows
    ]
    if len(identities) != len(set(identities)):
        raise ValueError("Duplicate PRM reuse comparison observations")
    pairing = defaultdict(set)
    for row in reuse_rows:
        pairing[(row["map_id"], row["roadmap_seed"], row["comparison_query_index"])].add(
            row["condition"]
        )
    if any(conditions != {"rebuild", "reuse"} for conditions in pairing.values()):
        raise ValueError("PRM reuse rows are not paired by map, seed, and query")

    route_cache: dict[Path, dict[str, Any]] = {}
    route_checkers: dict[str, RouteChecker] = {}
    invalid_paths: list[tuple[str, str, str]] = []
    missing_files: list[str] = []
    for row in tune_rows + reuse_rows:
        for field in ("map_file", "json_file"):
            if not Path(row[field]).is_file():
                missing_files.append(row[field])
        if row["status"] != "success":
            continue
        json_file = Path(row["json_file"])
        if json_file not in route_cache:
            route_cache[json_file] = json.loads(
                json_file.read_text(encoding="utf-8")
            )
        query_index = (
            int(row["query_index"])
            if row["algorithm"] == "prm_reuse" and row["query_index"]
            else None
        )
        route_checker = route_checkers.get(row["map_file"])
        if route_checker is None:
            map_data = route_cache[json_file]["map"]
            route_checker = RouteChecker(
                map_data["obstacles"], map_data["width"], map_data["height"]
            )
            route_checkers[row["map_file"]] = route_checker
        if not route_checker.validate(
            route_cache[json_file], row["algorithm"], query_index
        ):
            invalid_paths.append((
                row["map_id"], row["algorithm"], row["random_seed"]
            ))
    if missing_files:
        raise FileNotFoundError(f"Missing tune/reuse files: {missing_files[:5]}")
    if invalid_paths:
        raise ValueError(
            f"Independent tune/reuse route validation failed: {invalid_paths[:5]}"
        )

    return {
        "tune_meta": tune_meta,
        "tune_statuses": Counter(row["status"] for row in tune_rows),
        "reuse_meta": reuse_meta,
        "reuse_statuses": Counter(row["status"] for row in reuse_rows),
        "reuse_pairs": len(pairing),
        "validated_auxiliary_successes": sum(
            row["status"] == "success" for row in tune_rows + reuse_rows
        ),
    }


def grouped(
    rows: list[dict[str, str]],
    key: Callable[[dict[str, str]], Any],
) -> dict[Any, list[dict[str, str]]]:
    result: dict[Any, list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        result[key(row)].append(row)
    return result


def configure_plotting() -> None:
    plt.rcParams.update({
        "figure.dpi": 120,
        "savefig.dpi": 300,
        "font.size": 9,
        "axes.titlesize": 11,
        "axes.labelsize": 9,
        "legend.fontsize": 8,
        "figure.facecolor": "white",
        "axes.facecolor": "white",
    })


def save_figure(fig: plt.Figure, path: Path) -> None:
    fig.tight_layout()
    fig.savefig(path, dpi=300, bbox_inches="tight")
    plt.close(fig)


def plot_runtime_by_algorithm(
    rows: list[dict[str, str]], figures_dir: Path
) -> None:
    base = [
        row for row in rows
        if row["algorithm"] != "astar" or row["resolution"] == "100"
    ]
    kinds = ("open", "narrow", "maze")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.4), sharey=False)
    width = 0.23
    positions = list(range(len(kinds)))
    for axis, successful_only, title in (
        (axes[0], False, "All Runs (n=400 per Bar; Timeouts Capped at 5,000 ms)"),
        (axes[1], True, "Successful Runs Only (n Varies by Bar)"),
    ):
        for index, algorithm in enumerate(ALGORITHMS):
            means, deviations = [], []
            for kind in kinds:
                subset = [
                    row for row in base
                    if row["algorithm"] == algorithm and row["map_kind"] == kind
                    and (not successful_only or row["status"] == "success")
                ]
                values = [
                    TIME_LIMIT_MS if row["status"] == "timeout"
                    else float(row["execution_time_ms"])
                    for row in subset if row["execution_time_ms"]
                ]
                means.append(mean(values) or 0.0)
                deviations.append(sample_std(values) or 0.0)
            offset = (index - 1) * width
            axis.bar(
                [position + offset for position in positions], means, width,
                yerr=deviations, capsize=2, color=COLORS[algorithm],
                label=ALGORITHM_LABELS[algorithm],
            )
        axis.set_title(title)
        axis.set_xticks(positions, kinds)
        axis.set_xlabel("Map Type")
        axis.set_ylabel("Mean Execution Time (ms)")
        axis.set_ylim(bottom=0)
        axis.grid(axis="y", alpha=0.25)
        axis.legend(frameon=False)
    fig.suptitle("Execution Time by Algorithm and Map Type")
    save_figure(fig, figures_dir / "01_execution_time_by_algorithm_map.png")


def plot_success_by_density(rows: list[dict[str, str]], figures_dir: Path) -> None:
    base = [
        row for row in rows
        if row["algorithm"] != "astar" or row["resolution"] == "100"
    ]
    fig, ax = plt.subplots(figsize=(7.2, 4.5))
    for algorithm in ALGORITHMS:
        rates = []
        for density in DENSITIES:
            subset = [
                row for row in base
                if row["algorithm"] == algorithm
                and int(row["target_density_percent"]) == density
            ]
            rates.append(
                sum(row["status"] == "success" for row in subset) / len(subset)
            )
        ax.plot(
            DENSITIES, rates, marker="o", linewidth=2,
            color=COLORS[algorithm], label=ALGORITHM_LABELS[algorithm],
        )
        for density, rate in zip(DENSITIES, rates):
            ax.annotate(f"{rate:.1%}", (density, rate), xytext=(0, 7),
                        textcoords="offset points", ha="center", fontsize=8)
    ax.set(
        title=(
            "Success Rate by Obstacle Density\n"
            "(A*: n=90 per density; RRT/PRM: n=900)"
        ),
        xlabel="Target Obstacle Density (%)",
        ylabel="Successful Runs / All Runs",
        xticks=DENSITIES,
        ylim=(0, 1.05),
    )
    ax.yaxis.set_major_formatter(matplotlib.ticker.PercentFormatter(1.0))
    ax.grid(alpha=0.25)
    ax.legend(frameon=False)
    save_figure(fig, figures_dir / "02_success_rate_by_density.png")


def plot_path_length(rows: list[dict[str, str]], figures_dir: Path) -> None:
    base = [
        row for row in rows
        if row["status"] == "success"
        and (row["algorithm"] != "astar" or row["resolution"] == "100")
    ]
    kinds = ("open", "narrow", "maze")
    fig, ax = plt.subplots(figsize=(9, 4.8))
    width = 0.23
    positions = list(range(len(kinds)))
    for index, algorithm in enumerate(ALGORITHMS):
        means, deviations = [], []
        for kind in kinds:
            values = metric(
                base, "path_length",
                lambda row: row["algorithm"] == algorithm
                and row["map_kind"] == kind,
            )
            means.append(mean(values) or 0.0)
            deviations.append(sample_std(values) or 0.0)
        offset = (index - 1) * width
        ax.bar(
            [position + offset for position in positions], means, width,
            yerr=deviations, capsize=3, color=COLORS[algorithm],
            label=ALGORITHM_LABELS[algorithm],
        )
    ax.set(
        title="Successful Path Length by Algorithm and Map Type",
        xlabel="Map Type",
        ylabel="Mean Path Length (Map Units; Error Bars = Sample SD)",
        xticks=positions,
        xticklabels=kinds,
    )
    ax.set_ylim(bottom=0)
    ax.grid(axis="y", alpha=0.25)
    ax.legend(frameon=False)
    save_figure(fig, figures_dir / "03_successful_path_length.png")


def plot_operations(rows: list[dict[str, str]], figures_dir: Path) -> None:
    base = [
        row for row in rows
        if row["algorithm"] != "astar" or row["resolution"] == "100"
    ]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
    for axis, field, title, ylabel in (
        (axes[0], "explored_nodes", "Search Nodes", "Mean Nodes"),
        (axes[1], "collision_checks", "Collision Checks", "Mean Checks"),
    ):
        averages = [
            mean(metric(base, field, lambda row, a=algorithm: row["algorithm"] == a))
            or 0.0 for algorithm in ALGORITHMS
        ]
        deviations = [
            sample_std(metric(base, field, lambda row, a=algorithm: row["algorithm"] == a))
            or 0.0 for algorithm in ALGORITHMS
        ]
        bars = axis.bar(
            [ALGORITHM_LABELS[algorithm] for algorithm in ALGORITHMS],
            averages, yerr=deviations, capsize=3,
            color=[COLORS[algorithm] for algorithm in ALGORITHMS],
        )
        for bar, algorithm in zip(bars, ALGORITHMS):
            count = len(metric(base, field, lambda row, a=algorithm: row["algorithm"] == a))
            axis.annotate(
                f"n={count}", (bar.get_x() + bar.get_width() / 2, bar.get_height()),
                xytext=(0, 4), textcoords="offset points", ha="center", fontsize=7,
            )
        axis.set_title(title)
        axis.set_ylabel(ylabel)
        axis.grid(axis="y", alpha=0.25)
    fig.suptitle("Search Work by Algorithm (A* Resolution 100)")
    save_figure(fig, figures_dir / "04_search_nodes_and_collision_checks.png")


def plot_memory(rows: list[dict[str, str]], figures_dir: Path) -> None:
    base = [
        row for row in rows
        if row["algorithm"] != "astar" or row["resolution"] == "100"
    ]
    kinds = ("open", "narrow", "maze")
    fig, ax = plt.subplots(figsize=(9, 4.8))
    width = 0.23
    positions = list(range(len(kinds)))
    for index, algorithm in enumerate(ALGORITHMS):
        means, deviations = [], []
        for kind in kinds:
            subset = [
                row for row in base
                if row["algorithm"] == algorithm and row["map_kind"] == kind
            ]
            values = metric(subset, "additional_memory_bytes")
            means.append((mean(values) or 0.0) / (1024 * 1024))
            deviations.append((sample_std(values) or 0.0) / (1024 * 1024))
        offset = (index - 1) * width
        ax.bar(
            [position + offset for position in positions], means, width,
            yerr=deviations, capsize=2, color=COLORS[algorithm],
            label=ALGORITHM_LABELS[algorithm],
        )
    ax.set(
        title=(
            "Additional Algorithm Memory by Map Type\n"
            "(A*: n=120 per type; RRT/PRM: n=1,200)"
        ),
        xlabel="Map Type",
        ylabel="Mean Additional Memory (MiB; Error Bars = Sample SD)",
        xticks=positions,
        xticklabels=kinds,
    )
    ax.grid(axis="y", alpha=0.25)
    ax.legend(frameon=False)
    save_figure(fig, figures_dir / "05_additional_memory.png")


def plot_astar_resolution(rows: list[dict[str, str]], figures_dir: Path) -> None:
    astar = [row for row in rows if row["algorithm"] == "astar"]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.3))
    all_times, success_times = [], []
    path_means, path_devs = [], []
    for resolution in RESOLUTIONS:
        subset = [row for row in astar if int(row["resolution"]) == resolution]
        all_times.append(timed_mean(subset) or 0.0)
        success_times.append(
            timed_mean(subset, lambda row: row["status"] == "success") or 0.0
        )
        lengths = metric(
            subset, "path_length", lambda row: row["status"] == "success"
        )
        path_means.append(mean(lengths) or 0.0)
        path_devs.append(sample_std(lengths) or 0.0)
    axes[0].plot(RESOLUTIONS, all_times, marker="o", label="All runs")
    axes[0].plot(RESOLUTIONS, success_times, marker="s", label="Successful only")
    axes[0].set(
        title="A* Execution Time",
        xlabel="Grid Resolution (cells per axis)",
        ylabel="Mean Time (ms; timeout capped at 5,000 ms)",
        xticks=RESOLUTIONS,
    )
    axes[0].grid(alpha=0.25)
    axes[0].legend(frameon=False)
    axes[1].errorbar(
        RESOLUTIONS, path_means, yerr=path_devs, marker="o", capsize=3,
        color=COLORS["astar"],
    )
    axes[1].set(
        title="A* Successful Path Length",
        xlabel="Grid Resolution (cells per axis)",
        ylabel="Mean Path Length (Map Units; Error Bars = Sample SD)",
        xticks=RESOLUTIONS,
    )
    axes[1].grid(alpha=0.25)
    fig.suptitle("A* Resolution Trade-off (n=360 runs per resolution)")
    save_figure(fig, figures_dir / "06_astar_resolution_tradeoff.png")


def route_example(rows: list[dict[str, str]]) -> tuple[str, dict[str, Any]]:
    successful = [row for row in rows if row["status"] == "success"]
    map_ids = sorted({row["map_id"] for row in successful})
    for map_id in map_ids:
        chosen: dict[str, dict[str, str]] = {}
        for algorithm in ALGORITHMS:
            candidates = [
                row for row in successful
                if row["map_id"] == map_id and row["algorithm"] == algorithm
                and (algorithm != "astar" or row["resolution"] == "100")
            ]
            if candidates:
                chosen[algorithm] = sorted(
                    candidates, key=lambda row: int(row["random_seed"] or 0)
                )[0]
        if len(chosen) == len(ALGORITHMS):
            documents = {
                algorithm: json.loads(
                    Path(row["json_file"]).read_text(encoding="utf-8")
                )
                for algorithm, row in chosen.items()
            }
            return map_id, documents
    raise ValueError("No map has successful A*, RRT, and PRM routes")


def plot_routes(rows: list[dict[str, str]], figures_dir: Path) -> str:
    map_id, documents = route_example(rows)
    map_data = next(iter(documents.values()))["map"]
    fig, ax = plt.subplots(figsize=(7.5, 7.5))
    for min_x, min_y, max_x, max_y in map_data["obstacles"]:
        ax.add_patch(Rectangle(
            (min_x, min_y), max_x - min_x, max_y - min_y,
            facecolor="#d1d5db", edgecolor="#9ca3af", linewidth=0.2,
        ))
    for algorithm in ALGORITHMS:
        run = documents[algorithm]["runs"][0]
        path = run["path"]
        ax.plot(
            [point[0] for point in path], [point[1] for point in path],
            color=COLORS[algorithm], linewidth=1.6,
            label=(
                f"{ALGORITHM_LABELS[algorithm]} "
                f"(length {run['path_length']:.1f})"
            ),
        )
    ax.scatter(*map_data["start"], marker="o", s=45, c="#15803d",
               edgecolors="white", linewidths=0.6, label="Start", zorder=5)
    ax.scatter(*map_data["goal"], marker="*", s=85, c="#b91c1c",
               edgecolors="white", linewidths=0.6, label="Goal", zorder=5)
    ax.set(
        title=(
            f"Successful Routes on the Same Map ({map_id})\n"
            "(one successful run per algorithm; illustrative routes)"
        ),
        xlabel="X Coordinate (map units)",
        ylabel="Y Coordinate (map units)",
        xlim=(0, map_data["width"]),
        ylim=(0, map_data["height"]),
        aspect="equal",
    )
    ax.legend(frameon=True, loc="best")
    ax.grid(alpha=0.15)
    save_figure(fig, figures_dir / "07_same_map_route_comparison.png")
    return map_id


def parse_parameters(row: dict[str, str]) -> dict[str, float]:
    return {
        key: float(value)
        for key, value in re.findall(r"([a-z_]+)=([0-9.]+)", row["parameters"])
    }


def draw_heatmap(
    axis: plt.Axes,
    matrix: list[list[float]],
    xlabels: list[str],
    ylabels: list[str],
    title: str,
    formatter: Callable[[float], str],
    *,
    cmap: str = "YlGnBu",
    vmin: float | None = None,
    vmax: float | None = None,
    xlabel: str = "Parameter",
    ylabel: str = "Parameter",
) -> None:
    image = axis.imshow(matrix, aspect="auto", cmap=cmap, vmin=vmin, vmax=vmax)
    axis.set_xticks(range(len(xlabels)), xlabels)
    axis.set_yticks(range(len(ylabels)), ylabels)
    axis.set_xlabel(xlabel)
    axis.set_ylabel(ylabel)
    axis.set_title(title)
    color_min = vmin if vmin is not None else min(map(min, matrix))
    color_max = vmax if vmax is not None else max(map(max, matrix))
    color_span = color_max - color_min or 1.0
    for row_index, values in enumerate(matrix):
        for column_index, value in enumerate(values):
            axis.text(
                column_index, row_index, formatter(value),
                ha="center", va="center", fontsize=7,
                color=(
                    "white"
                    if (value - color_min) / color_span > 0.62
                    else "black"
                ),
            )
    axis.figure.colorbar(image, ax=axis, fraction=0.046, pad=0.04)


def plot_parameter_comparison(
    tune_rows: list[dict[str, str]], figures_dir: Path
) -> None:
    fig, axes = plt.subplots(2, 3, figsize=(14, 8))
    astar = [row for row in tune_rows if row["algorithm"] == "astar"]
    astar_times = [
        timed_mean([row for row in astar if int(row["resolution"]) == resolution])
        or 0.0 for resolution in RESOLUTIONS
    ]
    axes[0, 0].plot(RESOLUTIONS, astar_times, marker="o", color=COLORS["astar"])
    axes[0, 0].axvline(
        100, color="#b91c1c", linestyle="--", linewidth=1,
        label="Full-evaluation resolution",
    )
    axes[0, 0].set(
        title="A* Resolution: Mean Time",
        xlabel="Resolution (cells per axis)",
        ylabel="Mean Time (ms; n=3 maps)",
        xticks=RESOLUTIONS,
    )
    axes[0, 0].grid(alpha=0.25)
    axes[0, 0].legend(frameon=False)

    rrt = [row for row in tune_rows if row["algorithm"] == "rrt"]
    rrt_steps = (10.0, 25.0, 50.0)
    rrt_iterations = (5000.0, 20000.0, 50000.0)
    rrt_success, rrt_time = [], []
    for iterations in rrt_iterations:
        success_line, time_line = [], []
        for step in rrt_steps:
            subset = [
                row for row in rrt
                if parse_parameters(row).get("step_size") == step
                and parse_parameters(row).get("max_iterations") == iterations
            ]
            success_line.append(
                sum(row["status"] == "success" for row in subset) / len(subset)
            )
            time_line.append(timed_mean(subset) or 0.0)
        rrt_success.append(success_line)
        rrt_time.append(time_line)
    draw_heatmap(
        axes[0, 1], rrt_success, ["10", "25", "50"], ["5k", "20k", "50k"],
        "RRT Success Rate\n(step size × iteration cap)",
        lambda value: f"{value:.0%}", vmin=0, vmax=1,
        xlabel="RRT Step Size (map units)", ylabel="Max Iterations",
    )
    draw_heatmap(
        axes[0, 2], rrt_time, ["10", "25", "50"], ["5k", "20k", "50k"],
        "RRT Mean Time (ms)\n(step size × iteration cap)",
        lambda value: f"{value:.0f}",
        xlabel="RRT Step Size (map units)", ylabel="Max Iterations",
    )
    for axis in (axes[0, 1], axes[0, 2]):
        axis.add_patch(Rectangle(
            (1.5, 0.5), 1, 1, fill=False, edgecolor="#b91c1c", linewidth=2,
        ))

    prm = [row for row in tune_rows if row["algorithm"] == "prm"]
    prm_samples = (200.0, 500.0, 1000.0)
    prm_neighbors = (10.0, 20.0, 30.0)
    prm_success, prm_time = [], []
    for samples in prm_samples:
        success_line, time_line = [], []
        for neighbors in prm_neighbors:
            subset = [
                row for row in prm
                if parse_parameters(row).get("samples") == samples
                and parse_parameters(row).get("neighbors") == neighbors
            ]
            success_line.append(
                sum(row["status"] == "success" for row in subset) / len(subset)
            )
            time_line.append(timed_mean(subset) or 0.0)
        prm_success.append(success_line)
        prm_time.append(time_line)
    draw_heatmap(
        axes[1, 0], prm_success, ["10", "20", "30"], ["200", "500", "1000"],
        "PRM Success Rate\n(samples × k)",
        lambda value: f"{value:.0%}", vmin=0, vmax=1,
        xlabel="Neighbor Count (k)", ylabel="Sample Count (N)",
    )
    draw_heatmap(
        axes[1, 1], prm_time, ["10", "20", "30"], ["200", "500", "1000"],
        "PRM Mean Time (ms)\n(samples × k)",
        lambda value: f"{value:.0f}",
        xlabel="Neighbor Count (k)", ylabel="Sample Count (N)",
    )
    for axis in (axes[1, 0], axes[1, 1]):
        axis.add_patch(Rectangle(
            (1.5, 1.5), 1, 1, fill=False, edgecolor="#b91c1c", linewidth=2,
        ))

    reuse = [row for row in tune_rows if row["algorithm"] == "prm_reuse"]
    stages = ("First Query (Build + Query)", "Reused Queries")
    stage_means = []
    stage_devs = []
    for condition in (0, 1):
        values = metric(
            reuse, "execution_time_ms",
            lambda row, c=condition: (
                (int(row["query_index"]) == 0) == (c == 0)
            ),
        )
        stage_means.append(mean(values) or 0.0)
        stage_devs.append(sample_std(values) or 0.0)
    axes[1, 2].bar(stages, stage_means, yerr=stage_devs, capsize=3,
                   color=["#f4a261", "#2a9d8f"])
    axes[1, 2].set(
        title="Existing PRM Reuse Tune\n(N=500, k=20; 3 maps × 3 seeds)",
        ylabel="Mean Time per Reported Query (ms)",
    )
    axes[1, 2].tick_params(axis="x", labelrotation=15)
    axes[1, 2].grid(axis="y", alpha=0.25)
    fig.suptitle(
        "Existing Parameter-Selection Experiment "
        "(3 maps; 3 seeds per stochastic setting; red outline = full settings)"
    )
    save_figure(fig, figures_dir / "08_parameter_selection_comparison.png")


def plot_reuse_comparison(
    reuse_rows: list[dict[str, str]], figures_dir: Path
) -> None:
    kinds = ("open", "narrow", "maze")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.7))
    categories = ("rebuild", "reuse")
    for index, kind in enumerate(kinds):
        kind_rows = [row for row in reuse_rows if row["map_kind"] == kind]
        paired_groups = grouped(
            kind_rows,
            lambda row: (row["condition"], row["roadmap_seed"]),
        )
        rebuild_per_seed: list[float] = []
        reuse_per_seed: list[float] = []
        for seed in range(20_001, 20_011):
            rebuild = paired_groups.get(("rebuild", str(seed)), [])
            reused = paired_groups.get(("reuse", str(seed)), [])
            rebuild_times = metric(rebuild, "execution_time_ms")
            reuse_times = metric(reused, "execution_time_ms")
            if len(rebuild_times) != 5 or len(reuse_times) != 5:
                raise ValueError(f"Incomplete query batch in {kind}, seed {seed}")
            rebuild_per_seed.append(statistics.fmean(rebuild_times))
            reuse_per_seed.append(statistics.fmean(reuse_times))
        x = index * 4
        for offset, values, label, color in (
            (0, rebuild_per_seed, "Fresh roadmap each query", "#e76f51"),
            (1, reuse_per_seed, "Build once, amortized over 5", "#2a9d8f"),
        ):
            axes[0].bar(
                x + offset, statistics.fmean(values), width=0.8,
                yerr=statistics.stdev(values), capsize=3, color=color,
                label=label if index == 0 else None,
            )
        for query_index in range(5):
            reused_values = metric(
                kind_rows, "execution_time_ms",
                lambda row, q=query_index: row["condition"] == "reuse"
                and int(row["comparison_query_index"]) == q,
            )
            fresh_values = metric(
                kind_rows, "execution_time_ms",
                lambda row, q=query_index: row["condition"] == "rebuild"
                and int(row["comparison_query_index"]) == q,
            )
            axes[1].errorbar(
                query_index, mean(reused_values) or 0.0,
                yerr=(
                    [min(sample_std(reused_values) or 0.0, (mean(reused_values) or 0.0) * 0.9)],
                    [sample_std(reused_values) or 0.0],
                ),
                color=KIND_COLORS[kind], marker="o",
                capsize=2,
                label=f"{kind.title()} reuse" if query_index == 0 else None,
            )
            axes[1].errorbar(
                query_index, mean(fresh_values) or 0.0,
                yerr=(
                    [min(sample_std(fresh_values) or 0.0, (mean(fresh_values) or 0.0) * 0.9)],
                    [sample_std(fresh_values) or 0.0],
                ),
                color=KIND_COLORS[kind], marker="x", linestyle="--",
                capsize=2,
                label=f"{kind.title()} rebuild" if query_index == 0 else None,
            )
    axes[0].set_xticks(
        [index * 4 + 0.5 for index in range(len(kinds))], kinds
    )
    axes[0].set(
        title="Mean Per-Query Total Cost",
        xlabel="Map Type (20% density; n=10 roadmap seeds)",
        ylabel="Execution Time (ms; Error Bars = Sample SD)",
    )
    axes[0].legend(frameon=False, loc="upper right")
    axes[0].grid(axis="y", alpha=0.25)
    axes[1].set(
        title="Time by Query Index",
        xlabel="Query Index on Each Roadmap",
        ylabel="Mean Execution Time (ms; Error Bars = Sample SD; Log Scale)",
        xticks=range(5),
    )
    axes[1].grid(alpha=0.25)
    axes[1].set_yscale("log")
    axes[1].legend(frameon=False)
    fig.suptitle("PRM Roadmap Reuse vs Rebuilding (N=1,000, k=30)")
    save_figure(fig, figures_dir / "09_prm_reuse_vs_rebuild.png")


def print_summary(
    rows: list[dict[str, str]],
    tune_rows: list[dict[str, str]],
    reuse_rows: list[dict[str, str]],
    full_validation: dict[str, Any],
    auxiliary_validation: dict[str, Any],
    route_map: str,
) -> None:
    print("FULL VALIDATION")
    print(
        f"rows={len(rows)} maps={full_validation['map_count']} "
        f"duplicates={full_validation['duplicate_count']} "
        f"success_routes_independently_validated="
        f"{full_validation['validated_successes']} "
        f"invalid_routes={full_validation['invalid_paths']}"
    )
    print(f"statuses={dict(full_validation['statuses'])}")
    print(f"map-type/density row counts={dict(full_validation['strata_counts'])}")

    base = [
        row for row in rows
        if row["algorithm"] != "astar" or row["resolution"] == "100"
    ]
    print("\nBASELINE (A* resolution=100)")
    for algorithm in ALGORITHMS:
        subset = [row for row in base if row["algorithm"] == algorithm]
        successes = [row for row in subset if row["status"] == "success"]
        print(
            f"{algorithm}: n={len(subset)} success={len(successes)} "
            f"rate={len(successes)/len(subset):.4f} "
            f"all-time-mean-censored-ms={timed_mean(subset):.3f} "
            f"successful-time-mean-ms="
            f"{timed_mean(subset, lambda r: r['status']=='success'):.3f} "
            f"successful-path-mean="
            f"{mean(metric(successes, 'path_length')):.3f} "
            f"path-sd={sample_std(metric(successes, 'path_length')):.3f}"
        )
    print("success rate by density:")
    for algorithm in ALGORITHMS:
        parts = []
        for density in DENSITIES:
            subset = [
                row for row in base
                if row["algorithm"] == algorithm
                and int(row["target_density_percent"]) == density
            ]
            parts.append(
                f"{density}%={sum(r['status']=='success' for r in subset)/len(subset):.3f}"
            )
        print(f"  {algorithm}: " + ", ".join(parts))

    print("\nA* RESOLUTION")
    for resolution in RESOLUTIONS:
        subset = [
            row for row in rows if row["algorithm"] == "astar"
            and int(row["resolution"]) == resolution
        ]
        paths = metric(subset, "path_length", lambda r: r["status"] == "success")
        print(
            f"{resolution}: runs={len(subset)} successes="
            f"{sum(r['status']=='success' for r in subset)} "
            f"time-censored-ms={timed_mean(subset):.3f} "
            f"success-time-ms="
            f"{timed_mean(subset, lambda r: r['status']=='success'):.3f} "
            f"path={mean(paths):.3f} sd={sample_std(paths):.3f}"
        )
    by_map = grouped(
        [row for row in rows if row["algorithm"] == "astar"],
        lambda row: row["map_id"],
    )
    wins = losses = 0
    for subset in by_map.values():
        fast = next(r for r in subset if r["resolution"] == "50")
        fine = next(r for r in subset if r["resolution"] == "400")
        t50 = TIME_LIMIT_MS if fast["status"] == "timeout" else float(fast["execution_time_ms"])
        t400 = TIME_LIMIT_MS if fine["status"] == "timeout" else float(fine["execution_time_ms"])
        if t400 > t50:
            wins += 1
        elif t400 < t50:
            losses += 1
    print(
        f"paired 400ms-vs-50ms A* runtime sign test (n={wins+losses}, "
        f"400 slower in {wins} maps): p={exact_sign_test(wins, losses):.4g}"
    )

    per_map_rates: dict[str, dict[str, float]] = {}
    for algorithm in ("rrt", "prm"):
        for map_id, subset in grouped(
            [row for row in base if row["algorithm"] == algorithm],
            lambda row: row["map_id"],
        ).items():
            per_map_rates.setdefault(map_id, {})[algorithm] = (
                sum(row["status"] == "success" for row in subset) / len(subset)
            )
    wins = losses = 0
    for rates in per_map_rates.values():
        if rates["prm"] > rates["rrt"]:
            wins += 1
        elif rates["prm"] < rates["rrt"]:
            losses += 1
    print(
        f"paired map-level PRM-vs-RRT success-rate sign test "
        f"(ties excluded, n={wins+losses}, PRM higher in {wins}): "
        f"p={exact_sign_test(wins, losses):.4g}"
    )

    print("\nPARAMETER EXPERIMENT")
    print(f"rows={len(tune_rows)} statuses={dict(auxiliary_validation['tune_statuses'])}")
    for algorithm in ("astar", "rrt", "prm", "prm_reuse"):
        subset = [row for row in tune_rows if row["algorithm"] == algorithm]
        if subset:
            successes = sum(row["status"] == "success" for row in subset)
            print(
                f"{algorithm}: n={len(subset)}, successes={successes}, "
                f"rate={successes/len(subset):.3f}"
            )

    print("\nPRM REUSE EXPERIMENT")
    print(
        f"rows={len(reuse_rows)} pairs={auxiliary_validation['reuse_pairs']} "
        f"statuses={dict(auxiliary_validation['reuse_statuses'])} "
        f"illustration_map={route_map}"
    )
    for kind in ("open", "narrow", "maze"):
        subset = [row for row in reuse_rows if row["map_kind"] == kind]
        fresh = [
            row for row in subset if row["condition"] == "rebuild"
        ]
        reused = [
            row for row in subset if row["condition"] == "reuse"
        ]
        cold = [row for row in reused if row["comparison_query_index"] == "0"]
        warm = [row for row in reused if row["comparison_query_index"] != "0"]
        print(
            f"{kind}: fresh mean={mean(metric(fresh,'execution_time_ms')):.3f} ms, "
            f"reuse-amortized mean="
            f"{mean([float(r['execution_time_ms']) for r in reused]):.3f} ms, "
            f"reuse-first={mean(metric(cold,'execution_time_ms')):.3f} ms, "
            f"reuse-warm={mean(metric(warm,'execution_time_ms')):.3f} ms, "
            f"successes={sum(r['status']=='success' for r in reused)}/{len(reused)}"
        )
    paired_roads = grouped(
        [
            row for row in reuse_rows
            if row["comparison_query_index"] != "0"
        ],
        lambda row: (row["map_id"], row["roadmap_seed"], row["condition"]),
    )
    warm_pairs = []
    for (map_id, seed), _ in grouped(
        [
            row for row in reuse_rows
            if row["comparison_query_index"] != "0"
        ],
        lambda row: (row["map_id"], row["roadmap_seed"]),
    ).items():
        fresh_times = metric(
            paired_roads.get((map_id, seed, "rebuild"), []),
            "execution_time_ms",
        )
        reused_times = metric(
            paired_roads.get((map_id, seed, "reuse"), []),
            "execution_time_ms",
        )
        warm_pairs.append((statistics.fmean(fresh_times), statistics.fmean(reused_times)))
    wins = sum(fresh > reused for fresh, reused in warm_pairs)
    losses = sum(fresh < reused for fresh, reused in warm_pairs)
    print(
        f"warm-query paired runtime (fresh slower in {wins}/{wins+losses}; "
        f"sign-test p={exact_sign_test(wins, losses):.4g})"
    )


def main() -> None:
    args = parse_args()
    full_dir = args.full_dir.resolve()
    tune_dir = args.tune_dir.resolve()
    reuse_dir = args.reuse_dir.resolve()
    figures_dir = args.figures_dir.resolve()
    rows = read_csv(full_dir / "results.csv")
    tune_rows = read_csv(tune_dir / "results.csv")
    reuse_rows = read_csv(reuse_dir / "results.csv")
    full_validation = validate_full_dataset(rows, full_dir)
    auxiliary_validation = validate_auxiliary(
        tune_rows, reuse_rows, tune_dir, reuse_dir
    )
    figures_dir.mkdir(parents=True, exist_ok=True)
    configure_plotting()
    plot_runtime_by_algorithm(rows, figures_dir)
    plot_success_by_density(rows, figures_dir)
    plot_path_length(rows, figures_dir)
    plot_operations(rows, figures_dir)
    plot_memory(rows, figures_dir)
    plot_astar_resolution(rows, figures_dir)
    route_map = plot_routes(rows, figures_dir)
    plot_parameter_comparison(tune_rows, figures_dir)
    plot_reuse_comparison(reuse_rows, figures_dir)
    print_summary(
        rows, tune_rows, reuse_rows, full_validation,
        auxiliary_validation, route_map,
    )
    print(f"\nSaved 9 PNG figures at 300 dpi in {figures_dir}")


if __name__ == "__main__":
    main()
