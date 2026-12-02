#!/usr/bin/env python3
"""Analyze baseline complexity, geometric connectivity, and PRM reuse results."""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import math
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from scripts.rectilinear_connectivity import (
    RectilinearConnectivity,
    read_map,
)

DEFAULT_FULL_DIR = ROOT / "benchmark-results/full-recommended-20261130-0502"
DEFAULT_REUSE_DIR = (
    ROOT / "benchmark-results/final-report-20261202/prm-reuse-multiquery"
)
DEFAULT_OUTPUT_DIR = ROOT / "benchmark-results/final-report-20261202/analysis"
TIME_LIMIT_MS = 5000.0
ALGORITHM_LABELS = {"astar": "A*", "rrt": "RRT", "prm": "PRM"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full-dir", type=Path, default=DEFAULT_FULL_DIR)
    parser.add_argument("--reuse-dir", type=Path, default=DEFAULT_REUSE_DIR)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    return parser.parse_args()


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as source:
        return list(csv.DictReader(source))


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        raise ValueError(f"Refusing to write an empty result table: {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(
            output, fieldnames=list(rows[0]), lineterminator="\n"
        )
        writer.writeheader()
        writer.writerows(rows)


def value(row: dict[str, str], field: str) -> float | None:
    raw = row.get(field, "")
    return None if raw in ("", "null", None) else float(raw)


def mean_std(values: list[float]) -> tuple[float | None, float | None]:
    if not values:
        return None, None
    return (
        statistics.fmean(values),
        statistics.stdev(values) if len(values) > 1 else None,
    )


def pearson(xs: list[float], ys: list[float]) -> float | None:
    if len(xs) != len(ys) or len(xs) < 2:
        return None
    x_mean, y_mean = statistics.fmean(xs), statistics.fmean(ys)
    x_var = sum((x - x_mean) ** 2 for x in xs)
    y_var = sum((y - y_mean) ** 2 for y in ys)
    if x_var == 0 or y_var == 0:
        return None
    return sum((x - x_mean) * (y - y_mean) for x, y in zip(xs, ys)) / math.sqrt(
        x_var * y_var
    )


def summarize(values: list[float]) -> dict[str, float | int | None]:
    average, deviation = mean_std(values)
    return {
        "count": len(values),
        "mean": average,
        "sample_stddev": deviation,
        "median": statistics.median(values) if values else None,
    }


def map_identifier(map_file: Path) -> str:
    return map_file.name.removesuffix(".map").rsplit("_seed_", 1)[0]


def load_connectivity(full_dir: Path) -> tuple[
    dict[str, dict[str, Any]], dict[str, RectilinearConnectivity]
]:
    map_rows: dict[str, dict[str, Any]] = {}
    geometries: dict[str, RectilinearConnectivity] = {}
    for path in sorted((full_dir / "maps").glob("*.map")):
        map_id = map_identifier(path)
        map_data = read_map(path, map_id)
        geometry = RectilinearConnectivity(map_data)
        result = geometry.classify(map_data.start, map_data.goal)
        map_rows[map_id] = {
            "map_id": map_id,
            "map_file": str(path),
            "map_kind": map_data.kind,
            "target_density_percent": map_data.target_density_percent,
            "actual_density_percent": map_data.actual_density_percent,
            "generation_seed": map_data.seed,
            "rectangle_count": len(map_data.obstacles),
            "x_intervals": len(geometry.x_edges) - 1,
            "y_intervals": len(geometry.y_edges) - 1,
            "free_cell_count": result.free_cell_count,
            "component_count": result.component_count,
            "start_free": result.start_free,
            "goal_free": result.goal_free,
            "start_component_ids": ";".join(
                map(str, sorted(result.start_components))
            ),
            "goal_component_ids": ";".join(
                map(str, sorted(result.goal_components))
            ),
            "geometric_path_exists": result.path_exists,
        }
        geometries[map_id] = geometry
    return map_rows, geometries


def classify_outcome(
    row: dict[str, str], geometry: dict[str, Any]
) -> tuple[str, str]:
    status = row["status"]
    reachable = geometry["geometric_path_exists"]
    if status == "success":
        if row.get("path_validation") != "valid":
            return "invalid_success_path", "confirmed_invalid_result"
        if not reachable:
            return "connectivity_or_path_validation_conflict", "unresolved"
        return "valid_success", "confirmed"
    if status == "timeout":
        return "timeout", "termination_confirmed_root_cause_unresolved"
    if status == "no_path":
        if not reachable:
            return "confirmed_geometric_path_absence", "geometry_oracle_confirmed"
        if row["algorithm"] == "astar":
            return "astar_resolution_graph_exhausted", "mechanism_known_cause_unresolved"
        if row["algorithm"] == "rrt":
            return "rrt_iteration_limit_exhausted", "mechanism_known_cause_unresolved"
        return "prm_sampled_roadmap_exhausted", "mechanism_known_cause_unresolved"
    if status == "invalid_path":
        return "invalid_path", "confirmed_invalid_result"
    return "execution_error_or_unknown", "unresolved"


def build_outcome_rows(
    runs: list[dict[str, str]], geometries: dict[str, dict[str, Any]]
) -> list[dict[str, Any]]:
    outcomes = []
    for row in runs:
        geometry = geometries[row["map_id"]]
        category, certainty = classify_outcome(row, geometry)
        if category == "connectivity_or_path_validation_conflict":
            raise ValueError(
                f"Valid planner route contradicts connectivity oracle: "
                f"{row['map_id']} / {row['algorithm']}"
            )
        outcomes.append({
            "map_id": row["map_id"],
            "algorithm": row["algorithm"],
            "parameters": row["parameters"],
            "resolution": row["resolution"],
            "random_seed": row["random_seed"],
            "status": row["status"],
            "geometric_path_exists": geometry["geometric_path_exists"],
            "failure_category": category,
            "cause_certainty": certainty,
            "execution_time_ms": row["execution_time_ms"],
            "explored_nodes": row["explored_nodes"],
            "collision_checks": row["collision_checks"],
            "path_length": row["path_length"],
        })
    return outcomes


def selected_baseline_rows(
    rows: list[dict[str, str]]
) -> dict[str, list[dict[str, str]]]:
    selected: dict[str, list[dict[str, str]]] = {
        "astar": [], "rrt": [], "prm": []
    }
    for row in rows:
        algorithm = row["algorithm"]
        if algorithm == "astar" and row["resolution"] == "100":
            selected[algorithm].append(row)
        elif algorithm == "rrt" and row["parameters"] == (
            "step_size=50;max_iterations=20000"
        ):
            selected[algorithm].append(row)
        elif algorithm == "prm" and row["parameters"] == (
            "samples=1000;neighbors=30"
        ):
            selected[algorithm].append(row)
    return selected


def create_complexity_tables(
    rows: list[dict[str, str]],
    geometries: dict[str, dict[str, Any]],
) -> tuple[
    list[dict[str, Any]], list[dict[str, Any]], list[dict[str, Any]],
    dict[str, Any], list[dict[str, Any]],
]:
    groups: dict[tuple[str, str], list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        configuration = row["parameters"] or f"resolution={row['resolution']}"
        groups[(row["algorithm"], configuration)].append(row)

    theoretical = {
        "astar": (
            "O(R^2 log R + C*M); memory O(R^2), "
            "where C is edge/endpoint collision calls"
        ),
        "rrt": (
            "O(I^2 + I*M); memory O(I), due to full-tree nearest scans"
        ),
        "prm": (
            "O(N^2*k + N*k*log(N*k) + N*k*M + N*k*log N); "
            "memory O(N*k)"
        ),
    }
    config_rows = []
    for (algorithm, configuration), group in sorted(groups.items()):
        scale_proxy = ""
        if algorithm == "astar":
            resolution = int(configuration.split("=")[1])
            scale_proxy = f"R^2={resolution ** 2}"
        elif algorithm == "rrt":
            iterations = int(configuration.split("max_iterations=")[1])
            scale_proxy = f"I^2={iterations ** 2}"
        else:
            samples = int(configuration.split("samples=")[1].split(";")[0])
            neighbors = int(configuration.split("neighbors=")[1])
            scale_proxy = f"N^2*k={samples ** 2 * neighbors}"
        elapsed = [float(row["execution_time_ms"]) for row in group]
        capped = [
            TIME_LIMIT_MS if row["status"] == "timeout"
            else float(row["execution_time_ms"])
            for row in group
        ]
        successful = [
            float(row["execution_time_ms"])
            for row in group if row["status"] == "success"
        ]
        explored = [float(row["explored_nodes"]) for row in group]
        collisions = [float(row["collision_checks"]) for row in group]
        config_rows.append({
            "algorithm": algorithm,
            "configuration": configuration,
            "theoretical_time": theoretical[algorithm],
            "dominant_work_proxy": scale_proxy,
            "runs": len(group),
            "successes": sum(row["status"] == "success" for row in group),
            "timeouts": sum(row["status"] == "timeout" for row in group),
            "observed_time_ms_mean": statistics.fmean(elapsed),
            "observed_time_ms_stddev": (
                statistics.stdev(elapsed) if len(elapsed) > 1 else ""
            ),
            "timeout_capped_time_ms_mean": statistics.fmean(capped),
            "success_time_ms_mean": (
                statistics.fmean(successful) if successful else ""
            ),
            "explored_nodes_mean": statistics.fmean(explored),
            "collision_calls_mean": statistics.fmean(collisions),
            "path_length_success_mean": (
                statistics.fmean(
                    float(row["path_length"]) for row in group
                    if row["status"] == "success" and row["path_length"]
                )
                if any(row["status"] == "success" and row["path_length"]
                       for row in group)
                else ""
            ),
        })

    selected = selected_baseline_rows(rows)
    workload_rows = []
    correlations: dict[str, Any] = {}
    correlation_rows = []
    for algorithm, group in selected.items():
        times = [float(row["execution_time_ms"]) for row in group]
        nodes = [float(row["explored_nodes"]) for row in group]
        calls = [float(row["collision_checks"]) for row in group]
        obstacle_proxy = [
            calls[index] * int(geometries[row["map_id"]]["rectangle_count"])
            for index, row in enumerate(group)
        ]
        correlations[algorithm] = {
            "runs": len(group),
            "pearson_time_vs_explored_nodes": pearson(times, nodes),
            "pearson_time_vs_collision_calls": pearson(times, calls),
            "pearson_time_vs_collision_calls_times_rectangle_count_upper_bound":
                pearson(times, obstacle_proxy),
            "proxy_note": (
                "collision_calls * rectangle_count is an upper-bound proxy, "
                "not measured rectangle intersection tests"
            ),
        }
        correlation_rows.extend([
            {
                "algorithm": algorithm,
                "workload_metric": "explored_nodes",
                "pearson_r": pearson(times, nodes),
                "sample_count": len(times),
            },
            {
                "algorithm": algorithm,
                "workload_metric": "collision_function_calls",
                "pearson_r": pearson(times, calls),
                "sample_count": len(times),
            },
            {
                "algorithm": algorithm,
                "workload_metric": "collision_calls_times_rectangle_count_upper_bound",
                "pearson_r": pearson(times, obstacle_proxy),
                "sample_count": len(times),
            },
        ])
        for index, row in enumerate(group):
            workload_rows.append({
                "map_id": row["map_id"],
                "algorithm": algorithm,
                "configuration": row["parameters"] or row["resolution"],
                "status": row["status"],
                "execution_time_ms": row["execution_time_ms"],
                "timeout_capped_time_ms": (
                    TIME_LIMIT_MS if row["status"] == "timeout"
                    else row["execution_time_ms"]
                ),
                "explored_nodes": row["explored_nodes"],
                "collision_checks": row["collision_checks"],
                "rectangle_count": geometries[row["map_id"]]["rectangle_count"],
                "collision_calls_times_rectangle_count_upper_bound":
                    obstacle_proxy[index],
            })
    astar_groups = sorted(
        (row for row in config_rows if row["algorithm"] == "astar"),
        key=lambda row: int(row["configuration"].split("=")[1]),
    )
    reference_time = float(astar_groups[0]["observed_time_ms_mean"])
    reference_nodes = float(astar_groups[0]["explored_nodes_mean"])
    reference_resolution = int(astar_groups[0]["configuration"].split("=")[1])
    resolution_rows = []
    for row in astar_groups:
        resolution = int(row["configuration"].split("=")[1])
        resolution_rows.append({
            "resolution": resolution,
            "grid_nodes": resolution ** 2,
            "grid_node_ratio_vs_lowest": (
                resolution ** 2 / reference_resolution ** 2
            ),
            "observed_runtime_ms_mean": row["observed_time_ms_mean"],
            "runtime_ratio_vs_lowest": (
                float(row["observed_time_ms_mean"]) / reference_time
            ),
            "expanded_nodes_mean": row["explored_nodes_mean"],
            "expanded_nodes_ratio_vs_lowest": (
                float(row["explored_nodes_mean"]) / reference_nodes
                if reference_nodes else None
            ),
            "timeout_count": row["timeouts"],
            "runs": row["runs"],
        })
    return config_rows, workload_rows, correlation_rows, correlations, resolution_rows


def common_success_path_tables(
    rows: list[dict[str, str]]
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    selected = selected_baseline_rows(rows)
    by_map: dict[str, dict[str, list[dict[str, str]]]] = defaultdict(
        lambda: {algorithm: [] for algorithm in ("astar", "rrt", "prm")}
    )
    for algorithm, group in selected.items():
        for row in group:
            if row["status"] == "success" and row["path_length"]:
                by_map[row["map_id"]][algorithm].append(row)
    common_ids = sorted(
        map_id for map_id, algorithms in by_map.items()
        if all(algorithms[name] for name in ("astar", "rrt", "prm"))
    )
    per_map = []
    for map_id in common_ids:
        algorithms = by_map[map_id]
        record: dict[str, Any] = {"map_id": map_id}
        for algorithm in ("astar", "rrt", "prm"):
            lengths = [float(row["path_length"])
                       for row in algorithms[algorithm]]
            avg, deviation = mean_std(lengths)
            record[f"{algorithm}_successful_runs"] = len(lengths)
            record[f"{algorithm}_path_length_mean"] = avg
            record[f"{algorithm}_path_length_within_map_stddev"] = deviation
        per_map.append(record)

    summaries = []
    for algorithm in ("astar", "rrt", "prm"):
        map_means = [
            float(row[f"{algorithm}_path_length_mean"]) for row in per_map
        ]
        all_successes = [
            float(run["path_length"])
            for map_id in common_ids
            for run in by_map[map_id][algorithm]
        ]
        avg, deviation = mean_std(map_means)
        pooled_avg, pooled_deviation = mean_std(all_successes)
        summaries.append({
            "algorithm": algorithm,
            "common_map_count": len(common_ids),
            "successful_run_count_on_common_maps": len(all_successes),
            "mean_of_map_means": avg,
            "sample_stddev_across_map_means": deviation,
            "pooled_successful_run_mean": pooled_avg,
            "pooled_successful_run_stddev": pooled_deviation,
        })
    return per_map, summaries


def create_figures(
    output_dir: Path,
    config_rows: list[dict[str, Any]],
    workload_rows: list[dict[str, Any]],
    common_summary: list[dict[str, Any]],
    outcome_rows: list[dict[str, Any]],
    reuse_rows: list[dict[str, str]],
    resolution_rows: list[dict[str, Any]],
) -> list[str]:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    figures_dir = output_dir / "figures"
    figures_dir.mkdir(parents=True, exist_ok=True)
    names = []

    astar_rows = [
        row for row in config_rows
        if row["algorithm"] == "astar"
    ]
    astar_rows.sort(key=lambda row: int(row["configuration"].split("=")[1]))
    resolutions = [int(row["configuration"].split("=")[1]) for row in astar_rows]
    fig, axis = plt.subplots(figsize=(7, 4.5))
    axis.plot(
        resolutions,
        [float(row["observed_time_ms_mean"]) for row in astar_rows],
        marker="o",
        label="Observed mean runtime",
    )
    axis.set(xlabel="A* grid resolution R", ylabel="Mean measured runtime (ms)")
    axis.set_title("A* measured runtime across resolutions")
    axis.grid(True, alpha=0.25)
    axis.legend()
    name = "01_astar_resolution_runtime.png"
    fig.tight_layout()
    fig.savefig(figures_dir / name, dpi=200)
    plt.close(fig)
    names.append(name)

    fig, axis = plt.subplots(figsize=(7, 4.5))
    expected = [float(row["grid_node_ratio_vs_lowest"])
                for row in resolution_rows]
    measured = [float(row["runtime_ratio_vs_lowest"])
                for row in resolution_rows]
    axis.plot(resolutions, expected, marker="o", label="R² node-space ratio")
    axis.plot(resolutions, measured, marker="s", label="Measured runtime ratio")
    axis.set(
        xlabel="A* grid resolution R",
        ylabel="Ratio relative to resolution 50",
        title="Theoretical grid growth versus measured runtime",
    )
    axis.grid(True, alpha=0.25)
    axis.legend()
    fig.tight_layout()
    name = "02_astar_theory_vs_measured_scaling.png"
    fig.savefig(figures_dir / name, dpi=200)
    plt.close(fig)
    names.append(name)

    fig, axes = plt.subplots(1, 3, figsize=(13, 4))
    for axis, algorithm in zip(axes, ("astar", "rrt", "prm")):
        subset = [row for row in workload_rows if row["algorithm"] == algorithm]
        axis.scatter(
            [float(row["collision_checks"]) for row in subset],
            [float(row["execution_time_ms"]) for row in subset],
            alpha=0.45,
            s=12,
        )
        axis.set_title(ALGORITHM_LABELS[algorithm])
        axis.set_xlabel("Collision function calls")
        axis.grid(True, alpha=0.2)
    axes[0].set_ylabel("Observed runtime (ms)")
    fig.suptitle("Runtime versus measured workload proxy (selected settings)")
    fig.tight_layout()
    name = "02_runtime_vs_collision_calls.png"
    fig.savefig(figures_dir / name, dpi=200)
    plt.close(fig)
    names.append(name)

    fig, axis = plt.subplots(figsize=(7, 4.5))
    algorithms = [row["algorithm"] for row in common_summary]
    common_count = common_summary[0]["common_map_count"] if common_summary else 0
    if common_count:
        means = [row["mean_of_map_means"] for row in common_summary]
        deviations = [
            row["sample_stddev_across_map_means"] or 0
            for row in common_summary
        ]
        axis.bar(algorithms, means, yerr=deviations, capsize=4)
        axis.set_ylabel("Mean path length (map units; error bars = SD across maps)")
    else:
        axis.text(0.5, 0.5, "No common successful maps", ha="center", va="center")
        axis.set_xticks([])
    axis.set(
        xlabel="Algorithm",
        title="Path length on maps where all algorithms succeed",
    )
    axis.grid(True, axis="y", alpha=0.25)
    fig.tight_layout()
    name = "03_common_success_path_lengths.png"
    fig.savefig(figures_dir / name, dpi=200)
    plt.close(fig)
    names.append(name)

    selected_outcomes = [
        row for row in outcome_rows
        if ((row["algorithm"] == "astar" and row["resolution"] == "100") or
            (row["algorithm"] == "rrt" and
             row["parameters"] == "step_size=50;max_iterations=20000") or
            (row["algorithm"] == "prm" and
             row["parameters"] == "samples=1000;neighbors=30"))
    ]
    categories = sorted({row["failure_category"] for row in selected_outcomes})
    counts = {
        algorithm: Counter(row["failure_category"] for row in selected_outcomes
                           if row["algorithm"] == algorithm)
        for algorithm in ("astar", "rrt", "prm")
    }
    fig, axis = plt.subplots(figsize=(9, 5))
    bottoms = [0, 0, 0]
    for category in categories:
        heights = [counts[algorithm][category]
                   for algorithm in ("astar", "rrt", "prm")]
        axis.bar(("A*", "RRT", "PRM"), heights, bottom=bottoms, label=category)
        bottoms = [bottom + height for bottom, height in zip(bottoms, heights)]
    axis.set(ylabel="Runs", title="Outcome classification using geometry oracle")
    axis.legend(fontsize=7, loc="upper right")
    fig.tight_layout()
    name = "04_geometry_and_failure_categories.png"
    fig.savefig(figures_dir / name, dpi=200)
    plt.close(fig)
    names.append(name)

    if reuse_rows:
        pair_groups: dict[tuple[str, str, str], dict[str, dict[str, str]]] = {}
        for row in reuse_rows:
            key = (row["map_id"], row["roadmap_seed"],
                   row["comparison_query_index"])
            pair_groups.setdefault(key, {})[row["condition"]] = row
        conditions = {"rebuild": [], "reuse_amortized": []}
        for pair in pair_groups.values():
            rebuild = pair.get("rebuild")
            reused = pair.get("reuse")
            if (not rebuild or not reused or
                    not rebuild["execution_time_ms"] or
                    not reused["execution_time_ms"]):
                continue
            conditions["rebuild"].append(float(rebuild["execution_time_ms"]))
            conditions["reuse_amortized"].append(
                float(reused["execution_time_ms"])
            )
        if conditions["rebuild"]:
            fig, axis = plt.subplots(figsize=(7, 4.5))
            labels = list(conditions)
            averages = [statistics.fmean(conditions[label]) for label in labels]
            errors = [
                statistics.stdev(conditions[label])
                if len(conditions[label]) > 1 else 0
                for label in labels
            ]
            axis.bar(labels, averages, yerr=errors, capsize=4)
            axis.set(
                ylabel="Per-query runtime (ms)",
                title="PRM rebuilding versus multi-query reuse",
            )
            axis.grid(True, axis="y", alpha=0.25)
            fig.tight_layout()
            name = "06_prm_multiquery_reuse.png"
            fig.savefig(figures_dir / name, dpi=200)
            plt.close(fig)
            names.append(name)
    return names


def analyze_reuse(reuse_rows: list[dict[str, str]]) -> dict[str, Any]:
    grouped: dict[tuple[str, str, str], dict[str, dict[str, str]]] = {}
    for row in reuse_rows:
        key = (row["map_id"], row["roadmap_seed"],
               row["comparison_query_index"])
        if row["condition"] in grouped.setdefault(key, {}):
            raise ValueError(f"Duplicate PRM reuse observation: {key}")
        grouped[key][row["condition"]] = row
    if not grouped:
        return {"available": False}
    pairs = [value for value in grouped.values()
             if set(value) == {"rebuild", "reuse"}]
    if len(pairs) != len(grouped):
        raise ValueError("PRM reuse comparison has unmatched rows")
    for pair in pairs:
        left, right = pair["rebuild"], pair["reuse"]
        for field in ("start_x", "start_y", "goal_x", "goal_y", "random_seed"):
            if left[field] != right[field]:
                raise ValueError(f"PRM conditions differ in {field}")
        if left["status"] != right["status"]:
            raise ValueError("Matched rebuild/reuse statuses are not identical")
        left_path, right_path = value(left, "path_length"), value(right, "path_length")
        if left_path != right_path:
            raise ValueError("Matched rebuild/reuse path lengths differ")

    def summarize_pairs(selected_pairs: list[dict[str, dict[str, str]]]) -> dict[str, Any]:
        timed_pairs = [
            pair for pair in selected_pairs
            if pair["rebuild"]["execution_time_ms"] and
            pair["reuse"]["execution_time_ms"]
        ]
        rebuild_times = [
            float(pair["rebuild"]["execution_time_ms"])
            for pair in timed_pairs
        ]
        reuse_times = [
            float(pair["reuse"]["execution_time_ms"])
            for pair in timed_pairs
        ]
        cold_times = [
            float(pair["reuse"]["execution_time_ms"])
            for pair in timed_pairs
            if pair["reuse"]["comparison_query_index"] == "0"
        ]
        warm_times = [
            float(pair["reuse"]["query_ms"])
            for pair in timed_pairs
            if pair["reuse"]["comparison_query_index"] != "0"
            and pair["reuse"]["query_ms"]
        ]
        rebuild_mean = statistics.fmean(rebuild_times) if rebuild_times else None
        reuse_mean = statistics.fmean(reuse_times) if reuse_times else None
        return {
            "paired_queries": len(selected_pairs),
            "timed_pair_count": len(timed_pairs),
            "rebuild_statuses": dict(Counter(
                pair["rebuild"]["status"] for pair in selected_pairs
            )),
            "reuse_statuses": dict(Counter(
                pair["reuse"]["status"] for pair in selected_pairs
            )),
            "rebuild_per_query_mean_ms": rebuild_mean,
            "reuse_build_amortized_per_query_mean_ms": reuse_mean,
            "speedup": (
                rebuild_mean / reuse_mean
                if rebuild_mean is not None and reuse_mean else None
            ),
            "runtime_reduction_percent": (
                100 * (1 - reuse_mean / rebuild_mean)
                if rebuild_mean and reuse_mean is not None else None
            ),
            "reuse_cold_build_plus_query_mean_ms": (
                statistics.fmean(cold_times) if cold_times else None
            ),
            "reuse_warm_query_mean_ms": (
                statistics.fmean(warm_times) if warm_times else None
            ),
        }

    by_kind: dict[str, list[dict[str, dict[str, str]]]] = defaultdict(list)
    for pair in pairs:
        by_kind[pair["rebuild"]["map_kind"]].append(pair)
    return {
        "available": True,
        **summarize_pairs(pairs),
        "by_map_kind": {
            kind: summarize_pairs(kind_pairs)
            for kind, kind_pairs in sorted(by_kind.items())
        },
    }


def validate_reuse_queries(
    reuse_dir: Path, geometries: dict[str, RectilinearConnectivity]
) -> int:
    query_path = reuse_dir / "query_pairs.csv"
    if not query_path.is_file():
        raise FileNotFoundError(f"Missing PRM query pair manifest: {query_path}")
    query_rows = read_csv(query_path)
    observed: set[tuple[str, int]] = set()
    for row in query_rows:
        key = (row["map_id"], int(row["query_index"]))
        if key in observed:
            raise ValueError(f"Duplicate endpoint pair entry: {key}")
        observed.add(key)
        geometry = geometries.get(row["map_id"])
        if geometry is None:
            raise ValueError(f"PRM query uses unknown map: {row['map_id']}")
        start = (float(row["start_x"]), float(row["start_y"]))
        goal = (float(row["goal_x"]), float(row["goal_y"]))
        result = geometry.classify(start, goal)
        if (row["geometry_verified_connected"] != "True" or
                not result.start_free or not result.goal_free or
                not result.path_exists):
            raise ValueError(f"PRM endpoint pair failed geometry oracle: {key}")
    metadata = json.loads(
        (reuse_dir / "experiment.json").read_text(encoding="utf-8")
    )
    expected_map_ids = set(metadata["maps"])
    expected = len(expected_map_ids) * int(metadata["queries_per_roadmap"])
    if {map_id for map_id, _ in observed} != expected_map_ids:
        raise ValueError("Query pair manifest map coverage differs from metadata")
    if len(query_rows) != expected:
        raise ValueError(
            f"Expected {expected} query pairs; found {len(query_rows)}"
        )
    return len(query_rows)


def main() -> int:
    args = parse_args()
    full_dir = args.full_dir.resolve()
    output_dir = args.output_dir.resolve()
    if output_dir.exists():
        raise FileExistsError(
            f"{output_dir} already exists; choose a fresh output directory"
        )
    rows = read_csv(full_dir / "results.csv")
    if len(rows) != 8640:
        raise ValueError(f"Expected 8640 baseline rows, found {len(rows)}")
    metadata = json.loads((full_dir / "experiment.json").read_text(
        encoding="utf-8"
    ))
    if metadata.get("recorded_rows") != len(rows):
        raise ValueError("Baseline CSV and metadata row counts differ")

    map_rows, geometries = load_connectivity(full_dir)
    run_map_ids = {row["map_id"] for row in rows}
    if run_map_ids != set(map_rows) or len(map_rows) != 360:
        raise ValueError("Geometry oracle did not cover exactly 360 baseline maps")
    output_dir.mkdir(parents=True)

    outcome_rows = build_outcome_rows(rows, map_rows)
    (
        config_rows,
        workload_rows,
        correlation_rows,
        correlations,
        resolution_rows,
    ) = create_complexity_tables(rows, map_rows)
    path_map_rows, path_summary = common_success_path_tables(rows)
    write_csv(output_dir / "map_connectivity.csv", list(map_rows.values()))
    write_csv(output_dir / "run_outcomes.csv", outcome_rows)
    write_csv(output_dir / "complexity_by_configuration.csv", config_rows)
    write_csv(output_dir / "selected_run_workload.csv", workload_rows)
    write_csv(output_dir / "runtime_workload_correlations.csv", correlation_rows)
    write_csv(output_dir / "astar_resolution_scaling.csv", resolution_rows)
    write_csv(output_dir / "common_success_paths_by_map.csv", path_map_rows)
    write_csv(output_dir / "common_success_path_summary.csv", path_summary)

    reuse_rows: list[dict[str, str]] = []
    reuse_dir = args.reuse_dir.resolve()
    verified_query_pairs = 0
    if (reuse_dir / "results.csv").is_file():
        reuse_rows = read_csv(reuse_dir / "results.csv")
        verified_query_pairs = validate_reuse_queries(reuse_dir, geometries)
    reuse_summary = analyze_reuse(reuse_rows)
    if reuse_rows:
        summary_records = [{
            "map_kind": "all",
            **{
                key: value for key, value in reuse_summary.items()
                if key not in {"available", "by_map_kind"}
            },
        }]
        summary_records.extend(
            {"map_kind": kind, **summary}
            for kind, summary in reuse_summary["by_map_kind"].items()
        )
        for record in summary_records:
            for field in ("rebuild_statuses", "reuse_statuses"):
                record[field] = json.dumps(record[field], sort_keys=True)
        write_csv(output_dir / "prm_multiquery_reuse_summary.csv", summary_records)

    figure_names = create_figures(
        output_dir, config_rows, workload_rows, path_summary, outcome_rows,
        reuse_rows, resolution_rows,
    )
    outcome_counts = Counter(row["failure_category"] for row in outcome_rows)
    geometry_counts = Counter(
        str(row["geometric_path_exists"]) for row in map_rows.values()
    )
    result = {
        "format_version": 1,
        "generated_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "baseline_dir": str(full_dir),
        "baseline_rows": len(rows),
        "baseline_map_count": len(map_rows),
        "geometry_path_existence_by_map": dict(geometry_counts),
        "run_outcome_categories": dict(outcome_counts),
        "common_success_map_count": (
            path_summary[0]["common_map_count"] if path_summary else 0
        ),
        "common_success_path_summary": path_summary,
        "runtime_workload_correlations": correlations,
        "astar_resolution_scaling": resolution_rows,
        "prm_multiquery_reuse": reuse_summary,
        "prm_query_pairs_geometry_verified": verified_query_pairs,
        "time_limit_ms": TIME_LIMIT_MS,
        "theoretical_complexity": {
            "astar": config_rows[0]["theoretical_time"] if config_rows else "",
            "rrt": next(row["theoretical_time"] for row in config_rows
                        if row["algorithm"] == "rrt"),
            "prm": next(row["theoretical_time"] for row in config_rows
                        if row["algorithm"] == "prm"),
        },
        "figures": figure_names,
        "limitations": [
            "Collision_checks counts calls, not individual rectangle tests.",
            "The collision_calls times rectangle_count field is an upper-bound proxy.",
            "A correlation between workload counters and time is descriptive, not causal.",
            "The connectivity oracle models a static point robot and closed rectangles.",
        ],
    }
    (output_dir / "analysis.json").write_text(
        json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(
        f"Analyzed {len(rows)} runs and {len(map_rows)} maps; "
        f"{result['common_success_map_count']} maps have successful routes "
        "from all three selected algorithms."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
