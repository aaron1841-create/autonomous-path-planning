#!/usr/bin/env python3
"""Generate deterministic 1000-by-1000 rectangular-obstacle maps."""

from __future__ import annotations

import argparse
import random
from dataclasses import dataclass
from pathlib import Path
from typing import TypeAlias

Point: TypeAlias = tuple[float, float]
Rect: TypeAlias = tuple[float, float, float, float]

MAP_SIZE = 1000
CELL_SIZE = 10
GRID_SIZE = MAP_SIZE // CELL_SIZE
MAP_KINDS = ("open", "narrow", "maze")
SUPPORTED_DENSITIES = (10, 20, 30, 40)


@dataclass(frozen=True)
class MapDefinition:
    kind: str
    width: int
    height: int
    target_density_percent: int
    actual_density_percent: float
    seed: int
    obstacles: tuple[Rect, ...]
    start: Point
    goal: Point


def union_area(rectangles: tuple[Rect, ...] | list[Rect]) -> float:
    """Return the exact union area of axis-aligned rectangles by x-sweep."""
    if not rectangles:
        return 0.0
    x_edges = sorted({edge for rect in rectangles for edge in (rect[0], rect[2])})
    area = 0.0
    for left, right in zip(x_edges, x_edges[1:]):
        intervals = sorted(
            (rect[1], rect[3])
            for rect in rectangles
            if rect[0] < right and rect[2] > left
        )
        covered_y = 0.0
        if intervals:
            low, high = intervals[0]
            for next_low, next_high in intervals[1:]:
                if next_low > high:
                    covered_y += high - low
                    low, high = next_low, next_high
                else:
                    high = max(high, next_high)
            covered_y += high - low
        area += (right - left) * covered_y
    return area


def _cell_index(x: int, y: int) -> int:
    return y * GRID_SIZE + x


def _add_wide_segment(
    cells: set[int], start: tuple[int, int], end: tuple[int, int], width: int = 3
) -> None:
    x0, y0 = start
    x1, y1 = end
    radius_before = (width - 1) // 2
    radius_after = width // 2
    if y0 == y1:
        for x in range(min(x0, x1), max(x0, x1) + 1):
            for y in range(y0 - radius_before, y0 + radius_after + 1):
                if 0 <= x < GRID_SIZE and 0 <= y < GRID_SIZE:
                    cells.add(_cell_index(x, y))
    elif x0 == x1:
        for y in range(min(y0, y1), max(y0, y1) + 1):
            for x in range(x0 - radius_before, x0 + radius_after + 1):
                if 0 <= x < GRID_SIZE and 0 <= y < GRID_SIZE:
                    cells.add(_cell_index(x, y))
    else:
        raise ValueError("corridor segments must be horizontal or vertical")


def _narrow_corridor_cells() -> tuple[set[int], tuple[int, int], tuple[int, int]]:
    rows = (5, 17, 29, 41, 53, 65, 77, 89, 95)
    points = [(4 if index % 2 == 0 else GRID_SIZE - 5, row)
              for index, row in enumerate(rows)]
    reserved: set[int] = set()
    for start, end in zip(points, points[1:]):
        _add_wide_segment(reserved, start, (end[0], start[1]))
        _add_wide_segment(reserved, (end[0], start[1]), end)
    return reserved, points[0], points[-1]


def _maze_cells() -> tuple[set[int], set[int], tuple[int, int], tuple[int, int]]:
    blocked: set[int] = set()
    reserved: set[int] = set()
    wall_rows = tuple(range(10, GRID_SIZE, 12))
    gaps: list[tuple[int, int]] = []

    for index, y in enumerate(wall_rows):
        gap_x = 10 if index % 2 == 0 else GRID_SIZE - 11
        gaps.append((gap_x, y))
        for x in range(GRID_SIZE):
            if not gap_x - 2 <= x <= gap_x + 2:
                blocked.add(_cell_index(x, y))

    start = (5, 5)
    current = start
    for index, (gap_x, wall_y) in enumerate(gaps):
        approach = (gap_x, wall_y - 2)
        exit_point = (gap_x, wall_y + 2)
        _add_wide_segment(reserved, current, (approach[0], current[1]))
        _add_wide_segment(reserved, (approach[0], current[1]), approach)
        _add_wide_segment(reserved, approach, exit_point)
        if index + 1 < len(gaps):
            next_x, next_wall_y = gaps[index + 1]
            current = (next_x, wall_y + 7)
            _add_wide_segment(reserved, exit_point, (exit_point[0], current[1]))
            _add_wide_segment(
                reserved, (exit_point[0], current[1]), current
            )
    goal = (GRID_SIZE - 6, GRID_SIZE - 4)
    _add_wide_segment(reserved, exit_point, (goal[0], exit_point[1]))
    _add_wide_segment(reserved, (goal[0], exit_point[1]), goal)
    return blocked, reserved, start, goal


def _fill_to_density(
    blocked: set[int], reserved: set[int], target_count: int, rng: random.Random
) -> set[int]:
    if len(blocked) > target_count:
        raise ValueError("layout walls exceed the requested obstacle density")
    candidates = sorted(set(range(GRID_SIZE * GRID_SIZE)) - blocked - reserved)
    additions = target_count - len(blocked)
    if additions > len(candidates):
        raise ValueError("not enough free cells to reach the requested density")
    blocked.update(rng.sample(candidates, additions))
    return blocked


def _cells_to_rectangles(blocked: set[int]) -> tuple[Rect, ...]:
    active: dict[tuple[int, int], int] = {}
    rectangles: list[Rect] = []
    rows: list[list[int]] = [[] for _ in range(GRID_SIZE)]
    for index in sorted(blocked):
        rows[index // GRID_SIZE].append(index % GRID_SIZE)

    for y in range(GRID_SIZE):
        row_cells = sorted(rows[y])
        runs: list[tuple[int, int]] = []
        if row_cells:
            run_start = previous = row_cells[0]
            for x in row_cells[1:]:
                if x != previous + 1:
                    runs.append((run_start, previous + 1))
                    run_start = x
                previous = x
            runs.append((run_start, previous + 1))

        current_runs = set(runs)
        for run, start_y in list(active.items()):
            if run not in current_runs:
                rectangles.append(
                    (run[0] * CELL_SIZE, start_y * CELL_SIZE,
                     run[1] * CELL_SIZE, y * CELL_SIZE)
                )
                del active[run]
        for run in runs:
            active.setdefault(run, y)

    for run, start_y in active.items():
        rectangles.append(
            (run[0] * CELL_SIZE, start_y * CELL_SIZE,
             run[1] * CELL_SIZE, GRID_SIZE * CELL_SIZE)
        )
    return tuple(sorted(rectangles, key=lambda rect: (rect[1], rect[0], rect[3], rect[2])))


def _cell_center(cell: tuple[int, int]) -> Point:
    return (cell[0] * CELL_SIZE + CELL_SIZE / 2,
            cell[1] * CELL_SIZE + CELL_SIZE / 2)


def generate_map(kind: str, density_percent: int, seed: int) -> MapDefinition:
    if kind not in MAP_KINDS:
        raise ValueError(f"unknown map kind: {kind}")
    if density_percent not in SUPPORTED_DENSITIES:
        raise ValueError(f"density must be one of {SUPPORTED_DENSITIES}")
    if type(seed) is not int or not 0 <= seed <= (1 << 64) - 1:
        raise ValueError("seed must be an unsigned 64-bit integer")

    rng = random.Random(seed)
    target_count = GRID_SIZE * GRID_SIZE * density_percent // 100
    if kind == "open":
        blocked = set(rng.sample(range(GRID_SIZE * GRID_SIZE), target_count))
        start_cell = (0, 0)
        goal_cell = (GRID_SIZE - 1, GRID_SIZE - 1)
        if _cell_index(*start_cell) in blocked:
            start_cell = next(
                (x, y) for y in range(GRID_SIZE) for x in range(GRID_SIZE)
                if _cell_index(x, y) not in blocked
            )
        if _cell_index(*goal_cell) in blocked or goal_cell == start_cell:
            goal_cell = next(
                (x, y) for y in reversed(range(GRID_SIZE))
                for x in reversed(range(GRID_SIZE))
                if _cell_index(x, y) not in blocked and (x, y) != start_cell
            )
    elif kind == "narrow":
        reserved, start_cell, goal_cell = _narrow_corridor_cells()
        blocked = _fill_to_density(set(), reserved, target_count, rng)
    else:
        blocked, reserved, start_cell, goal_cell = _maze_cells()
        blocked = _fill_to_density(blocked, reserved, target_count, rng)

    obstacles = _cells_to_rectangles(blocked)
    actual_density_percent = union_area(obstacles) / (MAP_SIZE * MAP_SIZE) * 100
    return MapDefinition(
        kind=kind,
        width=MAP_SIZE,
        height=MAP_SIZE,
        target_density_percent=density_percent,
        actual_density_percent=actual_density_percent,
        seed=seed,
        obstacles=obstacles,
        start=_cell_center(start_cell),
        goal=_cell_center(goal_cell),
    )


def write_map(map_data: MapDefinition, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="ascii", newline="\n") as output:
        output.write("MAP 1\n")
        output.write(f"SIZE {map_data.width} {map_data.height}\n")
        output.write(
            f"META {map_data.kind} {map_data.target_density_percent} "
            f"{map_data.actual_density_percent:.10g} {map_data.seed}\n"
        )
        output.write(f"OBSTACLES {len(map_data.obstacles)}\n")
        for min_x, min_y, max_x, max_y in map_data.obstacles:
            output.write(f"RECT {min_x:g} {min_y:g} {max_x:g} {max_y:g}\n")
        output.write(f"START {map_data.start[0]:g} {map_data.start[1]:g}\n")
        output.write(f"GOAL {map_data.goal[0]:g} {map_data.goal[1]:g}\n")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kind", choices=(*MAP_KINDS, "all"), default="all")
    parser.add_argument(
        "--density", type=int, choices=SUPPORTED_DENSITIES, nargs="+",
        default=list(SUPPORTED_DENSITIES),
        help="target obstacle density percentages (default: all four levels)",
    )
    parser.add_argument("--count", type=int, default=30)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--output", type=Path, default=Path("maps"))
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count must be at least 1")
    if args.seed < 0 or args.seed + args.count - 1 > (1 << 64) - 1:
        parser.error("generated seeds must fit in an unsigned 64-bit integer")

    kinds = MAP_KINDS if args.kind == "all" else (args.kind,)
    for kind in kinds:
        for density in args.density:
            for index in range(args.count):
                seed = args.seed + index
                map_data = generate_map(kind, density, seed)
                filename = f"{kind}_{density:02d}_map_{index + 1:03d}_seed_{seed}.map"
                write_map(map_data, args.output / filename)
                print(
                    f"{args.output / filename}: "
                    f"{map_data.actual_density_percent:.2f}%"
                )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
