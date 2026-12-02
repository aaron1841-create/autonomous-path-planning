#!/usr/bin/env python3
"""Exact connectivity checks for maps with closed axis-aligned rectangles."""

from __future__ import annotations

import bisect
import random
from dataclasses import dataclass
from pathlib import Path

Point = tuple[float, float]
Rectangle = tuple[float, float, float, float]


@dataclass(frozen=True)
class RectilinearMap:
    map_id: str
    map_file: Path
    kind: str
    target_density_percent: int
    actual_density_percent: float
    seed: int
    width: float
    height: float
    start: Point
    goal: Point
    obstacles: tuple[Rectangle, ...]


@dataclass(frozen=True)
class ConnectivityResult:
    path_exists: bool
    start_free: bool
    goal_free: bool
    start_components: frozenset[int]
    goal_components: frozenset[int]
    component_count: int
    free_cell_count: int


def read_map(map_file: Path, map_id: str | None = None) -> RectilinearMap:
    lines = map_file.read_text(encoding="ascii").splitlines()
    if len(lines) < 6 or lines[0].split() != ["MAP", "1"]:
        raise ValueError(f"Unsupported map header: {map_file}")
    size = lines[1].split()
    meta = lines[2].split()
    obstacle_header = lines[3].split()
    if len(size) != 3 or size[0] != "SIZE":
        raise ValueError(f"Invalid SIZE record: {map_file}")
    if len(meta) != 5 or meta[0] != "META":
        raise ValueError(f"Invalid META record: {map_file}")
    if len(obstacle_header) != 2 or obstacle_header[0] != "OBSTACLES":
        raise ValueError(f"Invalid OBSTACLES record: {map_file}")
    width, height = float(size[1]), float(size[2])
    obstacle_count = int(obstacle_header[1])
    if len(lines) != 6 + obstacle_count:
        raise ValueError(f"Map record count does not match: {map_file}")
    obstacles = []
    for line in lines[4:4 + obstacle_count]:
        fields = line.split()
        if len(fields) != 5 or fields[0] != "RECT":
            raise ValueError(f"Invalid rectangle record in {map_file}")
        rect = tuple(float(value) for value in fields[1:])
        if not (0 <= rect[0] < rect[2] <= width and
                0 <= rect[1] < rect[3] <= height):
            raise ValueError(f"Rectangle out of bounds in {map_file}")
        obstacles.append(rect)
    start_fields, goal_fields = lines[-2].split(), lines[-1].split()
    if (len(start_fields) != 3 or start_fields[0] != "START" or
            len(goal_fields) != 3 or goal_fields[0] != "GOAL"):
        raise ValueError(f"Invalid endpoint records: {map_file}")
    return RectilinearMap(
        map_id=map_id or map_file.stem.split("_seed_")[0],
        map_file=map_file,
        kind=meta[1],
        target_density_percent=int(meta[2]),
        actual_density_percent=float(meta[3]),
        seed=int(meta[4]),
        width=width,
        height=height,
        start=(float(start_fields[1]), float(start_fields[2])),
        goal=(float(goal_fields[1]), float(goal_fields[2])),
        obstacles=tuple(obstacles),
    )


class RectilinearConnectivity:
    """Coordinate-compressed free-space cells with four-neighbor components."""

    def __init__(self, map_data: RectilinearMap):
        self.map = map_data
        self.x_edges = sorted({
            0.0, map_data.width,
            *(edge for rect in map_data.obstacles for edge in (rect[0], rect[2])),
        })
        self.y_edges = sorted({
            0.0, map_data.height,
            *(edge for rect in map_data.obstacles for edge in (rect[1], rect[3])),
        })
        x_index = {value: index for index, value in enumerate(self.x_edges)}
        y_index = {value: index for index, value in enumerate(self.y_edges)}
        nx, ny = len(self.x_edges), len(self.y_edges)
        coverage = [[0] * ny for _ in range(nx)]
        for min_x, min_y, max_x, max_y in map_data.obstacles:
            left, right = x_index[min_x], x_index[max_x]
            bottom, top = y_index[min_y], y_index[max_y]
            coverage[left][bottom] += 1
            coverage[right][bottom] -= 1
            coverage[left][top] -= 1
            coverage[right][top] += 1
        for i in range(nx):
            for j in range(ny):
                if i:
                    coverage[i][j] += coverage[i - 1][j]
                if j:
                    coverage[i][j] += coverage[i][j - 1]
                if i and j:
                    coverage[i][j] -= coverage[i - 1][j - 1]

        self.free = [
            [coverage[i][j] == 0 for j in range(ny - 1)]
            for i in range(nx - 1)
        ]
        self.labels = [[-1] * (ny - 1) for _ in range(nx - 1)]
        self.free_cell_count = 0
        self.component_count = 0
        for i in range(nx - 1):
            for j in range(ny - 1):
                if not self.free[i][j]:
                    continue
                self.free_cell_count += 1
                if self.labels[i][j] >= 0:
                    continue
                label = self.component_count
                self.component_count += 1
                self.labels[i][j] = label
                stack = [(i, j)]
                while stack:
                    x, y = stack.pop()
                    for next_x, next_y in (
                        (x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)
                    ):
                        if (0 <= next_x < nx - 1 and
                                0 <= next_y < ny - 1 and
                                self.free[next_x][next_y] and
                                self.labels[next_x][next_y] < 0):
                            self.labels[next_x][next_y] = label
                            stack.append((next_x, next_y))

    def _point_components(self, point: Point) -> frozenset[int]:
        x, y = point
        if not (0 <= x <= self.map.width and 0 <= y <= self.map.height):
            return frozenset()
        if any(min_x <= x <= max_x and min_y <= y <= max_y
               for min_x, min_y, max_x, max_y in self.map.obstacles):
            return frozenset()
        x_pos = bisect.bisect_left(self.x_edges, x)
        y_pos = bisect.bisect_left(self.y_edges, y)
        if x_pos < len(self.x_edges) and self.x_edges[x_pos] == x:
            xs = (x_pos - 1, x_pos)
        else:
            xs = (x_pos - 1,)
        if y_pos < len(self.y_edges) and self.y_edges[y_pos] == y:
            ys = (y_pos - 1, y_pos)
        else:
            ys = (y_pos - 1,)
        return frozenset(
            self.labels[i][j]
            for i in xs for j in ys
            if 0 <= i < len(self.labels) and
            0 <= j < len(self.labels[i]) and self.labels[i][j] >= 0
        )

    def classify(self, start: Point, goal: Point) -> ConnectivityResult:
        start_components = self._point_components(start)
        goal_components = self._point_components(goal)
        start_free, goal_free = bool(start_components), bool(goal_components)
        return ConnectivityResult(
            path_exists=bool(start_components & goal_components),
            start_free=start_free,
            goal_free=goal_free,
            start_components=start_components,
            goal_components=goal_components,
            component_count=self.component_count,
            free_cell_count=self.free_cell_count,
        )

    def representative_points(self) -> dict[int, list[Point]]:
        points: dict[int, list[Point]] = {}
        for i, column in enumerate(self.labels):
            for j, component in enumerate(column):
                if component < 0:
                    continue
                center = (
                    (self.x_edges[i] + self.x_edges[i + 1]) / 2,
                    (self.y_edges[j] + self.y_edges[j + 1]) / 2,
                )
                points.setdefault(component, []).append(center)
        return points


def deterministic_query_pairs(
    connectivity: RectilinearConnectivity, count: int, seed: int
) -> list[tuple[Point, Point]]:
    if count <= 0:
        raise ValueError("query count must be positive")
    cells_by_component: dict[int, list[tuple[float, float, float, float]]] = {}
    for i, column in enumerate(connectivity.labels):
        for j, component in enumerate(column):
            if component >= 0:
                cells_by_component.setdefault(component, []).append((
                    connectivity.x_edges[i],
                    connectivity.x_edges[i + 1],
                    connectivity.y_edges[j],
                    connectivity.y_edges[j + 1],
                ))
    if not cells_by_component:
        raise ValueError("No free-space component is available for query pairs")
    _, cells = max(cells_by_component.items(), key=lambda item: len(item[1]))
    rng = random.Random(seed)
    selected: list[Point] = []
    selected_set: set[Point] = set()
    attempts = 0
    while len(selected) < 2 * count and attempts < count * 1000:
        attempts += 1
        left, right, bottom, top = rng.choice(cells)
        point = (
            left + (right - left) * (0.1 + 0.8 * rng.random()),
            bottom + (top - bottom) * (0.1 + 0.8 * rng.random()),
        )
        if point not in selected_set:
            selected.append(point)
            selected_set.add(point)
    if len(selected) < 2 * count:
        raise ValueError(
            f"Could not generate {2 * count} distinct interior points from "
            f"the largest component after {attempts} attempts"
        )
    return [
        (selected[index], selected[index + 1])
        for index in range(0, 2 * count, 2)
    ]
