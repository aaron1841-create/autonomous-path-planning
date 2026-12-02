"""Tests for final-report outcome semantics and matched path aggregation."""

import tempfile
import unittest
from pathlib import Path

from scripts.analyze_final_report import (
    classify_outcome,
    common_success_path_tables,
    write_csv,
)


class TestFinalReportAnalysis(unittest.TestCase):
    def test_csv_writer_uses_lf_line_endings(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "analysis.csv"
            write_csv(path, [{"metric": "value"}])
            self.assertEqual(path.read_bytes(), b"metric\nvalue\n")

    def test_failure_categories_separate_absence_search_and_timeout(self):
        reachable = {"geometric_path_exists": True}
        disconnected = {"geometric_path_exists": False}
        row = {"status": "no_path", "algorithm": "rrt"}
        self.assertEqual(
            classify_outcome(row, disconnected),
            ("confirmed_geometric_path_absence", "geometry_oracle_confirmed"),
        )
        self.assertEqual(
            classify_outcome(row, reachable),
            ("rrt_iteration_limit_exhausted",
             "mechanism_known_cause_unresolved"),
        )
        timeout = {"status": "timeout", "algorithm": "astar"}
        self.assertEqual(
            classify_outcome(timeout, reachable),
            ("timeout", "termination_confirmed_root_cause_unresolved"),
        )

    def test_common_success_paths_average_stochastic_runs_per_map(self):
        rows = [
            {
                "map_id": "shared", "algorithm": "astar", "resolution": "100",
                "parameters": "resolution=100", "status": "success",
                "path_length": "10",
            },
            {
                "map_id": "shared", "algorithm": "rrt", "resolution": "",
                "parameters": "step_size=50;max_iterations=20000",
                "status": "success", "path_length": "8",
            },
            {
                "map_id": "shared", "algorithm": "rrt", "resolution": "",
                "parameters": "step_size=50;max_iterations=20000",
                "status": "success", "path_length": "12",
            },
            {
                "map_id": "shared", "algorithm": "prm", "resolution": "",
                "parameters": "samples=1000;neighbors=30",
                "status": "success", "path_length": "9",
            },
            {
                "map_id": "astar_only", "algorithm": "astar",
                "resolution": "100", "parameters": "resolution=100",
                "status": "success", "path_length": "3",
            },
        ]
        per_map, summary = common_success_path_tables(rows)
        self.assertEqual([row["map_id"] for row in per_map], ["shared"])
        self.assertEqual(per_map[0]["rrt_successful_runs"], 2)
        self.assertEqual(per_map[0]["rrt_path_length_mean"], 10.0)
        self.assertEqual(
            [row["mean_of_map_means"] for row in summary],
            [10.0, 10.0, 9.0],
        )
        self.assertEqual(
            [row["common_map_count"] for row in summary], [1, 1, 1]
        )


if __name__ == "__main__":
    unittest.main()
