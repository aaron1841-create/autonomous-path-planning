"""Integration checks for the benchmark runner and independent path verifier."""

import csv
import json
import subprocess
import tempfile
import unittest
from pathlib import Path

from scripts.benchmark import segment_collides, validate_visualization


ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / "src" / "benchmark.out"


class TestBenchmarkRunner(unittest.TestCase):
    def test_independent_collision_check_includes_rectangle_boundary(self):
        rectangle = [[4.0, 4.0, 6.0, 6.0]]
        self.assertTrue(segment_collides([0.0, 4.0], [10.0, 4.0], rectangle))
        self.assertTrue(segment_collides([0.0, 0.0], [4.0, 4.0], rectangle))
        self.assertFalse(segment_collides([0.0, 0.0], [3.0, 3.0], rectangle))

    def test_runner_writes_all_algorithms_and_visualization_geometry(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            map_file = directory / "open.map"
            map_file.write_text(
                "MAP 1\n"
                "SIZE 1000 1000\n"
                "META open 0 0 3\n"
                "OBSTACLES 0\n"
                "START 50 50\n"
                "GOAL 950 950\n",
                encoding="ascii",
            )
            csv_file = directory / "results.csv"
            json_file = directory / "view.json"
            subprocess.run(
                [
                    str(RUNNER), "--map", str(map_file), "--algorithm", "all",
                    "--csv", str(csv_file), "--json", str(json_file),
                    "--resolution", "50", "--step-size", "2000",
                    "--max-iterations", "10", "--samples", "10",
                    "--neighbors", "9", "--seed", "5",
                ],
                check=True,
                capture_output=True,
                text=True,
            )

            with csv_file.open(newline="", encoding="utf-8") as source:
                rows = list(csv.DictReader(source))
            document = json.loads(json_file.read_text(encoding="utf-8"))
            self.assertEqual(
                {row["algorithm"] for row in rows}, {"astar", "rrt", "prm"}
            )
            self.assertTrue(all(row["status"] == "success" for row in rows))
            self.assertTrue(all(row["path_length"] for row in rows))
            for row in rows:
                if row["algorithm"] == "prm":
                    self.assertTrue(row["roadmap_build_ms"])
                    self.assertTrue(row["query_ms"])
                    self.assertTrue(row["roadmap_nodes"])
                else:
                    self.assertEqual(row["roadmap_build_ms"], "")
                    self.assertEqual(row["query_ms"], "")
            self.assertEqual(len(document["map"]["obstacles"]), 0)
            self.assertEqual(document["map"]["generation_seed"], 3)
            for algorithm in ("astar", "rrt", "prm"):
                self.assertTrue(validate_visualization(document, algorithm))
                run = next(
                    item for item in document["runs"]
                    if item["algorithm"] == algorithm
                )
                self.assertTrue(run["path_valid"])
                self.assertEqual(run["path"][0], document["map"]["start"])
                self.assertEqual(run["path"][-1], document["map"]["goal"])
                self.assertEqual(
                    run["random_seed"], None if algorithm == "astar" else 5
                )


if __name__ == "__main__":
    unittest.main()
