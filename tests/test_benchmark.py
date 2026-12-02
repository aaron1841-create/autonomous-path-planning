"""Integration checks for the benchmark runner and independent path verifier."""

import csv
import json
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from scripts.benchmark import (
    PRM_NEIGHBOR_SWEEP,
    PRM_SAMPLE_SWEEP,
    RRT_ITERATION_SWEEP,
    RRT_STEP_SWEEP,
    make_jobs,
    run_benchmark,
    segment_collides,
    validate_visualization,
)
from scripts.benchmark_prm_reuse import write_csv_file


ROOT = Path(__file__).resolve().parents[1]
RUNNER = ROOT / "src" / "benchmark.out"


class TestBenchmarkRunner(unittest.TestCase):
    def test_prm_experiment_csv_writer_uses_lf_line_endings(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "results.csv"
            write_csv_file(path, ["metric"], [{"metric": "value"}])
            self.assertEqual(path.read_bytes(), b"metric\nvalue\n")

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

    def test_prm_reuse_builds_once_and_records_each_query(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            map_file = directory / "open.map"
            map_file.write_text(
                "MAP 1\nSIZE 1000 1000\nMETA open 0 0 3\n"
                "OBSTACLES 0\nSTART 50 50\nGOAL 950 950\n",
                encoding="ascii",
            )
            csv_file = directory / "reuse.csv"
            json_file = directory / "reuse.json"
            subprocess.run(
                [
                    str(RUNNER), "--map", str(map_file),
                    "--algorithm", "prm-reuse", "--reuse-queries", "4",
                    "--samples", "20", "--neighbors", "19", "--seed", "5",
                    "--csv", str(csv_file), "--json", str(json_file),
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            with csv_file.open(newline="", encoding="utf-8") as source:
                rows = list(csv.DictReader(source))
            document = json.loads(json_file.read_text(encoding="utf-8"))
            self.assertEqual(len(rows), 4)
            self.assertEqual([row["query_index"] for row in rows], ["0", "1", "2", "3"])
            self.assertEqual(
                [row["roadmap_reused"] for row in rows],
                ["first", "reused", "reused", "reused"],
            )
            self.assertTrue(rows[0]["roadmap_build_ms"])
            self.assertTrue(all(not row["roadmap_build_ms"] for row in rows[1:]))
            self.assertTrue(all(row["query_ms"] for row in rows))
            self.assertTrue(all(row["status"] == "success" for row in rows))
            for index in range(4):
                self.assertTrue(
                    validate_visualization(document, "prm_reuse", index)
                )

    def test_prm_reuse_accepts_distinct_endpoint_pairs(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            map_file = directory / "open.map"
            map_file.write_text(
                "MAP 1\nSIZE 1000 1000\nMETA open 0 0 3\n"
                "OBSTACLES 0\nSTART 50 50\nGOAL 950 950\n",
                encoding="ascii",
            )
            pairs_file = directory / "pairs.txt"
            pairs_file.write_text(
                "100 100 900 900\n100 900 900 100\n",
                encoding="ascii",
            )
            csv_file = directory / "reuse.csv"
            json_file = directory / "reuse.json"
            subprocess.run(
                [
                    str(RUNNER), "--map", str(map_file),
                    "--algorithm", "prm-reuse", "--reuse-queries", "2",
                    "--query-pairs", str(pairs_file),
                    "--samples", "20", "--neighbors", "19", "--seed", "5",
                    "--csv", str(csv_file), "--json", str(json_file),
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            with csv_file.open(newline="", encoding="utf-8") as source:
                rows = list(csv.DictReader(source))
            document = json.loads(json_file.read_text(encoding="utf-8"))
            self.assertEqual(
                [(row["start_x"], row["start_y"], row["goal_x"], row["goal_y"])
                 for row in rows],
                [("100", "100", "900", "900"),
                 ("100", "900", "900", "100")],
            )
            for index, row in enumerate(document["runs"]):
                self.assertEqual(row["start"], [[100, 100], [100, 900]][index])
                self.assertEqual(row["goal"], [[900, 900], [900, 100]][index])
                self.assertTrue(
                    validate_visualization(document, "prm_reuse", index)
                )

    def test_prm_rejects_malformed_query_pair_rows(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            map_file = directory / "open.map"
            map_file.write_text(
                "MAP 1\nSIZE 1000 1000\nMETA open 0 0 3\n"
                "OBSTACLES 0\nSTART 50 50\nGOAL 950 950\n",
                encoding="ascii",
            )
            pairs_file = directory / "pairs.txt"
            pairs_file.write_text("100 100 900 900 extra\n", encoding="ascii")
            result = subprocess.run(
                [
                    str(RUNNER), "--map", str(map_file),
                    "--algorithm", "prm", "--query-pairs", str(pairs_file),
                    "--samples", "20", "--neighbors", "19",
                    "--csv", str(directory / "result.csv"),
                    "--json", str(directory / "result.json"),
                ],
                capture_output=True,
                text=True,
                check=False,
            )
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("Unable to read valid query pairs", result.stderr)

    def test_tuning_plan_covers_requested_parameter_product(self):
        args = SimpleNamespace(
            algorithm_seed=10001,
            reuse_queries=5,
            rrt_step_size=25,
            rrt_max_iterations=20000,
            prm_samples=400,
            prm_neighbors=12,
        )
        jobs = make_jobs(args, "tune")
        prm_jobs = [job for job in jobs if job["algorithm"] == "prm"]
        rrt_jobs = [job for job in jobs if job["algorithm"] == "rrt"]
        reuse_jobs = [job for job in jobs if job["algorithm"] == "prm_reuse"]
        astar_jobs = [job for job in jobs if job["algorithm"] == "astar"]
        self.assertEqual(len(prm_jobs), 3 * len(PRM_SAMPLE_SWEEP) *
                         len(PRM_NEIGHBOR_SWEEP))
        self.assertEqual(len(rrt_jobs), 3 * len(RRT_STEP_SWEEP) *
                         len(RRT_ITERATION_SWEEP))
        self.assertEqual(len(reuse_jobs), 3)
        self.assertEqual(len(astar_jobs), 4)
        self.assertEqual(
            {(job["samples"], job["neighbors"]) for job in prm_jobs},
            {(samples, neighbors) for samples in PRM_SAMPLE_SWEEP
             for neighbors in PRM_NEIGHBOR_SWEEP},
        )

    def test_resume_preserves_completed_rows_and_retries_incomplete_job(self):
        with tempfile.TemporaryDirectory() as temporary:
            args = SimpleNamespace(
                output_dir=Path(temporary),
                binary=RUNNER,
                compiler="gcc",
                compile_flags="-std=c17 -Wall -Wextra -O2",
                mode="small",
                map_seed=1,
                algorithm_seed=1,
                time_limit_ms=5000.0,
                rrt_step_size=25.0,
                rrt_max_iterations=20000,
                prm_samples=400,
                prm_neighbors=12,
                reuse_queries=5,
                resume=False,
            )
            one_map = (("open",), (20,), 1, (50,), 3)
            jobs = [
                {"algorithm": "astar", "resolution": 50},
                {
                    "algorithm": "rrt", "step_size": 25,
                    "max_iterations": 100, "seed": 1,
                },
            ]
            original_run = subprocess.run
            runner_calls = 0

            def interrupt_second_runner(command, *run_args, **run_kwargs):
                nonlocal runner_calls
                if command[0] == str(RUNNER.resolve()):
                    runner_calls += 1
                    if runner_calls == 2:
                        raise KeyboardInterrupt
                return original_run(command, *run_args, **run_kwargs)

            with (
                patch("scripts.benchmark.plan_for_map", return_value=one_map),
                patch("scripts.benchmark.make_jobs", return_value=jobs),
            ):
                with patch(
                    "scripts.benchmark.subprocess.run",
                    side_effect=interrupt_second_runner,
                ):
                    output_dir, completed = run_benchmark(args)
                self.assertFalse(completed)
                with (output_dir / "results.csv").open(
                    newline="", encoding="utf-8"
                ) as results_file:
                    first_rows = list(csv.DictReader(results_file))
                first_experiment_id = first_rows[0]["experiment_id"]
                self.assertEqual(len(first_rows), 1)
                args.resume = True
                run_benchmark(args)
                with (output_dir / "results.csv").open(
                    newline="", encoding="utf-8"
                ) as results_file:
                    resumed_rows = list(csv.DictReader(results_file))
            self.assertEqual(len(resumed_rows), 2)
            self.assertEqual(
                {row["experiment_id"] for row in resumed_rows},
                {first_experiment_id},
            )
            self.assertNotIn(b"\r", (output_dir / "results.csv").read_bytes())
            self.assertNotIn(b"\r", (output_dir / "summary.csv").read_bytes())


if __name__ == "__main__":
    unittest.main()
