"""Tests for exact axis-aligned rectangle connectivity classification."""

import tempfile
import unittest
from pathlib import Path

from scripts.rectilinear_connectivity import (
    RectilinearConnectivity,
    RectilinearMap,
    deterministic_query_pairs,
)


def make_map(obstacles, start=(1.0, 5.0), goal=(9.0, 5.0)):
    return RectilinearMap(
        map_id="test",
        map_file=Path("test.map"),
        kind="test",
        target_density_percent=0,
        actual_density_percent=0.0,
        seed=1,
        width=10.0,
        height=10.0,
        start=start,
        goal=goal,
        obstacles=tuple(obstacles),
    )


class TestRectilinearConnectivity(unittest.TestCase):
    def test_open_map_is_connected_and_has_repeatable_query_pairs(self):
        connectivity = RectilinearConnectivity(make_map([]))
        result = connectivity.classify((1.0, 1.0), (9.0, 9.0))
        self.assertTrue(result.path_exists)
        self.assertEqual(result.component_count, 1)
        pairs = deterministic_query_pairs(connectivity, 2, 17)
        self.assertEqual(pairs, deterministic_query_pairs(connectivity, 2, 17))
        self.assertEqual(len({point for pair in pairs for point in pair}), 4)

    def test_full_rectangle_wall_separates_start_and_goal(self):
        connectivity = RectilinearConnectivity(
            make_map([(4.0, 0.0, 6.0, 10.0)])
        )
        result = connectivity.classify((1.0, 5.0), (9.0, 5.0))
        self.assertFalse(result.path_exists)
        self.assertEqual(result.component_count, 2)

    def test_positive_width_gap_remains_connected(self):
        connectivity = RectilinearConnectivity(make_map([
            (4.0, 0.0, 6.0, 4.9),
            (4.0, 5.1, 6.0, 10.0),
        ]))
        self.assertTrue(connectivity.classify(
            (1.0, 5.0), (9.0, 5.0)
        ).path_exists)

    def test_touching_rectangles_form_a_closed_barrier(self):
        connectivity = RectilinearConnectivity(make_map([
            (4.0, 0.0, 6.0, 5.0),
            (4.0, 5.0, 6.0, 10.0),
        ]))
        self.assertFalse(connectivity.classify(
            (1.0, 5.0), (9.0, 5.0)
        ).path_exists)

    def test_closed_obstacle_boundary_invalidates_endpoint(self):
        connectivity = RectilinearConnectivity(
            make_map([(4.0, 4.0, 6.0, 6.0)])
        )
        result = connectivity.classify((4.0, 5.0), (9.0, 5.0))
        self.assertFalse(result.start_free)
        self.assertFalse(result.path_exists)

    def test_map_file_parser_reads_stored_rectangle_geometry(self):
        from scripts.rectilinear_connectivity import read_map

        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "sample.map"
            path.write_text(
                "MAP 1\nSIZE 10 10\nMETA open 10 10 7\n"
                "OBSTACLES 1\nRECT 4 0 6 10\nSTART 1 5\nGOAL 9 5\n",
                encoding="ascii",
            )
            result = RectilinearConnectivity(read_map(path))
            self.assertFalse(result.classify((1, 5), (9, 5)).path_exists)


if __name__ == "__main__":
    unittest.main()
