"""Tests for deterministic standard-library map generation."""

import sys
import subprocess
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.generate_maps import (  # noqa: E402
    MAP_KINDS,
    generate_map,
    union_area,
    write_map,
)


class TestMapGeneration(unittest.TestCase):
    def test_all_layouts_hit_requested_density_and_keep_endpoints_free(self):
        for kind in MAP_KINDS:
            for density in (10, 20, 30, 40):
                with self.subTest(kind=kind, density=density):
                    map_data = generate_map(kind, density, seed=8675309)
                    area = union_area(map_data.obstacles)
                    self.assertAlmostEqual(
                        area / (map_data.width * map_data.height) * 100,
                        density,
                        places=10,
                    )
                    self.assertAlmostEqual(
                        map_data.actual_density_percent, density, places=10
                    )
                    for point in (map_data.start, map_data.goal):
                        self.assertGreaterEqual(point[0], 0)
                        self.assertGreaterEqual(point[1], 0)
                        self.assertLessEqual(point[0], map_data.width)
                        self.assertLessEqual(point[1], map_data.height)
                        self.assertFalse(
                            any(
                                rect[0] <= point[0] <= rect[2]
                                and rect[1] <= point[1] <= rect[3]
                                for rect in map_data.obstacles
                            )
                        )

    def test_same_seed_reproduces_map(self):
        self.assertEqual(
            generate_map("maze", 30, seed=1234),
            generate_map("maze", 30, seed=1234),
        )

    def test_union_area_does_not_double_count_overlaps(self):
        rectangles = [(0, 0, 10, 10), (5, 5, 15, 15)]
        self.assertEqual(union_area(rectangles), 175)

    def test_map_file_contains_c_reader_format_and_generation_metadata(self):
        map_data = generate_map("narrow", 10, seed=99)
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "nested" / "narrow.map"
            write_map(map_data, output)
            lines = output.read_text(encoding="ascii").splitlines()
        self.assertEqual(lines[0], "MAP 1")
        self.assertEqual(lines[1], "SIZE 1000 1000")
        self.assertEqual(lines[2], "META narrow 10 10 99")
        self.assertTrue(lines[3].startswith("OBSTACLES "))
        self.assertTrue(lines[-2].startswith("START "))
        self.assertTrue(lines[-1].startswith("GOAL "))

    def test_invalid_density_is_rejected(self):
        with self.assertRaises(ValueError):
            generate_map("open", 15, seed=1)

    def test_cli_generates_each_layout(self):
        repository_root = Path(__file__).resolve().parents[1]
        script = repository_root / "scripts" / "generate_maps.py"
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run(
                [
                    sys.executable,
                    str(script),
                    "--kind",
                    "all",
                    "--density",
                    "10",
                    "--count",
                    "1",
                    "--seed",
                    "7",
                    "--output",
                    directory,
                ],
                check=True,
                capture_output=True,
                text=True,
            )
            generated = sorted(Path(directory).glob("*.map"))
        self.assertEqual(len(generated), len(MAP_KINDS))
        self.assertEqual(
            {path.name.split("_", maxsplit=1)[0] for path in generated},
            set(MAP_KINDS),
        )


if __name__ == "__main__":
    unittest.main()
