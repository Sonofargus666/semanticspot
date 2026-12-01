import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from simulation.prepare_world import build_world


ROOT = Path(__file__).resolve().parents[1]
SAMPLE = "#VRML_SIM R2025a utf8\nSpot {\n  rotation 0 0 1 1.83\n}\nRubberDuck {\n}\n"


class PrepareWorldTests(unittest.TestCase):
    def test_mount_is_attached_to_spot_and_preserves_surroundings(self):
        world = build_world(SAMPLE)
        spot, surroundings = world.split("\n}\n", 1)
        self.assertIn('controller "<extern>"', spot)
        self.assertIn("rotation 0 0 1 1.83", spot)
        for device in ("semanticspot rgbd color", "semanticspot rgbd depth"):
            self.assertEqual(spot.count(f'name "{device}"'), 1)
        self.assertEqual(surroundings, "RubberDuck {\n}\n")

    def test_modified_or_wrong_version_world_is_rejected(self):
        cases = (build_world(SAMPLE), SAMPLE.replace("R2025a", "R2023b"),
                 SAMPLE + "Spot {\n}\n")
        for world in cases:
            with self.subTest(world=world), self.assertRaises(ValueError):
                build_world(world)

    def test_preparing_twice_preserves_existing_files(self):
        with tempfile.TemporaryDirectory() as temp:
            source = Path(temp, "stock.wbt")
            output = Path(temp, "session", "rgbd.wbt")
            source.write_text(SAMPLE, encoding="utf-8")
            command = [sys.executable, str(ROOT / "simulation/prepare_world.py"),
                       str(source), "--output", str(output)]
            for _ in range(2):
                subprocess.run(command, capture_output=True, check=True)
            self.assertEqual(output.read_text(), build_world(SAMPLE))
            output.write_text("custom world\n", encoding="utf-8")
            self.assertNotEqual(subprocess.run(command, capture_output=True).returncode, 0)
            self.assertEqual(output.read_text(), "custom world\n")
            self.assertEqual(source.read_text(), SAMPLE)
