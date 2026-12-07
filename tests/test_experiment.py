"""Integration checks for task completion and failure accounting."""

from perception_mpc.paths import CONFIG_DIR
import json
from pathlib import Path
import tempfile
import unittest

from perception_mpc.paths import ROOT
from perception_mpc.simulation.experiment import run


class TransportChecks(unittest.TestCase):
    def setUp(self):
        self.task = json.loads((CONFIG_DIR/"task_config.json").read_text())
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.output = Path(self.directory.name)

    def test_nominal_success_and_repeatability(self):
        first = run(self.task, self.output/"first")
        second = run(self.task, self.output/"second")
        self.assertTrue(first["success"])
        self.assertFalse(first["collision"])
        for key in ["placement_error_xy_m", "placement_error_z_m", "object_path_length_m"]:
            self.assertAlmostEqual(first[key], second[key], places=10)

    def test_timeout_cannot_count_as_success(self):
        self.task["timeout_seconds"] = 1.
        result = run(self.task, self.output)
        self.assertFalse(result["completed"])
        self.assertFalse(result["success"])

    def test_low_clearance_detects_collision_and_failure(self):
        # Deliberately route through the obstacle height to test failure accounting.
        self.task["clearance_above_obstacles"] = -.10
        result = run(self.task, self.output)
        self.assertTrue(result["collision"])
        self.assertFalse(result["success"])


if __name__ == "__main__":
    unittest.main()
