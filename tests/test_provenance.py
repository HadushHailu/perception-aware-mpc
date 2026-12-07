"""Verify moved sources can still be identified and archived for new studies."""
import hashlib
from pathlib import Path
import tempfile
import unittest

from perception_mpc.paths import ROOT
from perception_mpc.provenance import source_file, source_hashes, snapshot_sources


class ProvenanceChecks(unittest.TestCase):
    def test_legacy_inputs_resolve_and_all_runtime_sources_are_hashed(self):
        self.assertEqual(source_file("belief_mpc.py"), ROOT/"perception_mpc/controllers/belief_mpc.py")
        hashes=source_hashes(["DELAY_COVARIANCE_SPEC.md"])
        self.assertIn("perception_mpc/estimation/delayed_covariance.py",hashes)
        self.assertIn("configs/scene_config.json",hashes)
        self.assertIn("requirements-lock.txt",hashes)
        self.assertIn("docs/DELAY_COVARIANCE_SPEC.md",hashes)
        self.assertFalse(any(name.startswith("outputs/") for name in hashes))

    def test_snapshot_preserves_hashes_and_rejects_changed_source(self):
        hashes=source_hashes(["experiment.py"])
        with tempfile.TemporaryDirectory() as directory:
            snapshot_sources(hashes,Path(directory))
            for name,digest in hashes.items():
                self.assertEqual(hashlib.sha256((Path(directory)/name).read_bytes()).hexdigest(),digest)
            changed=dict(hashes)
            changed["configs/task_config.json"]="0"*64
            with self.assertRaises(RuntimeError):
                snapshot_sources(changed,Path(directory))
