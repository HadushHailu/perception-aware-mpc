"""Frozen source drift must stop validation before numerical execution."""
import hashlib
from pathlib import Path
import tempfile
import unittest

from perception_mpc.experiments.validate_patil_reconstruction import verify_source_pins


class SourcePinChecks(unittest.TestCase):
    def test_frozen_source_accepted_then_modified_source_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / 'solver.py'
            source.write_bytes(b'frozen solver')
            protocol = {'numerical_source_sha256': {
                'solver.py': hashlib.sha256(source.read_bytes()).hexdigest()}}
            verify_source_pins(protocol, root)
            source.write_bytes(b'changed solver')
            with self.assertRaisesRegex(ValueError, 'Numerical source differs'):
                verify_source_pins(protocol, root)


if __name__ == '__main__':
    unittest.main()
