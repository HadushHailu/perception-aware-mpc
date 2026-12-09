import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from perception_mpc.controllers import joint_directional_mpc
from perception_mpc.controllers.consistent_envelope_mpc import ConsistentEnvelopeNMPC
from perception_mpc.experiments import run_covariance_safety_setup_v2 as setup
from perception_mpc.paths import ROOT


class ContinuationGuards(unittest.TestCase):
    def test_adapter_binding_restores_original_policy(self):
        original = joint_directional_mpc.JointDirectionalNMPC
        original_replay = setup.first.JointDirectionalNMPC
        with setup.bind_adapter():
            self.assertIs(joint_directional_mpc.JointDirectionalNMPC, ConsistentEnvelopeNMPC)
            self.assertIs(setup.first.JointDirectionalNMPC, ConsistentEnvelopeNMPC)
        self.assertIs(joint_directional_mpc.JointDirectionalNMPC, original)
        self.assertIs(setup.first.JointDirectionalNMPC, original_replay)

    def test_second_execution_never_starts_an_episode(self):
        config = json.loads((ROOT / 'configs/covariance_safety_setup_v2.json').read_text())
        with tempfile.TemporaryDirectory() as name:
            output = Path(name)
            (output / 'execution_started.json').write_text('{}')
            with patch.object(setup, 'verify', return_value=dict(config=config, effective={}, kinematic_preflight=dict(passed=True))):
                with patch.dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'):
                    with patch.object(setup.first, 'run') as plant:
                        with self.assertRaises(FileExistsError):
                            setup.execute(output)
                        plant.assert_not_called()


if __name__ == '__main__':
    unittest.main()
