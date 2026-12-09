"""Keep transport clearance distinct from a closer retreat/table approach."""
import csv
import gzip
import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from perception_mpc.analysis.analyze_common_phases import analyze


class PhaseAnalysisChecks(unittest.TestCase):
    def test_physics_phase_and_held_error_windows_are_not_mixed(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);episode=root/'nominal/grasp_1/joint'
            (episode/'recording').mkdir(parents=True);(episode/'clearance').mkdir()
            (root/'report.json').write_text(json.dumps({'runs':[dict(scenario='nominal',grasp_seed=1,sensor_seed=2,mode='joint')]}))
            np.savez(episode/'recording/states.npz',states=np.array([[.1],[.2]]),kinds=np.array([2,2]),phases=np.array(['transfer','retreat']))
            with gzip.open(episode/'clearance/clearance.csv.gz','wt',newline='') as stream:
                writer=csv.DictWriter(stream,fieldnames=['time_s','distance_m','environment','group','body','target_geom_name'])
                writer.writeheader()
                writer.writerow(dict(time_s=.10000000000001,distance_m=.05,environment='obstacle',group='carried_object',body='object',target_geom_name='wall'))
                writer.writerow(dict(time_s=.2,distance_m=.01,environment='table',group='gripper',body='finger',target_geom_name='table'))
            (episode/'recording/updates.json').write_text(json.dumps([dict(simulation_time_s=.1,phase='transfer'),dict(simulation_time_s=.2,phase='retreat')]))
            (episode/'belief_evaluation.json').write_text(json.dumps([dict(time_s=.1,position_nees=3.,position_error_m=.001),dict(time_s=.2,position_nees=100.,position_error_m=1.)]))
            (episode/'uncertainty_config.json').write_text(json.dumps(dict(degradation_interval_s=[0,0],camera_delay_s=0)))
            result=analyze(root)[0]
            self.assertEqual(result['phase_minima']['transfer/carried_object_obstacle']['distance_m'],.05)
            self.assertEqual(result['phase_minima']['retreat/all_forbidden_pairs']['distance_m'],.01)
            held=result['estimation_diagnostics']['held_all']
            self.assertEqual(held['samples'],1);self.assertEqual(held['mean_position_nees'],3.)
            self.assertEqual(held['rms_position_error_mm'],1.)
            self.assertIsNone(result['estimation_diagnostics']['noisy_arrival_window']['mean_position_nees'])


if __name__=='__main__':unittest.main()
