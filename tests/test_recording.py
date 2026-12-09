"""Full-state replay, release and observation provenance integration checks."""
import json
from pathlib import Path
import tempfile
import unittest

import mujoco
import numpy as np

from perception_mpc.paths import CONFIG_DIR
from perception_mpc.simulation.experiment import run
from perception_mpc.simulation.replay import RecordedEpisode


class RecordingChecks(unittest.TestCase):
    def setUp(self):
        self.directory=tempfile.TemporaryDirectory();self.addCleanup(self.directory.cleanup);self.root=Path(self.directory.name)
        self.task=json.loads((CONFIG_DIR/'task_config.json').read_text())

    def test_capture_preserves_physics_and_replays_release_and_hidden_reset(self):
        self.task['object_mass_scale']=1.2;offset=np.array([.004,-.003,.001])
        baseline=run(self.task,self.root/'plain',grasp_offset_hand_m=offset)
        captured=run(self.task,self.root/'captured',grasp_offset_hand_m=offset,record=True)
        for name in ['success','collision','placement_error_xy_m','placement_error_z_m','object_path_length_m']:
            self.assertEqual(baseline[name],captured[name])
        plain=np.genfromtxt(self.root/'plain/trajectory.csv',delimiter=',',names=True,dtype=None,encoding='utf-8')
        recorded=np.genfromtxt(self.root/'captured/trajectory.csv',delimiter=',',names=True,dtype=None,encoding='utf-8')
        for name in plain.dtype.names:
            if name!='command_compute_s':np.testing.assert_array_equal(plain[name],recorded[name])
        episode=RecordedEpisode(self.root/'captured/recording');audit=episode.audit()
        self.assertTrue(audit['passed'],audit);self.assertGreater(audit['physics_transitions'],6000)
        weld=episode.model.equality('transport_grasp').id
        np.testing.assert_allclose(episode.model.eq_data[weld,3:6],episode.model.site_pos[episode.model.site('grasp_site').id]+offset)
        episode.restore(0);self.assertTrue(episode.data.eq_active[weld]);episode.restore(-1);self.assertFalse(episode.data.eq_active[weld])
        self.assertAlmostEqual(episode.data.time,captured['duration_s'])
        times,indices=episode.frame_indices(30)
        self.assertLessEqual(float(np.max(times-episode.times[indices])),episode.model.opt.timestep+1e-9)
        self.assertEqual(len(times),421)

    def test_original_delayed_and_missing_observations_are_preserved(self):
        self.task['timeout_seconds']=.8
        sensor=json.loads((CONFIG_DIR/'uncertainty_config.json').read_text())
        sensor.update(camera_delay_s=.1,dropout_interval_s=[.2,.4],process_force_std_n=0.)
        run(self.task,self.root/'delayed',controller='belief-grasp-directional',uncertainty_settings=sensor,record=True)
        episode=RecordedEpisode(self.root/'delayed/recording');self.assertTrue(episode.audit()['passed'])
        self.assertFalse(episode.updates[0]['observations'])
        frames=[(u,o) for u in episode.updates for o in u['observations'] if o is not None]
        self.assertGreater(len(frames),0)
        for update,frame in frames:
            self.assertAlmostEqual(update['arrival_time_s']-frame['capture_time_s'],.1)
            self.assertFalse(.2-1e-8<=frame['capture_time_s']<.4-1e-8)
            self.assertEqual(np.array(frame['rotation_camera']).shape,(3,3))
            self.assertNotIn('grasp_offset_hand_m_evaluator_only',frame)
        holds=[u for u in episode.updates if not any(o is not None for o in u['observations'])]
        self.assertTrue(holds)
        self.assertTrue(all(u['joint_policy_record_index'] is None for u in holds))

    def test_corruption_and_overwrite_are_rejected(self):
        self.task['timeout_seconds']=.1;run(self.task,self.root/'short',record=True)
        folder=self.root/'short/recording';episode=RecordedEpisode(folder)
        for fps in [0,-1,float('nan')]:
            with self.assertRaises(ValueError):episode.frame_indices(fps)
        with self.assertRaises(FileExistsError):run(self.task,self.root/'short',record=True)
        path=folder/'model.mjb';path.write_bytes(path.read_bytes()+b'corrupt')
        with self.assertRaisesRegex(ValueError,'checksum mismatch'):RecordedEpisode(folder)


if __name__=='__main__':unittest.main()
