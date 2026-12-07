from perception_mpc.paths import CONFIG_DIR
from dataclasses import replace
import json
import unittest

import numpy as np

from perception_mpc.paths import ROOT
from perception_mpc.estimation.delayed_estimator import FixedLagPoseEstimator
from perception_mpc.simulation.experiment import create_episode
from perception_mpc.simulation.simulation_sensors import SimulationSensors
from perception_mpc.estimation.uncertainty import PoseFilter, PoseObservation


class DelayedEstimatorChecks(unittest.TestCase):
    def setUp(self):
        self.settings=json.loads((CONFIG_DIR/"uncertainty_config.json").read_text())

    def measurement(self,t,camera="camera"):
        return PoseObservation(camera,np.array([.1*t,.02*t,1.]),np.eye(3),
                               np.zeros(3),np.eye(3),0.,60.,t)

    def test_replay_matches_chronological_filter_and_adaptation(self):
        filtered=PoseFilter(self.settings,"adaptive")
        replay=FixedLagPoseEstimator(filtered,.7)
        # Long enough to prune old snapshots. Camera delivery order differs
        # across ticks; both observations refer to their historical extrinsics.
        for k in range(24):
            batch=[self.measurement((k-3)*.1,c) for c in ("a","b")] if k>=3 else []
            replay.update(k*.1,batch)
            expected=PoseFilter(self.settings,"adaptive")
            for j in range(k+1):
                if j:
                    expected.predict(.1)
                if j<=k-3:
                    for c in ("a","b"):
                        expected.update(self.measurement(j*.1,c))
            np.testing.assert_allclose(filtered.position,expected.position,atol=1e-12)
            np.testing.assert_allclose(filtered.P,expected.P,atol=1e-12)
            for name in expected.scales:
                np.testing.assert_allclose(filtered.scales[name],expected.scales[name],atol=1e-12)
        self.assertLessEqual(len(replay.frames),9)
        self.assertEqual(replay.rejected_old,0)

    def test_rejects_old_future_and_duplicate_frames(self):
        replay=FixedLagPoseEstimator(PoseFilter(self.settings,"fixed"),.3)
        replay.update(0,[self.measurement(0)])
        replay.update(.1,[self.measurement(0),self.measurement(.2)])
        for t in [.2,.3,.4]: replay.update(t,[])
        replay.update(.5,[self.measurement(0)])
        self.assertEqual(replay.rejected_old,1)
        self.assertEqual(replay.rejected_invalid,1)
        self.assertEqual(replay.rejected_duplicate,1)
        with self.assertRaises(ValueError): replay.update(.5,[])

    def test_delay_queue_uses_capture_extrinsics_and_causal_delivery(self):
        task=json.loads((CONFIG_DIR/"task_config.json").read_text())
        model,data,scene,_,_=create_episode(task)
        settings={**self.settings,"camera_delay_s":.25,"dropout_interval_s":[0,0]}
        sensor=SimulationSensors(model,data,scene,settings,7)
        for t in [0,.1,.2]:
            self.assertEqual(sensor.observations(model,data,t,.1),[])
        observations=sensor.observations(model,data,.3,.1)
        self.assertTrue(any(o is not None for o in observations))
        for o in observations:
            if o is not None:
                self.assertEqual(o.capture_time_s,0.)
                np.testing.assert_allclose(o.camera_position_world,data.cam_xpos[model.camera(o.camera).id])
        self.assertAlmostEqual(sensor.delivery_records[-1]["ages_s"][0],.3)

    def test_capture_transform_survives_camera_motion(self):
        obs=self.measurement(0)
        moved=replace(obs,position_camera=obs.position_camera-np.array([.4,0,0]),
                      camera_position_world=np.array([.4,0,0]))
        np.testing.assert_allclose(obs.world_pose()[0],moved.world_pose()[0])
        first=PoseFilter(self.settings,"fixed");second=PoseFilter(self.settings,"fixed")
        first.update(obs);second.update(moved)
        first.predict(.3);second.predict(.3)
        np.testing.assert_allclose(first.position,second.position)


if __name__=="__main__":unittest.main()
