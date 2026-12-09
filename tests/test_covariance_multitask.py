import copy
import json
import unittest
import numpy as np
import mujoco
from perception_mpc.paths import ROOT
from perception_mpc.experiments.run_covariance_multitask_setup import settings
from perception_mpc.simulation.experiment import create_episode
from perception_mpc.simulation.placement_support import support_height, stack_score
from perception_mpc.analysis.whole_arm_clearance import ClearanceEvaluator


class MultitaskSupport(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = json.loads((ROOT/'configs/covariance_multitask_setup_v1.json').read_text())
        cls.base = json.loads((ROOT/cls.config['base_frozen']).read_text())['effective']

    def test_old_geometry_and_sensor_isolation(self):
        original = copy.deepcopy(self.base)
        for task in self.config['tasks']:
            e = settings(self.base, self.config, task)
            self.assertEqual(e['evaluator_sensor_settings']['noise_only']['dropout_interval_s'], [0., 0.])
            self.assertEqual(e['evaluator_sensor_settings']['outage_only']['degradation_std_multiplier'], 1.)
        self.assertEqual(self.base, original)
        self.assertEqual(settings(self.base,self.config,'passage')['scene'], self.base['scene'])
        self.assertEqual(support_height(self.base['scene']),self.base['scene']['table']['height'])

    def test_dynamic_support_and_forbidden_pairs(self):
        e = settings(self.base, self.config, 'stack')
        m,d,s,ref,_ = create_episode(e['task'],scene_config=e['scene'])
        self.assertEqual(m.nq,23)
        self.assertAlmostEqual(support_height(s), .82)
        pairs = ClearanceEvaluator(m,[]).pairs
        base_geom = m.geom('placement_support_geom').id
        self.assertTrue(any(target==base_geom for _,target,_,_,_ in pairs))
        self.assertFalse(any(target==base_geom and group=='object' for _,target,group,_,_ in pairs))
        # A correctly aligned but hovering payload is not a supported stack.
        adr = m.jnt_qposadr[m.joint('object_free').id]
        d.qpos[adr:adr+3] = [*s['target']['position_xy'], support_height(s)+s['object']['size'][2]/2+.003]
        d.qpos[adr+3:adr+7] = [1,0,0,0]
        mujoco.mj_forward(m,d)
        self.assertFalse(stack_score(m,d,s,e['task'])['passed'])
        d.qpos[adr+2] -= .0031
        mujoco.mj_forward(m,d)
        self.assertTrue(stack_score(m,d,s,e['task'])['passed'])
        base_adr=m.jnt_qposadr[m.joint('placement_support_free').id]
        d.qpos[base_adr] += .01
        mujoco.mj_forward(m,d)
        self.assertFalse(stack_score(m,d,s,e['task'])['passed'])


if __name__ == '__main__':
    unittest.main()
