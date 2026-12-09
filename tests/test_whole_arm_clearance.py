"""Analytic geometry, coverage, and recorded evaluation isolation checks."""
import json
import gzip
from pathlib import Path
import tempfile
import unittest

import mujoco
import numpy as np

from perception_mpc.analysis.whole_arm_clearance import ClearanceEvaluator
from perception_mpc.paths import CONFIG_DIR
from perception_mpc.simulation.experiment import run


class ClearanceChecks(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_string('''<mujoco><worldbody>
          <geom name="table_top" type="box" size="2 2 .1"/>
          <body name="link0" pos="0 0 2"><geom type="sphere" size=".1"/>
            <body name="link1" pos="0 0 -1"><geom name="arm" type="sphere" size=".1"/>
              <body name="hand" pos="1 0 0"><geom type="sphere" size=".1"/>
                <body name="left_finger" pos="0 .2 0"><geom type="sphere" size=".05"/></body>
              </body>
            </body>
          </body>
          <body name="object" pos="1 0 1"><freejoint/><geom type="sphere" size=".05"/></body>
          <body name="wall" pos=".5 0 1"><geom name="obstacle" type="sphere" size=".1"/></body>
        </worldbody><equality><weld name="transport_grasp" body1="hand" body2="object"/></equality></mujoco>''')
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)

    def test_signed_distance_coverage_and_intended_contact_exclusions(self):
        evaluator = ClearanceEvaluator(self.model, ['wall'])
        rows = evaluator.measure(self.data)
        arm = next(r for r in rows if r['body']=='link1' and r['environment']=='obstacle')
        self.assertAlmostEqual(arm['distance_m'], .3)
        self.assertAlmostEqual(np.linalg.norm(np.array(arm['nearest_points_m'][:3])-arm['nearest_points_m'][3:]), .3)
        table = next(r for r in rows if r['body']=='link1' and r['environment']=='table')
        self.assertAlmostEqual(table['distance_m'], .8)
        self.assertIn('left_finger', evaluator.coverage)
        self.assertTrue(any(r['group']=='gripper' for r in rows))
        self.assertFalse(any(r['body'] in ['link0','object'] and r['environment']=='table' for r in rows))
        self.assertTrue(any(r['group']=='carried_object' for r in rows))
        self.data.eq_active[evaluator.weld] = 0
        self.assertTrue(any(r['group']=='released_object' for r in evaluator.measure(self.data)))
        self.model.body_pos[self.model.body('wall').id, 0] = .15
        mujoco.mj_forward(self.model, self.data)
        arm = next(r for r in evaluator.measure(self.data) if r['body']=='link1' and r['environment']=='obstacle')
        self.assertAlmostEqual(arm['distance_m'], -.05)

    def test_queries_do_not_mutate_state_and_cap_is_explicit(self):
        qpos = self.data.qpos.copy(); ctrl = self.data.ctrl.copy(); poses = self.data.xpos.copy()
        rows = ClearanceEvaluator(self.model, ['wall'], .05).measure(self.data)
        self.assertTrue(all(r['distance_censored'] and r['nearest_points_m'] is None for r in rows))
        np.testing.assert_array_equal(qpos, self.data.qpos)
        np.testing.assert_array_equal(ctrl, self.data.ctrl)
        np.testing.assert_array_equal(poses, self.data.xpos)
        with self.assertRaises(ValueError):
            ClearanceEvaluator(self.model, ['wall'], float('nan'))

    def test_mesh_box_distance_is_cap_independent_on_private_native_model(self):
        xml = '''<mujoco><asset><mesh name="cube" vertex="-.1 -.1 -.1  .1 -.1 -.1  .1 .1 -.1  -.1 .1 -.1  -.1 -.1 .1  .1 -.1 .1  .1 .1 .1  -.1 .1 .1"/></asset>
          <worldbody><geom name="table_top" type="box" size="2 2 .1"/>
          <body name="link0" pos="0 0 2"><geom type="sphere" size=".1"/>
          <body name="hand" pos="0 0 -1"><geom name="mesh" type="mesh" mesh="cube"/></body></body>
          <body name="object" pos="1 0 1"><freejoint/><geom type="sphere" size=".05"/></body>
          <body name="wall" pos="1 0 2"><geom type="box" size=".1 .1 .1"/></body>
          </worldbody><equality><weld name="transport_grasp" body1="hand" body2="object"/></equality></mujoco>'''
        model = mujoco.MjModel.from_xml_string(xml); data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        flags = model.opt.enableflags
        for cap in [1., 10.]:
            evaluator = ClearanceEvaluator(model, ['wall'], cap)
            row = next(r for r in evaluator.measure(data) if r['body']=='hand' and r['environment']=='table')
            self.assertAlmostEqual(row['distance_m'], .8, places=6)
        self.assertEqual(model.opt.enableflags, flags)

    def test_recorded_pipeline_scores_geometry_without_changing_trajectory(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            task = json.loads((CONFIG_DIR/'task_config.json').read_text())
            task['timeout_seconds'] = .04
            plain = run(task, root/'plain')
            recorded = run(task, root/'recorded', record=True)
            self.assertEqual(plain['object_path_length_m'], recorded['object_path_length_m'])
            score = json.loads((root/'recorded/episode_score.json').read_text())
            geometry = score['geometric_clearance']
            self.assertEqual(geometry['samples'], 21)
            self.assertAlmostEqual(geometry['duration_s'], .04)
            self.assertEqual(geometry['censored_rows'], 0)
            self.assertIn('left_finger', geometry['collision_geom_ids_by_body'])
            self.assertIn('right_finger', geometry['collision_geom_ids_by_body'])
            self.assertTrue(recorded['whole_arm_clearance']['evaluated_after_execution'])
            with gzip.open(root/'recorded/clearance/clearance.csv.gz', 'rt') as stream:
                self.assertIn('distance_m', stream.readline())
                self.assertTrue(stream.readline())
            self.assertIsNone(json.loads((root/'plain/episode_score.json').read_text())['geometric_clearance'])


if __name__ == '__main__':
    unittest.main()
