import json
import unittest
import numpy as np
from perception_mpc.paths import ROOT
from perception_mpc.analysis.multitask_position_scoring import score_positions

class StudyDesignTests(unittest.TestCase):
    def test_exact_cells_and_disjoint_seeds(self):
        c=json.loads((ROOT/'configs/covariance_multitask_evaluation_v1.json').read_text())
        self.assertEqual(len(c['cases']),480)
        self.assertEqual(len({r['case_id'] for r in c['cases']}),480)
        for task,conditions in c['task_conditions'].items():
            for condition in conditions:
                for method in c['methods']:
                    rows=[r for r in c['cases'] if (r['task'],r['condition'],r['method'])==(task,condition,method)]
                    self.assertEqual(sorted(r['pair_index'] for r in rows),list(range(30)))
                    self.assertTrue(all(r['grasp_seed']>=792000000 and r['sensor_seed']>=792000100 for r in rows))

    def test_known_ellipsoid_and_missing_tick(self):
        t=np.arange(10)/10;err=np.zeros((10,3));cov=np.tile(np.eye(3)*.001**2,(10,1,1))
        r=score_positions(t,err,cov,np.ones(10,bool),[0,1])
        self.assertTrue(r['complete_window']);self.assertEqual(r['metrics']['coverage']['0.95'],1.)
        self.assertEqual(r['metrics']['rmse_mm'],0.)
        held=np.ones(10,bool);held[5]=False
        self.assertFalse(score_positions(t,err,cov,held,[0,1])['complete_window'])
        err[:,0]=.01
        r=score_positions(t,err,cov,np.ones(10,bool),[0,1])
        self.assertEqual(r['metrics']['coverage']['0.95'],0.)
        self.assertAlmostEqual(r['metrics']['mean_nees'],100.)

    def test_duplicate_ticks_and_nonpositive_covariance(self):
        t=np.array([0.,0.]);e=np.zeros((2,3));p=np.tile(np.eye(3),(2,1,1))
        self.assertFalse(score_positions(t,e,p,[True,True],[0,.2])['complete_window'])
        p[0,0,0]=-1
        with self.assertRaises(np.linalg.LinAlgError):score_positions(t,e,p,[True,True],[0,.2])

if __name__=='__main__':unittest.main()
