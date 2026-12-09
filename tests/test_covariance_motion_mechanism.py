import unittest
import numpy as np
from perception_mpc.analysis.analyze_covariance_motion_mechanism import interval_minima,verify_alignment
from perception_mpc.analysis.summarize_covariance_motion_mechanism import contrast

class MotionMechanism(unittest.TestCase):
 def test_interval_minimum_retains_boundary_and_interior_dip(self):
  result=interval_minima([0,.05,.1,.15,.2],[4,-1,2,3,0],2)
  np.testing.assert_array_equal(result,[-1,0])
 def test_alignment_rejects_equal_time_different_reference(self):
  a={'time':np.array([0.,.1]),'reference':np.array([0.,.1]),'phase':np.array(['transfer']*2),'paused':np.array([False,False])}
  b={k:v.copy() for k,v in a.items()};b['reference'][1]=0.
  with self.assertRaises(AssertionError):verify_alignment(a,b)
 def test_alignment_rejects_different_guard(self):
  a={'time':np.array([0.]),'reference':np.array([0.]),'phase':np.array(['transfer']),'paused':np.array([False])}
  b={k:v.copy() for k,v in a.items()};b['paused'][0]=True
  with self.assertRaises(AssertionError):verify_alignment(a,b)
 def test_bootstrap_uses_block_values_and_constant_contrast(self):
  result=contrast([2.]*30);self.assertEqual(result['n_blocks'],30);self.assertEqual(result['interval95'],[2.,2.])
  with self.assertRaises(AssertionError):contrast(np.ones((30,55)))
if __name__=='__main__':unittest.main()
