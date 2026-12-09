import unittest
from types import SimpleNamespace
import numpy as np
from perception_mpc.analysis.multitask_fault_exposure import exposure

class Episode:
    def __init__(self):
        self.times=np.r_[np.arange(60,83)/10,10.1]
        self.arrays={'kinds':np.ones(len(self.times),dtype=int)}
        self.metadata={'sample_kinds':{'command':1}}
        self.model=SimpleNamespace(equality=lambda _:SimpleNamespace(id=0))
        self.updates=[dict(simulation_time_s=float(t),phase='lower' if t<10 else 'release',
            observations=[None,None] if 7.2<=t<8. else [{'camera':'wrist'},None],command=[0]*8) for t in self.times]
    def restore(self,i):
        return SimpleNamespace(eq_active=[self.times[i]<10])

class ExposureTests(unittest.TestCase):
    def test_none_camera_entries_are_missing(self):
        r=exposure(Episode())
        self.assertTrue(r['passed']);self.assertEqual(r['outage_ticks_lowering_held_without_observations'],8)
        self.assertEqual(r['first_observation_after_outage_s'],8.)
    def test_visible_camera_invalidates_total_outage(self):
        e=Episode();e.updates[12]['observations']=[None,{'camera':'overview'}]
        self.assertFalse(exposure(e)['passed'])
    def test_wrong_phase_invalidates_overlap(self):
        e=Episode();e.updates[12]['phase']='transfer'
        self.assertFalse(exposure(e)['passed'])
    def test_absent_recovery_is_reported(self):
        e=Episode()
        for u in e.updates:
            if u['simulation_time_s']>=8:u['observations']=[None,None]
        r=exposure(e);self.assertFalse(r['passed']);self.assertIsNone(r['first_observation_after_outage_s'])

if __name__=='__main__':unittest.main()
