import copy,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import numpy as np
from perception_mpc.experiments import run_covariance_payload_evaluation as collect
from perception_mpc.analysis.analyze_payload_evaluation import analyze_rows
from perception_mpc.paths import ROOT

class Qualification(unittest.TestCase):
    def test_existing_execution_directory_cannot_run(self):
        with tempfile.TemporaryDirectory() as d:
            with patch.object(collect,'load_preparation',return_value={'config':{},'effective':{}}),patch.dict(collect.os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1'),patch.object(collect.common,'run') as plant:
                with self.assertRaises(FileExistsError):collect.execute(Path(d),Path(d))
                plant.assert_not_called()

    def test_incomplete_and_duplicate_windows_are_not_complete(self):
        config={'analysis':{'windows':{'noise':[1.5,7.]}}}
        rows=[dict(time_s=1.5+.1*i,held=True,posterior_position_m=[0,0,0],truth_position_m_evaluator_only=[0,0,0],posterior_covariance_m2=np.eye(3).tolist()) for i in range(55)]
        self.assertTrue(collect.windows(rows,config)['noise']['complete_window'])
        self.assertFalse(collect.windows(rows[:-1],config)['noise']['complete_window'])
        rows[-1]=rows[-2];self.assertFalse(collect.windows(rows,config)['noise']['complete_window'])

    def test_early_end_cannot_pass_fault_exposure(self):
        class Episode:
            times=np.array([0.,1.]);updates=[]
        with patch.object(collect,'RecordedEpisode',return_value=Episode()),patch.object(collect.common,'read',return_value={'passage':{'crossings':[]}}):
            self.assertFalse(collect.exposure(Path('/unused'),'S2',{})['passed'])

    def test_analysis_preserves_failed_cases_and_pairing(self):
        f=collect.common.read(ROOT/'outputs/covariance_payload_evaluation_v1/frozen.json')
        base=collect.common.read(ROOT/'outputs/covariance_margin_check_v4/episodes/S2_G-F/setup_analysis.json')
        import gzip,json
        with gzip.open(ROOT/'outputs/covariance_margin_check_v4/episodes/S2_G-F/calibration_updates.json.gz','rt') as s:updates=json.load(s)
        base['windows']=collect.windows(updates,f['config']);base['exposure']={'passed':True}
        rows=[{**copy.deepcopy(base),**case} for case in f['cases']]
        rows[0]['strict_physical_success']=False;rows[0]['completed']=False
        result=analyze_rows(f,rows)
        self.assertEqual(len(result['failures']),1)
        self.assertEqual(result['application_primary']['estimate'],0.)
        self.assertLess(result['application_primary']['interval95'][0],0)
        with self.assertRaises(ValueError):analyze_rows(f,rows[:-1])
        bad=copy.deepcopy(rows);bad[0]['grasp_seed']+=1
        with self.assertRaises(ValueError):analyze_rows(f,bad)

if __name__=='__main__':unittest.main()
