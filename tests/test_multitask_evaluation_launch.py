import tempfile
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace
import unittest
from perception_mpc.experiments import run_covariance_multitask_evaluation as runner

class LaunchTests(unittest.TestCase):
    def test_space_gate_precedes_creation(self):
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'study';archive=Path(folder)/'archives'
            with patch.object(runner.shutil,'disk_usage',return_value=SimpleNamespace(free=20000000000)):
                with self.assertRaisesRegex(RuntimeError,'Storage admission'):runner.prepare(output,archive)
            self.assertFalse(output.exists());self.assertFalse(archive.exists())
    def test_second_execution_refused_before_episode(self):
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder);(output/'execution_started.json').write_text('{}')
            with patch.object(runner,'verify',return_value={}):
                with patch.object(runner,'run') as plant:
                    with self.assertRaises(FileExistsError):runner.execute(output)
                    plant.assert_not_called()
    def test_scientific_failure_is_archived_and_next_case_runs(self):
        from contextlib import ExitStack
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder);(output/'summaries').mkdir()
            base=runner.read(runner.ROOT/'outputs/covariance_multitask_setup_v1/frozen.json')
            cases=[dict(case_id=f'test_{i}',task='precision',method='G-F',condition='combined',
                        grasp_seed=1,sensor_seed=2,pair_index=i) for i in range(2)]
            frozen=dict(config={},cases=cases,effective=base['effective'],motion_model=base['motion_model'],archive_directory=folder)
            with ExitStack() as stack:
                stack.enter_context(patch.object(runner,'verify',return_value=frozen))
                plant=stack.enter_context(patch.object(runner,'run',return_value=dict(success=False,optimizer=dict(failures=0))))
                replay=stack.enter_context(patch.object(runner,'RecordedEpisode'))
                replay.return_value.audit.return_value={'passed':True}
                stack.enter_context(patch.object(runner,'analyze',return_value={'minimum':{'distance_m':.01}}))
                stack.enter_context(patch.object(runner,'score_recording',return_value={'complete_window':True}))
                archive=stack.enter_context(patch.object(runner,'pack_verified',return_value={'archive_sha256':'test','archive_bytes':1}))
                runner.execute(output)
                self.assertEqual(plant.call_count,2);self.assertEqual(archive.call_count,2)
            self.assertEqual([r['status'] for r in runner.read(output/'report.json')],['scientific_failure']*2)
            self.assertTrue((output/'completion.json').exists())

    def test_capacity_reserve_never_disappears(self):
        self.assertEqual(runner.capacity_requirement(480),27285000000)
        self.assertGreater(runner.capacity_requirement(0),8000000000)

if __name__=='__main__':unittest.main()
