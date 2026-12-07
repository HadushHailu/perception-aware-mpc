"""Translate historical filenames for new-run source manifests.

Old manifests and snapshots remain unchanged. New runs use outputs/runs and hash
all production modules as well as the explicitly declared protocol inputs.
"""
import hashlib
from perception_mpc.paths import ROOT

LEGACY_PATHS = {'BELIEF_MPC_RESULTS.md': 'docs/BELIEF_MPC_RESULTS.md',
 'BELIEF_MPC_SPEC.md': 'docs/BELIEF_MPC_SPEC.md',
 'CAMERA_COMPARISON_RESULTS.md': 'docs/CAMERA_COMPARISON_RESULTS.md',
 'CAMERA_COMPARISON_SPEC.md': 'docs/CAMERA_COMPARISON_SPEC.md',
 'CAMERA_DELAY_RESULTS.md': 'docs/CAMERA_DELAY_RESULTS.md',
 'CAMERA_DELAY_SPEC.md': 'docs/CAMERA_DELAY_SPEC.md',
 'DELAY_COVARIANCE_RESULTS.md': 'docs/DELAY_COVARIANCE_RESULTS.md',
 'DELAY_COVARIANCE_SPEC.md': 'docs/DELAY_COVARIANCE_SPEC.md',
 'DROPOUT_PAUSE_RESULTS.md': 'docs/DROPOUT_PAUSE_RESULTS.md',
 'DROPOUT_PAUSE_SPEC.md': 'docs/DROPOUT_PAUSE_SPEC.md',
 'JOINT_MPC_RESULTS.md': 'docs/JOINT_MPC_RESULTS.md',
 'JOINT_MPC_SPEC.md': 'docs/JOINT_MPC_SPEC.md',
 'NMPC_SPEC.md': 'docs/NMPC_SPEC.md',
 'PILOT_RESULTS.md': 'docs/PILOT_RESULTS.md',
 'README.md': 'README.md',
 'TASK_SPEC.md': 'docs/TASK_SPEC.md',
 'UNCERTAINTY_RESULTS.md': 'docs/UNCERTAINTY_RESULTS.md',
 'UNCERTAINTY_SPEC.md': 'docs/UNCERTAINTY_SPEC.md',
 'analyze_camera_tracking.py': 'perception_mpc/analysis/analyze_camera_tracking.py',
 'belief_mpc.py': 'perception_mpc/controllers/belief_mpc.py',
 'belief_mpc_config.json': 'configs/belief_mpc_config.json',
 'build_scene.py': 'perception_mpc/simulation/build_scene.py',
 'compare_camera_delay.py': 'perception_mpc/experiments/compare_camera_delay.py',
 'compare_camera_failures.py': 'perception_mpc/experiments/compare_camera_failures.py',
 'compare_delay_covariance.py': 'perception_mpc/experiments/compare_delay_covariance.py',
 'compare_dropout_pause.py': 'perception_mpc/experiments/compare_dropout_pause.py',
 'compare_joint_mpc.py': 'perception_mpc/experiments/compare_joint_mpc.py',
 'delayed_covariance.py': 'perception_mpc/estimation/delayed_covariance.py',
 'delayed_estimator.py': 'perception_mpc/estimation/delayed_estimator.py',
 'dropout_pause.py': 'perception_mpc/controllers/dropout_pause.py',
 'dropout_pause_config.json': 'configs/dropout_pause_config.json',
 'experiment.py': 'perception_mpc/simulation/experiment.py',
 'joint_mpc.py': 'perception_mpc/controllers/joint_mpc.py',
 'joint_mpc_config.json': 'configs/joint_mpc_config.json',
 'joint_task_config.json': 'configs/joint_task_config.json',
 'nmpc.py': 'perception_mpc/controllers/nmpc.py',
 'nmpc_config.json': 'configs/nmpc_config.json',
 'plot_camera_failures.py': 'perception_mpc/analysis/plot_camera_failures.py',
 'plot_mpc_comparison.py': 'perception_mpc/analysis/plot_mpc_comparison.py',
 'probe_joint_mpc.py': 'perception_mpc/experiments/probe_joint_mpc.py',
 'run_scene.py': 'perception_mpc/simulation/run_scene.py',
 'scene_config.json': 'configs/scene_config.json',
 'simulation_sensors.py': 'perception_mpc/simulation/simulation_sensors.py',
 'task_config.json': 'configs/task_config.json',
 'test_belief_mpc.py': 'tests/test_belief_mpc.py',
 'test_camera_comparison.py': 'tests/test_camera_comparison.py',
 'test_delayed_covariance.py': 'tests/test_delayed_covariance.py',
 'test_delayed_estimator.py': 'tests/test_delayed_estimator.py',
 'test_dropout_pause.py': 'tests/test_dropout_pause.py',
 'test_experiment.py': 'tests/test_experiment.py',
 'test_joint_mpc.py': 'tests/test_joint_mpc.py',
 'test_nmpc.py': 'tests/test_nmpc.py',
 'test_uncertainty.py': 'tests/test_uncertainty.py',
 'uncertainty.py': 'perception_mpc/estimation/uncertainty.py',
 'uncertainty_config.json': 'configs/uncertainty_config.json',
 'uncertainty_experiment.py': 'perception_mpc/experiments/uncertainty_experiment.py'}


def source_file(name):
    path=ROOT/LEGACY_PATHS.get(name,name)
    if not path.is_file():
        raise FileNotFoundError(f"Unknown source or protocol input: {name}")
    return path


def source_hashes(names):
    paths={source_file(name) for name in names}
    paths.update((ROOT/"perception_mpc").rglob("*.py"))
    paths.update((ROOT/"configs").glob("*.json"))
    paths.update(ROOT/name for name in ("requirements.txt","requirements-lock.txt"))
    return {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(paths)}


def snapshot_sources(hashes, archive):
    """Save every hashed input at its repository-relative location."""
    for name,digest in hashes.items():
        source=ROOT/name
        if hashlib.sha256(source.read_bytes()).hexdigest()!=digest:
            raise RuntimeError(f"Source changed while snapshotting: {name}")
        target=archive/name
        target.parent.mkdir(parents=True,exist_ok=True)
        target.write_bytes(source.read_bytes())
