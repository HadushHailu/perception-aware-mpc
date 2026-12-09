"""Two frozen planner-only legacy-policy replays; capture first rejected QPs."""
import argparse
import ast
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import time

import casadi
import numpy as np
import scipy

from perception_mpc.analysis.audit_patil_qp import audit_file
from perception_mpc.benchmarks.patil_belief import GaussianBelief
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem, PatilArmMPC
from perception_mpc.experiments.validate_patil_reconstruction import write_json
from perception_mpc.paths import ROOT


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def logging_only_change(original, instrumented):
    """AST equivalence after removing only the observer assignment/call block."""
    old, new = ast.parse(original), ast.parse(instrumented)
    cls = next(node for node in new.body if isinstance(node, ast.ClassDef) and node.name == 'TrustRegionSQP')
    for method in cls.body:
        if isinstance(method, ast.FunctionDef) and method.name == '__init__':
            method.body = [node for node in method.body if not (
                isinstance(node, ast.Assign) and any(isinstance(target, ast.Attribute)
                and target.attr == 'qp_capture' for target in node.targets))]
        if isinstance(method, ast.FunctionDef) and method.name == 'solve_qp':
            method.body = [node for node in method.body if not (
                isinstance(node, ast.If) and isinstance(node.test, ast.Compare)
                and isinstance(node.test.left, ast.Attribute) and node.test.left.attr == 'qp_capture')]
    return ast.dump(old) == ast.dump(new)


def run(protocol_path, output):
    protocol = json.loads(protocol_path.read_text())
    if (not protocol['frozen_before_execution'] or protocol['maximum_planner_replays'] != 2
            or protocol['maximum_new_robot_episodes'] != 0 or protocol['maximum_applied_commands'] != 0):
        raise ValueError('Invalid diagnostic bounds')
    for name, digest in protocol['input_and_source_sha256'].items():
        if sha(ROOT / name) != digest:
            raise ValueError('Changed frozen diagnostic input: ' + name)
    legacy = ROOT / protocol['legacy_solver_source']
    if not logging_only_change(legacy.read_text(), (ROOT / 'perception_mpc/benchmarks/patil_mpc.py').read_text()):
        raise ValueError('Capture must leave the legacy numerical policy unchanged')
    config = json.loads((ROOT / protocol['base_configuration']).read_text())
    if config['solver']['max_plan_wall_s'] != protocol['max_plan_wall_s']:
        raise ValueError('Planning cap changed')
    output.mkdir(parents=True, exist_ok=False)
    names = [protocol_path.relative_to(ROOT).as_posix(), *protocol['input_and_source_sha256']]
    hashes = {}
    for name in dict.fromkeys(names):
        target = output / 'sources' / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((ROOT / name).read_bytes())
        hashes[name] = sha(target)
    write_json(output / 'freeze_receipt.json', {
        'timestamp_utc': datetime.now(timezone.utc).isoformat(), 'before_first_planner_replay': True,
        'source_sha256': hashes, 'logging_only_AST_equivalence_passed': True,
        'runtime': {'python': platform.python_version(), 'numpy': np.__version__,
                    'scipy': scipy.__version__, 'casadi': casadi.__version__}})
    start = time.perf_counter()
    deadline = start + protocol['maximum_total_wall_s']
    cases = []
    for case in protocol['cases']:
        case_output = output / case['id']
        case_output.mkdir()
        saved = json.loads((ROOT / case['saved_record']).read_text())
        belief = GaussianBelief(saved['prior']['mean'], saved['prior']['covariance'])
        problem = PatilArmProblem(config, case['rotating_camera'])
        controller = PatilArmMPC(problem)
        captures = []

        def capture(arrays, metadata):
            if metadata['success'] or captures:
                return
            np.savez_compressed(case_output / 'failed_qp.npz', **arrays)
            captures.append(metadata)
            write_json(case_output / 'qp_metadata.json', metadata)

        controller.inner.qp_capture = capture
        warm = saved['prior']['warm_start']
        plan = controller.plan(belief, saved['plan']['remaining_intervals'],
                               None if warm is None else np.asarray(warm),
                               remaining_wall_s=deadline - time.perf_counter())
        evaluation = plan.pop('evaluation')
        if evaluation is not None:
            plan['prediction'] = {'loss': evaluation.loss, 'constraints': evaluation.constraints,
                                  'states': evaluation.states, 'covariances': evaluation.covariances,
                                  'signed_distances': evaluation.distances}
        write_json(case_output / 'planning_replay.json', plan)
        original = saved['plan']
        same_controls = float(np.max(abs(np.asarray(plan['controls']) - original['controls'])))
        stage_match = ([(s['optimized_alpha'], s['inner_status'], len(s['sqp_iterations'])) for s in plan['stages']]
                       == [(s['optimized_alpha'], s['inner_status'], len(s['sqp_iterations'])) for s in original['stages']])
        audit = audit_file(case_output / 'failed_qp.npz') if captures else None
        if audit is not None:
            write_json(case_output / 'independent_audit.json', audit)
        report = {'case_id': case['id'], 'status': plan['status'], 'accepted': plan['accepted'],
                  'planning_wall_s': plan['wall_s'], 'captured_qps': len(captures),
                  'legacy_stages_and_iteration_counts_match': stage_match,
                  'legacy_final_control_max_error': same_controls,
                  'independent_polished_QP_certificate_passed': bool(audit and audit['passed']),
                  'capture_validation_passed': bool(captures and plan['status'] == original['status']
                      and stage_match and same_controls <= 1e-12 and audit and audit['passed'])}
        cases.append(report)
        print(json.dumps(report), flush=True)
    summary = {'study_id': protocol['study_id'], 'cases': cases,
               'validation_passed': all(case['capture_validation_passed'] for case in cases),
               'planner_replays': len(cases), 'wall_s': time.perf_counter() - start,
               'new_robot_episodes': 0, 'commands_applied': 0, 'sensor_frames': 0,
               'acceptance_policy_changed_during_capture': False, 'closed_loop_validation_passed': False}
    write_json(output / 'summary.json', summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = run(args.protocol.resolve(), args.output.resolve())
    if not report['validation_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
