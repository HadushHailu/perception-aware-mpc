"""One solve of each of two frozen captured QPs; no full plan or plant calls."""
import argparse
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
from perception_mpc.benchmarks.patil_mpc import PatilArmProblem, TrustRegionSQP
from perception_mpc.benchmarks.patil_qp_certificate import QP_CERTIFICATE_TOLERANCES
from perception_mpc.experiments.validate_patil_reconstruction import write_json
from perception_mpc.paths import ROOT


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(protocol_path, output):
    protocol = json.loads(protocol_path.read_text())
    if (not protocol['frozen_before_fixture_validation'] or protocol['maximum_captured_qp_solves'] != 2
            or protocol['maximum_full_plan_calls'] != 0 or protocol['maximum_new_robot_episodes'] != 0):
        raise ValueError('Invalid repair-validation scope')
    if protocol['certificate_tolerances'] != QP_CERTIFICATE_TOLERANCES:
        raise ValueError('Certificate tolerances changed')
    for name, digest in protocol['source_and_input_sha256'].items():
        if sha(ROOT / name) != digest:
            raise ValueError('Frozen repair source/input changed: ' + name)
    config = json.loads((ROOT / protocol['base_configuration']).read_text())
    output.mkdir(parents=True, exist_ok=False)
    sources = [protocol_path.relative_to(ROOT).as_posix(), *protocol['source_and_input_sha256']]
    hashes = {}
    for name in dict.fromkeys(sources):
        target = output / 'sources' / name
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((ROOT / name).read_bytes())
        hashes[name] = sha(target)
    write_json(output / 'freeze_receipt.json', {
        'timestamp_utc': datetime.now(timezone.utc).isoformat(), 'before_first_captured_QP_solve': True,
        'source_sha256': hashes,
        'runtime': {'python': platform.python_version(), 'numpy': np.__version__,
                    'scipy': scipy.__version__, 'casadi': casadi.__version__}})
    reports = []
    for case in protocol['cases']:
        directory = output / case['id']
        directory.mkdir()
        with np.load(ROOT / case['fixture'], allow_pickle=False) as fixture:
            original = {key: fixture[key].copy() for key in fixture.files}
        solver = TrustRegionSQP(PatilArmProblem(config, case['rotating_camera']))
        captures = []

        def capture(arrays, info):
            captures.append(info)
            np.savez_compressed(directory / 'repaired_qp.npz', **arrays)

        solver.qp_capture = capture
        start = time.perf_counter()
        result, info = solver.solve_qp(*(original[key] for key in ['h', 'g', 'a', 'lba', 'lbx', 'ubx']))
        wall = time.perf_counter() - start
        write_json(directory / 'qp_metadata.json', info)
        audit = audit_file(directory / 'repaired_qp.npz') if captures else None
        if audit is not None:
            write_json(directory / 'independent_audit.json', audit)
        with np.load(directory / 'repaired_qp.npz', allow_pickle=False) as repaired:
            errors = {key: float(np.max(abs(original[key] - repaired[key]), initial=0.))
                      for key in ['h', 'g', 'a', 'polished_x', 'multipliers_all']}
            bounds_match = all(np.array_equal(original[key], repaired[key]) for key in ['lba', 'lbx', 'ubx'])
        report = {'case_id': case['id'], 'QP_accepted': info['success'],
                  'original_SLSQP_success': info.get('slsqp_success'),
                  'independent_certificate_passed': bool(audit and audit['passed']),
                  'maximum_errors_against_captured_QP': errors, 'bounds_unchanged': bounds_match,
                  'wall_s': wall, 'captured_QP_solves': 1,
                  'validation_passed': bool(info['success'] and not info['slsqp_success']
                      and audit and audit['passed'] and bounds_match and max(errors.values()) <= 1e-12)}
        reports.append(report)
        print(json.dumps(report), flush=True)
    summary = {'study_id': protocol['study_id'], 'cases': reports,
               'validation_passed': all(report['validation_passed'] for report in reports),
               'captured_QP_solves': len(reports), 'full_plan_calls': 0, 'new_robot_episodes': 0,
               'applied_commands': 0, 'sensor_frames': 0,
               'closed_loop_revalidation_passed': False,
               'physical_model_objective_bounds_or_tolerances_relaxed': False}
    write_json(output / 'summary.json', summary)
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--protocol', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not run(args.protocol.resolve(), args.output.resolve())['validation_passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
