"""Frozen-margin intervention plus short identical-state physics branches."""
import copy
import json
import mujoco
import numpy as np
from perception_mpc.controllers.consistent_envelope_mpc import ConsistentEnvelopeNMPC as JointDirectionalNMPC
from perception_mpc.analysis.replay_calibration_setup import captured_observations
from perception_mpc.analysis.whole_arm_clearance import ClearanceEvaluator
from perception_mpc.simulation.experiment import create_episode
from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.experiments.run_covariance_multitask_setup import read, write as write_json

def margin_only_replay(directory, frozen, output):
    effective, config = frozen['effective'], frozen['config']
    beliefs = read(directory / 'belief.json')
    selected = next((r for r in beliefs if r['held'] and r['candidate_accepted'] and
        r['time_s'] >= 6. and np.min(r['constraint_slack_m']['table']) <= .001), None)
    if selected is None:
        result = dict(passed=False, optimizer_probes=0, reason='No active nominal support update')
        write_json(output / 'margin_only_replay.json', result)
        return result
    updates = read(directory / 'recording/updates.json')
    uid = next(i for i, r in enumerate(updates) if abs(r['simulation_time_s'] - selected['time_s']) < 1e-8)
    model, _, scene, reference, _ = create_episode(effective['task'], scene_config=effective['scene'])
    pipeline = effective['pipelines']['G-F']
    policy = JointDirectionalNMPC(model, scene, reference, effective['task']['control_period'],
        copy.deepcopy(effective['control']), copy.deepcopy(effective['public_sensor_settings']),
        copy.deepcopy(effective['risk']), copy.deepcopy(pipeline['predictor']), 'calibrated', frozen['motion_model'],
        constraint_mode='directional', joint_settings={**effective['joint'], 'comparison_mode': 'frozen_gaussian'})
    for update in updates[:uid + 1]:
        policy.reference_elapsed = update['reference_time_s']
        policy.physical_phase = update['phase']
        policy.update_estimate(update['simulation_time_s'], dict(joint_position=np.array(update['joint_position']),
            joint_velocity=np.array(update['joint_velocity']), camera_observations=captured_observations(update['observations'])))
    if np.max(np.abs(policy.filter.P - updates[uid]['estimate_covariance'])) > 1e-12:
        raise ValueError('Replay posterior differs from saved posterior')
    if np.max(np.abs(policy.filter.position - updates[uid]['estimate_position'])) > 1e-12:
        raise ValueError('Replay mean differs from saved mean')
    record = read(directory / 'joint_policy.json')[updates[uid]['joint_policy_record_index']]
    guess = np.asarray(record['frozen_forecast_controls']).ravel()
    policy.build_backend()
    q0 = np.asarray(updates[uid]['joint_position'])
    parameters = np.asarray(policy.policy_parameters(q0, updates[uid]['reference_time_s'], guess)[0]).ravel()
    n, size, backend = policy.n, policy.graph['state_size'], policy.backend
    base = 63 * (n + 1) + 16 + 8 * len(scene['obstacles']) * n
    start = base + size * size * (n + 1) + 49 * n
    stop = start + 9 * n
    if len(parameters) != stop + 70 * n + 3 * n:
        raise ValueError('Frozen parameter packing changed')
    seed = np.r_[guess, np.tile((np.eye(3) * effective['risk']['tracking_feedback_gain_s_inv']).reshape(-1, order='F'), n - 1)]
    seed = np.clip(seed, backend['lower'] * backend['scale'], backend['upper'] * backend['scale'])
    probes, changed = [], []
    for factor in [1., 4.]:
        supplied = parameters.copy()
        supplied[start:stop] *= factor
        changed.append(supplied)
        write_json(output / 'margin_only_progress.json', dict(status='probe_started', covariance_scale=factor,
            optimizer_probes_started=len(changed), completed_probes=probes))
        solution = backend['solver'](x0=seed / backend['scale'], p=supplied,
            lbx=backend['lower'], ubx=backend['upper'], lbg=-np.inf, ubg=0.)
        physical = np.asarray(solution['x']).ravel() * backend['scale']
        constraints = np.asarray(backend['constraints'](physical, supplied)).ravel()
        forecast = backend['forecast'](policy=physical, parameters=supplied)
        means = np.asarray(forecast['means'])
        positions = [policy.geometry(means[:7, k])[0] + policy.geometry(means[:7, k])[1] @ policy.grasp_filter.x for k in range(1, n + 1)]
        violation = max(0., float(constraints.max()), float(np.max(backend['lower'] - physical / backend['scale'])),
                        float(np.max(physical / backend['scale'] - backend['upper'])))
        probes.append(dict(covariance_scale=factor, solver_converged=bool(backend['solver'].stats()['success']),
            return_status=backend['solver'].stats()['return_status'], maximum_constraint_violation=violation,
            finite=bool(np.isfinite(physical).all() and np.isfinite(constraints).all()),
            policy=physical.tolist(), predicted_object_positions_m=np.asarray(positions).tolist(),
            margins_m=np.asarray(forecast['margins']).tolist()))
        write_json(output / 'margin_only_progress.json', dict(status='probe_completed',
            optimizer_probes_started=len(changed), completed_probes=probes))
    samples = [seed] + [np.array(p['policy']) for p in probes]
    objective_difference = max(abs(float(backend['objective'](x, changed[0])) - float(backend['objective'](x, changed[1]))) for x in samples)
    normal_change = float(np.max(np.abs(np.asarray(probes[0]['predicted_object_positions_m'])[:, 2] - np.asarray(probes[1]['predicted_object_positions_m'])[:, 2])))
    outside_unchanged = np.array_equal(np.r_[changed[0][:start], changed[0][stop:]], np.r_[changed[1][:start], changed[1][stop:]])
    passed = bool(all(p['solver_converged'] and p['finite'] and p['maximum_constraint_violation'] <= effective['control']['feasibility_tolerance'] for p in probes)
        and objective_difference <= 1e-12 and outside_unchanged and normal_change >= .001)
    episode = RecordedEpisode(directory/'recording')
    indices = np.flatnonzero(np.isclose(episode.times, selected['time_s'], atol=1e-10, rtol=0.) &
        (episode.arrays['kinds'] == episode.metadata['sample_kinds']['command']))
    if len(indices) != 1:
        raise ValueError('Ambiguous counterfactual start state')
    index = int(indices[0])
    branches = []
    for probe in probes:
        data = episode.restore(index)
        command = np.r_[q0 + effective['task']['control_period']*np.asarray(probe['policy'])[:7], 160.]
        initial = np.empty(episode.states.shape[1])
        mujoco.mj_getState(episode.model,data,initial,episode.spec)
        if not np.array_equal(initial, episode.states[index]):
            # mj_forward updates solver warm-start caches; restore integration state again.
            mujoco.mj_setState(episode.model,data,episode.states[index],episode.spec)
        data.ctrl[:] = command
        evaluator = ClearanceEvaluator(episode.model, [o['name'] for o in scene['obstacles']])
        minimum = float('inf')
        for _ in range(round(effective['task']['control_period']/episode.model.opt.timestep)):
            mujoco.mj_step(episode.model,data)
            mujoco.mj_forward(episode.model,data)
            minimum = min(minimum, min(r['distance_m'] for r in evaluator.measure(data)))
        branches.append(dict(command=command.tolist(), endpoint_payload_m=data.xpos[episode.model.body('object').id].tolist(),
            minimum_forbidden_clearance_m=minimum, covariance_scale=probe['covariance_scale']))
    executed_z = abs(branches[1]['endpoint_payload_m'][2]-branches[0]['endpoint_payload_m'][2])
    passed = bool(passed and executed_z >= .00001 and all(b['minimum_forbidden_clearance_m'] >= 0 for b in branches))
    result = dict(passed=passed, branches=branches, executed_vertical_difference_m=executed_z,
        counterfactual_interval_s=effective['task']['control_period'], identical_recorded_initial_state=True, optimizer_probes=2, robot_episodes=0, selected_time_s=selected['time_s'],
        selected_recorded_update_id=uid, identical_other_parameters=outside_unchanged,
        maximum_objective_difference_at_shared_vectors=objective_difference,
        maximum_predicted_object_z_change_m=normal_change, probes=probes,
        scope='Synthetic constraint-margin-only intervention; mean, objective and all other forecasts fixed')
    np.savez_compressed(output / 'margin_only_inputs.npz', low_parameters=changed[0], high_parameters=changed[1],
        identical_initial_guess=seed, joint_position=q0, local_grasp_mean=policy.grasp_filter.x,
        lower_bounds=backend['lower'], upper_bounds=backend['upper'], decision_scale=backend['scale'])
    write_json(output / 'margin_only_replay.json', result)
    return result

