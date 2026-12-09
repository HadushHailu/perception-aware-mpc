"""Evaluator-only geometry distances from recorded states; never reruns a policy."""
import argparse
import csv
import copy
import gzip
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from perception_mpc.simulation.replay import RecordedEpisode
from perception_mpc.simulation.recording import sha256


class ClearanceEvaluator:
    """Signed distances on collision geometry for the experiment's forbidden pairs.

    Distances at the query cap are explicitly censored. Geometry queries ignore
    contact activation margins; they do not change state, controls or the model.
    """
    def __init__(self, model, obstacle_names, distance_cap_m=10.):
        if not np.isfinite(distance_cap_m) or distance_cap_m <= 0:
            raise ValueError('Distance cap must be finite and positive')
        # MuJoCo 3.2.7's legacy mesh query is cap-dependent even for separated
        # geometry. Use native GJK on a private model; never change plant flags.
        self.model = copy.copy(model)
        self.model.opt.enableflags |= int(mujoco.mjtEnableBit.mjENBL_NATIVECCD)
        self.cap = float(distance_cap_m)
        root = model.body('link0').id
        hand = model.body('hand').id
        obj = model.body('object').id
        obstacle_bodies = {model.body(name).id for name in obstacle_names}
        support = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'placement_support_geom')
        table = model.geom('table_top').id
        collision = [g for g in range(model.ngeom)
                     if model.geom_contype[g] or model.geom_conaffinity[g]]
        def descends(body, ancestor):
            while body > 0:
                if body == ancestor:
                    return True
                body = model.body_parentid[body]
            return False
        obstacles = [g for g in collision if model.geom_bodyid[g] in obstacle_bodies]
        self.pairs = []
        self.coverage = {}
        for geom in collision:
            body = int(model.geom_bodyid[geom])
            if descends(body, root):
                group = 'gripper' if descends(body, hand) else 'arm'
                targets = [(g, 'obstacle') for g in obstacles]
                if support >= 0:
                    targets.append((support, 'support'))
                if body != root:
                    targets.append((table, 'table'))
            elif body == obj:
                group = 'object'
                targets = [(g, 'obstacle') for g in obstacles]
            else:
                continue
            name = model.body(body).name
            self.coverage.setdefault(name, []).append(geom)
            self.pairs.extend((geom, target, group, name, environment)
                              for target, environment in targets)
        if not self.pairs:
            raise ValueError('No clearance pairs selected')
        self.weld = model.equality('transport_grasp').id

    def measure(self, data):
        minima = {}
        for geom, target, group, body, environment in self.pairs:
            if group == 'object':
                group = 'carried_object' if data.eq_active[self.weld] else 'released_object'
            segment = np.empty(6)
            distance = float(mujoco.mj_geomDistance(self.model, data, geom, target, self.cap, segment))
            if not np.isfinite(distance):
                raise ValueError('Nonfinite geometry distance')
            key = (group, body, environment)
            if key not in minima or distance < minima[key]['distance_m']:
                censored = distance >= self.cap
                minima[key] = dict(time_s=float(data.time), group=group, body=body,
                    environment=environment, distance_m=distance, distance_censored=censored,
                    geom_id=geom, target_geom_id=target,
                    geom_name=self.model.geom(geom).name or f'geom_{geom}',
                    target_geom_name=self.model.geom(target).name or f'geom_{target}',
                    nearest_points_m=segment.tolist() if not censored else None)
        return list(minima.values())


def analyze(recording, output):
    """Analyze initial state plus every physics state, excluding duplicate commands."""
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    start = time.perf_counter()
    episode = RecordedEpisode(recording)
    scene = episode.metadata['metadata']['scene']
    evaluator = ClearanceEvaluator(episode.model, [o['name'] for o in scene['obstacles']])
    physics = episode.metadata['sample_kinds']['physics']
    minima = {}
    groups = {}
    thresholds = [0., .005, .01, .02]
    threshold_time = {str(t): 0. for t in thresholds}
    previous = float(episode.times[0])
    samples = 0
    censored_rows = 0
    minimum_trace = []
    fields = ['time_s', 'group', 'body', 'environment', 'distance_m', 'distance_censored',
              'geom_id', 'target_geom_id', 'geom_name', 'target_geom_name', 'nearest_points_m']
    with gzip.open(output/'clearance.csv.gz', 'wt', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for index in range(len(episode.states)):
            if index != 0 and episode.arrays['kinds'][index] != physics:
                continue
            data = episode.restore(index)
            rows = evaluator.measure(data)
            dt = max(0., float(data.time)-previous)
            previous = float(data.time)
            samples += 1
            for row in rows:
                writer.writerow(row)
                censored_rows += row['distance_censored']
                key = '/'.join([row['group'], row['body'], row['environment']])
                if key not in minima or row['distance_m'] < minima[key]['distance_m']:
                    minima[key] = row
                group = row['group']
                if group not in groups or row['distance_m'] < groups[group]['distance_m']:
                    groups[group] = row
            closest = min(rows, key=lambda row: row['distance_m'])
            minimum_trace.append(dict(time_s=float(data.time), distance_m=closest['distance_m']))
            for threshold in thresholds:
                if closest['distance_m'] < threshold:
                    threshold_time[str(threshold)] += dt
    closest = min(minima.values(), key=lambda row: row['distance_m'])
    summary = dict(schema_version=1, evaluator_only=True, sampling='initial plus every recorded physics state',
        physics_timestep_s=float(episode.model.opt.timestep), samples=samples,
        duration_s=previous-float(episode.times[0]), minimum=closest,
        group_minima=groups, body_environment_minima=minima,
        collision_geom_ids_by_body=evaluator.coverage, queried_pairs=len(evaluator.pairs),
        distance_cap_m=evaluator.cap, censored_rows=censored_rows,
        distance_backend='MuJoCo native CCD on private query model',
        recorded_enableflags=int(episode.model.opt.enableflags),
        query_enableflags=int(evaluator.model.opt.enableflags),
        time_below_threshold_s=threshold_time,
        threshold_time_rule='right-endpoint physics sampling; strict distance < threshold',
        scope='Robot-obstacle, distal robot-table, and object-obstacle collision geometry; object tracked after release too',
        exclusions=['base-table mount', 'object-table support', 'robot-object grasp', 'self-collision', 'floor and table legs'],
        limitations='Discrete-state collision-geometry distances; no swept-volume, uncertainty or physical safety guarantee',
        provenance=dict(recording=str(Path(recording).resolve()),
            model_sha256=episode.metadata['model_sha256'], states_sha256=episode.metadata['states_sha256'],
            recording_metadata_sha256=sha256(Path(recording)/'recording.json'),
            evaluator_sha256=sha256(Path(__file__)), mujoco_version=mujoco.__version__),
        analysis_wall_s=time.perf_counter()-start)
    (output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    (output/'minimum_trace.json').write_text(json.dumps(minimum_trace)+'\n')
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = analyze(args.recording, args.output)
    print(json.dumps(dict(minimum_m=result['minimum']['distance_m'], samples=result['samples'],
                         analysis_wall_s=result['analysis_wall_s']), indent=2))


if __name__ == '__main__':
    main()
