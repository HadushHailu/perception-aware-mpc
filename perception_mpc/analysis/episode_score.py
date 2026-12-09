"""Common episode endpoints. Offline budget compliance is not real-time success."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np


def timing(values):
    a=np.asarray(values,dtype=float)
    return dict(count=len(a),mean_ms=float(a.mean()*1000) if len(a) else None,
        median_ms=float(np.median(a)*1000) if len(a) else None,
        p95_ms=float(np.quantile(a,.95)*1000) if len(a) else None,
        p99_ms=float(np.quantile(a,.99)*1000) if len(a) else None,max_ms=float(a.max()*1000) if len(a) else None)


def score_episode(directory):
    directory=Path(directory);result=json.loads((directory/'result.json').read_text());task=json.loads((directory/'task_config.json').read_text())
    def load(name,default):return json.loads((directory/name).read_text()) if (directory/name).exists() else default
    records=load('optimizer.json',[]);jobs=load('deadline_jobs.json',[]);execution=load('execution.json',[])
    optimizer=[r for r in records if r.get('kind','optimizer')=='optimizer'];events=result.get('collision_events',[])
    with (directory/'trajectory.csv').open() as stream:trajectory=list(csv.DictReader(stream))
    passage=result.get('passage');physical=bool(result.get('completed') and result.get('placed') and result.get('collision') is False and (passage is None or passage.get('valid_traversal')))
    failed=sum(r.get('accepted') is False for r in optimizer);updates=[float(r['command_compute_s']) for r in trajectory]
    mode=result.get('execution',{}).get('mode','offline');period=task['control_period']
    deadline_misses=sum(j.get('deadline_missed',False) for j in jobs);stale=sum(j.get('outcome')=='stale' for j in jobs)
    application_misses=sum(j.get('application_deadline_met') is False for j in jobs)
    sensor=load('uncertainty_config.json',{});deliveries=load('sensor_delivery.json',[])
    ages=[a for row in deliveries for a in row['ages_s']];captures=[c for row in deliveries for c in row['capture_times_s']]
    fault_exposure=None
    if deliveries:
        fault_exposure=dict(delivered_frames=len(captures),empty_delivery_updates=sum(not row['ages_s'] for row in deliveries),
            maximum_delivered_age_s=max(ages) if ages else None,last_arrival_time_s=deliveries[-1]['arrival_time_s'])
        for name,key in [('noise','degradation_interval_s'),('dropout','dropout_interval_s')]:
            start,end=sensor.get(key,[0,0]);active=end>start
            fault_exposure[name]=dict(schedule_active=active,
                arrival_window_completed=bool(deliveries[-1]['arrival_time_s']>=end+sensor.get('camera_delay_s',0.)) if active else None,
                frames_delivered_from_capture_window=sum(start-1e-8<=c<end-1e-8 for c in captures) if active else None)
    reasons=[]
    if not result.get('completed'):reasons.append('incomplete_or_timeout')
    if not result.get('placed'):reasons.append('placement_not_achieved')
    if result.get('collision'):reasons.append('forbidden_contact')
    if passage is not None and not passage.get('valid_traversal'):reasons.append('invalid_passage')
    if failed:reasons.append('optimizer_rejection')
    if deadline_misses:reasons.append('planning_deadline_miss')
    if stale:reasons.append('stale_plan')
    if application_misses:reasons.append('application_deadline_miss')
    if result.get('execution',{}).get('worker_error'):reasons.append('worker_exception')
    clearance=load('clearance/summary.json',None)
    score=dict(schema_version=1,controller=result['controller'],execution_mode=mode,physical_task_success=physical,
        comparison_mode=result.get('comparison_mode'),
        geometric_clearance=clearance,
        optimizer_reliability_success=bool(physical and failed==0),legacy_success=result.get('success'),
        deadline_compliant_task_success=bool(physical and not(deadline_misses or stale or application_misses)) if mode=='deadline' else None,
        offline_compute_budget_compliant_task_success=bool(physical and all(t<=period for t in updates)) if mode=='offline' else None,
        collision=result.get('collision'),forbidden_contact_pairs=len(events),
        maximum_penetration_mm=-1000*min([e['min_distance_m'] for e in events],default=0.),
        completed=result.get('completed'),placed=result.get('placed'),valid_passage=passage.get('valid_traversal') if passage else None,
        failure_reasons=reasons,fault_exposure=fault_exposure,
        placement_error_xy_mm=result['placement_error_xy_m']*1000 if result.get('placement_error_xy_m') is not None else None,
        duration_s=result.get('duration_s'),optimizer_rejections=failed,optimizer_calls=len(optimizer),
        main_loop_update=timing(updates),optimizer=timing([r['solve_s'] for r in optimizer]),
        planning_job_latency=timing([j['latency_s'] for j in jobs if 'latency_s' in j]),
        planning_deadline_misses=deadline_misses if mode=='deadline' else None,
        stale_plan_rejections=stale if mode=='deadline' else None,application_deadline_misses=application_misses if mode=='deadline' else None,
        observation_hold_updates=result.get('observation_hold_updates',0),
        execution_outcomes={name:sum(r['outcome']==name for r in execution) for name in sorted({r['outcome'] for r in execution})},
        maximum_wall_lag_s=result.get('execution',{}).get('maximum_wall_lag_s'),
        endpoint_scope='Physical task outcome, numerical reliability and execution deadlines are distinct; no safety guarantee')
    return score


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('episode',type=Path);args=parser.parse_args()
    print(json.dumps(score_episode(args.episode),indent=2))


if __name__=='__main__':main()
