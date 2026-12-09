"""Pinned author example and explicitly limited clearance-rule transfers.

The Franka estimator, learned covariance table and controller are not transferred.
The experimental variants add state chance constraints to the author's complete
output-feedback NLP without changing its original expected-penalty objective.
"""
import hashlib
import json
import sys
import time
from pathlib import Path

import casadi as ca
import numpy as np
from scipy.stats import norm

from perception_mpc.paths import ROOT

VENDOR=ROOT/"vendor/ofsmpc"
# The unmodified upstream uses flat imports; this isolated benchmark owns them.
sys.path.insert(0,str(VENDOR/"src"))
from robot_nl_probdef import (get_params,get_dyn_discr,get_dyn_nom,get_output_func,
                             get_cost_stage,get_cost_terminal,get_constr_state,get_constr_contr)
from extendedKalmanFilter import createEKFstepfunc
from solverNominalMPC import solverNominalMPC
from solverOpenLoopSMPC import solverOpenLoopSMPC
from solverOutputFeedbackSMPC import solverOutputFeedbackSMPC
from ellipsoid_utils import vecToSymm
from simulate_closed_loop import simulate_closed_loop
sys.path.pop(0)


def verify_vendor():
    provenance=json.loads((VENDOR/"UPSTREAM.json").read_text())
    for name,digest in provenance["files_sha256"].items():
        if hashlib.sha256((VENDOR/name).read_bytes()).hexdigest()!=digest:
            raise RuntimeError("Vendored author source changed: "+name)
    return provenance


def position_variance(covariance,mode):
    """Position only: do not mix heading units with meter-valued uncertainty."""
    if mode=="directional":return covariance[0,0]
    if mode!="spectral_xy":raise ValueError(mode)
    a,b,c=covariance[0,0],covariance[1,1],(covariance[0,1]+covariance[1,0])/2
    return .5*(a+b+ca.sqrt((a-b)**2+4*c*c+1e-24))


def configure_backend(solver,mode=None,horizon_risk=.05):
    """Preserve author NLP; quiet logs and optionally append N state constraints."""
    decision,parameters=solver.decvar,solver.nlp_params
    objective=solver.solver.get_function("nlp_f")(decision,parameters)
    constraints=solver.solver.get_function("nlp_g")(decision,parameters)
    solver.projected_mode=mode
    if mode is not None:
        quantile=float(norm.ppf(1-horizon_risk/solver.N))
        extra=[]
        for k in range(1,solver.N+1):
            covariance=vecToSymm(solver.Sigma_vec_all[:,k],2*solver.nx)[:solver.nx,:solver.nx]
            variance=position_variance(covariance,mode)
            # Author covariance variables need not be PSD during NLP iterations.
            # A floor keeps expressions finite; feasible covariances follow the
            # original augmented dynamics. Match the author's variance floor.
            margin=quantile*ca.sqrt(ca.fmax(variance,solver.epsilon_var))
            extra.append(solver.params['rx_min']-solver.Xbar[0,k]+margin)
        constraints=ca.vertcat(constraints,*extra)
        solver.lbg=list(solver.lbg)+[-np.inf]*solver.N
        solver.ubg=np.r_[solver.ubg,np.zeros(solver.N)]
    solver.solver=ca.nlpsol("benchmark_solver","ipopt",{'x':decision,'p':parameters,'f':objective,'g':constraints},
                           {'ipopt.print_level':0,'print_time':False,'ipopt.sb':'yes'})


def make_problem():
    params=get_params()
    dynamics=get_dyn_discr(params);measurement=get_output_func(params)
    return params,dynamics,measurement,createEKFstepfunc(dynamics,measurement)


def make_solver(method,params,dynamics,measurement,risk=.05):
    args=(get_cost_stage(params),get_cost_terminal(params),params)
    kwargs={'constr_state':get_constr_state(params),'constr_contr':get_constr_contr(params)}
    if method=='author_nominal':solver=solverNominalMPC(get_dyn_nom(params),*args,**kwargs)
    elif method=='author_open_loop':solver=solverOpenLoopSMPC(dynamics,*args,**kwargs)
    elif method in ['author_output_feedback','of_project_spectral_xy','of_project_directional']:
        solver=solverOutputFeedbackSMPC(dynamics,measurement,*args,**kwargs)
    else:raise ValueError(method)
    solver.create_solver()
    mode={'of_project_spectral_xy':'spectral_xy','of_project_directional':'directional'}.get(method)
    configure_backend(solver,mode,risk)
    return solver


def reset_solver(solver,params,initial):
    solver.set_value_x0(params['x0bar'])
    if solver.uncertainty_aware:solver.set_value_P0(params['P0bar'])
    solver.set_initial_guess_primal(*initial)


def run_episode(solver,params,dynamics,measurement,ekf,draws,steps):
    """Author closed-loop sequence with JSON diagnostics and no safe imputation."""
    estimate=params['x0bar'].copy();covariance=params['P0bar'].copy()
    state=estimate+np.linalg.cholesky(covariance)@np.asarray(draws['initial'])
    states=[state.tolist()];estimates=[estimate.tolist()];covariances=[covariance.tolist()]
    controls=[];solves=[];status='complete'
    for k in range(steps):
        solver.set_value_x0(estimate)
        if solver.uncertainty_aware:solver.set_value_P0(covariance)
        start=time.perf_counter()
        try:
            accepted=bool(solver.solve());exception=None
        except Exception as error:accepted=False;exception=str(error)
        elapsed=time.perf_counter()-start
        stats=solver.solver.stats()
        record={'step':k,'accepted':accepted,'wall_time_s':elapsed,
                'return_status':stats.get('return_status'),'iterations':stats.get('iter_count'),'exception':exception}
        if accepted and getattr(solver,'projected_mode',None) is not None:
            g=np.asarray(solver.solver.get_function('nlp_g')(solver.init_guess,solver.pars_val)).reshape(-1)
            record['predicted_chance_slack_m']=(-g[-solver.N:]).tolist()
        solves.append(record)
        if not accepted:status='solver_failed';break
        control=np.asarray(solver.get_value_u0()).reshape(-1)
        state=np.asarray(dynamics(state,control,draws['process'][k],0)).reshape(-1)
        observation=measurement(state,draws['measurement'][k],0)
        estimate,covariance=ekf(estimate,control,observation,covariance,0)
        estimate=np.asarray(estimate).reshape(-1);covariance=np.asarray(covariance)
        if not all(np.isfinite(a).all() for a in [state,control,estimate,covariance]):
            status='nonfinite';break
        controls.append(control.tolist());states.append(state.tolist());estimates.append(estimate.tolist());covariances.append(covariance.tolist())
        if solver.uncertainty_aware:solver.set_value_P0(covariance)
        solver.set_initial_guess_by_shifting()
    return {'status':status,'states':states,'estimates':estimates,'covariances':covariances,'controls':controls,'solves':solves}


def episode_metrics(episode,params,steps):
    states=np.asarray(episode['states']);estimates=np.asarray(episode['estimates']);controls=np.asarray(episode['controls'])
    boundary=states[:,0]-params['rx_min'];complete=episode['status']=='complete' and len(controls)==steps
    violation=bool(np.any(boundary<0))
    nominal_cost=float(np.sum(states[:,0])+1e-6*np.sum(controls**2))
    realized_penalty=float(params['constr_x_pen']*np.maximum(-boundary[1:],0).sum())
    timings=[s['wall_time_s'] for s in episode['solves']]
    return {'complete':complete,'solver_failed':episode['status']=='solver_failed',
            'nonfinite':episode['status']=='nonfinite','violation_observed':violation,
            'safe_completed':complete and not violation,'completed_steps':len(controls),
            'minimum_rx_m':float(states[:,0].min()),'final_rx_m':float(states[-1,0]),
            'final_abs_ry_m':float(abs(states[-1,1])),
            'state_estimation_rmse':float(np.sqrt(np.mean((states-estimates)**2))),
            'position_estimation_rmse_m':float(np.sqrt(np.mean(np.sum((states[:,:2]-estimates[:,:2])**2,axis=1)))),
            'task_cost':nominal_cost if complete else None,
            'realized_penalized_cost':nominal_cost+realized_penalty if complete else None,
            'mean_solve_ms':float(np.mean(timings)*1000) if timings else None,
            'p95_solve_ms':float(np.quantile(timings,.95)*1000) if timings else None,
            'deadline_misses':sum(t>params['T']/params['N'] for t in timings)}
